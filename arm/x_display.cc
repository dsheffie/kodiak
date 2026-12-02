/* x_display.cc -- kodiak_arm --display (x_display.hh).  The X side follows
 * henry's ultra96v2_driver/newport_arm.cc: one thread owns the X connection,
 * redraws the rows that changed at FRAME_NS, and queues key and pointer
 * events for the main loop, which feeds them to the Sun keyboard and mouse at
 * its usual pace.
 *
 * Threads: render() only reads the model, so it runs here, racing the main
 * loop's register writes (a frame can tear; the next one is right).  For a
 * CG14 this thread is the only writer of the model's VRAM (kodiak_arm refuses
 * --display with --fb-dump, the other writer).
 *
 * The VRAM is read through a mapping of its own, cacheable and read-only:
 * kodiak_arm's O_SYNC (device) mapping reads 4 MB in ~80 ms on the board, this
 * one in ~7 ms.  The ARM's caches are not coherent with the PL's writes, so
 * each chunk is cleaned+invalidated (dc civac, allowed at EL0 on arm64 Linux)
 * before it is read; this mapping is never written, so the clean is a no-op. */
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include "fb.hh"
#include "x_display.hh"

static const long FRAME_NS = 40000000L;              /* 25 Hz */
static const uint32_t MAX_W = 1280, MAX_H = 1024;     /* the largest CG14 mode (cg14.hh) */
static const uint32_t CHUNK = 4096;
/* the Sun mouse is relative and the guest accelerates it, so the guest's
 * cursor drifts from ours; at our window's edge, push the guest past its edge
 * too so both clamp at the same place */
static const int32_t EDGE_PUSH = 64;

static std::thread g_thr;
static std::atomic<bool> g_stop{false};
static std::mutex g_lock;
static std::deque<x_input_t> g_in;

/* drop [p, p+n) from the ARM's caches so the next read comes from DRAM */
static void cache_inval(const uint8_t *p, uint32_t n) {
#ifdef __aarch64__
  for(uint32_t i = 0; i < n; i += 64) {
    asm volatile("dc civac, %0" :: "r"(p + i) : "memory");
  }
  asm volatile("dsb sy" ::: "memory");
#else
  (void)p;
  (void)n;
#endif
}

static void push_input(const x_input_t &e) {
  std::lock_guard<std::mutex> lk(g_lock);
  g_in.push_back(e);
}

void x_display_input(std::deque<x_input_t> *out) {
  std::lock_guard<std::mutex> lk(g_lock);
  while(not g_in.empty()) {
    out->push_back(g_in.front());
    g_in.pop_front();
  }
}

/* an unshifted X keysym -> USB HID usage; 0 = no such key.  The Sun Meta
 * (diamond) keys are NeXTSTEP's Command keys, which a VNC viewer rarely sends
 * as Super/Meta, so left Alt is Meta as well; right Alt stays Sun Alt. */
static uint32_t keysym_to_usb(KeySym k) {
  if(k >= XK_a and k <= XK_z) {
    return 0x04 + static_cast<uint32_t>(k - XK_a);
  }
  if(k >= XK_1 and k <= XK_9) {
    return 0x1e + static_cast<uint32_t>(k - XK_1);
  }
  if(k >= XK_F1 and k <= XK_F12) {
    return 0x3a + static_cast<uint32_t>(k - XK_F1);
  }
  switch(k)
    {
    case XK_0:            return 0x27;
    case XK_Return:       return 0x28;
    case XK_KP_Enter:     return 0x58;
    case XK_Escape:       return 0x29;
    case XK_BackSpace:    return 0x2a;
    case XK_Tab:          return 0x2b;
    case XK_space:        return 0x2c;
    case XK_minus:        return 0x2d;
    case XK_equal:        return 0x2e;
    case XK_bracketleft:  return 0x2f;
    case XK_bracketright: return 0x30;
    case XK_backslash:    return 0x31;
    case XK_semicolon:    return 0x33;
    case XK_apostrophe:   return 0x34;
    case XK_grave:        return 0x35;
    case XK_comma:        return 0x36;
    case XK_period:       return 0x37;
    case XK_slash:        return 0x38;
    case XK_Caps_Lock:    return 0x39;
    case XK_Insert:       return 0x49;
    case XK_Home:         return 0x4a;
    case XK_Prior:        return 0x4b;
    case XK_Delete:       return 0x4c;
    case XK_End:          return 0x4d;
    case XK_Next:         return 0x4e;
    case XK_Right:        return 0x4f;
    case XK_Left:         return 0x50;
    case XK_Down:         return 0x51;
    case XK_Up:           return 0x52;
    case XK_Control_L:    return 0xe0;
    case XK_Shift_L:      return 0xe1;
    case XK_Alt_L:        return 0xe3;   /* Meta = Command, see above */
    case XK_Super_L:      return 0xe3;
    case XK_Meta_L:       return 0xe3;
    case XK_Control_R:    return 0xe4;
    case XK_Shift_R:      return 0xe5;
    case XK_Alt_R:        return 0xe2;   /* Sun Alt */
    case XK_Super_R:      return 0xe7;
    case XK_Meta_R:       return 0xe7;
    default:              return 0;
    }
}

struct x_win_t {
  Display *dpy = nullptr;
  Visual *vis = nullptr;
  Window win = 0;
  GC gc = nullptr;
  XImage *img = nullptr;
  uint32_t w = 0, h = 0;
};

/* (re)size the window and the XImage over cur to w x h */
static void x_resize(x_win_t *x, std::vector<uint32_t> *cur, uint32_t w, uint32_t h) {
  if(x->img != nullptr) {
    x->img->data = nullptr;   /* the vector owns the pixels */
    XDestroyImage(x->img);
  }
  x->w = w;
  x->h = h;
  XResizeWindow(x->dpy, x->win, w, h);
  x->img = XCreateImage(x->dpy, x->vis, 24, ZPixmap, 0, reinterpret_cast<char *>(cur->data()),
			w, h, 32, w * 4);
}

static void x_main(x_win_t x, framebuffer_t *fb, uint8_t *model_vram, const uint8_t *vram,
		   uint32_t vram_size) {
  std::vector<uint32_t> cur(MAX_W * MAX_H), prev(MAX_W * MAX_H, 0);
  std::vector<uint8_t> chunk(CHUNK);
  int32_t last_x = -1, last_y = -1, acc_dx = 0, acc_dy = 0;
  uint8_t buttons = 0;
  uint64_t last_gen = ~0ULL;
  bool full = true;
  struct timespec next;
  clock_gettime(CLOCK_MONOTONIC, &next);
  while(not g_stop.load(std::memory_order_relaxed)) {
    while(XPending(x.dpy)) {
      XEvent e;
      XNextEvent(x.dpy, &e);
      if(e.type == Expose) {
	full = true;
      }
      else if(e.type == KeyPress or e.type == KeyRelease) {
	/* X autorepeat is a Release+Press pair with one timestamp; the guest
	 * repeats keys itself */
	if(e.type == KeyRelease and XPending(x.dpy)) {
	  XEvent nx;
	  XPeekEvent(x.dpy, &nx);
	  if(nx.type == KeyPress and nx.xkey.time == e.xkey.time and nx.xkey.keycode == e.xkey.keycode) {
	    XNextEvent(x.dpy, &nx);
	    continue;
	  }
	}
	const uint32_t usb = keysym_to_usb(XLookupKeysym(&e.xkey, 0));
	if(usb != 0) {
	  push_input({false, usb, e.type == KeyPress, 0, 0, 0});
	}
      }
      else if(e.type == MotionNotify) {
	if(last_x >= 0) {
	  acc_dx += e.xmotion.x - last_x;
	  acc_dy += e.xmotion.y - last_y;
	}
	last_x = e.xmotion.x;
	last_y = e.xmotion.y;
	if(last_x <= 0) {
	  acc_dx -= EDGE_PUSH;
	}
	else if(last_x >= static_cast<int32_t>(x.w) - 1) {
	  acc_dx += EDGE_PUSH;
	}
	if(last_y <= 0) {
	  acc_dy -= EDGE_PUSH;
	}
	else if(last_y >= static_cast<int32_t>(x.h) - 1) {
	  acc_dy += EDGE_PUSH;
	}
      }
      else if(e.type == ButtonPress or e.type == ButtonRelease) {
	/* X 1/2/3 = left/middle/right -> Sun bits 4/2/1 */
	static const uint8_t s_bit[4] = {0, 4, 2, 1};
	if(e.xbutton.button >= 1 and e.xbutton.button <= 3) {
	  const uint8_t b = s_bit[e.xbutton.button];
	  buttons = (e.type == ButtonPress) ? (buttons | b) : (buttons & ~b);
	  push_input({true, 0, false, acc_dx, acc_dy, buttons});
	  acc_dx = 0;
	  acc_dy = 0;
	  /* the guest acts on a mouse packet only when the next one arrives
	   * (docs/software-stack.md, known problems), so follow the button
	   * change with two packets of net zero motion */
	  push_input({true, 0, false, 1, 0, buttons});
	  push_input({true, 0, false, -1, 0, buttons});
	}
      }
    }
    if(acc_dx != 0 or acc_dy != 0) {
      push_input({true, 0, false, acc_dx, acc_dy, buttons});
      acc_dx = 0;
      acc_dy = 0;
    }

    const uint32_t w = fb->width(), h = fb->height();
    if(w != x.w or h != x.h) {
      x_resize(&x, &cur, w, h);
      full = true;
    }
    /* the CG14's VRAM: copy what changed into the model, a chunk at a time
     * (one pass over the uncached DRAM mapping) */
    bool changed = full or (fb->gen != last_gen);
    last_gen = fb->gen;
    if(model_vram != nullptr) {
      const uint32_t n = std::min(vram_size, w * h * 4);
      for(uint32_t off = 0; off < n; off += CHUNK) {
	const uint32_t len = std::min(CHUNK, n - off);
	cache_inval(vram + off, len);
	memcpy(chunk.data(), vram + off, len);
	if(memcmp(chunk.data(), model_vram + off, len) != 0) {
	  memcpy(model_vram + off, chunk.data(), len);
	  changed = true;
	}
      }
    }
    if(changed) {
      fb->render(cur.data());
      /* a mode change mid-render: the next frame starts over at the new size */
      if(fb->width() == w and fb->height() == h) {
	uint32_t y0 = 0, y1 = h - 1;
	if(not full) {
	  while(y0 < h and memcmp(&cur[y0 * w], &prev[y0 * w], w * 4) == 0) {
	    y0++;
	  }
	  while(y1 > y0 and memcmp(&cur[y1 * w], &prev[y1 * w], w * 4) == 0) {
	    y1--;
	  }
	}
	if(y0 < h) {
	  XPutImage(x.dpy, x.win, x.gc, x.img, 0, y0, 0, y0, w, y1 - y0 + 1);
	  XFlush(x.dpy);
	  memcpy(&prev[y0 * w], &cur[y0 * w], static_cast<size_t>(y1 - y0 + 1) * w * 4);
	}
	full = false;
      }
    }
    next.tv_nsec += FRAME_NS;
    if(next.tv_nsec >= 1000000000L) {
      next.tv_sec++;
      next.tv_nsec -= 1000000000L;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
  }
  if(x.img != nullptr) {
    x.img->data = nullptr;
    XDestroyImage(x.img);
  }
  XCloseDisplay(x.dpy);
}

bool x_display_start(const std::string &disp, framebuffer_t *fb, uint8_t *model_vram,
		     uint64_t vram_pa, uint32_t vram_size) {
  const uint8_t *vram = nullptr;
  if(model_vram != nullptr) {
    const int fd = open("/dev/mem", O_RDONLY);   /* not O_SYNC: cacheable */
    void *v = (fd < 0) ? MAP_FAILED : mmap(nullptr, vram_size, PROT_READ, MAP_SHARED, fd, vram_pa);
    if(fd >= 0) {
      close(fd);
    }
    if(v == MAP_FAILED) {
      perror("kodiak_arm: --display: mapping the VRAM");
      return false;
    }
    vram = static_cast<const uint8_t *>(v);
  }
  x_win_t x;
  x.dpy = XOpenDisplay(disp.c_str());
  if(x.dpy == nullptr) {
    fprintf(stderr, "kodiak_arm: cannot open X display %s\n", disp.c_str());
    return false;
  }
  const int scr = DefaultScreen(x.dpy);
  x.vis = DefaultVisual(x.dpy, scr);
  if(DefaultDepth(x.dpy, scr) != 24 or x.vis->red_mask != 0xff0000 or x.vis->blue_mask != 0xff) {
    fprintf(stderr, "kodiak_arm: X display %s is not 24-bit RGB888\n", disp.c_str());
    XCloseDisplay(x.dpy);
    return false;
  }
  x.w = fb->width();
  x.h = fb->height();
  x.win = XCreateSimpleWindow(x.dpy, RootWindow(x.dpy, scr), 0, 0, x.w, x.h, 0, 0, BlackPixel(x.dpy, scr));
  XStoreName(x.dpy, x.win, "Kodiak (SPARCstation 20)");
  XSelectInput(x.dpy, x.win, ExposureMask | KeyPressMask | KeyReleaseMask |
	       ButtonPressMask | ButtonReleaseMask | PointerMotionMask);
  XMapWindow(x.dpy, x.win);
  x.gc = DefaultGC(x.dpy, scr);
  x.w = 0;   /* x_main sizes the image on its first frame */
  x.h = 0;
  g_stop = false;
  g_thr = std::thread(x_main, x, fb, model_vram, vram, vram_size);
  fprintf(stderr, "kodiak_arm: screen on X display %s\n", disp.c_str());
  return true;
}

void x_display_stop() {
  if(g_thr.joinable()) {
    g_stop = true;
    g_thr.join();
  }
}
