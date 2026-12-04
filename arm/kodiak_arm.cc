/* kodiak_arm.cc -- the ARM side of Kodiak (the SPARCstation 20 SoC) on the
 * Ultra96-v2.
 *
 * The PL runs the superdupersparc core and the devices in RTL (SLAVIO misc,
 * counter/timers, interrupt controller, the ECC and IOMMU registers).  This
 * program runs every other device: ss10sim's sun4m C++ models (the ZS serial
 * ports, NVRAM, ESP + SCSI disks, Lance, TCX), served through the window
 * (rtl/arm_window.sv, win_service.h -- the same code kodiak_tb runs).
 *
 * DRAM (the 496 MB the kernel reserves, base = S00 write 0x06, mask = write 0x08):
 *   0x00000000  guest RAM (kodiak_soc's RAM_BYTES, 256 MB)
 *   0x1c000000  the CG14's VRAM, 8 MB (kodiak_soc sends VRAM to memory; --fb-dump
 *               copies it out in bulk)
 *   0x1d000000  the boot PROM, 1 MB (OBP is loaded here)
 *   0x1e000000  the window's staging region (16 MB, to the end)
 *
 * DMA (ESP, Lance) translates DVMA on the ARM (sun4m_t::iommu_dma) with the
 * IOMMU's CTRL and BASE from the RTL, and reads and writes guest RAM directly;
 * each line is first snooped out of the core's caches (arm_snoop.sv), and a
 * written line again after, so DRAM and the caches agree.
 *
 * NVRAM: ss20_nvram_nodiag.bin (--nvram) is the SS-20 image with a valid
 * configuration checksum and diag-switch? false, written by OBP itself
 * (setenv under ss10sim).  With an invalid checksum OBP falls back to
 * diag-switch? true and runs the full 256 MB memory test -- MMU-bypass
 * stda/ldda, uncached, one memory round trip each: ~4 of the 7 minutes to a
 * Solaris prompt on the board. */
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/stat.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <boost/program_options.hpp>
#include "driver.hh"
#include "interpret.hh"
#include "sparse_mem.hh"
#include "sun4m.hh"
#include "scsi.hh"
#include "tcx.hh"
#include "keymap.hh"
#ifdef KODIAK_X11
#include "x_display.hh"
#endif
#include <deque>
#include "win_service.h"

namespace po = boost::program_options;

/* S00_AXI registers (Kodiak) */
enum {
  REG_CONTROL0 = 0x00, REG_CONTROL = 0x04, REG_RESUME_PC = 0x05, REG_BASE = 0x06, REG_MAGIC = 0x08,
  REG_MASK = 0x08, REG_SNOOP_SEQ = 0x0d, REG_SNOOP_LINE = 0x0f,
  REG_SNOOP_DONE = 0x30, REG_IOMMU_CTRL = 0x31, REG_IOMMU_BASE = 0x32, REG_SYS_RESETS = 0x33,
  REG_SYS_RESET_ACK = 0x34,   /* write: the system resets whose device models are reset */
  /* debug readback */
  REG_STATUS = 0x03, REG_LAST_PC = 0x07, REG_LAST_ADDR = 0x09, REG_INSNS = 0x28,
  REG_WIN_HELD = 0x21,   /* {held load pending, its recno[30:0]} */
  /* HW_TOPDOWN counters: write {high half, counter} to 0x24, read that half at 0x02 */
  REG_PMU_SEL = 0x24, REG_PMU_DATA = 0x02,
  /* snoop_storm.sv (debug): ctrl {gap mask[31:16], wbinv, enable}, base pa[35:4], line mask;
   * read 0x35 = storm snoops done */
  REG_STORM_CTRL = 0x35, REG_STORM_BASE = 0x36, REG_STORM_MASK = 0x37, REG_STORM_COUNT = 0x35,
  REG_STORM_SLEEP = 0x38,
};
static const uint32_t CTRL_RESET = 1u << 0, CTRL_RESUME = 1u << 1;
static const uint32_t STATUS_READY = 1u << 0;   /* ready_for_resume */
static const uint32_t MAGIC = 0x7370696d;
static const uint64_t DRAM_SIZE = 496ULL << 20;    /* reserved by the kernel (as Henry's driver):
						    * never touch past it -- that is kernel memory */
static const uint64_t RAM_BYTES = 256ULL << 20;
static const uint64_t PROM_OFF = 0x1d000000ULL;
static const uint64_t VRAM_OFF = 0x1c000000ULL;   /* the AXI wrapper's VRAM fold */

static Driver *g_d = nullptr;

/* --elf: a bare-metal test's loadable segments (ELF32, big-endian SPARC) copied into guest
 * RAM at their physical addresses, after the DRAM is cleared */
static bool load_elf_ram(const std::string &path, uint8_t *ram) {
  FILE *f = fopen(path.c_str(), "rb");
  if(f == nullptr) {
    perror(path.c_str());
    return false;
  }
  std::vector<uint8_t> b;
  uint8_t buf[65536];
  size_t n;
  while((n = fread(buf, 1, sizeof(buf), f)) > 0) {
    b.insert(b.end(), buf, buf + n);
  }
  fclose(f);
  auto be32 = [&](size_t o) -> uint32_t {
    return (static_cast<uint32_t>(b[o]) << 24) | (static_cast<uint32_t>(b[o + 1]) << 16) |
      (static_cast<uint32_t>(b[o + 2]) << 8) | b[o + 3];
  };
  auto be16 = [&](size_t o) -> uint32_t {
    return (static_cast<uint32_t>(b[o]) << 8) | b[o + 1];
  };
  if(b.size() < 52 or memcmp(b.data(), "\177ELF\001\002", 6) != 0) {
    fprintf(stderr, "kodiak_arm: %s is not a big-endian ELF32\n", path.c_str());
    return false;
  }
  const uint32_t phoff = be32(28), phentsize = be16(42), phnum = be16(44);
  for(uint32_t i = 0; i < phnum; i++) {
    const size_t ph = phoff + i * phentsize;
    if(ph + 32 > b.size() or be32(ph) != 1) {   /* PT_LOAD */
      continue;
    }
    const uint32_t off = be32(ph + 4), pa = be32(ph + 12), filesz = be32(ph + 16), memsz = be32(ph + 20);
    if(static_cast<uint64_t>(pa) + memsz > RAM_BYTES or static_cast<uint64_t>(off) + filesz > b.size()) {
      fprintf(stderr, "kodiak_arm: %s: a segment outside guest RAM or the file\n", path.c_str());
      return false;
    }
    memcpy(ram + pa, b.data() + off, filesz);
    printf("kodiak_arm: --elf: %u bytes at pa 0x%08x\n", filesz, pa);
  }
  return true;
}

/* --pmu: the core's HW_TOPDOWN counters (superdupersparc core.sv, core_l1d_l1i.sv),
 * snapshotted when the console prints a C95_BEGIN / UB_BEGIN line and printed as
 * deltas at the matching *_END line.  The counters are 48 bits wide. */
static const int N_PMU = 23;
static const char *const g_pmu_names[N_PMU] = {
  "cycles", "retired", "allocated", "fe_lat", "fe_bw",
  "be_rob_full", "be_uq_full", "be_freelist", "be_oldest_first", "be_pending_fault",
  "be_other", "be_pairing", "not_active", nullptr, nullptr, nullptr,
  "l1i_acc", "l1i_hit", "l1d_acc", "l1d_hit", "l2_acc", "l2_hit", "l2_snp_absorb"
};
static uint64_t g_pmu_start[N_PMU];
static std::string g_pmu_tag;

static uint32_t pmu_half(int i, bool hi) {
  g_d->write32(REG_PMU_SEL, static_cast<uint32_t>(i) | (hi ? 0x20u : 0u));
  /* the select and the value each cross two flop stages: a first read covers them */
  g_d->read32(REG_PMU_DATA);
  return g_d->read32(REG_PMU_DATA);
}

/* SIGTERM/SIGINT: leave the run loop, so the exit summary (window counts,
 * the --storm snoop and D3-absorb counts) prints */
static volatile sig_atomic_t g_stop = 0;
static void stop_handler(int) {
  g_stop = 1;
}

static uint64_t pmu_read(int i) {
  for(;;) {
    const uint32_t hi0 = pmu_half(i, true);
    const uint32_t lo = pmu_half(i, false);
    const uint32_t hi1 = pmu_half(i, true);
    if(hi0 == hi1) {
      return (static_cast<uint64_t>(hi1) << 32) | lo;
    }
  }
}

static void pmu_snapshot(uint64_t v[N_PMU]) {
  for(int i = 0; i < N_PMU; i++) {
    v[i] = (g_pmu_names[i] != nullptr) ? pmu_read(i) : 0;
  }
}

static bool starts_with(const std::string &s, const char *p) {
  return s.compare(0, strlen(p), p) == 0;
}

static void pmu_line(const std::string &line) {
  if(starts_with(line, "C95_BEGIN") or starts_with(line, "UB_BEGIN")) {
    g_pmu_tag = line;
    pmu_snapshot(g_pmu_start);
    return;
  }
  if(not (starts_with(line, "C95_END") or starts_with(line, "UB_END")) or g_pmu_tag.empty()) {
    return;
  }
  uint64_t now[N_PMU], d[N_PMU];
  pmu_snapshot(now);
  for(int i = 0; i < N_PMU; i++) {
    d[i] = now[i] - g_pmu_start[i];
  }
  /* slots: 2 per ACTIVE cycle */
  const double slots = 2.0 * static_cast<double>(d[0] - d[12]);
  const uint64_t be = d[5] + d[6] + d[7] + d[8] + d[9] + d[10] + d[11];
  printf("\nPMU %s: cycles=%llu retired=%llu ipc=%.3f | slots: alloc %.1f%% fe_lat %.1f%% fe_bw %.1f%% be %.1f%%"
	 " (rob %.1f%% uq %.1f%% fl %.1f%% other %.1f%%) | not_active %.1f%% of cycles"
	 " | l1i miss %llu l1d miss %llu l2 miss %llu\n",
	 g_pmu_tag.c_str() + (starts_with(g_pmu_tag, "UB") ? 0 : 10),
	 static_cast<unsigned long long>(d[0]), static_cast<unsigned long long>(d[1]),
	 d[0] ? static_cast<double>(d[1]) / d[0] : 0.0,
	 100.0 * d[2] / slots, 100.0 * d[3] / slots, 100.0 * d[4] / slots, 100.0 * be / slots,
	 100.0 * d[5] / slots, 100.0 * d[6] / slots, 100.0 * d[7] / slots,
	 100.0 * (d[8] + d[9] + d[10] + d[11]) / slots,
	 d[0] ? 100.0 * d[12] / d[0] : 0.0,
	 static_cast<unsigned long long>(d[16] - d[17]), static_cast<unsigned long long>(d[18] - d[19]),
	 static_cast<unsigned long long>(d[20] - d[21]));
  printf("PMU_RAW %s:", g_pmu_tag.c_str());
  for(int i = 0; i < N_PMU; i++) {
    if(g_pmu_names[i] != nullptr) {
      printf(" %s=%llu", g_pmu_names[i], static_cast<unsigned long long>(d[i]));
    }
  }
  printf("\n");
  fflush(stdout);
  g_pmu_tag.clear();
}
static uint8_t *g_dram = nullptr;
static uint32_t g_snoop_seq = 0;
static uint64_t g_snoops = 0;
static uint64_t g_t0_ns = 0;
static win_svc_t g_win;

#ifdef ENABLE_WIN_STATS
/* Window traffic per device, to see where the board's time goes: every access
 * the PL captures is a round trip through this program, and a read holds the
 * core until it is answered.  ns = time inside the model (DMA snoops
 * included); the rest of a round trip is the ring and the doorbells.  Printed
 * every STAT_PERIOD_NS with the core's instruction count, and once at exit.
 * Off by default (two clock reads per record): make WIN_STATS=1. */
struct dev_stat_t {
  const char *name;
  uint64_t lo, hi;
  uint64_t reads, writes, ns;
  uint64_t p_reads, p_writes, p_ns;   /* at the last periodic line */
};
static dev_stat_t g_dev_stats[] = {
  {"kbd/ms-zs", 0xff1000000ULL, 0xff1000008ULL, 0, 0, 0, 0, 0, 0},
  {"serial-zs", 0xff1100000ULL, 0xff1100008ULL, 0, 0, 0, 0, 0, 0},
  {"nvram",     0xff1200000ULL, 0xff1200000ULL + SUN4M_NVRAM_SIZE, 0, 0, 0, 0, 0, 0},
  {"dma",       0xef0400000ULL, 0xef0400024ULL, 0, 0, 0, 0, 0, 0},
  {"esp",       0xef0800000ULL, 0xef0800040ULL, 0, 0, 0, 0, 0, 0},
  {"lance",     0xef0c00000ULL, 0xef0c00004ULL, 0, 0, 0, 0, 0, 0},
  {"tcx",       tcx_t::BASE, tcx_t::BASE + tcx_t::SPAN, 0, 0, 0, 0, 0, 0},
  {"cg14-regs", cg14_t::REG_BASE, cg14_t::REG_BASE + cg14_t::REG_SPAN, 0, 0, 0, 0, 0, 0},
  {"cg14-vram", cg14_t::VRAM_BASE, cg14_t::VRAM_BASE + cg14_t::VRAM_SPAN, 0, 0, 0, 0, 0, 0},
  {"other",     0, ~0ULL, 0, 0, 0, 0, 0, 0},
};
static const uint64_t STAT_PERIOD_NS = 30ULL * 1000000000ULL;

static dev_stat_t *dev_stat(uint64_t pa) {
  dev_stat_t *d = g_dev_stats;
  while(not (pa >= d->lo and pa < d->hi)) {
    ++d;
  }
  return d;
}
#endif

static uint64_t mono_ns();

/* --fb-dump: the board has no display, so the screen goes to a PPM file (written
 * to FILE.tmp and renamed, so a reader never sees half a frame) */
static const uint64_t FB_DUMP_NS = 5ULL * 1000000000ULL;
static void write_ppm(const framebuffer_t *fb, const std::string &path) {
  const uint32_t w = fb->width(), h = fb->height();
  if(w == 0 or h == 0) {
    return;
  }
  std::vector<uint32_t> px(static_cast<size_t>(w) * h);
  fb->render(px.data());
  const std::string tmp = path + ".tmp";
  FILE *fp = fopen(tmp.c_str(), "wb");
  if(fp == nullptr) {
    return;
  }
  fprintf(fp, "P6\n%u %u\n255\n", w, h);
  std::vector<uint8_t> row(static_cast<size_t>(w) * 3);
  for(uint32_t y = 0; y < h; y++) {
    for(uint32_t x = 0; x < w; x++) {
      const uint32_t v = px[static_cast<size_t>(y) * w + x];
      row[3 * x + 0] = (v >> 16) & 0xff;
      row[3 * x + 1] = (v >> 8) & 0xff;
      row[3 * x + 2] = v & 0xff;
    }
    fwrite(row.data(), 1, row.size(), fp);
  }
  fclose(fp);
  rename(tmp.c_str(), path.c_str());
}

/* the Sun keyboard (a framebuffer without --no-kbd): ASCII as key events, keycode |
 * 0x80 = release, as ss10sim --kbd-input; ^A-^Z are Control + the letter */
/* one keyboard or mouse event: a Sun keycode (| 0x80 = release), or mouse motion
 * (y down positive) with the button state (bit 2 left, 1 middle, 0 right) */
struct input_ev_t {
  bool mouse;
  uint8_t key;
  int32_t dx, dy;
  uint8_t buttons;
};
static void push_key(std::deque<input_ev_t> *q, uint8_t k) {
  q->push_back({false, k, 0, 0, 0});
}
static void ascii_to_keys(int c, std::deque<input_ev_t> *keys) {
  const uint8_t sun_shift = usb_to_sun(0xe1), sun_ctrl = usb_to_sun(0xe0);
  if(c >= 1 and c <= 26 and c != '\t' and c != '\n' and c != '\r') {
    const uint8_t k = usb_to_sun(0x04 + (c - 1));
    push_key(keys, sun_ctrl);
    push_key(keys, k);
    push_key(keys, k | 0x80);
    push_key(keys, sun_ctrl | 0x80);
    return;
  }
  bool shift = false;
  const uint8_t k = usb_to_sun(ascii_to_usb(static_cast<char>((c == '\r') ? '\n' : c), &shift));
  if(k == 0) {
    return;
  }
  if(shift) {
    push_key(keys, sun_shift);
  }
  push_key(keys, k);
  push_key(keys, k | 0x80);
  if(shift) {
    push_key(keys, sun_shift | 0x80);
  }
}

/* --input-fifo: one command per line --
 *   type TEXT      TEXT on the keyboard (\n = Return)
 *   meta C         Meta (NeXTSTEP's Command) + C
 *   ctrl C         Control + C
 *   move DX DY     mouse motion, in steps of at most 8 so the OS's acceleration
 *                  stays out of it (y down positive)
 *   home           far up and left: the cursor parks in the top-left corner
 *   down | up | click   the left button */
static void input_command(const std::string &line, std::deque<input_ev_t> *q, uint8_t *buttons) {
  const size_t sp = line.find(' ');
  const std::string cmd = line.substr(0, sp);
  const std::string arg = (sp == std::string::npos) ? "" : line.substr(sp + 1);
  if(cmd == "type") {
    for(size_t i = 0; i < arg.size(); i++) {
      if(arg[i] == '\\' and i + 1 < arg.size() and arg[i + 1] == 'n') {
	ascii_to_keys('\n', q);
	i++;
      }
      else {
	ascii_to_keys(static_cast<uint8_t>(arg[i]), q);
      }
    }
  }
  else if((cmd == "meta" or cmd == "ctrl") and not arg.empty()) {
    const uint8_t mod = usb_to_sun((cmd == "meta") ? 0xe3 : 0xe0);
    bool shift = false;
    const uint8_t k = usb_to_sun(ascii_to_usb(arg[0], &shift));
    push_key(q, mod);
    push_key(q, k);
    push_key(q, k | 0x80);
    push_key(q, mod | 0x80);
  }
  else if(cmd == "move" or cmd == "home") {
    int32_t dx = -4000, dy = -4000;
    if(cmd == "move" and sscanf(arg.c_str(), "%d %d", &dx, &dy) != 2) {
      fprintf(stderr, "kodiak_arm: input-fifo: bad move '%s'\n", arg.c_str());
      return;
    }
    while(dx != 0 or dy != 0) {
      const int32_t sx = std::max(-8, std::min(8, dx)), sy = std::max(-8, std::min(8, dy));
      q->push_back({true, 0, sx, sy, *buttons});
      dx -= sx;
      dy -= sy;
    }
  }
  else if(cmd == "down" or cmd == "up" or cmd == "click") {
    if(cmd != "up") {
      *buttons |= 4;
      q->push_back({true, 0, 0, 0, *buttons});
    }
    if(cmd != "down") {
      *buttons &= ~4;
      q->push_back({true, 0, 0, 0, *buttons});
    }
  }
  else if(not cmd.empty()) {
    fprintf(stderr, "kodiak_arm: input-fifo: unknown command '%s'\n", line.c_str());
  }
}
static const uint64_t KBD_EVENT_NS = 20ULL * 1000000ULL;   /* one key event per 20 ms */

static uint64_t mono_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

/* the C++ models' clock: real time since the core started */
static uint64_t board_clock_ns(void *ctx) {
  (void)ctx;
  return mono_ns() - g_t0_ns;
}

static void doorbell(void *ctx, uint32_t reg, uint32_t v) {
  (void)ctx;
  g_d->write32(reg, v);
}

/* one line out of the core's caches (WBINV), so DRAM holds its latest data */
static void snoop_line(uint64_t line) {
  ring_wmb();
  g_d->write32(REG_SNOOP_LINE, static_cast<uint32_t>(line >> 4));
  g_d->write32(REG_SNOOP_SEQ, ++g_snoop_seq);
  while(g_d->read32(REG_SNOOP_DONE) != g_snoop_seq) {
    /* the L2 takes the snoop only while the core is not waiting on us: NACK a
     * held window load (win_service.h) */
    win_nack_held(&g_win, g_d->read32(REG_WIN_HELD));
  }
  ring_rmb();
  ++g_snoops;
}

/* --dma-seq LINE:WORD:USEC: the load-load ordering test's DMA writer (sparc_tests
 * ldld_dma.S BOARD=1, as ooo_core --dma-seq): every USEC the next number goes into
 * the line at LINE (DRAM, then snooped out of the core's caches -- the guest only
 * reads it, so the WBINV writes nothing back) and only then into WORD, which the
 * guest reads uncached */
static uint64_t g_seq_line = 0, g_seq_word = 0, g_seq_ns = 0, g_seq_next = 0;
static uint32_t g_seq_n = 0;
static void put_be32(uint64_t pa, uint32_t v) {
  for(int k = 0; k < 4; k++) {
    g_dram[pa + k] = static_cast<uint8_t>(v >> (8 * (3 - k)));
  }
}
static void dma_seq_tick() {
  if(g_seq_ns == 0 or mono_ns() < g_seq_next) {
    return;
  }
  ++g_seq_n;
  put_be32(g_seq_line, g_seq_n);
  snoop_line(g_seq_line);
  put_be32(g_seq_word, g_seq_n);
  g_seq_next = mono_ns() + g_seq_ns;
}

static void dma_snoop(void *ctx, uint64_t pa, uint32_t len) {
  (void)ctx;
  for(uint64_t line = pa & ~15ULL; line < pa + len; line += 16) {
    snoop_line(line);
  }
}

static void iommu_from_rtl(sun4m_t *board);

/* the models behind the window */
struct board_ctx_t {
  sun4m_t *board;
  state_t *s;
};
static uint32_t win_read(void *ctx, uint64_t pa, uint32_t size, bool *bus_error) {
  board_ctx_t *b = static_cast<board_ctx_t*>(ctx);
#ifdef ENABLE_WIN_STATS
  dev_stat_t *d = dev_stat(pa);
  const uint64_t t0 = mono_ns();
  const uint32_t v = b->board->read(b->s, pa, size, bus_error);
  d->ns += mono_ns() - t0;
  ++d->reads;
  return v;
#else
  return b->board->read(b->s, pa, size, bus_error);
#endif
}
static void win_write(void *ctx, uint64_t pa, uint32_t size, uint32_t v, bool *bus_error) {
  board_ctx_t *b = static_cast<board_ctx_t*>(ctx);
#ifdef ENABLE_WIN_STATS
  dev_stat_t *d = dev_stat(pa);
  const uint64_t t0 = mono_ns();
#endif
  iommu_from_rtl(b->board);   /* a store can start a DMA */
  b->board->write(b->s, pa, size, v, bus_error);
#ifdef ENABLE_WIN_STATS
  d->ns += mono_ns() - t0;
  ++d->writes;
#endif
}

/* the IOMMU registers live in RTL: the DMA translation reads them from there,
 * before anything that can start or continue a DMA (a store, a device event) */
static void iommu_from_rtl(sun4m_t *board) {
  board->iommu[0] = g_d->read32(REG_IOMMU_CTRL);
  board->iommu[1] = g_d->read32(REG_IOMMU_BASE);
}

/* the interrupt sources of the devices on the ARM (kodiak_tb's ext_irq) */
static uint32_t ext_irq(const sun4m_t *b) {
  return (b->kbd_ms.irq ? (1u << 14) : 0) | (b->serial.irq ? (1u << 15) : 0) |
    (b->fdc.irq ? (1u << 22) : 0) | (b->espdma.irq ? (1u << 18) : 0) |
    (b->ledma.irq ? (1u << 16) : 0);
}

#ifdef ENABLE_WIN_STATS
/* one stats line: the core's instructions and each device's window traffic,
 * since the last line (periodic) or since the start (final) */
static void print_stats(const char *tag, bool periodic, uint64_t elapsed_ns, uint64_t insns) {
  fprintf(stderr, "\nstat %s: %.1f s, %.1fM insns (%.2fM/s), %llu snoops so far", tag, elapsed_ns * 1e-9,
	  insns * 1e-6, (elapsed_ns != 0) ? insns * 1e3 / elapsed_ns : 0.0,
	  static_cast<unsigned long long>(g_snoops));
  for(dev_stat_t &d : g_dev_stats) {
    const uint64_t r = d.reads - (periodic ? d.p_reads : 0);
    const uint64_t w = d.writes - (periodic ? d.p_writes : 0);
    const uint64_t ns = d.ns - (periodic ? d.p_ns : 0);
    if(r + w != 0) {
      fprintf(stderr, " | %s r %llu w %llu %.2f s", d.name, static_cast<unsigned long long>(r),
	      static_cast<unsigned long long>(w), ns * 1e-9);
    }
    if(periodic) {
      d.p_reads = d.reads;
      d.p_writes = d.writes;
      d.p_ns = d.ns;
    }
  }
  fprintf(stderr, "\n");
}
#endif

/* --scsi-disk / --scsi-cdrom "[ID:]image", as ss10sim's */
static bool attach_scsi(sun4m_t *m, const std::vector<std::string> &specs, scsi_dev_t::type_t t,
			uint32_t first_id) {
  uint32_t next = first_id;
  for(const std::string &spec : specs) {
    uint32_t id;
    std::string path = spec;
    if(spec.size() > 2 and spec[1] == ':' and spec[0] >= '0' and spec[0] <= '6') {
      id = spec[0] - '0';
      path = spec.substr(2);
    }
    else {
      while(next < 7 and m->scsi[next] != nullptr) {
	next++;
      }
      id = next;
    }
    if(id >= 7 or m->scsi[id] != nullptr) {
      fprintf(stderr, "scsi: no free target ID for '%s'\n", spec.c_str());
      return false;
    }
    scsi_dev_t *d = new scsi_dev_t(t, path);
    if(not d->ok()) {
      delete d;
      return false;
    }
    m->scsi[id] = d;
    fprintf(stderr, "scsi: target %u: %s\n", id, path.c_str());
  }
  return true;
}

int main(int argc, char *argv[]) {
  std::string rom, nvram, tcx_rom, fb_dump, kbd_input, input_fifo, display;
  uint64_t kbd_input_after = 0;
  bool cg14 = false;
  uint32_t cg14_depth = 0;
  std::vector<std::string> scsi_disks, scsi_cdroms;
  uint64_t control = 0xa0050000ULL;   /* the BD address of the axi_is_the_worst slave */
  bool no_kbd = false;
  uint64_t scsi_cmd_us = 250;
  bool no_esp_timing = false;
  bool pmu = false;
  std::string storm, elf;
  bool storm_drop = false;
  uint32_t storm_sleep = 0;
  std::string dma_seq;
  try {
    po::options_description desc("Options");
    desc.add_options()
      ("help", "Print help messages")
      ("rom,r", po::value<std::string>(&rom)->required(), "SS-20 boot PROM image (OBP 2.25R)")
      ("nvram", po::value<std::string>(&nvram), "M48T08 NVRAM image")
      ("tcx", po::value<std::string>(&tcx_rom), "a TCX framebuffer, with this FCode PROM")
      ("cg14", po::bool_switch(&cg14), "a CG14 (SX) framebuffer on an 8 MB VSIMM in slot 3 (what NeXTSTEP drives on an SS-20)")
      ("cg14-depth", po::value<uint32_t>(&cg14_depth), "with --cg14: show the VRAM as 8 or 32 (XBGR) bits per pixel whatever the MCR says (NeXTSTEP: 32)")
      ("fb-dump", po::value<std::string>(&fb_dump), "with --tcx/--cg14: write the screen to this PPM file every few seconds when it changes (the board has no display)")
      ("display", po::value<std::string>(&display), "with --tcx/--cg14: show the screen in a window on this X display (e.g. :3 from kodiak_vnc.sh, viewed over VNC); without --no-kbd its keyboard and mouse are the Sun keyboard and mouse (left Alt = Meta, NeXTSTEP's Command)")
      ("no-kbd", po::bool_switch(&no_kbd), "no keyboard: the console is ttya")
      ("kbd-input", po::value<std::string>(&kbd_input), "with --tcx/--cg14 and a keyboard: a file typed on the Sun keyboard (ASCII, US layout; \\n is Return, ^A-^Z are Control+letter)")
      ("kbd-input-after", po::value<uint64_t>(&kbd_input_after), "with --kbd-input: start typing this many seconds after the core starts")
      ("input-fifo", po::value<std::string>(&input_fifo), "with a keyboard: a FIFO (made if missing) of keyboard/mouse commands, one per line: type TEXT, meta C, ctrl C, move DX DY, home, down, up, click")
      ("scsi-disk", po::value<std::vector<std::string>>(&scsi_disks), "[ID:]image: a SCSI disk")
      ("scsi-cdrom", po::value<std::vector<std::string>>(&scsi_cdroms), "[ID:]image: a SCSI CD-ROM")
      ("control", po::value<uint64_t>(&control), "physical address of the S00_AXI registers")
      ("scsi-cmd-us", po::value<uint64_t>(&scsi_cmd_us), "a SCSI target's command overhead in us (default 250): the ESP's interrupt waits for it")
      ("no-esp-timing", po::bool_switch(&no_esp_timing), "the ESP interrupts as soon as the model finishes a command")
      ("storm", po::value<std::string>(&storm), "debug: snoop_storm.sv snoops hex PA:LINES[:GAPMASK] while the guest runs -- LINES (a power of two) lines from PA, the next GAPMASK & random cycles after each (default 0xff)")
      ("elf", po::value<std::string>(&elf), "debug: a bare-metal ELF loaded into guest RAM (with a -r ROM stub that jumps to it)")
      ("dma-seq", po::value<std::string>(&dma_seq), "debug: hex LINE:WORD:USEC, the load-load ordering test's DMA writer (sparc_tests/ldld_dma.S BOARD=1)")
      ("storm-drop", po::bool_switch(&storm_drop), "with --storm: DROP snoops (dirty data discarded) instead of WBINV")
      ("storm-sleep", po::value<uint32_t>(&storm_sleep), "with --storm: at least this many cycles between snoops (the GAPMASK jitter adds to it; GAPMASK 0 = exactly this)")
      ("pmu", po::bool_switch(&pmu), "print the core's HW_TOPDOWN counters over each C95_BEGIN..C95_END / UB_BEGIN..UB_END console span")
      ;
    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    if(vm.count("help")) {
      std::cout << desc << "\n";
      return 0;
    }
    po::notify(vm);
  }
  catch(po::error &e) {
    std::cerr << "command-line error : " << e.what() << "\n";
    return -1;
  }

  /* the board: as ss10sim's sun4m power-on */
  sun4m_t *board = new sun4m_t();
  if(not board->load_prom(rom.c_str())) {
    return 1;
  }
  if(not nvram.empty() and not board->load_nvram(nvram.c_str())) {
    return 1;
  }
  if(not tcx_rom.empty()) {
    board->tcx = new tcx_t();
    if(not board->tcx->load_rom(tcx_rom)) {
      fprintf(stderr, "kodiak_arm: cannot read the TCX FCode %s\n", tcx_rom.c_str());
      return 1;
    }
  }
  if(cg14) {
    board->cg14 = new cg14_t();
    board->cg14->depth_override = cg14_depth;
  }
  if(board->tcx != nullptr or board->cg14 != nullptr) {
    board->have_kbd = not no_kbd;
    board->reset_devices(0);
  }
  if(pmu) {
    board->serial.line_hook = pmu_line;
  }
  /* the framebuffer --fb-dump shows: the CG14 if there is one */
  framebuffer_t *fb = (board->cg14 != nullptr) ? static_cast<framebuffer_t *>(board->cg14) :
    static_cast<framebuffer_t *>(board->tcx);
  if(not display.empty()) {
#ifdef KODIAK_X11
    if(fb == nullptr or not fb_dump.empty()) {
      fprintf(stderr, "kodiak_arm: --display needs --tcx or --cg14, and not --fb-dump\n");
      return 1;
    }
#else
    fprintf(stderr, "kodiak_arm: built without X11 (no /usr/include/X11/Xlib.h): no --display\n");
    return 1;
#endif
  }
  if(not attach_scsi(board, scsi_disks, scsi_dev_t::type_t::disk, 0) or
     not attach_scsi(board, scsi_cdroms, scsi_dev_t::type_t::cdrom, 6)) {
    return 1;
  }

  /* the reserved DRAM and the PL's registers */
  uint64_t phys_addr = 0;
  int fd = open("/dev/rv64core_fpga", O_RDWR | O_SYNC);
  if(fd < 0 or ioctl(fd, 0, &phys_addr) < 0) {
    fprintf(stderr, "kodiak_arm: cannot get the FPGA memory region\n");
    return 1;
  }
  close(fd);
  g_d = new Driver(control);
  if(g_d->read32(REG_MAGIC) != MAGIC) {
    fprintf(stderr, "kodiak_arm: no core at 0x%llx\n", static_cast<unsigned long long>(control));
    return 1;
  }
  fd = open("/dev/mem", O_RDWR | O_SYNC);
  if(fd < 0) {
    perror("/dev/mem");
    return 1;
  }
  void *v = mmap(nullptr, DRAM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, phys_addr);
  if(v == MAP_FAILED) {
    perror("mmap");
    return 1;
  }
  g_dram = static_cast<uint8_t*>(v);
  memset(g_dram, 0, DRAM_SIZE);
  memcpy(g_dram + PROM_OFF, board->prom, SUN4M_PROM_SIZE);
  printf("kodiak_arm: DRAM at 0x%llx, OBP loaded\n", static_cast<unsigned long long>(phys_addr));
  if(not elf.empty() and not load_elf_ram(elf, g_dram)) {
    return 1;
  }

  /* the models' view of guest RAM: the DRAM itself */
  sparse_mem *mem = new sparse_mem();
  munmap(mem->mem, sparse_mem::sz);
  mem->mem = g_dram;
  state_t *s = new state_t(*mem);
  s->ram_size = RAM_BYTES;
  s->sun4m = board;
  board->clock_ns = board_clock_ns;
  board->dma_snoop = dma_snoop;
  board->esp_cmd_ns = scsi_cmd_us * 1000;
  board->esp_timing = not no_esp_timing;

  board_ctx_t bctx = {board, s};
  win_svc_t &win = g_win;
  ring_io_t io;
  io.stg = g_dram + RING_STG_PA;
  io.doorbell = doorbell;
  io.ctx = nullptr;
  win_dev_t dev;
  dev.ctx = &bctx;
  dev.read = win_read;
  dev.write = win_write;
  win_init(&win, io, dev);

  /* reset the PL (core, window, snoop doorbell), then run from the PROM */
  g_d->write32(REG_BASE, static_cast<uint32_t>(phys_addr));
  g_d->write32(REG_MASK, static_cast<uint32_t>(DRAM_SIZE - 1));
  g_d->write32(REG_CONTROL0, 0);
  for(uint32_t r : {(uint32_t)WIN_DB_ANS_LO, (uint32_t)WIN_DB_ANS_HI, (uint32_t)WIN_DB_ANS_SEQ,
		    (uint32_t)WIN_DB_CONS, (uint32_t)WIN_DB_IRQ, (uint32_t)REG_SNOOP_SEQ,
		    (uint32_t)REG_SYS_RESET_ACK}) {
    g_d->write32(r, 0);
  }
  /* hold reset well past the core's per-cycle register-file seeding (kodiak_tb
   * holds it >= 256 cycles), then wait for the core to finish its reset flush */
  g_d->write32(REG_RESUME_PC, 0);
  g_d->write32(REG_CONTROL, CTRL_RESET);
  usleep(10000);
  g_d->write32(REG_CONTROL, 0);
  for(int i = 0; (i < 1000) and not (g_d->read32(REG_STATUS) & STATUS_READY); i++) {
    usleep(1000);
  }
  if(not (g_d->read32(REG_STATUS) & STATUS_READY)) {
    fprintf(stderr, "kodiak_arm: the core is not ready after reset (status 0x%08x)\n", g_d->read32(REG_STATUS));
    return 1;
  }
#ifdef KODIAK_X11
  if(not display.empty()) {
    /* a CG14's pixels are in DRAM (VRAM_OFF); a TCX's are in its model */
    uint8_t *model_vram = (board->cg14 != nullptr) ? board->cg14->vram.data() : nullptr;
    if(not x_display_start(display, fb, model_vram, phys_addr + VRAM_OFF, cg14_t::VRAM_SIZE)) {
      return 1;
    }
  }
  std::deque<x_input_t> x_in;
#endif
  /* the storm's registers outlive a run: always set (or clear) them */
  uint32_t storm_ctrl = 0;
  if(not storm.empty()) {
    uint64_t pa = 0, lines = 0, gap = 0xff;
    char *e = nullptr;
    pa = strtoull(storm.c_str(), &e, 16);
    if(*e == ':') {
      lines = strtoull(e + 1, &e, 16);
    }
    if(*e == ':') {
      gap = strtoull(e + 1, &e, 16);
    }
    if(*e != '\0' or lines == 0 or (lines & (lines - 1)) != 0 or gap > 0xffff) {
      fprintf(stderr, "kodiak_arm: --storm wants hex PA:LINES[:GAPMASK], LINES a power of two, GAPMASK <= 0xffff\n");
      return 1;
    }
    g_d->write32(REG_STORM_BASE, static_cast<uint32_t>(pa >> 4));
    g_d->write32(REG_STORM_MASK, static_cast<uint32_t>(lines - 1));
    storm_ctrl = (static_cast<uint32_t>(gap) << 16) | (storm_drop ? 0u : 2u) | 1u;
    printf("kodiak_arm: snoop storm: %s snoops of %llu lines from pa 0x%llx, sleep %u cycles + gap mask 0x%llx\n",
	   storm_drop ? "DROP" : "WBINV", static_cast<unsigned long long>(lines),
	   static_cast<unsigned long long>(pa & ~15ULL), storm_sleep, static_cast<unsigned long long>(gap));
  }
  g_d->write32(REG_STORM_SLEEP, storm_sleep);
  g_d->write32(REG_STORM_CTRL, storm_ctrl);
  if(not dma_seq.empty()) {
    char *e = nullptr;
    g_seq_line = strtoull(dma_seq.c_str(), &e, 16) & ~15ULL;
    if(*e == ':') {
      g_seq_word = strtoull(e + 1, &e, 16);
    }
    if(*e == ':') {
      g_seq_ns = 1000 * strtoull(e + 1, &e, 16);
    }
    if(*e != '\0' or g_seq_ns == 0) {
      fprintf(stderr, "kodiak_arm: --dma-seq wants hex LINE:WORD:USEC\n");
      return 1;
    }
  }
  uint32_t sys_resets = g_d->read32(REG_SYS_RESETS);
  g_t0_ns = mono_ns();
  g_d->write32(REG_CONTROL, CTRL_RESUME);
  usleep(100000);
  printf("kodiak_arm: running: status 0x%08x, %u insns, last pc 0x%08x, last AXI addr 0x%08x\n",
	 g_d->read32(REG_STATUS), g_d->read32(REG_INSNS), g_d->read32(REG_LAST_PC), g_d->read32(REG_LAST_ADDR));
  fflush(stdout);

  /* the console: stdin raw, a byte into ttya whenever it can take one */
  struct termios old_tio, tio;
  const bool tty = (tcgetattr(0, &old_tio) == 0);
  if(tty) {
    tio = old_tio;
    tio.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(0, TCSANOW, &tio);
  }
  uint32_t irq = 0;
  uint64_t iter = 0;
  uint64_t fb_dump_t0 = mono_ns(), fb_dump_gen = ~0ULL;
  /* the keyboard: stdin (and --kbd-input) go to it instead of ttya */
  const bool kbd = board->have_kbd;
  std::deque<input_ev_t> kbd_keys;
  uint8_t mouse_buttons = 0;
  int fifo_fd = -1;
  std::string fifo_line;
  if(not input_fifo.empty()) {
    if(not kbd) {
      fprintf(stderr, "kodiak_arm: --input-fifo needs --tcx or --cg14 (no --no-kbd)\n");
      return 1;
    }
    mkfifo(input_fifo.c_str(), 0600);
    fifo_fd = open(input_fifo.c_str(), O_RDONLY | O_NONBLOCK);
    /* a writer of our own, so the FIFO never reads as EOF between commands */
    if(fifo_fd < 0 or open(input_fifo.c_str(), O_WRONLY | O_NONBLOCK) < 0) {
      fprintf(stderr, "kodiak_arm: cannot open --input-fifo %s\n", input_fifo.c_str());
      return 1;
    }
  }
  std::string kbd_file;
  if(not kbd_input.empty()) {
    FILE *kf = fopen(kbd_input.c_str(), "rb");
    if(kf == nullptr or not kbd) {
      fprintf(stderr, "kodiak_arm: --kbd-input needs --tcx or --cg14 (no --no-kbd) and a readable %s\n", kbd_input.c_str());
      return 1;
    }
    for(int c = fgetc(kf); c != EOF; c = fgetc(kf)) {
      kbd_file.push_back(static_cast<char>(c));
    }
    fclose(kf);
  }
  const uint64_t kbd_file_at = mono_ns() + kbd_input_after * 1000000000ULL;
  uint64_t kbd_next_ns = 0;
  std::vector<uint8_t> fb_last;   /* the CG14 VRAM as last dumped */
#ifdef ENABLE_WIN_STATS
  /* REG_INSNS is 32 bits: accumulate deltas (a period is far under 2^32 insns) */
  uint32_t last_insns = g_d->read32(REG_INSNS);
  uint64_t insns = 0, period_insns = 0, period_t0 = g_t0_ns;
#endif
  signal(SIGTERM, stop_handler);
  signal(SIGINT, stop_handler);
  while(not g_stop) {
    /* the window, a batch at a time */
    for(int i = 0; i < 64; i++) {
      if(not win_service_one(&win)) {
	break;
      }
    }
    if(win.bad_recno != 0) {
      fprintf(stderr, "kodiak_arm: a bad window record, stopping\n");
      break;
    }
    dma_seq_tick();
    if(board->now_ns(s) >= board->next_event_ns) {
      iommu_from_rtl(board);
      board->timer_event(s);
    }
    if((++iter & 255) == 0) {
      if(fb != nullptr and not fb_dump.empty() and (mono_ns() - fb_dump_t0) >= FB_DUMP_NS) {
	fb_dump_t0 = mono_ns();
	/* the CG14's VRAM is in DRAM (the core's stores never come here): copy it in
	 * bulk into the model, which then renders it.  A line still dirty in the
	 * core's caches shows up a dump or so late. */
	bool changed = (fb->gen != fb_dump_gen);
	if(board->cg14 != nullptr) {
	  std::vector<uint8_t> &vram = board->cg14->vram;
	  memcpy(vram.data(), g_dram + VRAM_OFF, cg14_t::VRAM_SIZE);
	  if(fb_last != vram) {
	    fb_last = vram;
	    changed = true;
	  }
	}
	if(changed) {
	  fb_dump_gen = fb->gen;
	  write_ppm(fb, fb_dump);
	}
      }
      /* a system reset by the RTL's sequencer: the devices here reset too, and
       * the core stays in reset until we say so (kodiak_soc.sv RESUME_WAIT) */
      const uint32_t n = g_d->read32(REG_SYS_RESETS);
      if(n != sys_resets) {
	sys_resets = n;
	board->reset_devices(board->now_ns(s));
	board->reset_req = false;
	g_d->write32(REG_SYS_RESET_ACK, n);
	printf("\nkodiak_arm: system reset\n");
      }
#ifdef KODIAK_X11
      /* the --display window's keys and mouse join the keyboard queue (dropped
       * with --no-kbd) */
      x_display_input(&x_in);
      for(const x_input_t &e : x_in) {
	if(not kbd) {
	  break;
	}
	if(e.mouse) {
	  kbd_keys.push_back({true, 0, e.dx, e.dy, e.buttons});
	}
	else if(usb_to_sun(e.usb) != 0) {
	  push_key(&kbd_keys, usb_to_sun(e.usb) | (e.down ? 0 : 0x80));
	}
      }
      x_in.clear();
#endif
      struct pollfd pfd = {0, POLLIN, 0};
      if(kbd) {
	if(poll(&pfd, 1, 0) > 0) {
	  uint8_t ch;
	  if(read(0, &ch, 1) == 1) {
	    ascii_to_keys(ch, &kbd_keys);
	  }
	}
	const uint64_t now = mono_ns();
	if(not kbd_file.empty() and now >= kbd_file_at) {
	  for(char c : kbd_file) {
	    ascii_to_keys(static_cast<uint8_t>(c), &kbd_keys);
	  }
	  kbd_file.clear();
	}
	if(fifo_fd >= 0) {
	  char buf[256];
	  const ssize_t n = read(fifo_fd, buf, sizeof(buf));
	  for(ssize_t i = 0; i < n; i++) {
	    if(buf[i] == '\n') {
	      input_command(fifo_line, &kbd_keys, &mouse_buttons);
	      fifo_line.clear();
	    }
	    else {
	      fifo_line.push_back(buf[i]);
	    }
	  }
	}
	/* one event per KBD_EVENT_NS, each when its channel (A keyboard, B mouse,
	 * chn[0]) has drained */
	if(not kbd_keys.empty() and now >= kbd_next_ns) {
	  const input_ev_t e = kbd_keys.front();
	  if(e.mouse and board->kbd_ms.chn[0].queue.empty()) {
	    kbd_keys.pop_front();
	    board->kbd_ms.mouse_event(e.dx, e.dy, e.buttons);
	    board->update_irqs(s);
	    kbd_next_ns = now + KBD_EVENT_NS;
	  }
	  else if(not e.mouse and board->kbd_ms.kbd_idle()) {
	    kbd_keys.pop_front();
	    board->kbd_ms.kbd_event(e.key & 0x7f, not (e.key & 0x80));
	    board->update_irqs(s);
	    kbd_next_ns = now + KBD_EVENT_NS;
	  }
	}
      }
      else if(board->serial.can_receive(1) and poll(&pfd, 1, 0) > 0) {
	uint8_t ch;
	if(read(0, &ch, 1) == 1) {
	  board->serial.receive(1, (ch == '\n') ? '\r' : ch);
	  board->update_irqs(s);
	}
      }
#ifdef ENABLE_WIN_STATS
      const uint64_t now = mono_ns();
      if(now - period_t0 >= STAT_PERIOD_NS) {
	const uint32_t ni = g_d->read32(REG_INSNS);
	insns += ni - last_insns;
	last_insns = ni;
	print_stats("period", true, now - period_t0, insns - period_insns);
	period_insns = insns;
	period_t0 = now;
      }
#endif
    }
    const uint32_t ni = ext_irq(board);
    if(ni != irq) {
      irq = ni;
      g_d->write32(WIN_DB_IRQ, irq);
    }
  }
  if(tty) {
    tcsetattr(0, TCSANOW, &old_tio);
  }
#ifdef KODIAK_X11
  x_display_stop();
#endif
#ifdef ENABLE_WIN_STATS
  insns += g_d->read32(REG_INSNS) - last_insns;
  print_stats("total", false, mono_ns() - g_t0_ns, insns);
#endif
  if(storm_ctrl != 0) {
    g_d->write32(REG_STORM_CTRL, 0);
    printf("kodiak_arm: snoop storm: %u snoops, %llu L1D writebacks absorbed (D3)\n",
	   g_d->read32(REG_STORM_COUNT), static_cast<unsigned long long>(pmu_read(22)));
  }
  if(g_seq_ns != 0) {
    printf("kodiak_arm: dma-seq: %u DMA writes\n", g_seq_n);
  }
  printf("kodiak_arm: %llu NACKs, %llu NACKed records dropped\n", static_cast<unsigned long long>(win.nacks),
	 static_cast<unsigned long long>(win.skipped));
  printf("kodiak_arm: %llu records (%llu stores, %llu reads, %llu atomics, %llu bus errors), %llu snoops\n",
	 static_cast<unsigned long long>(win.cons), static_cast<unsigned long long>(win.stores),
	 static_cast<unsigned long long>(win.reads), static_cast<unsigned long long>(win.atomics),
	 static_cast<unsigned long long>(win.bus_errors), static_cast<unsigned long long>(g_snoops));
  return 0;
}
