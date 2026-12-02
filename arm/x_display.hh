#ifndef __X_DISPLAY_HH__
#define __X_DISPLAY_HH__
/* --display: the framebuffer in an X11 window (on the board, the Xtightvnc
 * display kodiak_vnc.sh starts, viewed over VNC), and the window's keyboard
 * and mouse as the Sun keyboard and mouse.  A thread of its own redraws. */

#include <cstdint>
#include <deque>
#include <string>

struct framebuffer_t;

/* one input event from the window */
struct x_input_t {
  bool mouse;
  uint32_t usb;        /* keyboard: a USB HID usage (keymap.hh usb_to_sun) */
  bool down;
  int32_t dx, dy;      /* mouse: motion, y down positive */
  uint8_t buttons;     /* mouse: bit 2 left, 1 middle, 0 right */
};

/* vram_pa/vram_size: where the CG14's VRAM really is (the core's stores go
 * to DRAM, never to the model), copied into model_vram before each frame;
 * model_vram = nullptr for a TCX, whose model holds its own pixels.
 * false: the display or the VRAM cannot be opened, or the display is not
 * 24-bit RGB888. */
bool x_display_start(const std::string &disp, framebuffer_t *fb, uint8_t *model_vram,
		     uint64_t vram_pa, uint32_t vram_size);
void x_display_stop();
/* append the input events since the last call */
void x_display_input(std::deque<x_input_t> *out);

#endif
