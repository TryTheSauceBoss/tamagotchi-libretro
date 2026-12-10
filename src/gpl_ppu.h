/* GeneralPlus GPL951 / GPL162xx PPU renderer, converted to C from MAME's
 * gpl_renderer.cpp and generalplus_gpl162xx_soc_video.cpp (BSD-3-Clause,
 * David Haywood, Ryan Holtz). */
#include <stdint.h>
typedef struct {
  uint16_t pal[0x400];
  uint16_t spr[0x800];
  uint16_t (*rd)(void *u, uint32_t a);
  void *user;
  uint16_t *io; /* io[0..0xfff] = registers 0x7000..0x7fff */
  uint16_t line[640];
} ppu_t;
void ppu_render(ppu_t *p, uint32_t *out, int w, int h); /* out: w*h xrgb */
