#include "gpl_ppu.h"
#include <string.h>
#include <stdlib.h>
#define R(a) p->io[(a) - 0x7000]
static uint16_t rw(ppu_t *p, uint32_t a) { return p->rd(p->user, a & 0x7ffffff); }
static uint8_t mixc(uint8_t b, uint8_t t, uint8_t al) { return (uint8_t)(((0x20 - al) * b + al * t) >> 5); }

static void tilestrip(ppu_t *p, uint32_t sw, uint32_t mask, int blend, int flipx, uint32_t th, uint32_t tw, uint32_t gfx, uint32_t tile,
                      uint32_t tsl, int drawx, int flipy, uint32_t paloff, uint32_t bpp, uint32_t bpr, uint32_t wpt, uint8_t bl)
{
  uint32_t yf = flipy ? th - 1 : 0, m = gfx + wpt * tile + bpr * (tsl ^ yf), bits = 0, nb = 0;
  int32_t i;
  for (i = 0; i < (int32_t)tw; i++) {
    int32_t x = flipx ? (int32_t)tw - 1 - i : i;
    int pos = (drawx + x) & mask;
    uint32_t pal;
    bits <<= bpp;
    if (nb < bpp) {
      uint16_t b = rw(p, m++);
      b = (uint16_t)((b << 8) | (b >> 8));
      bits |= (uint32_t)b << (bpp - nb);
      nb += 16;
    }
    nb -= bpp;
    pal = paloff + (bits >> 16);
    bits &= 0xffff;
    if (pos >= 0 && pos < (int)sw) {
      uint16_t rgb = p->pal[pal & 0x3ff];
      if (!(rgb & 0x8000)) {
        uint16_t o = p->line[pos];
        if (blend && !(o & 0x8000))
          p->line[pos] = (uint16_t)((mixc((o >> 10) & 31, (rgb >> 10) & 31, bl) << 10) | (mixc((o >> 5) & 31, (rgb >> 5) & 31, bl) << 5) | mixc(o & 31, rgb & 31, bl));
        else
          p->line[pos] = rgb;
      }
    }
  }
}

static const uint8_t blv[4] = { 8, 16, 24, 32 };

static void linemap(ppu_t *p, uint32_t sl, uint32_t gfx, uint16_t *scroll, uint16_t *regs, int w)
{
  uint32_t real = (sl + scroll[1]) & 0xff, tile = rw(p, regs[2] + real), pa = rw(p, regs[3] + real / 2), src, attr = regs[0];
  uint32_t bpp = ((attr & 3) + 1) << 1, paloff = ((attr & 0x0f00) >> 4), bits = 0, nb = 0;
  int i;
  pa = (sl & 1) ? pa >> 8 : pa & 0xff;
  src = (tile | (pa << 16)) + gfx;
  if (regs[1] & 0x80) {
    for (i = 0; i < w; i++) { uint16_t d = rw(p, src + i); if (!(d & 0x8000)) p->line[i] = d & 0x7fff; }
    return;
  }
  paloff = (paloff >> bpp) << bpp;
  for (i = 0; i < w; i++) {
    uint32_t pal; uint16_t rgb;
    bits <<= bpp;
    if (nb < bpp) { uint16_t b = rw(p, src++); b = (uint16_t)((b << 8) | (b >> 8)); bits |= (uint32_t)b << (bpp - nb); nb += 16; }
    nb -= bpp; pal = paloff + (bits >> 16); bits &= 0xffff;
    rgb = p->pal[pal & 0x3ff];
    if (!(rgb & 0x8000)) p->line[i] = rgb;
  }
}

static void page(ppu_t *p, uint32_t sl, int prio, uint16_t gmsb, uint16_t glsb, uint16_t *scroll, uint16_t *regs, int w)
{
  uint32_t attr = regs[0], ctrl = regs[1], gfx, tw, th, tcx, by, y0, tsl, bpp, bpr, wpt, x0, endpos, total_width = 512, ymask = 0x100, sw = 320;
  int tile_width, rx, up;
  uint16_t r7f = R(0x707F);
  uint8_t bl = blv[R(0x702A) & 3];
  if (!(ctrl & 8) || (int)((attr & 0x3000) >> 12) != prio) return;
  gfx = (r7f & 0x40) ? (((uint32_t)(gmsb & 0x7ff) << 16) | glsb) : (uint32_t)glsb * 0x40;
  if (ctrl & 1) { linemap(p, sl, gfx, scroll, regs, w); return; }
  if (attr & 0x8000) { total_width = 1024; ymask = 0x200; sw = 640; }
  if (attr & 0x4000) ymask <<= 1;
  ymask--;
  tile_width = (attr & 0x30) >> 4;
  th = 8u << ((attr & 0xc0) >> 6); tw = 8u << tile_width; tcx = total_width / tw;
  by = (sl + scroll[1]) & ymask; y0 = by / th; tsl = by % th;
  bpp = ((attr & 3) + 1) << 1; bpr = bpp * tw / 16;
  wpt = (r7f & 4) ? 8 : bpr * th;
  rx = scroll[0];
  if (ctrl & 0x10) rx += (int16_t)p->io[0x100 + (sl & 0xff)];
  up = rx >> (tile_width + 3);
  endpos = (sw + tw) / tw;
  for (x0 = 0; x0 < endpos; x0++) {
    uint32_t rx0 = (x0 + up) & (tcx - 1), ta = rx0 + tcx * y0, tile, ta2 = attr, tc = ctrl, paloff;
    tile = (ctrl & 4) ? rw(p, regs[2]) : rw(p, regs[2] + ta);
    if (!tile && (r7f & 2)) continue;
    if (r7f & 4) {
      uint16_t ex = (tc & 4) ? rw(p, regs[3]) : rw(p, regs[3] + ta / 2);
      ex = (rx0 & 1) ? ex >> 8 : ex & 0xff;
      tile |= (uint32_t)(ex & 0xff) << 16;
    } else if (!(tc & 2)) {
      uint16_t ex = (tc & 4) ? rw(p, regs[3]) : rw(p, regs[3] + ta / 2);
      ex = (rx0 & 1) ? ex >> 8 : ex & 0xff;
      ta2 = (ta2 & ~0x0cu) | ((ex >> 2) & 0x0c);
      ta2 = (ta2 & ~0xf00u) | ((ex << 8) & 0xf00);
      tc = (tc & ~0x100u) | ((ex << 2) & 0x100);
    }
    paloff = (ta2 & 0x0f00) >> 4;
    if (gmsb & 0x8000) paloff |= 0x200;
    paloff = (paloff >> bpp) << bpp;
    tilestrip(p, (uint32_t)w < sw ? sw : sw, total_width - 1, (tc & 0x100) != 0, (ta2 & 4) != 0, th, tw, gfx, tile, tsl,
              (int)(x0 * tw) - (rx & (int)(tw - 1)), (ta2 & 8) != 0, paloff, bpp, bpr, wpt, bl);
  }
}

static void sprites(ppu_t *p, uint32_t sl, int prio, uint32_t gfx)
{
  uint16_t r42 = R(0x7042), r7f = R(0x707F);
  int n, lim = (r42 & 0xff00) >> 8;
  if (!(r42 & 1)) return;
  if (!lim) lim = 0x100;
  for (n = 0; n < lim; n++) {
    uint32_t base = 4 * n, tile = p->spr[base], th, tw, bpp, bpr, wpt, paloff;
    int16_t x = (int16_t)p->spr[base + 1], y = (int16_t)p->spr[base + 2];
    uint16_t attr = p->spr[base + 3];
    int first, last, blend, fx, fy, k;
    uint8_t bl;
    if (!tile || (int)((attr & 0x3000) >> 12) != prio) continue;
    th = 8u << ((attr & 0xc0) >> 6); tw = 8u << ((attr & 0x30) >> 4);
    if (!(r42 & 2)) { x = (int16_t)(160 + x - tw / 2); y = (int16_t)(128 - y - th / 2); }
    x &= 0x1ff; y &= 0x1ff;
    first = y; last = (y + (int)th - 1) & 0x1ff;
    blend = (attr & 0x4000) != 0; fx = (attr & 4) != 0; fy = (attr & 8) != 0;
    bpp = ((attr & 3) + 1) << 1; bpr = bpp * tw / 16; wpt = bpr * th;
    if (r7f & 0x200) { fx = fy = 0; tile |= (uint32_t)(p->spr[(base + 0x400) & 0x7ff] & 0xff) << 16; bl = (uint8_t)((p->spr[(base + 0x400) & 0x7ff] & 0x3f00) >> 8); }
    else { tile |= (uint32_t)(p->spr[(base / 4) + 0x400] & 0xff) << 16; bl = (uint8_t)((p->spr[(base / 4) + 0x400] & 0x3f00) >> 8); }
    bl >>= 1;
    if (r42 & 0x10) wpt = 8; else tile &= 0xffff;
    paloff = (attr & 0x0f00) >> 4;
    if ((R(0x703A) & 1) && !getenv("NOPB")) paloff |= 0x100;
    if (attr & 0x8000) paloff |= 0x200;
    paloff = (paloff >> bpp) << bpp;
    for (k = 0; k < 2; k++) {
      int f = first, l = last, sx;
      if (first > last) { if (k == 0) f = first - 512; else l = last + 512; } else if (k) break;
      sx = (int)sl - f;
      if (sx >= 0 && (int)sl <= l)
        tilestrip(p, 320, 0x1ff, blend, fx, th, tw, gfx, tile, (uint32_t)sx, x, fy, paloff, bpp, bpr, wpt, bl);
    }
  }
}

void ppu_render(ppu_t *p, uint32_t *out, int w, int h)
{
  uint16_t s0[2] = { R(0x7010), R(0x7011) }, g0[4] = { R(0x7012), R(0x7013), R(0x7014), R(0x7015) };
  uint16_t s1[2] = { R(0x7016), R(0x7017) }, g1[4] = { R(0x7018), R(0x7019), R(0x701A), R(0x701B) };
  uint16_t s2[2] = { R(0x7000), R(0x7001) }, g2[4] = { R(0x7004), R(0x7005), R(0x7006), R(0x7007) };
  uint16_t s3[2] = { R(0x7008), R(0x7009) }, g3[4] = { R(0x700C), R(0x700D), R(0x700E), R(0x700F) };
  uint16_t r7f = R(0x707F);
  uint32_t sgfx = (r7f & 0x40) ? (((uint32_t)(R(0x702D) & 0x7ff) << 16) | R(0x7022)) : (uint32_t)R(0x7022) * 0x40;
  int y, x, pr;
  for (y = 0; y < h; y++) {
    memset(p->line, 0, sizeof(p->line));
    for (pr = 0; pr < 4; pr++) {
      page(p, (uint32_t)y, pr, R(0x702B), R(0x7020), s0, g0, w);
      page(p, (uint32_t)y, pr, R(0x702C), R(0x7021), s1, g1, w);
      page(p, (uint32_t)y, pr, R(0x702E), R(0x7023), s2, g2, w);
      page(p, (uint32_t)y, pr, R(0x702F), R(0x7024), s3, g3, w);
      sprites(p, (uint32_t)y, pr, sgfx);
    }
    for (x = 0; x < w; x++) {
      uint16_t c = (p->line[x] & 0x8000) ? 0 : p->line[x];
      uint32_t r = (c >> 10) & 31, g = (c >> 5) & 31, b = c & 31;
      out[y * w + x] = ((r << 3 | r >> 2) << 16) | ((g << 3 | g >> 2) << 8) | (b << 3 | b >> 2);
    }
  }
}
