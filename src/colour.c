/*
 * Colour Tamagotchi backend: Tamagotchi iD, iD L, P's and 4U / 4U+.
 *
 * These run on an Epson S1C33 SoC with an 8 MB NOR flash holding all of the
 * firmware. The board model was worked out by tracing the firmware:
 *
 *   0x0000000  internal RAM (and fast routines copied there at boot)
 *   0x0080000  internal RAM 2
 *   0x0300000  I/O: interrupt controller (0x260 priorities, 0x270 enables,
 *              0x280 flags), port P0 (0x380: buttons on bits 0-2, active
 *              low), 16-bit timers (0x780 + 8n, clock select 0x7E0 + 2n),
 *              A/D converter (0x540 data, 0x544 control), RTC (0x1900,
 *              BCD), clock unit (0x1B00)
 *   0x0600000  LCD controller, command at +0 and data at +1 (MIPI DCS style,
 *              128x128, 18-bit colour sent as three bytes)
 *   0x2000000  NOR flash (the dump); the firmware writes saves to it
 *
 * The trap table is at flash offset 0x400000 (CPU address 0x2400000).
 *
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3.
 */
#include "colour.h"
#include "pn512.h"
extern int pn_log_id;
static uint32_t bus_rd32(void *u, uint32_t a);
#include "s1c33.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FLASH_SIZE 0x800000u
#define RAM0_SIZE 0x20000u
#define RAM1_BASE 0x80000u
#define RAM1_SIZE 0x80000u /* 0x80000-0xFFFFF: iD RAM, m!x IVRAM/DSTRAM */
#define IO_BASE 0x300000u
#define IO_SIZE 0x3000u
#define LCD_BASE 0x600000u
/* flash kept in save states: where each model keeps its save data */
#define SAVE_BASE (l27 ? 0x5E0000u : 0u)
#define SAVE_AREA (l27 ? 0x220000u : 0x20000u)

/* 8 KB boot sectors: at the bottom on the iD's flash, at the top on the m!x's
 * MX29LV640ET; 64 KB sectors elsewhere */
#define SMALL_SECT(a) (l27 ? (a) >= 0x7F0000u : (a) < 0x10000u)
#define SECTOR_OF(a) (SMALL_SECT(a) ? ((a) & ~0x1FFFu) : ((a) & ~0xFFFFu))
#define SECTOR_LEN(a) (SMALL_SECT(a) ? 0x2000u : 0x10000u)

typedef struct {
  uint32_t magic;
  s33_t cpu;
  uint8_t ram0[RAM0_SIZE];
  uint8_t ram1[RAM1_SIZE];
  uint8_t io[IO_SIZE];
  uint8_t keys;
  /* m!x (S1C33L27) timer, ADC and RTC bookkeeping */
  uint64_t l27_frac_[10], l27_adc_due_, l27_rtc_acc_;
  uint32_t l27_owed; /* RTC seconds still to replay (time spent closed) */
  /* timers */
  uint64_t t16_frac[6];
  /* LCD controller */
  uint8_t lc_cmd, lc_colmod, lc_nparm, lc_parm[4], lc_px[3], lc_pxn;
  uint8_t lc_xs, lc_xe, lc_ys, lc_ye, lc_cx, lc_cy, lc_on;
  uint16_t fb[CO_LCD_H][CO_LCD_W];
  /* RTC: seconds since 2000-01-01 as the game sees it */
  int64_t rtc_offset; /* game time = wall + offset */
  int64_t wall;
  uint64_t rtc_frac;
  /* flash command state machine */
  uint8_t fl_state, fl_mode;
  /* sound: square wave from timer 0 (timer 1 drives the other piezo pin) */
  uint32_t snd_phase;
  uint64_t snd_next;
  /* bookkeeping */
  uint64_t now;
} co_state_t;

#define CO_MAGIC 0x434F4C31u /* "COL1" */

/* Two consoles can run side by side (infrared link). Everything below
 * means the one picked with co_select(). */
static int cur;
static co_state_t st_[2];
static uint8_t *flash_[2];   /* live flash (firmware + saves) */
static uint8_t *orig_[2];    /* the dump as loaded */
static uint8_t *dirty_[2];   /* per 8 KB block: rewritten since load */
static uint32_t FLASH_BASE_[2] = { 0x2000000u, 0x2000000u }, boot_ttbr_[2] = { 0x2400000u, 0x2400000u };
static int l27_[2]; /* m!x: S1C33L27 peripherals instead of the iD's */
static int64_t saved_wall_[2]; /* from the save's WALL trailer, 0 if none */
#define s (st_[cur])
#define flash (flash_[cur])
#define orig (orig_[cur])
#define dirty (dirty_[cur])
#define FLASH_BASE (FLASH_BASE_[cur])
#define boot_ttbr (boot_ttbr_[cur])
#define l27 (l27_[cur])
#define saved_wall (saved_wall_[cur])

/* ------------------------------------------------------------------------- */
/* interrupt controller                                                      */
/* ------------------------------------------------------------------------- */

/* the 4U's serial channel goes to its PN512 NFC chip instead of an IrDA LED:
   it turns the channel on (B15 bit 0) without IrDA mode (B14 bits 0-1), where
   the infrared models always pick IrDA */
#define nfc_wired() (!l27 && ((s.io[0xB15] & 1) && !(s.io[0xB14] & 3) ? (nfc_seen_[cur] = 1) : nfc_seen_[cur]))
static uint8_t nfc_seen_[2];

typedef struct { uint8_t reg, bit, vec, preg, shift; } src_t;
static const src_t SRC[] = {
  { 0, 0, 16, 0x60, 0 }, { 0, 1, 17, 0x60, 4 }, { 0, 2, 18, 0x61, 0 }, { 0, 3, 19, 0x61, 4 },
  { 0, 4, 20, 0x62, 0 }, { 0, 5, 21, 0x62, 4 },
  { 1, 0, 22, 0x63, 0 }, { 1, 1, 23, 0x63, 4 }, { 1, 2, 24, 0x64, 0 }, { 1, 3, 25, 0x64, 4 },
  { 1, 4, 26, 0x65, 0 },
  { 2, 2, 30, 0x66, 0 }, { 2, 3, 31, 0x66, 0 }, { 2, 6, 34, 0x66, 4 }, { 2, 7, 35, 0x66, 4 },
  { 3, 2, 38, 0x67, 0 }, { 3, 3, 39, 0x67, 0 }, { 3, 6, 42, 0x67, 4 }, { 3, 7, 43, 0x67, 4 },
  { 4, 2, 46, 0x68, 0 }, { 4, 3, 47, 0x68, 0 }, { 4, 6, 50, 0x68, 4 }, { 4, 7, 51, 0x68, 4 },
  { 5, 0, 52, 0x65, 4 }, { 5, 1, 53, 0x65, 4 }, { 5, 2, 54, 0x65, 4 }, { 5, 3, 55, 0x65, 4 },
  { 6, 0, 56, 0x69, 0 }, { 6, 1, 57, 0x69, 0 }, { 6, 2, 58, 0x69, 0 },
  { 6, 3, 60, 0x6C, 0 }, { 6, 4, 61, 0x6C, 0 }, { 6, 5, 62, 0x6C, 0 }, /* serial at 0xB10 */
  { 7, 2, 65, 0x6A, 4 }, { 7, 1, 64, 0x6A, 4 }, /* RTC, A/D: one priority (0x26A bits 4-6) */
  { 7, 3, 68, 0x6B, 0 }, /* infrared light seen (the iD L's stand-by listens for it) */
  { 8, 0, 68, 0x6B, 0 }, { 8, 1, 69, 0x6B, 4 }, { 8, 2, 70, 0x6C, 0 }, { 8, 3, 71, 0x6C, 4 },
};

#define IOB(o) (s.io[(o)])

static uint16_t ioh(unsigned o) { return (uint16_t)(s.io[o] | s.io[o + 1] << 8); }
static void set_ioh(unsigned o, uint16_t v) { s.io[o] = (uint8_t)v; s.io[o + 1] = (uint8_t)(v >> 8); }

static void irq_raise(unsigned reg, unsigned bit)
{
  s.io[0x280 + reg] |= (uint8_t)(1u << bit);
}

static void l27_irq_check(void);
static void irq_check(void)
{
  int best = -1;
  unsigned bl = 0, i;
  if (l27) { l27_irq_check(); return; }
  /* the RTC interrupt is a level from the RTC's status register (0x1900 bit 0) */
  if (s.io[0x1900] & 1) s.io[0x287] |= 4;
  else s.io[0x287] &= (uint8_t)~4u;
  if (!(s.cpu.psr & S33_IE))
    return;
  for (i = 0; i < sizeof(SRC) / sizeof(SRC[0]); i++) {
    const src_t *x = &SRC[i];
    if ((s.io[0x280 + x->reg] >> x->bit) & (s.io[0x270 + x->reg] >> x->bit) & 1) {
      unsigned l = (s.io[0x200 + x->preg] >> x->shift) & 7;
      if (x->vec >= 60 && x->vec <= 62 && nfc_wired())
        l = s.io[0x26A] & 7; /* the 4U's NFC serial: 0x26A bits 0-2 */
      if (l > bl) { bl = l; best = (int)i; }
    }
  }
  /* 4U: the PN512's IRQ pin, on the port interrupt at 0x2A9 bit 4 (enable
     0x2A6 bit 4) that the firmware's vector 88 serves */
  if (nfc_seen_[cur] && (s.io[0x2A9] & s.io[0x2A6] & 0x10)) {
    unsigned l = s.io[0x2A2] & 7;
    if (!l) l = 1;
    if (l > bl) {
      if (s33_interrupt(&s.cpu, 88, l))
        return;
    }
  }
  if (best >= 0) {
    int took = s33_interrupt(&s.cpu, SRC[best].vec, bl);
#ifdef CO_DEBUG
    if (getenv("CO_IRQLOG") && (SRC[best].vec < 22 || (SRC[best].vec >= 60 && SRC[best].vec <= 64)))
      fprintf(stderr, "irq %u took=%d psr=%X pc=%07X c%d t=%.2f\n", SRC[best].vec, took, s.cpu.psr, s.cpu.pc, cur, (double)s.now / CO_FCLK);
#else
    (void)took;
#endif
  }
}

/* ------------------------------------------------------------------------- */
/* 16-bit timers                                                             */
/* ------------------------------------------------------------------------- */

/* Prescaler per channel: bit 3 enables, bits 0-2 pick 1/1 ... 1/64, 1/4096. */
static unsigned t16_shift(unsigned n)
{
  static const uint8_t sh[8] = { 0, 1, 2, 3, 4, 5, 6, 12 };
  return sh[s.io[0x7E0 + 2 * n] & 7];
}

static int t16_running(unsigned n)
{
  return (s.io[0x780 + 8 * n + 6] & 1) && (s.io[0x7E0 + 2 * n] & 8);
}

/* Cycles until timer n next hits a compare value (0 if not running). */
static uint64_t t16_next(unsigned n)
{
  unsigned b = 0x780 + 8 * n, sh;
  uint32_t tc, cra, crb, ticks;
  if (!t16_running(n))
    return 0;
  sh = t16_shift(n);
  tc = ioh(b + 4);
  cra = ioh(b + 0);
  crb = ioh(b + 2);
  ticks = crb > tc ? crb - tc : 1;
  if (cra > tc && cra - tc < ticks)
    ticks = cra - tc;
  return ((uint64_t)ticks << sh) - (s.t16_frac[n] & (((uint64_t)1 << sh) - 1));
}

static void t16_advance(uint64_t cyc)
{
  unsigned n;
  for (n = 0; n < 6; n++) {
    unsigned b = 0x780 + 8 * n, sh;
    uint64_t ticks;
    if (!t16_running(n))
      continue;
    sh = t16_shift(n);
    s.t16_frac[n] += cyc;
    ticks = s.t16_frac[n] >> sh;
    s.t16_frac[n] &= ((uint64_t)1 << sh) - 1;
    while (ticks) {
      uint32_t tc = ioh(b + 4), cra = ioh(b + 0), crb = ioh(b + 2);
      uint32_t step = crb > tc ? crb - tc : 1;
      if (cra > tc && cra - tc < step) step = cra - tc;
      if (step > ticks) {
        set_ioh(b + 4, (uint16_t)(tc + ticks));
        break;
      }
      ticks -= step;
      tc += step;
      set_ioh(b + 4, (uint16_t)tc);
      if (tc == cra)
        irq_raise(2 + n / 2, (n & 1) ? 7 : 3);
      if (tc >= crb) {
        set_ioh(b + 4, 0);
        irq_raise(2 + n / 2, (n & 1) ? 6 : 2);
      }
    }
  }
}

/* ------------------------------------------------------------------------- */
/* m!x (S1C33L27): T8F 8-bit timers, T16A6 timers and the ITC, whose         */
/* interrupt flags and enables live in each peripheral                        */
/* ------------------------------------------------------------------------- */

#define T8F(n) (0x1100u + 0x10u * (n))
#define T16A(n) (0x1160u + 0x10u * (n))

#define l27_frac s.l27_frac_
#define l27_adc_due s.l27_adc_due_
#define l27_rtc_acc s.l27_rtc_acc_

/* RTC periodic interrupt: RTC_INTMODE RTCT[2:0] (bits 4-2) */
static uint64_t l27_rtc_period(void)
{
  static const uint32_t div[8] = { 64, 1, 0, 0, 512, 256, 128, 1 };
  unsigned t = (s.io[0xA01] >> 2) & 7;
  if (t == 2) return (uint64_t)CO_FCLK * 60;
  if (t == 3) return (uint64_t)CO_FCLK * 3600;
  return CO_FCLK / div[t];
}

static int t8f_running(unsigned n) { return (s.io[T8F(n) + 6] & 1) && (s.io[0xE01] & 1); }
static unsigned t8f_shift(unsigned n) { unsigned d = s.io[T8F(n)] & 15; return d > 14 ? 14 : d; }

static int t16a_running(unsigned n) { return (s.io[T16A(n)] & 1) && (s.io[0xE00] & 1); }
static unsigned t16a_shift(unsigned n) { unsigned d = s.io[T16A(n) + 1] & 15; return d > 14 ? 14 : d; }

static uint64_t l27_next(void)
{
  uint64_t n = ~0ull, t;
  unsigned i;
  if (l27_adc_due) n = l27_adc_due > s.now ? l27_adc_due - s.now : 1;
  if ((s.io[0xA01] & 1) && !(s.io[0xA02] & 2)) {
    t = l27_rtc_period();
    t = l27_rtc_acc < t ? t - l27_rtc_acc : 1;
    if (t < n) n = t;
  }
  for (i = 0; i < 6; i++) {
    unsigned b = T8F(i), sh;
    if (!t8f_running(i)) continue;
    sh = t8f_shift(i);
    t = ((uint64_t)s.io[b + 4] + 1) << sh;
    t -= l27_frac[i] & (((uint64_t)1 << sh) - 1);
    if (t < n) n = t;
  }
  for (i = 0; i < 4; i++) {
    unsigned b = T16A(i), sh;
    uint32_t tc, ca, cb, d;
    if (!t16a_running(i)) continue;
    sh = t16a_shift(i);
    tc = ioh(b + 2); ca = ioh(b + 6); cb = ioh(b + 8);
    d = cb > tc ? cb - tc : 1;
    if (ca > tc && ca - tc < d) d = ca - tc;
    t = ((uint64_t)d << sh) - (l27_frac[6 + i] & (((uint64_t)1 << sh) - 1));
    if (t < n) n = t;
  }
  return n;
}

static void l27_advance(uint64_t cyc)
{
  unsigned i;
  if (!(s.io[0xA02] & 2)) {
    uint64_t per = l27_rtc_period();
    l27_rtc_acc += cyc;
    if (l27_rtc_acc >= per) {
      l27_rtc_acc %= per;
      s.io[0xA00] |= 1;
    }
  }
  if (l27_adc_due && s.now >= l27_adc_due) {
    uint16_t r = 0x3A0; /* battery reads healthy */
    l27_adc_due = 0;
    if (s.io[0x1302] & 0x80) r <<= 6;
    set_ioh(0x1300, r);
    s.io[0x1304] &= (uint8_t)~2u;
    s.io[0x1305] = (uint8_t)((s.io[0x1305] & ~4u) | 1u);
  }
  for (i = 0; i < 6; i++) {
    unsigned b = T8F(i), sh;
    uint64_t ticks;
    if (!t8f_running(i)) continue;
    sh = t8f_shift(i);
    l27_frac[i] += cyc;
    ticks = l27_frac[i] >> sh;
    l27_frac[i] &= ((uint64_t)1 << sh) - 1;
    while (ticks) {
      uint32_t tc = s.io[b + 4];
      if (ticks <= tc) { s.io[b + 4] = (uint8_t)(tc - ticks); break; }
      ticks -= tc + 1;
      s.io[b + 4] = s.io[b + 2]; /* underflow: reload */
      s.io[b + 8] |= 1;
      if (s.io[b + 6] & 0x10) { s.io[b + 6] &= (uint8_t)~1u; break; } /* one-shot */
    }
  }
  for (i = 0; i < 4; i++) {
    unsigned b = T16A(i), sh;
    uint64_t ticks;
    if (!t16a_running(i)) continue;
    sh = t16a_shift(i);
    l27_frac[6 + i] += cyc;
    ticks = l27_frac[6 + i] >> sh;
    l27_frac[6 + i] &= ((uint64_t)1 << sh) - 1;
    while (ticks) {
      uint32_t tc = ioh(b + 2), ca = ioh(b + 6), cb = ioh(b + 8);
      uint32_t step = cb > tc ? cb - tc : 1;
      if (ca > tc && ca - tc < step) step = ca - tc;
      if (step > ticks) { set_ioh(b + 2, (uint16_t)(tc + ticks)); break; }
      ticks -= step;
      tc += step;
      set_ioh(b + 2, (uint16_t)tc);
      if (tc == ca) s.io[b + 0xC] |= 1;
      if (tc >= cb) {
        set_ioh(b + 2, 0);
        s.io[b + 0xC] |= 2;
        if (s.io[b] & 4) { s.io[b] &= (uint8_t)~1u; break; }
      }
    }
  }
}

/* interrupt requests by vector number (flag & enable in the peripheral) */
static int l27_req(unsigned v)
{
  unsigned i;
  switch (v) {
  case 26: case 27: case 28: case 29:
    i = T16A(v - 26);
    return (s.io[i + 0xC] & s.io[i + 0xA] & 0x3F) != 0;
  case 30: case 31:
    for (i = v - 30; i < 6; i += 2)
      if ((s.io[T8F(i) + 8] & 1) && (s.io[T8F(i) + 9] & 1)) return 1;
    return 0;
  case 24: case 25:
    i = 0x1200 + 0x10 * (v - 24);
    return ((s.io[i + 0xF] & 7) & (s.io[i + 0xE] & 7)) != 0;
  case 33:
    return (s.io[0xA00] & s.io[0xA01] & 1) != 0;
  case 32:
    return ((s.io[0x1305] & 1) && (s.io[0x1304] & 0x10)) || ((s.io[0x1305] & 2) && (s.io[0x1304] & 0x20));
  case 38:
    return (s.io[0x2000] & 1) && (s.io[0x2001] & 1);
  case 34: {
    unsigned st = s.io[0xE10], ctl = s.io[0xE14];
    return ((ctl & 0x10) && (st & 1)) || ((ctl & 0x20) && (st & ((ctl & 2) ? 8 : 2))) ||
           ((ctl & 0x40) && (st & 0x70));
  }
  case 16: case 17:
    return (s.io[0x34A + (v - 16)] & s.io[0x348 + (v - 16)] & 0xF) != 0;
  case 18: case 19:
    return (s.io[0x373] & s.io[0x372] >> (v - 18) & 1) != 0;
  }
  return 0;
}

static void l27_irq_check(void)
{
  unsigned v, best = 0, bl = 0;
  for (v = 16; v <= 44; v++) {
    unsigned l;
    if (!l27_req(v)) continue;
    l = s.io[0x210 + (v - 16)] & 7;
    if (l > bl) { bl = l; best = v; }
  }
  if (!bl) return;
  if (s.cpu.halted) s.cpu.halted = 0;
  if (!(s.cpu.psr & S33_IE)) return;
  if (s33_interrupt(&s.cpu, best, bl) && getenv("CO_IRQLOG")) fprintf(stderr, "irq %u lv %u t=%.3f\n", best, bl, (double)s.now / CO_FCLK);
}

/* ------------------------------------------------------------------------- */
/* RTC (BCD registers at 0x1910...)                                          */
/* ------------------------------------------------------------------------- */

static int64_t game_time(void)
{
  return s.wall + s.rtc_offset;
}

static uint8_t bcd(unsigned v) { return (uint8_t)((v / 10) << 4 | (v % 10)); }
static unsigned unbcd(uint8_t v) { return (v >> 4) * 10u + (v & 15u); }

static void civil(int64_t t, unsigned *y, unsigned *mo, unsigned *d, unsigned *h, unsigned *mi, unsigned *se, unsigned *wd)
{
  int64_t days = t / 86400, rem = t % 86400, z, era, yoe, doy, mp, yy;
  unsigned doe;
  if (rem < 0) { rem += 86400; days--; }
  *h = (unsigned)(rem / 3600);
  *mi = (unsigned)(rem / 60 % 60);
  *se = (unsigned)(rem % 60);
  *wd = (unsigned)((days % 7 + 11) % 7); /* 1970-01-01 was a Thursday (4) */
  z = days + 719468;
  era = (z >= 0 ? z : z - 146096) / 146097;
  doe = (unsigned)(z - era * 146097);
  yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  yy = yoe + era * 400;
  doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  mp = (5 * doy + 2) / 153;
  *d = (unsigned)(doy - (153 * mp + 2) / 5 + 1);
  *mo = (unsigned)(mp < 10 ? mp + 3 : mp - 9);
  *y = (unsigned)(yy + (*mo <= 2));
}

static int64_t days_from_civil(int64_t y, unsigned m, unsigned d)
{
  int64_t era, yoe, doy, doe;
  y -= m <= 2;
  era = (y >= 0 ? y : y - 399) / 400;
  yoe = y - era * 400;
  doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

static uint32_t rtc_read(unsigned o)
{
  unsigned y, mo, d, h, mi, se, wd;
  civil(game_time(), &y, &mo, &d, &h, &mi, &se, &wd);
  switch (o) {
  case 0x1910: return bcd(se);
  case 0x1914: return bcd(mi);
  case 0x1918: return bcd(h);
  case 0x191C: return bcd(d);
  case 0x1920: return bcd(mo);
  case 0x1924: return bcd(y % 100);
  case 0x1928: return wd;
  default: return (uint32_t)(s.io[o] | s.io[o + 1] << 8 | s.io[o + 2] << 16 | (uint32_t)s.io[o + 3] << 24);
  }
}

static void rtc_write(unsigned o, uint32_t v)
{
  unsigned y, mo, d, h, mi, se, wd;
  int64_t t;
  if (o == 0x1900) { /* status: write 1 to clear */
    s.io[o] &= (uint8_t)~v;
    return;
  }
  if (o < 0x1910 || o > 0x1924) {
    s.io[o] = (uint8_t)v; s.io[o + 1] = (uint8_t)(v >> 8);
    s.io[o + 2] = (uint8_t)(v >> 16); s.io[o + 3] = (uint8_t)(v >> 24);
    return;
  }
  civil(game_time(), &y, &mo, &d, &h, &mi, &se, &wd);
  switch (o) {
  case 0x1910: se = unbcd((uint8_t)v) % 60; break;
  case 0x1914: mi = unbcd((uint8_t)v) % 60; break;
  case 0x1918: h = unbcd((uint8_t)v) % 24; break;
  case 0x191C: d = unbcd((uint8_t)v); if (!d) d = 1; break;
  case 0x1920: mo = unbcd((uint8_t)v); if (!mo || mo > 12) mo = 1; break;
  case 0x1924: y = 2000 + unbcd((uint8_t)v); break;
  }
  t = days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + se;
  s.rtc_offset = t - s.wall;
}

static void rtc_advance(uint64_t cyc)
{
  s.rtc_frac += cyc;
  while (s.rtc_frac >= CO_FCLK) {
    s.rtc_frac -= CO_FCLK;
    s.wall++;
    /* 0x1904 bit 0 enables the periodic interrupt; 0x190C is the counter
       hold/busy register, not a flag */
    if (s.io[0x1904] & 1)
      s.io[0x1900] |= 1;
  }
}

/* ------------------------------------------------------------------------- */
/* LCD controller                                                            */
/* ------------------------------------------------------------------------- */

static void lcd_cmd(uint8_t c)
{
  s.lc_cmd = c;
  s.lc_nparm = 0;
  s.lc_pxn = 0;
  if (c == 0x2C) {
    s.lc_cx = s.lc_xs;
    s.lc_cy = s.lc_ys;
  } else if (c == 0x29 || c == 0x11) {
    s.lc_on = 1;  /* display on / sleep out */
  } else if (c == 0x28 || c == 0x10) {
    s.lc_on = 0;  /* display off / sleep in: the screen goes dark */
  }
}

static void lcd_pixel(uint16_t c)
{
  if (s.lc_cy < CO_LCD_H && s.lc_cx < CO_LCD_W)
    s.fb[s.lc_cy][s.lc_cx] = c;
  if (++s.lc_cx > s.lc_xe) {
    s.lc_cx = s.lc_xs;
    if (++s.lc_cy > s.lc_ye)
      s.lc_cy = s.lc_ys;
  }
}

static void lcd_data(uint8_t d)
{
  switch (s.lc_cmd) {
  case 0x2A: case 0x2B:
    if (s.lc_nparm < 4) s.lc_parm[s.lc_nparm] = d;
    if (++s.lc_nparm == 4) {
      if (s.lc_cmd == 0x2A) { s.lc_xs = s.lc_parm[1]; s.lc_xe = s.lc_parm[3]; }
      else { s.lc_ys = s.lc_parm[1]; s.lc_ye = s.lc_parm[3]; }
    }
    return;
  case 0x3A:
    s.lc_colmod = d;
    return;
  case 0x2C: case 0x3C:
    s.lc_px[s.lc_pxn++] = d;
    if ((s.lc_colmod & 7) == 5) {
      if (s.lc_pxn == 2) {
        lcd_pixel((uint16_t)(s.lc_px[0] << 8 | s.lc_px[1]));
        s.lc_pxn = 0;
      }
    } else if (s.lc_pxn == 3) {
      lcd_pixel((uint16_t)((s.lc_px[0] & 0xF8) << 8 | (s.lc_px[1] & 0xFC) << 3 | s.lc_px[2] >> 3));
      s.lc_pxn = 0;
    }
    return;
  default:
    return;
  }
}

/* ------------------------------------------------------------------------- */
/* NOR flash (AMD command set, 16-bit wide)                                  */
/* ------------------------------------------------------------------------- */

static void mark_dirty(uint32_t off, uint32_t len)
{
  uint32_t b;
  for (b = off >> 13; b <= (off + len - 1) >> 13; b++)
    dirty[b] = 1;
}

static void flash_write(uint32_t off, uint16_t v)
{
  uint32_t cmd = off & 0xFFF;
  switch (s.fl_state) {
  case 0:
    if (cmd == 0xAAA && (v & 0xFF) == 0xAA) s.fl_state = 1;
    else if ((v & 0xFF) == 0xF0) s.fl_mode = 0;
    else if (cmd == 0xAA && (v & 0xFF) == 0x98) s.fl_mode = 0; /* CFI: ignore */
    return;
  case 1:
    s.fl_state = (cmd == 0x554 && (v & 0xFF) == 0x55) ? 2 : 0;
    return;
  case 2:
    s.fl_state = 0;
    if (cmd != 0xAAA) return;
    switch (v & 0xFF) {
    case 0xA0: s.fl_state = 3; return;
    case 0x80: s.fl_state = 4; return;
    case 0x90: s.fl_mode = 1; return;
    case 0xF0: s.fl_mode = 0; return;
    }
    return;
  case 3: /* program: bits can only go from 1 to 0 */
    s.fl_state = 0;
#ifdef CO_DEBUG
    if (getenv("CO_FLLOG")) fprintf(stderr, "flash prog %06X t=%.2f\n", off, (double)s.now / CO_FCLK);
#endif
    flash[off] &= (uint8_t)v;
    flash[off + 1] &= (uint8_t)(v >> 8);
    mark_dirty(off, 2);
    return;
  case 4:
    s.fl_state = (cmd == 0xAAA && (v & 0xFF) == 0xAA) ? 5 : 0;
    return;
  case 5:
    s.fl_state = (cmd == 0x554 && (v & 0xFF) == 0x55) ? 6 : 0;
    return;
  case 6:
    s.fl_state = 0;
#ifdef CO_DEBUG
    if (getenv("CO_FLLOG")) fprintf(stderr, "flash erase %06X t=%.2f\n", off, (double)s.now / CO_FCLK);
#endif
    if ((v & 0xFF) == 0x30) {
      uint32_t sec = SECTOR_OF(off), len = SECTOR_LEN(off);
      memset(flash + sec, 0xFF, len);
      mark_dirty(sec, len);
    }
    return;
  }
}

static uint16_t flash_read16(uint32_t off)
{
  if (s.fl_mode == 1) {
    switch ((off >> 1) & 0xFF) {
    case 0: return 0x00C2;  /* Macronix */
    case 1: return 0x22CB;  /* MX29LV640 bottom boot */
    default: return 0;
    }
  }
  return (uint16_t)(flash[off] | flash[off + 1] << 8);
}

/* ------------------------------------------------------------------------- */
/* bus                                                                       */
/* ------------------------------------------------------------------------- */

static uint8_t dummy[4];

#ifdef CO_DEBUG
static long watch_a = -2;
static void watch(uint32_t a, uint32_t v, int sz)
{
  if (watch_a == -2) watch_a = getenv("CO_WATCH") ? strtol(getenv("CO_WATCH"), NULL, 16) : -1;
  if (watch_a >= 0 && (uint32_t)watch_a >= a && (uint32_t)watch_a < a + (uint32_t)sz)
    fprintf(stderr, "W%d %07X<-%X pc=%07X t=%.3f\n", sz, a, v, s.cpu.pc, (double)s.now / CO_FCLK);
}
#define WATCH(a, v, n) watch(a, v, n)
#else
#define WATCH(a, v, n) ((void)0)
#endif

static uint8_t *ram_ptr(uint32_t a)
{
  if (a < RAM0_SIZE) return s.ram0 + a;
  if (a >= RAM1_BASE && a < RAM1_BASE + RAM1_SIZE) return s.ram1 + (a - RAM1_BASE);
  return NULL;
}

/* ------------------------------------------------------------------------- */
/* Serial channel at 0x300B10 (IrDA infrared on the iD, iD L, P's and 4U)    */
/*   B10 transmit data, B11 receive data, B12 status (bit 0 byte received,    */
/*   bit 1 transmit buffer empty, bits 2-4 errors, bit 5 sending), B13 mode   */
/*   and enables, B14 IrDA, B15-B17 baud. Interrupts in group 6: bit 3 error  */
/*   (vector 60), bit 4 received (61), bit 5 transmit empty (62).             */
/* Linked consoles pass each byte to the other one a byte time after it is    */
/* written, counting time from a shared start.                                */
/* ------------------------------------------------------------------------- */

/* a byte is 10 bits; the baud divisor in B16 counts 16ths of a bit at the
   CPU clock (0x3B gives 19200 baud, the rate the firmware uses for IrDA) */
#define SIF_BYTE (10u * 16u * ((unsigned)s.io[0xB16] + 1u))
#define SIF_Q 256

static uint64_t sif_due_[2];          /* s.now when the byte being sent is out, 0 = idle */
static uint8_t sif_byte_[2];
static int co_linked;
static uint64_t link_base[2], link_clock;
/* bytes on the way to console i: link time they arrive, and the byte */
static uint64_t q_t[2][SIF_Q];
static uint8_t q_b[2][SIF_Q];
static unsigned q_r[2], q_w[2];
static int sif_log = -1;

static uint64_t link_time(void) { return s.now - link_base[cur]; }

/* link time during which each console's infrared LED is sending a byte */
static uint64_t ir_from[2], ir_to[2];

/* the infrared receiver's demodulated output, which the iD L also polls on
   P0 bit 4 (low while light arrives) to notice a partner while on STAND BY */
static int ir_light(void)
{
  uint64_t t;
  if (!co_linked)
    return 0;
  t = link_time();
  return t >= ir_from[cur ^ 1] && t < ir_to[cur ^ 1];
}

/* The 4U has no infrared: its serial channel is wired to a PN512 NFC chip
   (the firmware sets B15 bit 0, which the IrDA models never do). */
static pn512_t pn_[2];
static uint64_t pn_due_[2];      /* s.now when the PN512's next reply byte is in */
static uint64_t pn_clk_[2];      /* s.now up to which its timer has run */
/* between linked 4Us: the frame each one last sent, from and to link time */
static pn_frame_t air_f[2];
static uint64_t air_from[2], air_to[2];
static uint8_t air_new[2];
#define PN_REPLY 400u            /* CPU clocks from a request to the answer */

static void sif_reset(void)
{
  if (sif_log < 0) sif_log = getenv("CO_SIFLOG") ? atoi(getenv("CO_SIFLOG")) : 0;
  sif_due_[cur] = 0;
  s.io[0xB12] = 0x02;
  pn_reset(&pn_[cur]);
  nfc_seen_[cur] = 0;
  pn_due_[cur] = 0;
  pn_clk_[cur] = 0;
}

static void sif_write_tx(uint8_t v)
{
  if (nfc_wired()) {
    pn_log_id = cur;
#ifdef CO_DEBUG
    if (getenv("PNPC")) fprintf(stderr, "%d UART %02X pc=%07X ra=%08X\n", cur, v, s.cpu.pc, bus_rd32(NULL, s.cpu.sp));
#endif
    pn_uart_in(&pn_[cur], v);
    if (!pn_due_[cur])
      pn_due_[cur] = s.now + PN_REPLY;
    s.io[0xB12] = (uint8_t)((s.io[0xB12] & ~0x20) | 0x02);
    irq_raise(6, 5);
    return;
  }
  if (sif_log < 0) sif_log = getenv("CO_SIFLOG") ? atoi(getenv("CO_SIFLOG")) : 0;
  if (sif_log) fprintf(stderr, "SIF %d tx %02X mode=%02X ir=%02X t=%.4f\n", cur, v, s.io[0xB13], s.io[0xB14], (double)link_time() / CO_FCLK);
  sif_byte_[cur] = v;
  sif_due_[cur] = s.now + SIF_BYTE;
  if (co_linked) {
    ir_from[cur] = link_time();
    ir_to[cur] = ir_from[cur] + SIF_BYTE;
  }
  s.io[0xB12] = (uint8_t)((s.io[0xB12] & ~0x02) | 0x20);
}

static void sif_rx(uint8_t v)
{
  /* the receiver's light detector raises group 7 bit 3 whether or not the
     serial receiver is on: that is how a console on STAND BY notices a
     partner calling */
  if (s.io[0x277] & 8)
    s.io[0x287] |= 8;
  if (!(s.io[0xB13] & 0x40))
    return; /* receiver off: the light goes nowhere */
  if (s.io[0xB12] & 1)
    s.io[0xB12] |= 0x04; /* overrun */
  s.io[0xB11] = v;
  s.io[0xB12] |= 0x01;
  irq_raise(6, 4);
  if (sif_log > 0) fprintf(stderr, "SIF %d rx %02X t=%.4f en276=%02X pri269=%02X fl286=%02X psr=%X mode=%02X\n", cur, v, (double)link_time() / CO_FCLK, s.io[0x276], s.io[0x269], s.io[0x286], s.cpu.psr, s.io[0xB13]);
}

static void bus_wr8(void *u, uint32_t a, uint8_t v);
static void nfc_advance(void)
{
  pn_log_id = cur;
#ifdef CO_DEBUG
  {
    /* CO_POKE=addr:val keeps a RAM byte at a value (tests only) */
    static long pa = -2, pv;
    if (pa == -2) { const char *e = getenv("CO_POKE"); pa = e ? strtol(e, NULL, 16) : -1; if (e && strchr(e, ':')) pv = strtol(strchr(e, ':') + 1, NULL, 16); }
    if (pa >= 0) bus_wr8(NULL, (uint32_t)pa, (uint8_t)pv);
  }
  {
    static double every = -2, next[2];
    if (every == -2) every = getenv("PNPCS") ? atof(getenv("PNPCS")) : -1;
    if (every > 0 && (double)link_time() / CO_FCLK >= next[cur]) {
      next[cur] = (double)link_time() / CO_FCLK + every;
      fprintf(stderr, "S c%d t=%.3f pc=%07X%s psr=%03X 4064=%04X\n", cur, (double)link_time() / CO_FCLK, s.cpu.pc, s.cpu.halted ? " H" : "", s.cpu.psr, bus_rd32(NULL, 0x4064) & 0xFFFF);
    }
  }
#endif
  uint8_t b;
  uint64_t d = s.now - pn_clk_[cur];
  /* the PN512 runs from its own 13.56 MHz crystal */
  if (d >= 64) {
    pn_tick(&pn_[cur], (uint32_t)(d * 13560000u / CO_FCLK));
    pn_clk_[cur] = s.now;
  }
  {
    pn_frame_t f;
    if (pn_pop_tx(&pn_[cur], &f) && co_linked) {
      /* 424 kbit/s plus a little start-up: about 20 us a byte */
      air_f[cur] = f;
      air_from[cur] = link_time();
      air_to[cur] = air_from[cur] + (uint64_t)(f.len + 4) * (CO_FCLK / 50000u);
      air_new[cur] = 1;
    }
    if (co_linked) {
      unsigned o = cur ^ 1;
      uint64_t t = link_time();
      /* a frame reaches the other one if it is listening by the time the
         frame is over */
      if (air_new[o] && t >= air_to[o]) {
        air_new[o] = 0;
        if (pn_listening(&pn_[cur]))
          pn_rx_frame(&pn_[cur], &air_f[o]);
      }
      pn_ext_field(&pn_[cur], nfc_seen_[o] && (pn_field(&pn_[o]) || (t >= air_from[o] && t < air_to[o])));
    } else
      pn_ext_field(&pn_[cur], 0);
  }
  {
    /* the IRQ pin's active edge latches the port interrupt */
    static uint8_t was[2];
    int a = (pn_[cur].reg[0x07] & 0x10) != 0;
    if (a && !was[cur]) {
      s.io[0x2A9] |= 0x10;
#ifdef CO_DEBUG
      if (getenv("PNLOG")) fprintf(stderr, "PN irq pin c%d en2A6=%02X t=%.4f pc=%07X\n", cur, s.io[0x2A6], (double)link_time() / CO_FCLK, s.cpu.pc);
#endif
    }
    was[cur] = (uint8_t)a;
  }
  /* the next answer byte waits until the last one was read: the real chip's
     bytes come slowly enough that the 4U never overruns */
#ifdef CO_DEBUG
  if (getenv("PNLOG") && pn_due_[cur] && s.now >= pn_due_[cur] + 200000) {
    fprintf(stderr, "%d PN stall B12=%02X B13=%02X on=%d oh=%d t=%.4f\n", cur, s.io[0xB12], s.io[0xB13], pn_[cur].on, pn_[cur].oh, (double)link_time() / CO_FCLK);
    pn_due_[cur] = s.now;
  }
#endif
  if (pn_due_[cur] && s.now >= pn_due_[cur] && !(s.io[0xB12] & 1)) {
    if (pn_uart_out(&pn_[cur], &b)) {
#ifdef CO_DEBUG
      if (getenv("PNPC")) fprintf(stderr, "%d REPLY %02X B13=%02X t=%.4f\n", cur, b, s.io[0xB13], (double)link_time() / CO_FCLK);
#endif
      sif_rx(b);
      pn_due_[cur] = s.now + PN_REPLY;
    } else {
#ifdef CO_DEBUG
      if (getenv("PNPC")) fprintf(stderr, "%d REPLY none on=%d oh=%d\n", cur, pn_[cur].on, pn_[cur].oh);
#endif
      pn_due_[cur] = 0;
    }
  }
}

static void sif_advance(void)
{
  if (nfc_wired()) {
    nfc_advance();
    return;
  }
  if (sif_due_[cur] && s.now >= sif_due_[cur]) {
    sif_due_[cur] = 0;
    s.io[0xB12] = (uint8_t)((s.io[0xB12] & ~0x20) | 0x02);
    irq_raise(6, 5);
    if (co_linked) {
      unsigned o = cur ^ 1, w = q_w[o];
      if (((w + 1) & (SIF_Q - 1)) != q_r[o]) {
        q_t[o][w] = link_time();
        q_b[o][w] = sif_byte_[cur];
        q_w[o] = (w + 1) & (SIF_Q - 1);
      }
    }
  }
  while (co_linked && q_r[cur] != q_w[cur] && q_t[cur][q_r[cur]] <= link_time()) {
    sif_rx(q_b[cur][q_r[cur]]);
    q_r[cur] = (q_r[cur] + 1) & (SIF_Q - 1);
  }
}

/* m!x (S1C33L27): the UART at 0xE10 in IrDA mode is the infrared port.     */
/*   E10 status (bit0 TDBE, bit1 RDRY, bit2 TRBS, bit3 RD2B, bits4-6 errors), */
/*   E11 TXD, E12 RXD, E13 mode, E14 control (bit0 RXEN, bit1 RBFI, bit4     */
/*   TIEN, bit5 RIEN, bit6 REIEN), E15 IrDA.  Interrupt vector 34.  Its baud */
/*   clock is T8F Ch.5 (16 underflows a bit).  The receiver pin is also P00, */
/*   whose port interrupt (FPK0) wakes a console waiting on STAND BY.         */
#define L27_BYTE (10u * 16u * ((unsigned)s.io[T8F(5) + 2] + 1u) << (s.io[T8F(5)] & 15))
static uint8_t l27_rx_[2][2];
static unsigned l27_rxn_[2];

static void l27_uart_write(uint8_t v)
{
  if (sif_log < 0) sif_log = getenv("CO_SIFLOG") ? atoi(getenv("CO_SIFLOG")) : 0;
  if (sif_log) fprintf(stderr, "UART %d tx %02X t=%.4f\n", cur, v, (double)link_time() / CO_FCLK);
  sif_byte_[cur] = v;
  sif_due_[cur] = s.now + L27_BYTE;
  if (co_linked) {
    ir_from[cur] = link_time();
    ir_to[cur] = ir_from[cur] + L27_BYTE;
  }
  s.io[0xE10] = (uint8_t)((s.io[0xE10] & ~1u) | 4u);
}

static void l27_uart_rx(uint8_t v)
{
  s.io[0x34A] |= 1; /* P00 edge: light arriving */
  if (!(s.io[0xE14] & 1))
    return;
  if (l27_rxn_[cur] >= 2)
    s.io[0xE10] |= 0x10; /* overrun */
  else
    l27_rx_[cur][l27_rxn_[cur]++] = v;
  s.io[0xE10] = (uint8_t)((s.io[0xE10] & ~0x0Au) | 2u | (l27_rxn_[cur] > 1 ? 8u : 0u));
  if (sif_log) fprintf(stderr, "UART %d rx %02X t=%.4f\n", cur, v, (double)link_time() / CO_FCLK);
}

static uint8_t l27_uart_read(void)
{
  uint8_t v = l27_rx_[cur][0];
  if (l27_rxn_[cur]) {
    l27_rx_[cur][0] = l27_rx_[cur][1];
    l27_rxn_[cur]--;
  }
  s.io[0xE10] = (uint8_t)((s.io[0xE10] & ~0x0Au) | (l27_rxn_[cur] ? 2u : 0u));
  return v;
}

static void l27_uart_advance(void)
{
  if (sif_due_[cur] && s.now >= sif_due_[cur]) {
    sif_due_[cur] = 0;
    s.io[0xE10] = (uint8_t)((s.io[0xE10] & ~4u) | 1u);
    if (co_linked) {
      unsigned o = cur ^ 1, w = q_w[o];
      if (((w + 1) & (SIF_Q - 1)) != q_r[o]) {
        q_t[o][w] = link_time();
        q_b[o][w] = sif_byte_[cur];
        q_w[o] = (w + 1) & (SIF_Q - 1);
      }
    }
  }
  while (co_linked && q_r[cur] != q_w[cur] && q_t[cur][q_r[cur]] <= link_time()) {
    l27_uart_rx(q_b[cur][q_r[cur]]);
    q_r[cur] = (q_r[cur] + 1) & (SIF_Q - 1);
  }
}

/* I/O access histogram (CO_IOHIST=1), printed when the model is unloaded; used
   to find which registers a feature touches. */
static uint32_t io_hist[IO_SIZE][2];
static int io_hist_on = -1;

static void io_hist_note(uint32_t o, int w)
{
  if (io_hist_on < 0)
    io_hist_on = getenv("CO_IOHIST") != NULL;
  if (io_hist_on && o < IO_SIZE)
    io_hist[o][w]++;
}

static void io_hist_dump(void)
{
  unsigned o;
  if (io_hist_on <= 0)
    return;
  for (o = 0; o < IO_SIZE; o++)
    if (io_hist[o][0] || io_hist[o][1])
      fprintf(stderr, "IOH %04X r%u w%u\n", o, io_hist[o][0], io_hist[o][1]);
}

static uint32_t io_read(uint32_t o, int size)
{
  uint32_t v;
  io_hist_note(o, 0);
#ifdef CO_DEBUG
  if (getenv("CO_IOLOG")) fprintf(stderr, "ior%d %04X pc=%07X t=%.3f\n", size, o, s.cpu.pc, (double)s.now / CO_FCLK);
#endif
  if (o >= 0x1900 && o < 0x1930) {
#ifdef CO_DEBUG
    if (getenv("CO_RTCLOG")) fprintf(stderr, "rtc r%d %04X = %X pc=%07X\n", size, o, rtc_read(o & ~3u) >> (8 * (o & 3)), s.cpu.pc);
#endif
    return rtc_read(o & ~3u) >> (8 * (o & 3));
  }
  if (l27 && o >= 0xA04 && o <= 0xA0A) {
    unsigned y, mo, d, h, mi, se, wd;
    civil(game_time(), &y, &mo, &d, &h, &mi, &se, &wd);
    switch (o) {
    case 0xA04: return bcd(se);
    case 0xA05: return bcd(mi);
    case 0xA06: return bcd(h);
    case 0xA07: return bcd(d);
    case 0xA08: return bcd(mo);
    case 0xA09: return bcd(y % 100);
    default: return wd;
    }
  }
  if (l27 && o == 0xA03) return s.io[o] & ~0x2u; /* RTC never busy */
  if (l27 && o == 0xE12) return l27_uart_read();
  if (l27 && (o == 0x1300 || o == 0x1301)) s.io[0x1305] &= (uint8_t)~1u; /* reading the result clears ADCF */
  if (!l27 && o == 0xB11)
    s.io[0xB12] &= (uint8_t)~1u; /* reading the byte empties the buffer */
  if (!l27 && o >= 0xB11 && o <= 0xB12 && sif_log > 1)
    fprintf(stderr, "SIF %d r%X=%02X pc=%07X\n", cur, o, s.io[o], s.cpu.pc);
  v = s.io[o];
  if (size >= 2) v |= (uint32_t)s.io[o + 1] << 8;
  if (size == 4) v |= (uint32_t)s.io[o + 2] << 16 | (uint32_t)s.io[o + 3] << 24;
  if (l27 && o == 0x302) /* m!x buttons on P12-P14, active low */
    v = (v & ~0x1Cu) | ((~s.keys & 7u) << 2);
  if (!l27 && o == 0x380)
  {
    v = (v & ~0x47u) | 0x80u | (~s.keys & 7u); /* bit 6 low: powered, bit 7 high */
    if (co_linked) /* bit 4 low: infrared light arriving */
      v = (v & ~0x10u) | (ir_light() ? 0 : 0x10u);
  }
  return v;
}

static void l27_io_write(uint32_t o, uint32_t v, int size)
{
  if (o == 0xE11) {
    l27_uart_write((uint8_t)v);
    return;
  }
  if (o == 0xE10) {
    s.io[0xE10] &= (uint8_t)~(v & 0x70u); /* errors clear when written 1 */
    return;
  }

  int i;
  for (i = 0; i < size; i++) {
    unsigned a = o + (unsigned)i;
    uint8_t b = (uint8_t)(v >> (8 * i));
    if (a >= 0x1100 && a < 0x1160) {
      unsigned r = (a - 0x1100) & 15, n = (a - 0x1100) >> 4;
      if (r == 8) { s.io[a] &= (uint8_t)~(b & 1); continue; }          /* T8FIF: write 1 to clear */
      if (r == 4 || r == 5) continue;                                     /* TC is read-only */
      if (r == 6 && (b & 2)) { s.io[T8F(n) + 4] = s.io[T8F(n) + 2]; l27_frac[n] = 0; b &= (uint8_t)~2u; }
    }
    if (a >= 0x1160 && a < 0x11A0) {
      unsigned r = (a - 0x1160) & 15, n = (a - 0x1160) >> 4;
      if (r == 0xC) { s.io[a] &= (uint8_t)~b; continue; }
      if (r == 0 && (b & 2)) { set_ioh(T16A(n) + 2, 0); l27_frac[6 + n] = 0; b &= (uint8_t)~2u; }
      if (r == 0) b &= (uint8_t)~0x80u;
    }
    if (a == 0x34A || a == 0x34B || a == 0x373) { s.io[a] &= (uint8_t)~b; continue; } /* port interrupt flags */
    if (a == 0x1305) { s.io[a] &= (uint8_t)~(b & 2); continue; }            /* ADOWE: write 1 to clear */
    if (a == 0x1304) {
      s.io[a] = (uint8_t)(b & ~2u);
      if ((b & 3) == 3) { /* software-triggered conversion: done a little later */
        s.io[a] |= 2;
        s.io[0x1305] |= 4; /* ADIBS */
        l27_adc_due = s.now + 2048;
      }
      continue;
    }
    if ((a == 0x120F || a == 0x121F)) { s.io[a] &= (uint8_t)~b; continue; } /* T16P flags */
    if (a == 0xA00) { s.io[a] &= (uint8_t)~b; continue; }                   /* RTC_INTSTAT (guess: W1C) */
    if (a == 0xA02 && (b & 1)) { s.io[0xA00] = 0; s.io[0xA01] &= (uint8_t)~1u; l27_rtc_acc = 0; } /* RTCRST */
    if (a >= 0xA04 && a <= 0xA0A) {
      unsigned y, mo, d, h, mi, se, wd;
      civil(game_time(), &y, &mo, &d, &h, &mi, &se, &wd);
      switch (a) {
      case 0xA04: se = unbcd(b) % 60; break;
      case 0xA05: mi = unbcd(b) % 60; break;
      case 0xA06: h = unbcd(b & 0x3F) % 24; break;
      case 0xA07: d = unbcd(b); if (!d) d = 1; break;
      case 0xA08: mo = unbcd(b); if (!mo || mo > 12) mo = 1; break;
      case 0xA09: y = 2000 + unbcd(b); break;
      default: break;
      }
      s.rtc_offset = days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + se - s.wall;
      continue;
    }
    s.io[a] = b;
  }
}

static void io_write(uint32_t o, uint32_t v, int size)
{
  io_hist_note(o, 1);
  int i;
  if (l27) {
#ifdef CO_DEBUG
    if (getenv("CO_IOLOG")) fprintf(stderr, "iow%d %04X<-%X pc=%07X t=%.3f\n", size, o, v, s.cpu.pc, (double)s.now / CO_FCLK);
#endif
    l27_io_write(o, v, size);
    return;
  }
#ifdef CO_DEBUG
  if (getenv("CO_IOLOG")) fprintf(stderr, "iow%d %04X<-%X pc=%07X t=%.3f\n", size, o, v, s.cpu.pc, (double)s.now / CO_FCLK);
#endif
  if (o == 0x2A9 && size == 1) {
    s.io[o] &= (uint8_t)~v; /* port interrupt flags: writing 1 clears */
    return;
  }
  if (o >= 0x280 && o < 0x290) {
    for (i = 0; i < size; i++)
      s.io[o + i] &= (uint8_t)~(v >> (8 * i));
    return;
  }
  if (o >= 0x1900 && o < 0x1930) {
    rtc_write(o & ~3u, v);
    return;
  }
  if (o >= 0xB11 && o <= 0xB17 && sif_log > 0)
    fprintf(stderr, "SIF %d w%X=%02X pc=%07X t=%.4f\n", cur, o, v & 0xFF, s.cpu.pc, (double)link_time() / CO_FCLK);
  if (((o >= 0x260 && o < 0x2C0)) && sif_log > 2)
    fprintf(stderr, "SIF %d intc w%X=%02X pc=%07X t=%.4f\n", cur, o, v & 0xFF, s.cpu.pc, (double)link_time() / CO_FCLK);
  if (o >= 0x3A0 && o <= 0x3A3 && sif_log > 1)
    fprintf(stderr, "SIF %d port w%X=%02X pc=%07X t=%.4f\n", cur, o, v & 0xFF, s.cpu.pc, (double)link_time() / CO_FCLK);
  if (o == 0xB10) {
    sif_write_tx((uint8_t)v);
    return;
  }
  if (o == 0xB12) {
    /* the error bits clear when written 0; the others are the hardware's */
    s.io[0xB12] = (uint8_t)((s.io[0xB12] & 0x23) | (s.io[0xB12] & v & 0x1C));
    return;
  }
  for (i = 0; i < size; i++)
    s.io[o + i] = (uint8_t)(v >> (8 * i));
  if (o >= 0x780 && o < 0x7B0 && ((o - 0x780) & 7) == 6 && (v & 2))
    set_ioh(o - 2, 0); /* counter reset */
  if (o == 0x544 && (v & 2)) {
    /* A/D conversion (battery check): a healthy reading, ready a few
       microseconds later; the 4U halts after starting one and wants the
       interrupt to wake it */
    set_ioh(0x540, 0x3A0);
    set_ioh(0x548, 0x3A0);
    l27_adc_due = s.now + 256;
  }
}

static void adc_done(void)
{
  {
#ifdef CO_DEBUG
    { const char *e = getenv("CO_ADV"); unsigned av = e ? (unsigned)strtol(e, NULL, 16) : 0x3A0u, bv = getenv("CO_ADV2") ? (unsigned)strtol(getenv("CO_ADV2"), NULL, 16) : av;
    set_ioh(0x540, av); set_ioh(0x548, bv); }
#else
    set_ioh(0x540, 0x3A0);
    set_ioh(0x548, 0x3A0);
#endif
    irq_raise(7, 1);
#ifdef CO_DEBUG
    if (getenv("CO_ADLOG")) fprintf(stderr, "AD done 26A=%02X 277=%02X 287=%02X psr=%X\n", s.io[0x26A], s.io[0x277], s.io[0x287], s.cpu.psr);
#endif
  }
}

static uint8_t bus_rd8(void *u, uint32_t a)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFF;
  if ((p = ram_ptr(a))) return *p;
  if (a - FLASH_BASE < FLASH_SIZE) return (uint8_t)(flash_read16((a - FLASH_BASE) & ~1u) >> (8 * (a & 1)));
  if (a - IO_BASE < IO_SIZE) return (uint8_t)io_read(a - IO_BASE, 1);
#ifdef CO_DEBUG
  if (getenv("CO_IOLOG")) fprintf(stderr, "unmapped r8 %07X pc=%07X\n", a, s.cpu.pc);
#endif
  return 0;
}

static uint16_t bus_rd16(void *u, uint32_t a)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFE;
  if ((p = ram_ptr(a))) return (uint16_t)(p[0] | p[1] << 8);
  if (a - FLASH_BASE < FLASH_SIZE) return flash_read16(a - FLASH_BASE);
  if (a - IO_BASE < IO_SIZE) return (uint16_t)io_read(a - IO_BASE, 2);
#ifdef CO_DEBUG
  if (getenv("CO_IOLOG")) fprintf(stderr, "unmapped r16 %07X pc=%07X\n", a, s.cpu.pc);
#endif
  return 0;
}

static uint32_t bus_rd32(void *u, uint32_t a)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFC;
  if ((p = ram_ptr(a))) return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
  if (a - FLASH_BASE < FLASH_SIZE) {
    uint32_t o = a - FLASH_BASE;
    return flash_read16(o) | (uint32_t)flash_read16(o + 2) << 16;
  }
  if (a - IO_BASE < IO_SIZE) return io_read(a - IO_BASE, 4);
#ifdef CO_DEBUG
  if (getenv("CO_IOLOG")) fprintf(stderr, "unmapped r32 %07X pc=%07X\n", a, s.cpu.pc);
#endif
  return 0;
}

static void bus_wr8(void *u, uint32_t a, uint8_t v)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFF;
  WATCH(a, v, 1);
  if ((p = ram_ptr(a))) {
    *p = v;
    return;
  }
  if (a == LCD_BASE) { lcd_cmd(v); return; }
  if (a == LCD_BASE + 1) { lcd_data(v); return; }
  if (a - IO_BASE < IO_SIZE) { io_write(a - IO_BASE, v, 1); return; }
  if (a - FLASH_BASE < FLASH_SIZE) { flash_write((a - FLASH_BASE) & ~1u, v); return; }
#ifdef CO_DEBUG
  { static int n; if (n++ < 50) fprintf(stderr, "drop w8 %07X<-%X pc=%07X\n", a, v, s.cpu.pc); }
#endif
  (void)dummy;
}

static void bus_wr16(void *u, uint32_t a, uint16_t v)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFE;
  WATCH(a, v, 2);
  if ((p = ram_ptr(a))) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return; }
  if (a == LCD_BASE) { lcd_cmd((uint8_t)v); lcd_data((uint8_t)(v >> 8)); return; }
  if (a - IO_BASE < IO_SIZE) { io_write(a - IO_BASE, v, 2); return; }
  if (a - FLASH_BASE < FLASH_SIZE) { flash_write(a - FLASH_BASE, v); return; }
#ifdef CO_DEBUG
  { static int n; if (n++ < 50) fprintf(stderr, "drop w16 %07X<-%X pc=%07X\n", a, v, s.cpu.pc); }
#endif
}

static void bus_wr32(void *u, uint32_t a, uint32_t v)
{
  uint8_t *p;
  (void)u;
  a &= 0x0FFFFFFC;
  WATCH(a, v, 4);
  if ((p = ram_ptr(a))) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
    return;
  }
  if (a - IO_BASE < IO_SIZE) { io_write(a - IO_BASE, v, 4); return; }
  if (a - FLASH_BASE < FLASH_SIZE) {
    flash_write(a - FLASH_BASE, (uint16_t)v);
    flash_write(a - FLASH_BASE + 2, (uint16_t)(v >> 16));
    return;
  }
#ifdef CO_DEBUG
  { static int n; if (n++ < 50) fprintf(stderr, "drop w32 %07X<-%X pc=%07X\n", a, v, s.cpu.pc); }
#endif
}

static void bind_cpu(void)
{
  s.cpu.user = NULL;
  s.cpu.rd8 = bus_rd8;
  s.cpu.rd16 = bus_rd16;
  s.cpu.rd32 = bus_rd32;
  s.cpu.wr8 = bus_wr8;
  s.cpu.wr16 = bus_wr16;
  s.cpu.wr32 = bus_wr32;
}

/* ------------------------------------------------------------------------- */
/* sound                                                                     */
/* ------------------------------------------------------------------------- */

#define SND_RATE 44100u
#define SND_BUF 8192u
static int16_t snd_buf_[2][SND_BUF];
static unsigned snd_w_[2], snd_r_[2];
#define snd_buf (snd_buf_[cur])
#define snd_w (snd_w_[cur])
#define snd_r (snd_r_[cur])

/* Timer 0 runs as a PWM: compare B is the period and compare A the duty, so
 * the piezo sees a square wave of clk / (CRB + 1). A duty past the period
 * keeps the pin still (a rest). */
static int t16a_running(unsigned n);
static unsigned t16a_shift(unsigned n);
static void snd_sample(void)
{
  int16_t v = 0;
  if (l27) {
    /* m!x: the piezo hangs off T16A6 Ch.2 (compare B = period, A = duty) */
    if (t16a_running(2)) {
      uint32_t ccb = ioh(0x1188), cca = ioh(0x1186);
      if (ccb >= 8 && cca > 0 && cca <= ccb) {
        uint32_t clk = CO_FCLK >> t16a_shift(2);
        uint32_t inc = (uint32_t)(((uint64_t)clk << 32) / ((uint64_t)(ccb + 1) * SND_RATE));
        uint32_t duty = (uint32_t)(((uint64_t)cca << 32) / (ccb + 1));
        s.snd_phase += inc;
        v = s.snd_phase < duty ? 0x1800 : -0x1800;
      }
    }
  } else if (t16_running(0)) {
    uint32_t crb = ioh(0x782), cra = ioh(0x780);
    if (crb >= 8 && cra > 0 && cra <= crb) {
      uint32_t clk = CO_FCLK >> t16_shift(0);
      uint32_t inc = (uint32_t)(((uint64_t)clk << 32) / ((uint64_t)(crb + 1) * SND_RATE));
      uint32_t duty = (uint32_t)(((uint64_t)cra << 32) / (crb + 1));
      s.snd_phase += inc;
      v = s.snd_phase < duty ? 0x1800 : -0x1800;
    }
  }
  if (((snd_w + 1) & (SND_BUF - 1)) != snd_r) {
    snd_buf[snd_w] = v;
    snd_w = (snd_w + 1) & (SND_BUF - 1);
  }
}

static void snd_advance(void)
{
  while (s.now >= s.snd_next) {
    snd_sample();
    s.snd_next += CO_FCLK / SND_RATE;
  }
}

/* ------------------------------------------------------------------------- */
/* public API                                                                */
/* ------------------------------------------------------------------------- */

static uint32_t le32(const uint8_t *p)
{
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

/* Two layouts: a full 8 MB flash dump (trap table at offset 0x400000, flash
 * at CPU address 0x2000000), or a 4 MB firmware image that boots from the
 * external ROM area at 0xC00000 with its trap table at offset 0. Returns the
 * layout (1 or 2), or 0. */
static int layout_of(const uint8_t *rom, size_t len)
{
  uint32_t rst, dflt;
  if (len > 0x400008 && len <= FLASH_SIZE) {
    rst = le32(rom + 0x400000);
    dflt = le32(rom + 0x400004);
    if (rst >= 0x2400000u && rst < 0x2800000u && !(rst & 1) && dflt >= 0x2400000u && dflt < 0x2800000u)
      return 1;
  }
  if (len >= 0x100000 && len <= 0x400000) {
    rst = le32(rom);
    dflt = le32(rom + 4);
    if (rst >= 0xC00000u && rst < 0xC00000u + len && !(rst & 1) && dflt >= 0xC00000u && dflt < 0xC00000u + len)
      return 2;
    if (rst >= 0x2000000u && rst < 0x2000000u + len && !(rst & 1) && dflt >= 0x2000000u && dflt < 0x2000000u + len)
      return 3; /* m!x: vectors at the start of the flash at 0x2000000 */
  }
  if (len > 0x400000 && len <= FLASH_SIZE) {
    rst = le32(rom);
    dflt = le32(rom + 4);
    if (rst >= 0x2000000u && rst < 0x2000000u + len && !(rst & 1) && dflt >= 0x2000000u && dflt < 0x2000000u + len)
      return 3;
  }
  return 0;
}

int co_probe(const uint8_t *rom, size_t len)
{
  return layout_of(rom, len) != 0;
}

const char *co_model_name(const uint8_t *rom, size_t len)
{
  static const struct { const char *needle, *name; } k[] = {
    { "4U", "Tamagotchi 4U" },
  };
  (void)k;
  if (layout_of(rom, len) == 3)
    return "Tamagotchi m!x";
  return "Colour Tamagotchi (iD / iD L / P's / 4U)";
}

static int co_init_slot(const uint8_t *rom, size_t len);

int co_init(const uint8_t *rom, size_t len)
{
  co_deinit();
  cur = 0;
  return co_init_slot(rom, len);
}

static int co_init_slot(const uint8_t *rom, size_t len)
{
  free(flash);
  free(orig);
  free(dirty);
  flash = (uint8_t *)malloc(FLASH_SIZE);
  orig = (uint8_t *)malloc(FLASH_SIZE);
  dirty = (uint8_t *)calloc(FLASH_SIZE >> 13, 1);
  if (!flash || !orig || !dirty) {
    free(flash); free(orig); free(dirty); flash = orig = dirty = NULL;
    return 0;
  }
  memset(flash, 0xFF, FLASH_SIZE);
  memcpy(flash, rom, len);
  memcpy(orig, flash, FLASH_SIZE);
  l27 = 0;
  if (layout_of(rom, len) == 2) {
    FLASH_BASE = 0xC00000u;
    boot_ttbr = 0xC00000u;
  } else {
    FLASH_BASE = 0x2000000u;
    boot_ttbr = layout_of(rom, len) == 3 ? 0x2000000u : 0x2400000u;
    l27 = layout_of(rom, len) == 3;
  }
  s.magic = 0;
  co_reset();
  return 1;
}

void co_deinit(void)
{
  int i;
  io_hist_dump();
  for (i = 0; i < 2; i++) {
    free(flash_[i]);
    free(orig_[i]);
    free(dirty_[i]);
    flash_[i] = orig_[i] = dirty_[i] = NULL;
    st_[i].magic = 0;
  }
  cur = 0;
  co_linked = 0;
}

/* test hooks: read and write memory as console `cur` sees it */
uint8_t co_test_peek(uint32_t a) { return bus_rd8(NULL, a); }
void co_test_poke(uint32_t a, uint8_t v) { bus_wr8(NULL, a, v); }

/* test hook: move the RTC (and so the game's clock) by `seconds` */
void co_test_shift(long seconds)
{
  s.rtc_offset += seconds;
}

void co_select(int which)
{
  cur = which ? 1 : 0;
}

int co_partner_init(const uint8_t *rom, size_t len)
{
  int ok;
  if (!co_probe(rom, len))
    return 0;
  cur = 1;
  ok = co_init_slot(rom, len);
  cur = 0;
  return ok;
}

void co_link_start(void)
{
  link_base[0] = st_[0].now;
  link_base[1] = st_[1].now;
  link_clock = 0;
  q_r[0] = q_w[0] = q_r[1] = q_w[1] = 0;
  ir_from[0] = ir_from[1] = ir_to[0] = ir_to[1] = 0;
  co_linked = flash_[0] && flash_[1] && l27_[0] == l27_[1];
}

int co_is_linked(void)
{
  return co_linked;
}

static void co_run_to(uint64_t end);

#define LINK_SLICE 512u /* cycles each console runs before the other catches up */

void co_run_pair(uint64_t cycles)
{
  uint64_t done = 0;
  int was = cur;
  if (!co_linked) {
    co_run(cycles);
    return;
  }
  while (done < cycles) {
    uint64_t n = cycles - done < LINK_SLICE ? cycles - done : LINK_SLICE;
    link_clock += n;
    cur = 0;
    co_run_to(link_base[0] + link_clock);
    cur = 1;
    co_run_to(link_base[1] + link_clock);
    done += n;
  }
  cur = was;
}

void co_reset(void)
{
  int64_t off = s.magic == CO_MAGIC ? s.rtc_offset : 0, wall = s.wall;
  memset(&s, 0, sizeof(s));
  s.magic = CO_MAGIC;
  s.rtc_offset = off;
  s.wall = wall;
  s.lc_colmod = 6;
  s.lc_xe = CO_LCD_W - 1;
  s.lc_ye = CO_LCD_H - 1;
  bind_cpu();
  snd_r = snd_w = 0;
  sif_reset();
  s.io[0xE10] = 1; /* m!x UART: transmit buffer empty */
  l27_rxn_[cur] = 0;
  s33_reset(&s.cpu, boot_ttbr);
}

void co_set_buttons(unsigned mask)
{
  unsigned b, pressed = mask & 7u & ~s.keys;
  if (l27) {
    /* m!x: buttons on FPT0-2 (port P1 bits 2-4, active low) */
    unsigned released = s.keys & 7u & ~mask;
    for (b = 0; b < 3; b++) {
      unsigned bit = 1u << b, pol = s.io[0x344] & bit, edge = s.io[0x346] & bit;
      if (edge && (((pressed & bit) && !pol) || ((released & bit) && pol)))
        s.io[0x34A] |= (uint8_t)bit;
    }
    s.keys = (uint8_t)(mask & 7u);
    return;
  }
  for (b = 0; b < 3; b++)
    if (pressed >> b & 1)
      irq_raise(0, b);
  s.keys = (uint8_t)(mask & 7u);
}

void co_set_wall(time_t local_epoch)
{
  /* The RTC shows wall time plus the offset the player set in the game; the
   * emulated clock then advances it one second at a time. */
  s.wall = (int64_t)local_epoch;
}

static uint64_t next_event(void)
{
  uint64_t n = CO_FCLK - s.rtc_frac, t;
  unsigned i;
  if (l27 && (t = l27_next()) < n) n = t;
  if (!l27 && l27_adc_due) {
    t = l27_adc_due > s.now ? l27_adc_due - s.now : 1;
    if (t < n) n = t;
  }
  for (i = 0; i < 6; i++) {
    t = t16_next(i);
    if (t && t < n) n = t;
  }
  return n ? n : 1;
}

void co_run(uint64_t cycles)
{
  co_run_to(s.now + cycles);
}

static void co_run_to(uint64_t end)
{
  if (!flash)
    return;
  while (s.now < end) {
    uint64_t c;
    if (s.cpu.halted) {
      c = next_event();
      if (c > end - s.now)
        c = end - s.now;
    } else {
#ifdef CO_DEBUG
      static double tr_at = -2;
      static long tr_n;
      if (tr_at == -2) { tr_at = getenv("CO_TRACE") ? atof(getenv("CO_TRACE")) : -1; tr_n = getenv("CO_TRACEN") ? atol(getenv("CO_TRACEN")) : 200; }
      if (tr_at >= 0 && (double)(co_linked ? link_time() : s.now) / CO_FCLK >= tr_at && tr_n > 0 &&
          (!getenv("CO_TRACEC") || atoi(getenv("CO_TRACEC")) == cur)) {
        tr_n--;
        fprintf(stderr, "T %07X psr=%03X sp=%X r4=%X r5=%X r6=%X cyc=%llu\n", s.cpu.pc, s.cpu.psr, s.cpu.sp, s.cpu.r[4], s.cpu.r[5], s.cpu.r[6], (unsigned long long)s.now);
      }
      {
        static uint32_t ring[2][128];
        static unsigned rp[2];
        static int dumped[2];
        ring[cur][rp[cur]++ & 127] = s.cpu.pc;
        {
          static long brk = -2;
          if (brk == -2) brk = getenv("CO_BRK") ? strtol(getenv("CO_BRK"), NULL, 16) : -1;
          static long watch = -2;
          static int wv[2] = { -1, -1 };
          if (watch == -2) watch = getenv("CO_WATCH") ? strtol(getenv("CO_WATCH"), NULL, 16) : -1;
          if (watch >= 0) {
            int v = bus_rd8(NULL, (uint32_t)watch) | bus_rd8(NULL, (uint32_t)watch + 1) << 8;
            if (v != wv[cur]) {
              fprintf(stderr, "WATCH c%d %lX=%04X pc=%X t=%.4f\n", cur, watch, v, s.cpu.pc, (double)(co_linked ? link_time() : s.now) / CO_FCLK);
              wv[cur] = v;
            }
          }
          if (brk >= 0 && s.cpu.pc == (uint32_t)brk) {
            uint32_t p = bus_rd32(NULL, 0x84100), i;
            fprintf(stderr, "BRK c%d t=%.4f pc=%X r4=%X r5=%X r6=%X r7=%X 8412A=%02X 84104=%02X buf=%X:", cur, (double)(co_linked ? link_time() : s.now) / CO_FCLK, s.cpu.pc, s.cpu.r[4], s.cpu.r[5], s.cpu.r[6], s.cpu.r[7], bus_rd8(NULL, 0x8412A), bus_rd8(NULL, 0x84104), p);
            for (i = 0x40; i < 0x60 && p; i++) fprintf(stderr, " %02X", bus_rd8(NULL, p + i));
            fprintf(stderr, " | sp:");
            for (i = 0; i < 0x18; i++) fprintf(stderr, " %02X", bus_rd8(NULL, s.cpu.sp + i));
            fprintf(stderr, " | C6C:");
            for (i = 0; i < 8; i++) fprintf(stderr, " %02X", bus_rd8(NULL, 0xC6C + i));
            fprintf(stderr, "\n");
          }
        }
        if (!dumped[cur] && ((s.cpu.pc & 1) || (s.cpu.pc >= 0x2800000 && s.cpu.pc < 0x10000000))) {
          unsigned i;
          dumped[cur] = 1;
          fprintf(stderr, "WILD PC c%d %07X psr=%X sp=%X; last:", cur, s.cpu.pc, s.cpu.psr, s.cpu.sp);
          for (i = 0; i < 128; i++) fprintf(stderr, " %07X", ring[cur][(rp[cur] + i) & 127]);
          fprintf(stderr, "\n");
        }
      }
      {
        static int cov_on = -1; static double cov_t; static uint8_t *seen;
        if (cov_on < 0) { cov_on = getenv("CO_COVT") != NULL; if (cov_on) { cov_t = atof(getenv("CO_COVT")); seen = calloc(1, 0x400000); } }
        if (cov_on && s.cpu.pc >= 0x2000000 && s.cpu.pc < 0x2800000) {
          uint32_t k = (s.cpu.pc - 0x2000000) >> 1;
          if (!seen[k]) { seen[k] = 1; if ((double)s.now / CO_FCLK >= cov_t) fprintf(stderr, "NEW %07X t=%.4f\n", s.cpu.pc, (double)s.now / CO_FCLK); }
        }
      }
#endif
      c = (uint64_t)s33_step(&s.cpu);
    }
    s.now += c;
    if (l27) l27_advance(c); else t16_advance(c);
    if (!l27 && l27_adc_due && s.now >= l27_adc_due) {
      l27_adc_due = 0;
      adc_done();
    }
    snd_advance();
    rtc_advance(c);
    if (!l27) sif_advance(); else l27_uart_advance();
    irq_check();
    if (s.cpu.halted && !(s.cpu.psr & S33_IE))
      s.cpu.halted = 0;
    if (l27 && s.l27_owed && s.cpu.halted && (s.io[0xA01] & 1) && ((s.io[0xA01] >> 2) & 7) == 1 &&
        !(s.io[0xA00] & 1)) {
      /* catching up: the next second arrives as soon as the last one is done */
      s.io[0xA00] |= 1;
      s.l27_owed--;
      irq_check();
    }
  }
}

uint64_t co_run_budget(uint64_t cycles, unsigned max_ms)
{
  uint64_t done = 0, chunk = CO_FCLK / 32;
  clock_t start = clock();
  while (done < cycles) {
    uint64_t n = cycles - done < chunk ? cycles - done : chunk;
    co_run(n);
    done += n;
    if ((uint64_t)(clock() - start) * 1000 / CLOCKS_PER_SEC >= max_ms)
      break;
  }
  return done;
}

#ifdef CO_DEBUG
uint8_t co_debug_peek(uint32_t a);
uint8_t co_debug_peek(uint32_t a) { return bus_rd8(NULL, a); }
uint32_t co_debug_pc(void);
uint32_t co_debug_pc(void) { return s.cpu.pc | (s.cpu.halted ? 0x80000000u : 0); }
#endif

const uint16_t *co_frame(void)
{
  static uint16_t dark[CO_LCD_H][CO_LCD_W];
  return s.lc_on ? &s.fb[0][0] : &dark[0][0];
}

size_t co_audio(int16_t *out, size_t max, unsigned rate)
{
  size_t n = 0;
  (void)rate; /* produced at SND_RATE, which the core also uses */
  while (n < max && snd_r != snd_w) {
    out[n++] = snd_buf[snd_r];
    snd_r = (snd_r + 1) & (SND_BUF - 1);
  }
  while (n < max)
    out[n++] = 0;
  /* drop any backlog so audio doesn't lag behind the picture */
  if (((snd_w - snd_r) & (SND_BUF - 1)) > max * 2)
    snd_r = (snd_w - (unsigned)max) & (SND_BUF - 1);
  return max;
}

/* Save file: "COLSAV1\0", rtc offset (8), then for each rewritten 8 KB block:
 * block number (4) + 8 KB data. */
size_t co_save_size(void)
{
  size_t n = 16 + 12, b; /* header, blocks, then a "WALL" trailer */
  for (b = 0; b < (FLASH_SIZE >> 13); b++)
    if (dirty[b]) n += 4 + 0x2000;
  return n;
}

void co_save(uint8_t *out)
{
  size_t b;
  memcpy(out, "COLSAV1", 8);
  memcpy(out + 8, &s.rtc_offset, 8);
  out += 16;
  for (b = 0; b < (FLASH_SIZE >> 13); b++) {
    if (!dirty[b]) continue;
    uint32_t n = (uint32_t)b;
    memcpy(out, &n, 4);
    memcpy(out + 4, flash + (b << 13), 0x2000);
    out += 4 + 0x2000;
  }
  /* trailer (older versions skip it): the clock time at the save */
  memcpy(out, "WALL", 4);
  memcpy(out + 4, &s.wall, 8);
}

int co_load_save(const uint8_t *in, size_t len)
{
  size_t p = 16;
  if (len < 16 || memcmp(in, "COLSAV1", 8))
    return 0;
  memcpy(&s.rtc_offset, in + 8, 8);
  while (p + 4 + 0x2000 <= len) {
    uint32_t b;
    memcpy(&b, in + p, 4);
    if (b < (FLASH_SIZE >> 13)) {
      memcpy(flash + ((size_t)b << 13), in + p + 4, 0x2000);
      dirty[b] = 1;
    }
    p += 4 + 0x2000;
  }
  saved_wall = 0;
  if (p + 12 <= len && !memcmp(in + p, "WALL", 4))
    memcpy(&saved_wall, in + p + 4, 8);
  return 1;
}

int64_t co_saved_wall(void)
{
  return saved_wall;
}

void co_catch_up(int64_t seconds)
{
  /* Only the m!x needs this: it keeps its own clock by counting RTC
   * interrupts, so the time away is replayed as extra interrupts. The other
   * models read the RTC, which follows the wall clock. */
  if (l27 && seconds > 0)
    s.l27_owed = (uint32_t)(seconds > 7 * 86400 ? 7 * 86400 : seconds);
}

int co_catching_up(void)
{
  return l27 && s.l27_owed;
}

/* A savestate is the console's state and save area; after that come its
   NFC chip and, when two are linked, the partner and where the link stands.
   States from before that trailer still load. */
#define ST_ONE (sizeof(co_state_t) + SAVE_AREA)
#define ST_TAG 0x33505453u /* "STP3" */

size_t co_state_size(void)
{
  size_t n = ST_ONE + 12 + sizeof(pn512_t) + 1;
  if (co_linked)
    n += ST_ONE + sizeof(pn512_t) + 3 * sizeof(uint64_t) + 2;
  return n;
}

static void put_one(uint8_t **o, int which)
{
  memcpy(*o, &st_[which], sizeof(co_state_t)); *o += sizeof(co_state_t);
  memcpy(*o, flash_[which] + SAVE_BASE, SAVE_AREA); *o += SAVE_AREA;
}

void co_state_save(uint8_t *out)
{
  uint32_t tag = ST_TAG, len = (uint32_t)co_state_size(), pns = (uint32_t)sizeof(pn512_t);
  put_one(&out, 0);
  memcpy(out, &tag, 4); out += 4;
  memcpy(out, &len, 4); out += 4;
  memcpy(out, &pns, 4); out += 4;
  memcpy(out, &pn_[0], sizeof(pn512_t)); out += sizeof(pn512_t);
  *out++ = nfc_seen_[0];
  if (co_linked) {
    put_one(&out, 1);
    memcpy(out, &pn_[1], sizeof(pn512_t)); out += sizeof(pn512_t);
    *out++ = nfc_seen_[1];
    *out++ = (uint8_t)cur;
    memcpy(out, &link_base[0], 8); out += 8;
    memcpy(out, &link_base[1], 8); out += 8;
    memcpy(out, &link_clock, 8); out += 8;
  }
}

static int get_one(const uint8_t **in, int which)
{
  co_state_t tmp;
  int was = cur;
  memcpy(&tmp, *in, sizeof(tmp));
  if (tmp.magic != CO_MAGIC || !flash_[which])
    return 0;
  cur = which;
  s = tmp;
  bind_cpu();
  memcpy(flash + SAVE_BASE, *in + sizeof(co_state_t), SAVE_AREA);
  mark_dirty(SAVE_BASE, SAVE_AREA);
  cur = was;
  *in += ST_ONE;
  return 1;
}

int co_state_load(const uint8_t *in, size_t len)
{
  uint32_t tag = 0, n = 0, pns = 0;
  if (!flash || len < ST_ONE)
    return 0;
  {
    co_state_t tmp;
    memcpy(&tmp, in, sizeof(tmp));
    if (tmp.magic != CO_MAGIC)
      return 0;
  }
  if (len >= ST_ONE + 12) {
    memcpy(&tag, in + ST_ONE, 4);
    memcpy(&n, in + ST_ONE + 4, 4);
    memcpy(&pns, in + ST_ONE + 8, 4);
  }
  if (tag != ST_TAG || n > len || pns != sizeof(pn512_t)) {
    /* an older state: just the console */
    int was = cur;
    cur = 0;
    pn_reset(&pn_[0]);
    nfc_seen_[0] = 0;
    cur = was;
    return get_one(&in, 0);
  }
  if (!get_one(&in, 0))
    return 0;
  in += 12;
  memcpy(&pn_[0], in, sizeof(pn512_t)); in += sizeof(pn512_t);
  nfc_seen_[0] = *in++;
  pn_due_[0] = 0;
  if (n > ST_ONE + 12 + sizeof(pn512_t) + 1 && co_linked) {
    if (!get_one(&in, 1))
      return 1;
    memcpy(&pn_[1], in, sizeof(pn512_t)); in += sizeof(pn512_t);
    nfc_seen_[1] = *in++;
    in++; /* which had the buttons: the frontend keeps its own */
    memcpy(&link_base[0], in, 8); in += 8;
    memcpy(&link_base[1], in, 8); in += 8;
    memcpy(&link_clock, in, 8);
    pn_due_[1] = 0;
    air_new[0] = air_new[1] = 0;
  }
  return 1;
}
