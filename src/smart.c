/* Tamagotchi Smart (GeneralPlus GPL951, u'nSP 2.0) board model, written for
 * this core (GPLv3).
 *
 * Worked out by tracing the Smart firmware, using MAME's GPL951 / GPL162xx
 * drivers as a map of the register layout.  No boot ROM is needed: the SPI
 * flash's own vector table (word 0xFFF0, mapped from byte 0xDFE0) starts the
 * firmware, which then sets everything up itself.
 *
 *   0x000000-0x0027FF  RAM (16-bit words)
 *   0x007000-0x007FFF  I/O: PPU, TFT, timers, DMA, SPI flash controller, RTC,
 *                      capacitive touch, ADC, sound
 *   0x009000-0x1FFFFF  SPI flash, word = flash byte (addr - 0x9000) * 2
 *   0x200000-0x3FFFFF  the same, through the bank register at 0x7810
 */
#include "smart.h"
#include "unsp.h"
#include "gpl_ppu.h"
#include "gpl_spu.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define CLK 48000000ull
#define VB_CYC (CLK / 60)
#define RAMW 0x2800
#define SECT 4096u
#define NSECT ((16u << 20) / SECT)
#define CTS_BASE 400 /* the firmware sums ~40 counts in 16 bits */
#define CTS_TOUCH 20

typedef struct {
  uint16_t ram[RAMW];
  uint16_t io[0x1000];
  uint16_t pal[0x400], spr[0x800];
  uint16_t bank;
  /* timers A..H */
  uint16_t tctl[8], tpre[8];
  uint32_t tcnt[8];
  uint64_t tacc[8], tlast;
  /* timebase */
  uint16_t tbctl[3];
  uint64_t tbnext[3];
  /* system DMA */
  uint16_t dmap[2][8];
  uint8_t tft_kick;
  uint8_t dlat[2];
  uint16_t dstat;
  /* SPI flash controller */
  uint8_t fifo[64];
  int nfifo, ftx, fwel;
  uint16_t rxlatch;
  uint32_t faddr;
  uint8_t fcmd, fstat, fcr;
  /* RTC block (serial registers behind 0x79F0) */
  uint8_t rtc[256];
  int64_t rtc_off;        /* 32768 Hz counter = host seconds * 32768 + rtc_off */
  uint32_t rtc_init;
  uint64_t rtc_half;
  uint16_t rtc_rd;
  /* video */
  uint16_t vstat;
  uint64_t next_vb;
  /* touch */
  uint16_t cts_flag;
  uint64_t cts_done;
  /* misc */
  uint64_t spi0_t;
  uint32_t halted;
  uint32_t touch, home;
  uint32_t off; /* powered down: waiting for the home button, a touch or the RTC */
  /* sound */
  gpl_spu_t spu;
  uint64_t spu_n; /* SPU ticks done: tick k happens at cycle k * 2048 / 3 */
  uint8_t dirty[NSECT / 8];
} sm_state_t;

typedef struct {
  sm_state_t s;
  unsp_t cpu;
  ppu_t ppu;
  uint8_t *flash, *rom;
  size_t flen;
  uint16_t fb[SM_LCD_W * SM_LCD_H];
  uint32_t line[320 * 240];
  int64_t wall_base;
  uint64_t wall_cyc;
  int save_dirty;
  /* SPU output at 70312.5 Hz, waiting for sm_audio */
  int16_t snd[8192];
  unsigned snd_w, snd_r;
  uint32_t snd_pos;
  /* microphone (the audio ADC at 0x79B0-0x79BB): one sample per IRQ 1 */
  uint64_t mic_next;
  uint16_t mic_flag, mic_val;
  /* the speaker at the microphone's 8 kHz, for a linked partner to hear */
  int16_t spk[4096];
  uint32_t spk_n, mic_n;
  int32_t spk_acc, spk_cnt;
  uint32_t spk_frac;
} sm_machine_t;

/* two consoles when linked: everything works on the selected one */
static sm_machine_t sm_[2];
static int sm_cur, sm_linked;
#define M (sm_[sm_cur])
#define S M.s

static const uint16_t T_CTL[8] = { 0x7A00, 0x7A08, 0x7A10, 0x7A18, 0x7A20, 0x7A21, 0x78E0, 0x78E8 };
static const uint16_t T_PRE[8] = { 0x7A02, 0x7A0A, 0x7A12, 0x7A1A, 0x7A24, 0x7A25, 0x78E2, 0x78EA };
static const uint16_t T_CNT[8] = { 0x7A04, 0x7A0C, 0x7A14, 0x7A1C, 0x7A2A, 0x7A2B, 0x78E4, 0x78EC };

static uint16_t rd(void *u, uint32_t a);
static void wr(void *u, uint32_t a, uint16_t v);

static uint16_t flashw(uint32_t woff)
{
  size_t b = ((size_t)woff * 2) % M.flen;
  return (uint16_t)(M.flash[b] | M.flash[(b + 1) % M.flen] << 8);
}

static void flash_touch(uint32_t a)
{
  S.dirty[a / SECT / 8] |= (uint8_t)(1u << (a / SECT % 8));
  M.save_dirty = 1;
}

/* ------------------------------------------------------------------------- */
/* timers: srcA 0 sysclk/2, 1 sysclk/256, 2 32768 Hz, 3 8192 Hz, 4 4096 Hz;  */
/* count up from the preload, flag bit 15 on overflow                        */

static uint64_t tdiv(int n)
{
  switch (S.tctl[n] & 0xf) {
  case 0: return 2 * 256;
  case 1: return 256 * 256;
  case 2: return CLK * 256 / 32768;
  case 3: return CLK * 256 / 8192;
  case 4: return CLK * 256 / 4096;
  default: return 0;
  }
}

static void timers_run(void)
{
  uint64_t d = M.cpu.cycles - S.tlast;
  int n;
  S.tlast = M.cpu.cycles;
  if (!d) return;
  for (n = 0; n < 8; n++) {
    uint64_t dv, ticks, to_of;
    uint32_t per;
    if (!(S.tctl[n] & 0x2000) || !(dv = tdiv(n))) continue;
    S.tacc[n] += d * 256;
    ticks = S.tacc[n] / dv;
    S.tacc[n] %= dv;
    if (!ticks) continue;
    per = 0x10000 - S.tpre[n];
    to_of = 0x10000 - S.tcnt[n];
    if (ticks >= to_of) {
      S.tctl[n] |= 0x8000;
      ticks -= to_of;
      S.tcnt[n] = S.tpre[n] + (uint32_t)(ticks % per);
    } else
      S.tcnt[n] += (uint32_t)ticks;
  }
}

static uint64_t timer_next(void)
{
  uint64_t best = ~0ull;
  int n;
  for (n = 0; n < 8; n++) {
    uint64_t dv, t;
    if ((S.tctl[n] & 0x6000) != 0x6000 || !(dv = tdiv(n))) continue;
    t = M.cpu.cycles + ((0x10000 - S.tcnt[n]) * dv - S.tacc[n]) / 256 + 1;
    if (t < best) best = t;
  }
  return best;
}

static int tfind(const uint16_t *t, uint32_t a)
{
  int n;
  for (n = 0; n < 8; n++)
    if (t[n] == a) return n;
  return -1;
}

/* timebase A 1/2/4 Hz, B 16/32/64 Hz, C 256/512/1024 Hz */
static uint64_t tb_period(int n)
{
  int which = (n << 2) | (S.tbctl[n] & 3);
  return which ? CLK / (1u << (which - 1)) : 0;
}

static void tb_run(void)
{
  int n;
  for (n = 0; n < 3; n++) {
    uint64_t p;
    if (!(S.tbctl[n] & 0x2000) || !(p = tb_period(n))) continue;
    if (!S.tbnext[n]) S.tbnext[n] = M.cpu.cycles + p;
    while (M.cpu.cycles >= S.tbnext[n]) {
      S.tbctl[n] |= 0x8000;
      S.tbnext[n] += p;
    }
  }
}

/* ------------------------------------------------------------------------- */
/* RTC: 0x10-0x15 load the 32768 Hz counter, 0x20-0x25 alarm, 0x30-0x35 read */
/* it, 0x40 flags (0 seconds, 1 alarm, 3 half seconds), 0x50 enables, RAM    */
/* from 0x90.  Its interrupt arrives on IRQ 7 (INT_Status2 bit 1).           */

#ifdef SM_DEBUG
static int64_t host_shift(void) { static int64_t v = -1; if (v < 0) v = getenv("SM_SHIFT") ? atoll(getenv("SM_SHIFT")) : 0; return v; }
#else
#define host_shift() 0
#endif
static int64_t host_secs(void) { return M.wall_base + host_shift() + (int64_t)((M.cpu.cycles - M.wall_cyc) / CLK); }

static uint64_t rtc_count(void)
{
  uint64_t sub = ((M.cpu.cycles - M.wall_cyc) % CLK) * 32768 / CLK;
  return (uint64_t)(host_secs() * 32768 + S.rtc_off) + sub;
}

static uint64_t rtc_reg48(int base)
{
  uint64_t t = 0;
  int k;
  for (k = 5; k >= 0; k--) t = (t << 8) | S.rtc[base + k];
  return t;
}

static uint8_t rtc_r(uint8_t r)
{
  if (r == 0) return 0;
  if (r == 1) return 1;
  if (r >= 0x30 && r <= 0x35) return (uint8_t)(rtc_count() >> (8 * (r - 0x30)));
  return S.rtc[r];
}

static void rtc_w(uint8_t r, uint8_t v)
{
  if (r == 0x40) { S.rtc[0x40] &= v; return; }
  S.rtc[r] = v;
  if (r == 0x15) {
    S.rtc_off = (int64_t)rtc_reg48(0x10) - host_secs() * 32768;
    S.rtc_init = 1;
  }
  if (r >= 0x90) M.save_dirty = 1;
}

static uint64_t rtc_next(void) { return M.wall_cyc + (S.rtc_half + 1) * (CLK / 2); }

static void rtc_run(void)
{
  while (M.cpu.cycles >= rtc_next()) {
    S.rtc_half++;
    S.rtc[0x40] |= 8;
    if (!(S.rtc_half & 1)) S.rtc[0x40] |= 1;
  }
  {
    uint64_t al = rtc_reg48(0x20);
    if (al && rtc_count() >= al) S.rtc[0x40] |= 2;
  }
}

void sm_set_wall(int64_t local_epoch)
{
  M.wall_base = local_epoch;
  M.wall_cyc = M.cpu.cycles;
  S.rtc_half = 0;
  if (!S.rtc_init) {
    S.rtc_off = -local_epoch * 32768; /* fresh battery: the game asks for the time */
    S.rtc_init = 1;
  }
}

/* ------------------------------------------------------------------------- */
/* interrupts (IRQ lines as the firmware's handlers expect them)              */

/* The audio ADC hands the firmware one microphone sample at a time: IRQ 1
   (INT_Status2 bit 0) with the sample in 0x79B4, cleared through 0x79B3 bit
   15.  It runs while 0x79B1 bit 0 is set, at 8 kHz (timer F's rate). */
#define MIC_RATE 8000u
static int16_t mic_input(void);

static void mic_run(void)
{
  if (!(S.io[0x9B1] & 1)) { M.mic_next = 0; return; }
  if (!M.mic_next) M.mic_next = M.cpu.cycles + CLK / MIC_RATE;
  while (M.cpu.cycles >= M.mic_next) {
    M.mic_val = (uint16_t)mic_input();
    M.mic_flag = 1;
    M.mic_next += CLK / MIC_RATE;
  }
}

static void irq_update(void)
{
  int tb01 = ((S.tbctl[0] & 0xC000) == 0xC000) || ((S.tbctl[1] & 0xC000) == 0xC000);
  int tb2 = (S.tbctl[2] & 0xC000) == 0xC000, tm = 0, n;
  if (S.cts_done && M.cpu.cycles >= S.cts_done) { S.cts_done = 0; S.cts_flag = 1; }
  for (n = 0; n < 8; n++)
    if ((S.tctl[n] & 0xC000) == 0xC000) tm = 1;
  unsp_set_irq(&M.cpu, UNSP_IRQ1_LINE, M.mic_flag);
  unsp_set_irq(&M.cpu, UNSP_IRQ4_LINE, tm || S.spu.beat_irq);
  unsp_set_irq(&M.cpu, UNSP_IRQ5_LINE, (S.vstat & S.io[0x062]) != 0);
  unsp_set_irq(&M.cpu, UNSP_IRQ6_LINE, tb2 || S.cts_flag);
  unsp_set_irq(&M.cpu, UNSP_IRQ7_LINE, tb01 || (S.rtc[0x40] & S.rtc[0x50]));
}

/* ------------------------------------------------------------------------- */
/* system DMA (2 channels at 0x7A80 / 0x7A88, status 0x7ABF)                   */

/* DMA uses 28-bit addresses: beyond the CPU's 4M words it sees the flash linearly */
static uint16_t dma_rd(uint32_t a) { return a >= 0x400000 ? flashw(a - 0x9000) : rd(0, a); }

static void dma_go(int ch)
{
  uint16_t mode = S.dmap[ch][0];
  uint32_t src = S.dmap[ch][1] | ((uint32_t)S.dmap[ch][4] << 16), dst = S.dmap[ch][2] | ((uint32_t)S.dmap[ch][5] << 16);
  uint32_t len = (S.dmap[ch][3] | ((uint32_t)S.dmap[ch][6] << 16)) & 0x0fffffff, i;
  int sd = 0, dd = 0, k;
  if ((mode & 0xa0) == 0) sd = 1; else if ((mode & 0xa0) == 0x20) sd = -1;
  if ((mode & 0x50) == 0) dd = 1; else if ((mode & 0x50) == 0x10) dd = -1;
  src &= 0x0fffffff;
  for (i = 0; i < len; i++) {
    uint16_t v;
    if (mode & 0x1000) { v = (uint16_t)((dma_rd(src) & 0xff) | (dma_rd(src) << 8)); i++; }
    else v = dma_rd(src);
    src += (uint32_t)sd;
    if (mode & 0x2000) { wr(0, dst, v & 0xff); dst += (uint32_t)dd; wr(0, dst, v >> 8); }
    else wr(0, dst, v);
    dst += (uint32_t)dd;
  }
  S.dmap[ch][0] &= 0xf7;
  for (k = 1; k < 7; k++) S.dmap[ch][k] = 0;
  S.dlat[ch] = 0;
  S.dstat |= (uint16_t)(1u << ch);
}

/* ------------------------------------------------------------------------- */
/* SPI flash controller (0x7B40-0x7B4B) and the flash behind it                */

static uint8_t flash_out(void)
{
  switch (S.fcmd) {
  case 0x03: case 0x0B: { uint8_t v = S.faddr < M.flen ? M.flash[S.faddr] : 0xff; S.faddr++; return v; }
  case 0x9F: { static const uint8_t id[3] = { 0xC2, 0x20, 0x18 }; return id[(S.faddr++) % 3]; }
  case 0x05: return (uint8_t)((S.fstat & ~3) | (S.fwel ? 2 : 0));
  case 0x15: return S.fcr;
  default: return 0xff;
  }
}

static void spifc_cmd(uint16_t v)
{
  uint16_t para = S.io[0xB42];
  int rxbc = S.io[0xB48] & 0x1ff, i;
  S.fcmd = (uint8_t)v;
  S.nfifo = 0;
  S.ftx = 0;
  S.faddr = (para & 0x1000) ? 0 : ((((uint32_t)S.io[0xB44] << 16) | S.io[0xB43]) & 0xffffff);
  if (S.fcmd == 0x06) S.fwel = 1;
  if (S.fcmd == 0x04) S.fwel = 0;
  if ((S.fcmd == 0x20 || S.fcmd == 0xD8 || S.fcmd == 0x52) && S.fwel) {
    uint32_t sz = S.fcmd == 0x20 ? 4096 : S.fcmd == 0x52 ? 32768 : 65536, b = S.faddr & ~(sz - 1), k;
    for (k = b; k < b + sz && k + SECT <= M.flen; k += SECT) {
      memset(M.flash + k, 0xff, SECT);
      flash_touch(k);
    }
    S.fwel = 0;
  }
  for (i = 0; i < rxbc && S.nfifo < 64; i++) S.fifo[S.nfifo++] = flash_out();
}

static void spifc_tx(uint16_t v)
{
  if (S.fcmd == 0x01) {
    if (S.ftx == 0) S.fstat = v & 0xfc;
    else if (S.ftx == 1) S.fcr = (uint8_t)v;
    S.ftx++;
    S.fwel = 0;
    return;
  }
  if (S.fcmd == 0x02 && S.fwel) {
    if (S.faddr < M.flen) {
      M.flash[S.faddr] &= (uint8_t)v;
      flash_touch(S.faddr);
    }
    S.faddr = (S.faddr & ~0xffu) | ((S.faddr + 1) & 0xff);
  }
}

static uint8_t fifo_pop(void)
{
  uint8_t r = S.fifo[0];
  if (S.nfifo > 0) {
    memmove(S.fifo, S.fifo + 1, 63);
    S.nfifo--;
  }
  return r;
}

/* ------------------------------------------------------------------------- */
/* memory                                                                     */

static uint16_t io_read_(uint32_t a);
static uint16_t io_read(uint32_t a)
{
  uint16_t v = io_read_(a);
#ifdef SM_DEBUG
  if (getenv("SMIO")) fprintf(stderr, "R %04X -> %04X pc=%06X\n", a, v, (unsigned)unsp_pc(&M.cpu));
#endif
  return v;
}

static uint16_t io_read_(uint32_t a)
{
  if (a >= 0x7B80 && a < 0x7BC0) return spu_ctrl_r(&S.spu, a - 0x7B80);
  if (a >= 0x7C00 && a < 0x7D00) return spu_ch_r(&S.spu, a - 0x7C00);
  if (a >= 0x7E00 && a < 0x7F00) return spu_ph_r(&S.spu, a - 0x7E00);
  uint16_t v = S.io[a - 0x7000];
  int n;
  switch (a) {
  case 0x79A1: return (v & 0x40) ? v | 0x8080 : v;          /* ADC ready */
  case 0x79A2: return 0x6000;                               /* battery: ~4.5 V on the firmware's scale (3.2 V is empty) */
  case 0x780F: return 2;                                    /* power state */
  case 0x7819: return v & ~2;                               /* cache ready */
  case 0x7B40: return (uint16_t)(v | 0x8000 | (S.nfifo == 0 ? 0x4000 : 0) | 1);
  case 0x7B46: return S.rxlatch;
  case 0x79F4: return 1;
  case 0x79F5: return S.rtc_rd;
  case 0x7063: return S.vstat;
  case 0x7072: return 0;
  case 0x707C: return 0x8000;
  case 0x7AC5: return S.cts_flag;
  case 0x7AC9: {
    /* channels 8-11 sense the lower right, upper right, upper left and lower
       left pads (S.touch: bit0 upper left, 1 upper right, 2 lower right,
       3 lower left) */
    static const int pad[4] = { 2, 1, 0, 3 };
    int ch = (S.io[0xAC1] & 0xf) - 8;
    return (uint16_t)(CTS_BASE + ((ch >= 0 && ch < 4 && (S.touch >> pad[ch] & 1)) ? CTS_TOUCH : 0));
  }
  case 0x7880: return v & ~1u;                              /* port A0 held low: the firmware counts pulses here */
  case 0x7868:                                              /* home button, active low */
  case 0x786E: return S.home ? (v & ~4) : (v | 4);
  case 0x7870: return (M.cpu.cycles - S.spi0_t > 2000) ? (v | 0x1000) : (v & ~0x1000);
  case 0x79B4: return M.mic_val;
  case 0x79B3: return (uint16_t)(v | (M.mic_flag ? 0x8000 : 0));
  case 0x78A1: {
    uint16_t r = M.mic_flag ? 1 : 0;
    for (n = 0; n < 3; n++) if (S.tbctl[n] & 0x8000) r |= (uint16_t)(0x100 << n);
    if (S.cts_flag) r |= 0x80;
    if (S.rtc[0x40] & S.rtc[0x50]) r |= 2;
    return r;
  }
  case 0x78A2: {
    uint16_t r = 0;
    timers_run();
    for (n = 0; n < 8; n++) if (S.tctl[n] & 0x8000) r |= (uint16_t)(0x100 << n);
    return r;
  }
  case 0x7ABF: return S.dstat;
  case 0x7AF0: return (uint16_t)((v >> 8) | (v << 8));
  case 0x7AF1: return (uint16_t)(((v >> 4) & 0x0f0f) | ((v << 4) & 0xf0f0));
  case 0x7AF3: { uint16_t r = 0; int k; for (k = 0; k < 16; k++) if (v >> k & 1) r |= (uint16_t)(0x8000 >> k); return r; }
  }
  if (a >= 0x78B0 && a <= 0x78B2) return S.tbctl[a - 0x78B0];
  if (a >= 0x7A80 && a < 0x7A90) return S.dmap[(a >> 3) & 1][a & 7];
  if ((n = tfind(T_CTL, a)) >= 0) { timers_run(); return S.tctl[n]; }
  if ((n = tfind(T_PRE, a)) >= 0) return S.tpre[n];
  if ((n = tfind(T_CNT, a)) >= 0) { timers_run(); return (uint16_t)S.tcnt[n]; }
  return v;
}

static void io_write(uint32_t a, uint16_t v)
{
  int n;
#ifdef SM_DEBUG
  if (getenv("SMIO")) fprintf(stderr, "W %04X <- %04X pc=%06X\n", a, v, (unsigned)unsp_pc(&M.cpu));
#endif
  uint16_t old = S.io[a - 0x7000];
  S.io[a - 0x7000] = v;
  if (a >= 0x7B80 && a < 0x7BC0) { spu_ctrl_w(&S.spu, a - 0x7B80, v); return; }
  if (a >= 0x7C00 && a < 0x7D00) { spu_ch_w(&S.spu, a - 0x7C00, v); return; }
  if (a >= 0x7E00 && a < 0x7F00) { spu_ph_w(&S.spu, a - 0x7E00, v); return; }
  switch (a) {
  case 0x7803:
      if ((old & 0x8000) && !(v & 0x8000)) { S.off = 1; M.cpu.m_icount = -1; }
    return;
  case 0x7050: if (v & 1) S.tft_kick = 1; return; /* LCD transfer started */
  case 0x78A0: S.io[0x8A0] = (uint16_t)(old & ~v); return; /* INT status: write 1 to clear */
  case 0x79B3: if (v & 0x8000) M.mic_flag = 0; S.io[0x9B3] = (uint16_t)(v & 0x7fff); return;
  case 0x78AB: S.io[0x8AB] = (uint16_t)(old & ~v); return; /* key-change wake flags */
  case 0x7810: S.bank = v; return;
  case 0x7B41: spifc_cmd(v); return;
  case 0x7B45: spifc_tx(v); return;
  case 0x7B46: { uint16_t w = fifo_pop(); w |= (uint16_t)(fifo_pop() << 8); S.rxlatch = w; return; }
  case 0x780C: S.halted = 1; M.cpu.m_icount = -1; return; /* WAIT: sleep until an interrupt */
  case 0x7063: S.vstat &= (uint16_t)~v; return;
  case 0x7AC5: S.cts_flag = 0; return;
  case 0x7AC0: if ((v & 0x8000) && (v & 1)) S.cts_done = M.cpu.cycles + 2000; return;
  case 0x7ABF: S.dstat &= (uint16_t)~v; return;
  case 0x79F3:
    if (v & 1) rtc_w((uint8_t)S.io[0x9F1], (uint8_t)S.io[0x9F2]);
    if (v & 2) S.rtc_rd = rtc_r((uint8_t)S.io[0x9F1]);
    return;
  case 0x7072: {
    int dst = S.io[0x071] & 0x3ff, sz = v & 0x3ff, k;
    for (k = 0; k <= sz; k++) {
      uint16_t d = rd(0, S.io[0x070] + (uint32_t)k);
      if (dst + k < 0x400) wr(0, 0x7400 + (uint32_t)(dst + k), d);
    }
    S.io[0x072] = 0;
    if (S.io[0x062] & 4) S.vstat |= 4;
    return;
  }
  }
  if (a >= 0x7940 && a < 0x7950) S.spi0_t = M.cpu.cycles;
  if (a >= 0x78B0 && a <= 0x78B2) {
    n = (int)(a - 0x78B0);
    if (v & 0x8000) S.tbctl[n] = v & 0x7fff;
    else S.tbctl[n] = (uint16_t)((S.tbctl[n] & 0x8000) | v);
    if (v & 0x2000) { uint64_t p = tb_period(n); S.tbnext[n] = p ? M.cpu.cycles + p : 0; }
    return;
  }
  if (a >= 0x7A80 && a < 0x7A90) {
    int ch = (a >> 3) & 1, o = a & 7;
    S.dmap[ch][o] = v;
    if (o == 3) { S.dlat[ch] = 1; if (S.dmap[ch][0] & 1) dma_go(ch); }
    if (o == 0 && (v & 1) && S.dlat[ch]) dma_go(ch);
    return;
  }
  if ((n = tfind(T_CTL, a)) >= 0) {
    uint16_t o;
    timers_run();
    o = S.tctl[n];
    if (v & 0x8000) o &= 0x7fff;
    if ((v & 0x2000) && !(o & 0x2000)) { S.tcnt[n] = S.tpre[n]; S.tacc[n] = 0; }
    S.tctl[n] = (uint16_t)((o & 0x8000) | (v & 0x7fff));
    return;
  }
  if ((n = tfind(T_PRE, a)) >= 0) S.tpre[n] = v;
}

static uint16_t rd(void *u, uint32_t a)
{
  (void)u;
  a &= 0x3fffff;
  if (a < RAMW) return S.ram[a];
  if (a >= 0x7300 && a < 0x7400) return S.pal[((a - 0x7300) | ((S.io[0x03A] & 0xc) << 6)) & 0x3ff];
  if (a >= 0x7400 && a < 0x7800) return S.io[0x07E] == 1 ? S.spr[(a - 0x7400 + 0x400) & 0x7ff] : S.spr[a - 0x7400];
  if (a >= 0x7000 && a < 0x8000) return io_read(a);
  if (a < 0x9000) return 0; /* internal ROM: not needed */
  if (a < 0x200000) return flashw(a - 0x9000);
  return flashw(a - 0x200000 + 0x1f7000 + (S.bank & 0x3f) * 0x200000u);
}

static void wr(void *u, uint32_t a, uint16_t v)
{
  (void)u;
  a &= 0x3fffff;
  if (a < RAMW) { S.ram[a] = v; return; }
  if (a >= 0x7300 && a < 0x7400) { S.pal[((a - 0x7300) | ((S.io[0x03A] & 0xc) << 6)) & 0x3ff] = v; return; }
  if (a >= 0x7400 && a < 0x7800) {
    if (S.io[0x07E] == 1) S.spr[(a - 0x7400 + 0x400) & 0x7ff] = v;
    else if (S.io[0x07E] == 0) S.spr[a - 0x7400] = v;
    return;
  }
  if (a >= 0x7000 && a < 0x8000) io_write(a, v);
}

/* the PPU reads graphics from the flash linearly */
static uint16_t ppu_rd(void *u, uint32_t a)
{
  if (a < 0x9000) return rd(u, a);
  return flashw(a - 0x9000);
}

/* ------------------------------------------------------------------------- */

/* Where the flash image starts: at 0, or after the 1 KB block that some
 * dumps (the "SmacardVer" one) carry in front of it. */
static size_t image_start(const uint8_t *d, size_t len)
{
  if (len >= 0x400000 && !memcmp(d, "GP-SPIF-HEADER--", 16)) return 0;
  if (len >= 0x400400 && !memcmp(d + 0x400, "GP-SPIF-HEADER--", 16)) return 0x400;
  return (size_t)-1;
}

/* The GPL951 vector table.  Some firmware (the English one) keeps a copy at
 * 0xFFF5 in the flash; others (the Japanese Mint / Niziu ones) have code
 * there, and use the same fixed entry points, with the reset address in the
 * SPI flash header. */
static uint16_t vector(void *u, unsigned n)
{
  static const uint16_t fixed[11] = { 0x9049, 0x904A, 0, 0x905F, 0x9060, 0x906F, 0x907C, 0x9095, 0x90DA, 0x9110, 0x9151 };
  (void)u;
  if (n < 5 || n > 15) return 0;
  if (n == 7) return (uint16_t)(M.flash[0x7C] | M.flash[0x7D] << 8);
  return fixed[n - 5];
}

/* The boot loader sums the bytes 0x80-0xDFFF and compares the sum with the
 * header; a dump that fails this won't boot on the toy either. */
int sm_boot_ok(void)
{
  uint32_t sum = 0, hdr, i;
  if (!M.flash) return 0;
  for (i = 0x80; i < 0xE000; i++) sum += M.flash[i];
  hdr = (uint32_t)M.flash[0x20] | (uint32_t)M.flash[0x21] << 8 | (uint32_t)M.flash[0x22] << 16 | (uint32_t)M.flash[0x23] << 24;
  return sum == hdr;
}

int sm_probe(const uint8_t *d, size_t len)
{
  return len <= (16u << 20) && image_start(d, len) != (size_t)-1;
}

void sm_reset(void)
{
  uint8_t dirty[NSECT / 8], rtcsave[256];
  int64_t off = S.rtc_off;
  uint32_t init = S.rtc_init;
  uint64_t cyc = M.cpu.cycles;
  uint32_t touch = S.touch, home = S.home;
  memcpy(dirty, S.dirty, sizeof(dirty));
  memcpy(rtcsave, S.rtc, sizeof(rtcsave));
  memset(&S, 0, sizeof(S));
  memcpy(S.dirty, dirty, sizeof(dirty));
  memcpy(S.rtc, rtcsave, sizeof(rtcsave));
  S.rtc_off = off;
  S.rtc_init = init;
  memset(&M.cpu, 0, sizeof(M.cpu));
  M.cpu.rd = rd;
  M.cpu.wr = wr;
  M.cpu.numregs = 16;
  M.cpu.iso = 20;
  M.cpu.vectorbase = 0xfff0;
  M.cpu.vec = vector;
  unsp_reset(&M.cpu);
  M.cpu.cycles = cyc;
  S.tlast = cyc;
  S.touch = touch;
  S.home = home;
  S.next_vb = cyc + VB_CYC;
  spu_reset(&S.spu);
  S.spu_n = cyc * 3 / 2048;
  memset(&M.ppu, 0, sizeof(M.ppu));
  memset(M.fb, 0, sizeof(M.fb));
}

static void power_on(void)
{
  uint64_t vb = S.next_vb;
  sm_reset();
  S.next_vb = vb;
  M.wall_cyc = M.wall_cyc; /* the clocks keep running */
}

int sm_init(const uint8_t *data, size_t len)
{
  size_t start = image_start(data, len);
  sm_deinit();
  if (start == (size_t)-1) return 0;
  M.flash = (uint8_t *)malloc(len);
  M.rom = (uint8_t *)malloc(len);
  if (!M.flash || !M.rom) { sm_deinit(); return 0; }
  memset(M.flash, 0xFF, len); /* the shifted image leaves its last 1 KB blank */
  memcpy(M.flash, data + start, len - start);
  memcpy(M.rom, M.flash, len);
  M.flen = len;
  memset(&S, 0, sizeof(S));
  M.cpu.cycles = 0;
  M.wall_cyc = 0;
  sm_reset();
  return 1;
}

void sm_deinit(void)
{
  free(M.flash);
  free(M.rom);
  M.flash = M.rom = NULL;
  if (sm_cur == 0) {
    /* the main console going away takes the partner with it */
    sm_cur = 1;
    free(M.flash);
    free(M.rom);
    M.flash = M.rom = NULL;
    sm_cur = 0;
    sm_linked = 0;
  }
}

void sm_select(int which) { sm_cur = which ? 1 : 0; }

int sm_partner_init(const uint8_t *data, size_t len)
{
  int ok;
  sm_cur = 1;
  free(M.flash);
  free(M.rom);
  memset(&sm_[1], 0, sizeof(sm_[1]));
  {
    size_t start = image_start(data, len);
    ok = start != (size_t)-1;
    if (ok) {
      M.flash = (uint8_t *)malloc(len);
      M.rom = (uint8_t *)malloc(len);
      ok = M.flash && M.rom;
    }
    if (ok) {
      memset(M.flash, 0xFF, len);
      memcpy(M.flash, data + start, len - start);
      memcpy(M.rom, M.flash, len);
      M.flen = len;
      M.wall_base = sm_[0].wall_base;
      sm_reset();
    }
  }
  sm_cur = 0;
  return ok;
}

void sm_link_start(void)
{
  sm_linked = sm_[0].flash && sm_[1].flash;
  sm_[0].mic_n = sm_[1].mic_n = 0;
  sm_[0].spk_n = sm_[1].spk_n = 0;
}

void sm_link_stop(void) { sm_linked = 0; }
int sm_is_linked(void) { return sm_linked; }

void sm_set_input(unsigned touch, int home)
{
  /* the pads sit on the CTS channels as UL=0, UR=1, LR=2, LL=3 */
  S.touch = (touch & 3) | ((touch & 4) << 1) | ((touch & 8) >> 1);
  if (home && !S.home && (S.io[0x86F] & 4))
    S.io[0x8AB] |= 0x400; /* port B bit 2 changed: wakes the toy from its sleep loop */
  S.home = home ? 1 : 0;
}


static void vblank(void)
{
  int x, y;
  S.vstat |= 1;
  /* the LCD keeps its own picture: it only changes when the PPU is on and a
     transfer to the panel was started this frame */
  if (!(S.io[0x07F] & 1) || !(S.tft_kick || (S.io[0x050] & 1)))
    return;
  S.tft_kick = 0;
  M.ppu.rd = ppu_rd;
  M.ppu.io = S.io;
  memcpy(M.ppu.pal, S.pal, sizeof(S.pal));
  memcpy(M.ppu.spr, S.spr, sizeof(S.spr));
  ppu_render(&M.ppu, M.line, 320, SM_LCD_H);
  for (y = 0; y < SM_LCD_H; y++)
    for (x = 0; x < SM_LCD_W; x++) {
      uint32_t c = M.line[y * 320 + 96 + x];
      M.fb[y * SM_LCD_W + x] = (uint16_t)(((c >> 8) & 0xf800) | ((c >> 5) & 0x07e0) | ((c >> 3) & 0x1f));
    }
}

static void power_on(void);

static uint16_t spu_rd(uint32_t a) { return a < 0x9000 ? rd(0, a) : flashw(a - 0x9000); }
static uint64_t spu_next(void) { return (S.spu_n + 1) * 2048 / 3; }
static void spu_run(void)
{
  while (M.cpu.cycles >= spu_next()) {
    int16_t v = spu_tick(&S.spu, spu_rd);
    S.spu_n++;
#ifdef SM_DEBUG
    {
      static FILE *f;
      static int tried;
      if (!tried) { tried = 1; if (getenv("SM_SPKRAW")) f = fopen(getenv("SM_SPKRAW"), "wb"); }
      if (f) fwrite(&v, 2, 1, f);
    }
#endif
    /* 70312.5 Hz -> 8 kHz for the partner's microphone */
    M.spk_acc += v;
    M.spk_cnt++;
    M.spk_frac += 8000u * 2u;
    if (M.spk_frac >= 140625u) {
      M.spk_frac -= 140625u;
      M.spk[M.spk_n & 4095] = (int16_t)(M.spk_acc / M.spk_cnt);
      M.spk_n++;
      M.spk_acc = M.spk_cnt = 0;
    }
    if (((M.snd_w + 1) & 8191) != M.snd_r) {
      M.snd[M.snd_w] = v;
      M.snd_w = (M.snd_w + 1) & 8191;
    }
  }
}

void sm_run_frame(void)
{
  uint64_t end = S.next_vb;
  if (S.off) {
    /* asleep: screen dark, CPU stopped until something wakes it */
    M.cpu.cycles = end;
    S.next_vb += VB_CYC;
    if (M.cpu.cycles >= rtc_next()) rtc_run();
    memset(M.fb, 0, sizeof(M.fb));
    if (S.home || S.touch || (S.rtc[0x40] & S.rtc[0x50] & 6))
      power_on();
    return;
  }
  while (M.cpu.cycles < end) {
    spu_run();
    timers_run();
    tb_run();
    mic_run();
    if (M.cpu.cycles >= rtc_next()) rtc_run();
    irq_update();
    if (S.halted) {
      uint64_t t;
      if (M.cpu.m_sirq) { S.halted = 0; continue; }
      t = timer_next();
      if (S.tbnext[0] && (S.tbctl[0] & 0x6000) == 0x6000 && S.tbnext[0] < t) t = S.tbnext[0];
      if (S.tbnext[1] && (S.tbctl[1] & 0x6000) == 0x6000 && S.tbnext[1] < t) t = S.tbnext[1];
      if (S.tbnext[2] && (S.tbctl[2] & 0x6000) == 0x6000 && S.tbnext[2] < t) t = S.tbnext[2];
      if (S.cts_done && S.cts_done < t) t = S.cts_done;
      if (M.mic_next && M.mic_next < t) t = M.mic_next;
      if (rtc_next() < t) t = rtc_next();
      if (spu_next() < t) t = spu_next();
      if (t > end) t = end;
      if (t <= M.cpu.cycles) t = M.cpu.cycles + 64;
      M.cpu.cycles = t;
      continue;
    }
    unsp_run(&M.cpu, 256);
  }
  S.next_vb += VB_CYC;
  vblank();
#ifdef SM_DEBUG
  if (getenv("SMLINK")) {
    static uint32_t fr[2];
    if (++fr[sm_cur] % 60 == 0) {
      int32_t e = 0; uint32_t k;
      for (k = 0; k < 400; k++) { int v = M.spk[(M.spk_n - 1 - k) & 4095]; e += v < 0 ? -v : v; }
      fprintf(stderr, "SM%d f=%u spk_n=%u mic_n=%u spk=%d mic_on=%d val=%04X off=%d\n", sm_cur, fr[sm_cur], M.spk_n, M.mic_n, e / 400, S.io[0x9B1] & 1, M.mic_val, S.off);
    }
  }
#endif
}

/* what the microphone hears: the partner's speaker when linked (later),
   otherwise silence; a debug build can play a raw 8 kHz s16 file into it */
static int16_t mic_input(void)
{
#ifdef SM_DEBUG
  static FILE *f;
  static int tried;
  int16_t v;
  if (!tried) { tried = 1; if (getenv("SM_MICRAW")) f = fopen(getenv("SM_MICRAW"), "rb"); }
  if (f && fread(&v, 2, 1, f) == 1) return v;
  if (getenv("SM_MICNOISE")) return (int16_t)((rand() & 0x3ff) - 0x200 + atoi(getenv("SM_MICNOISE")));
#endif
  if (sm_linked) {
    /* the partner's speaker, a frame behind so it has always been produced */
    sm_machine_t *o = &sm_[sm_cur ^ 1];
    uint32_t want = M.mic_n++;
    int32_t v;
    if (want + 200 > o->spk_n || want + 4000 < o->spk_n) {
      M.mic_n = o->spk_n > 200 ? o->spk_n - 200 : 0; /* resync */
      want = M.mic_n++;
    }
    if (want >= o->spk_n) return 0;
    v = o->spk[want & 4095] * 4; /* held against the other's speaker */
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
  }
  return 0;
}

const uint16_t *sm_frame(void) { return M.fb; }

void sm_audio(int16_t *out, int n, int rate)
{
  /* 70312.5 Hz -> rate: average the SPU samples that fall in each output one */
  uint32_t step = (uint32_t)(70312.5 * 65536.0 / rate);
  int i;
  for (i = 0; i < n; i++) {
    int32_t acc = 0, cnt = 0;
    M.snd_pos += step;
    while (M.snd_pos >= 65536) {
      M.snd_pos -= 65536;
      if (M.snd_r != M.snd_w) {
        acc += M.snd[M.snd_r];
        M.snd_r = (M.snd_r + 1) & 8191;
      }
      cnt++;
    }
    out[i] = cnt ? (int16_t)(acc / cnt) : 0;
  }
  /* don't let the buffer drift behind */
  while (((M.snd_w - M.snd_r) & 8191) > 4096) M.snd_r = (M.snd_r + 1) & 8191;
}

/* ------------------------------------------------------------------------- */
/* saves: "SMSAVE01", u32 count, i64 rtc offset, RTC registers (256 bytes),   */
/* then count x (u32 sector [bit31: all 0xFF], 4096 bytes unless blank)       */

static int sect_blank(uint32_t i)
{
  const uint8_t *p = M.flash + (size_t)i * SECT;
  uint32_t k;
  for (k = 0; k < SECT; k++)
    if (p[k] != 0xFF) return 0;
  return 1;
}

static int sect_used(uint32_t i) { return (S.dirty[i / 8] >> (i % 8) & 1) && (size_t)(i + 1) * SECT <= M.flen; }

size_t sm_save_size(void)
{
  uint32_t i;
  size_t n = 20 + 256;
  for (i = 0; i < NSECT; i++)
    if (sect_used(i)) n += 4 + (sect_blank(i) ? 0 : SECT);
  return n;
}

void sm_save(uint8_t *o)
{
  uint32_t i, n = 0;
  for (i = 0; i < NSECT; i++)
    if (sect_used(i)) n++;
  memcpy(o, "SMSAVE01", 8);
  memcpy(o + 8, &n, 4);
  memcpy(o + 12, &S.rtc_off, 8);
  memcpy(o + 20, S.rtc, 256);
  o[20 + 0x40] = 0;
  o += 20 + 256;
  for (i = 0; i < NSECT; i++) {
    if (!sect_used(i)) continue;
    if (sect_blank(i)) { uint32_t t = i | 0x80000000u; memcpy(o, &t, 4); o += 4; continue; }
    memcpy(o, &i, 4);
    memcpy(o + 4, M.flash + (size_t)i * SECT, SECT);
    o += 4 + SECT;
  }
  M.save_dirty = 0;
}

int sm_load_save(const uint8_t *in, size_t len)
{
  const uint8_t *end = in + len;
  uint32_t n, i;
  if (len < 20 + 256 || memcmp(in, "SMSAVE01", 8)) return 0;
  memcpy(&n, in + 8, 4);
  memcpy(&S.rtc_off, in + 12, 8);
  memcpy(S.rtc, in + 20, 256);
  S.rtc_init = 1;
  in += 20 + 256;
  for (i = 0; i < n; i++) {
    uint32_t sec, blank;
    if (in + 4 > end) return 0;
    memcpy(&sec, in, 4);
    in += 4;
    blank = sec & 0x80000000u;
    sec &= 0x7fffffffu;
    if (!blank && in + SECT > end) return 0;
    if ((size_t)(sec + 1) * SECT <= M.flen) {
      if (blank) memset(M.flash + (size_t)sec * SECT, 0xff, SECT);
      else memcpy(M.flash + (size_t)sec * SECT, in, SECT);
      S.dirty[sec / 8] |= (uint8_t)(1u << (sec % 8));
    }
    if (!blank) in += SECT;
  }
  M.save_dirty = 0;
  return 1;
}

int sm_save_dirty(void) { return M.save_dirty; }

/* ------------------------------------------------------------------------- */
/* save states: state, CPU registers, and the flash sectors written so far    */

#define STATE_FLASH (512u * 1024u) /* room for the game's own save area */

size_t sm_state_size(void) { return sizeof(sm_state_t) + sizeof(unsp_t) + 4 + STATE_FLASH; }

void sm_state_save(uint8_t *o)
{
  uint32_t i, used = 0;
  memset(o, 0, sm_state_size());
  memcpy(o, &S, sizeof(S)); o += sizeof(S);
  memcpy(o, &M.cpu, sizeof(M.cpu)); o += sizeof(M.cpu);
  /* the written sectors, in order, as many as fit */
  {
    uint8_t *cnt = o;
    o += 4;
    for (i = 0; i < NSECT && (used + 1) * SECT <= STATE_FLASH; i++) {
      if (!sect_used(i)) continue;
      memcpy(o + (size_t)used * SECT, M.flash + (size_t)i * SECT, SECT);
      used++;
    }
    memcpy(cnt, &used, 4);
  }
}

int sm_state_load(const uint8_t *in, size_t len)
{
  unsp_t c;
  uint32_t used, i, k = 0;
  if (len < sm_state_size()) return 0;
  memcpy(&S, in, sizeof(S)); in += sizeof(S);
  memcpy(&c, in, sizeof(c)); in += sizeof(c);
  memcpy(&used, in, 4); in += 4;
  c.rd = rd; c.wr = wr; c.vec = vector; c.trace = NULL; c.user = NULL; c.irq_vector = NULL;
  M.cpu = c;
  memcpy(M.flash, M.rom, M.flen);
  for (i = 0; i < NSECT && k < used; i++) {
    if (!sect_used(i)) continue;
    memcpy(M.flash + (size_t)i * SECT, in + (size_t)k * SECT, SECT);
    k++;
  }
  M.wall_cyc = M.cpu.cycles;
  M.save_dirty = 1;
  return 1;
}

/* test hook: a RAM word */
uint16_t sm_test_peek(uint32_t a) { return a < RAMW ? S.ram[a] : 0; }
