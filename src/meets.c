/* Tamagotchi Meets / On (GeneralPlus ARM926 SoC) board model, written for this
 * core (GPLv3).
 *
 * Everything here was worked out by tracing the firmware; nothing comes from
 * GeneralPlus documentation.  The model covers what the Meets/On firmware
 * touches:
 *   - 16 MB SDRAM at 0x20000000 holding the whole 8 MB SPI flash image (the
 *     boot ROM copies it there), 256 KB SRAM at 0xF8000000
 *   - interrupt controller (D0100000), six timers (C0020000), clock/power
 *     status bits, PMU bus (C0090000)
 *   - SPI flash controller (C0150000): status, ID, read, write enable, page
 *     program, sector/block erase.  Writes land both in the flash copy and in
 *     the SDRAM mirror, which is where the game reads its save back from.
 *   - A/D converter (C00C0000): the battery reading the game checks at boot
 *   - TFT controller (D0500000): 60 Hz frame interrupt, frame buffer address
 *     register, RGB565 128x128
 *   - buttons on GPIO port 1 (C0000020 bits 5-7, active high)
 */
#include "meets.h"
#include "arm9.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define SDRAM_BASE 0x20000000u
#define SDRAM_SIZE (16u << 20)
#define SRAM_BASE 0xF8000000u
#define SRAM_SIZE 0x40000u
#define SECT 4096u
#define NSECT (16u << 20) / SECT
#define IOH 4096
#define VB_CYCLES (MT_CLK / 60)
#define BATTERY 0x7000u

typedef struct {
  /* --- everything below is saved in states --- */
  uint32_t io_a[IOH], io_v[IOH];
  uint32_t irq_pend;
  uint32_t ppu_stat;
  uint64_t next_vb;
  uint64_t tlast;
  uint64_t tacc[6];
  uint32_t adc_cnt;
  uint8_t pmu[256];
  uint8_t spi_cs, spi_cmd, spi_rx;
  uint32_t spi_n, spi_addr;
  uint32_t keys;
  uint8_t dirty[NSECT / 8];
  uint32_t idle_pc;
  int64_t rtc_off; /* seconds added to the host's local time of day */
  uint32_t rtc_stat; /* C0040054 interrupt flags */
  uint64_t rtc_half; /* half seconds counted since wall_cyc */
  int64_t pmu_off;   /* PMU clock = host seconds + pmu_off */
  uint32_t off;      /* powered down, waiting for a key or the alarm */
  uint32_t pmu_init;
} mt_state_t;

#define UQ 256
typedef struct { uint64_t due; uint8_t b; } uq_t;

typedef struct {
  mt_state_t s;
  arm9_t cpu;
  uint8_t *sdram, *sram, *flash, *rom;
  size_t flen;
  uint8_t **page;
  uint16_t fb[MT_LCD_W * MT_LCD_H];
  /* buzzer: tone changes during the current frame */
  uint64_t ev_t[512];
  uint32_t ev_f[512];
  int nev;
  uint32_t ev_start_f;
  uint64_t frame_start;
  int64_t wall_base;
  uint64_t wall_cyc;
  uint32_t cur_f;
  double phase;
  int save_dirty;
  /* infrared UART (C0060000); link state, not saved in states */
  uint8_t rx[64];
  int rx_n, rx_r;
  uq_t q[UQ];       /* bytes on their way from the partner, by link time */
  int q_n, q_r;
  uint64_t tx_free; /* link time when the transmitter is idle again */
  uint64_t link_base;
} mt_t;

static mt_t mt_[2];
static int mt_cur, mt_linked;
#define M (mt_[mt_cur])
#define S M.s

/* ------------------------------------------------------------------------- */
/* register store                                                            */

static int io_slot(uint32_t a)
{
  uint32_t h = (a * 2654435761u) >> 20;
  while (S.io_a[h] && S.io_a[h] != a)
    h = (h + 1) & (IOH - 1);
  return (int)h;
}
static uint32_t io_get(uint32_t a)
{
  int h = io_slot(a);
  return S.io_a[h] == a ? S.io_v[h] : 0;
}
static void io_set(uint32_t a, uint32_t v)
{
  int h = io_slot(a);
  S.io_a[h] = a;
  S.io_v[h] = v;
}

/* ------------------------------------------------------------------------- */
/* timers: C0020000 + 32n, ctl bit13 run, bit14 irq enable, bit15 pending,    */
/* bit0 = slow clock (cpu/256) else cpu/4; +8 reload, counts up to 0x10000.  */

static uint64_t timer_period(int n)
{
  uint32_t ctl = io_get(0xC0020000 + 32 * n);
  uint32_t per = 0x10000 - (io_get(0xC0020008 + 32 * n) & 0xFFFF);
  if (!per) per = 0x10000;
  return (uint64_t)per * ((ctl & 1) ? 256 : 4);
}

static void timers_run(void)
{
  uint64_t now = M.cpu.cycles, d = now - S.tlast;
  int n;
  S.tlast = now;
  if (!d) return;
  for (n = 0; n < 6; n++) {
    uint32_t b = 0xC0020000 + 32 * n, ctl = io_get(b);
    uint64_t per;
    if (!(ctl & 0x2000)) continue;
    per = timer_period(n);
    S.tacc[n] += d;
    if (S.tacc[n] >= per) {
      S.tacc[n] %= per;
      io_set(b, io_get(b) | 0x8000);
    }
  }
}

static uint64_t rtc_next(void);
static uint64_t uart_next(void);
static uint64_t next_event(void)
{
  uint64_t best = S.next_vb;
  int n;
  if (rtc_next() < best) best = rtc_next();
  if (uart_next() < best) best = uart_next();
  for (n = 0; n < 6; n++) {
    uint64_t per, t;
    if (!(io_get(0xC0020000 + 32 * n) & 0x2000)) continue;
    per = timer_period(n);
    t = S.tlast + (per > S.tacc[n] ? per - S.tacc[n] : 1);
    if (t < best) best = t;
  }
  return best;
}

/* ------------------------------------------------------------------------- */
/* infrared UART (C0060000), worked out from the firmware's IR driver:      */
/*   +0 data, +4 RX error flags, +8 control (bit15 RX interrupt, bit14 TX    */
/*   interrupt, bit13 RX timeout interrupt, bits 5-6 word length), +C baud    */
/*   divisor (96 MHz / divisor: 0x341 = 115200 baud), +10 status (bit3 busy,     */
/*   bit4 RX FIFO empty, bit5 TX FIFO full, bit7 transmitter empty, bit14 TX  */
/*   FIFO below its trigger level, bit15 / bit13 RX interrupts), IRQ 14.      */
/*   Two linked consoles pass bytes to each other by link time.               */

static uint64_t link_now(void) { return M.cpu.cycles - M.link_base; }

static uint64_t uart_byte_cycles(void)
{
  uint32_t div = io_get(0xC006000C) & 0xFFFF;
  if (!div) div = 0x341;
  return (uint64_t)div * 10u * MT_CLK / 96000000u;
}

/* bytes written but not yet on the air (the one being sent not counted) */
static uint32_t uart_tx_count(void)
{
  uint64_t now = link_now(), bc = uart_byte_cycles();
  if (M.tx_free <= now) return 0;
  return (uint32_t)((M.tx_free - now + bc - 1) / bc) - 1;
}

static uint32_t uart_status(void)
{
  uint32_t v = 0, ctl = io_get(0xC0060008), n = uart_tx_count();
  if (M.tx_free <= link_now()) v |= 0x80;
  else v |= 0x08;
  if (n >= 16) v |= 0x20;
  if (n < 8) v |= 0x4000;
  if (!M.rx_n) v |= 0x10;
  else {
    if (ctl & 0x8000) v |= 0x8000;
    if (ctl & 0x2000) v |= 0x2000;
  }
  return v;
}

static uint8_t uart_read(void)
{
  uint8_t b;
  if (!M.rx_n) return 0;
  b = M.rx[M.rx_r];
  M.rx_r = (M.rx_r + 1) & 63;
  M.rx_n--;
  return b;
}

static void uart_write(uint8_t b)
{
  mt_t *o;
  uint64_t due;
  if (!mt_linked) return;
  due = link_now() > M.tx_free ? link_now() : M.tx_free;
  due += uart_byte_cycles();
  M.tx_free = due;
  o = &mt_[mt_cur ^ 1];
  if (o->q_n < UQ) {
    o->q[(o->q_r + o->q_n) % UQ].due = due;
    o->q[(o->q_r + o->q_n) % UQ].b = b;
    o->q_n++;
  }
#ifdef MT_DEBUG
  if (getenv("MTIR")) fprintf(stderr, "IR%d tx %02X t=%llu\n", mt_cur, b, (unsigned long long)due);
#endif
}

/* hand over the partner's bytes whose time has come */
static void uart_poll(void)
{
  while (M.q_n && M.q[M.q_r].due <= link_now()) {
    if (M.rx_n < 64) {
      M.rx[(M.rx_r + M.rx_n) & 63] = M.q[M.q_r].b;
      M.rx_n++;
    }
    M.q_r = (M.q_r + 1) % UQ;
    M.q_n--;
  }
}

static uint64_t uart_next(void)
{
  return M.q_n ? M.q[M.q_r].due + M.link_base : ~0ull;
}

/* ------------------------------------------------------------------------- */
/* interrupt controller: D0100030 mask (bit 32-n clear = IRQ n enabled),     */
/* D0100028 returns the lowest pending enabled IRQ number.                    */

static void irq_update(void)
{
  int n, any = 0;
  for (n = 0; n < 6; n++)
    if ((io_get(0xC0020000 + 32 * n) & 0xC000) == 0xC000) any = 1;
  S.irq_pend &= ~(1u | (1u << 7) | (1u << 14) | (1u << 26) | (1u << 28));
  if (S.rtc_stat & (io_get(0xC0040058) | 0x500)) S.irq_pend |= 1u;      /* IRQ 1 RTC */
  S.irq_pend &= ~(1u << 2);
  if (S.pmu[0x40] & S.pmu[0x50]) S.irq_pend |= 1u << 2;                /* IRQ 3 PMU */
  if (any) S.irq_pend |= 1u << 7;                                       /* IRQ 8 timers */
  if (S.adc_cnt && (io_get(0xC00C000C) & 0x4000)) S.irq_pend |= 1u << 14; /* IRQ 15 ADC fifo */
  S.irq_pend &= ~(1u << 13);
  {
    uint32_t us = uart_status(), uc = io_get(0xC0060008);
    if ((us & uc & 0xA000) || (us & uc & 0x4000))
      S.irq_pend |= 1u << 13;                                           /* IRQ 14 IR UART */
  }
  if (S.ppu_stat & io_get(0xD0500188)) S.irq_pend |= 1u << 26;           /* IRQ 27 TFT */
  if ((io_get(0xC00C0004) & 0xC000) == 0xC000) S.irq_pend |= 1u << 28;   /* IRQ 29 ADC */
}

static uint32_t irq_number(void)
{
  uint32_t mask = io_get(0xD0100030), n;
  irq_update();
  for (n = 1; n <= 32; n++)
    if ((S.irq_pend >> (n - 1) & 1) && !(mask & (1u << (32 - n))))
      return n;
  return 0;
}

/* ------------------------------------------------------------------------- */
/* SPI flash                                                                  */

static void flash_touch(uint32_t a)
{
  S.dirty[a / SECT / 8] |= 1u << (a / SECT % 8);
  M.save_dirty = 1;
}

static uint8_t spi_xfer(uint8_t in)
{
  uint8_t out = 0xFF;
  if (S.spi_n == 0) {
    S.spi_cmd = in;
    S.spi_addr = 0;
  } else switch (S.spi_cmd) {
  case 0x05: out = 0x00; break;
  case 0x9F: { static const uint8_t id[3] = { 0xC2, 0x20, 0x17 }; out = S.spi_n <= 3 ? id[S.spi_n - 1] : 0; break; }
  case 0x03: case 0x0B:
    if (S.spi_n <= 3) S.spi_addr = (S.spi_addr << 8) | in;
    else if (S.spi_cmd == 0x0B && S.spi_n == 4) {}
    else { out = S.spi_addr < M.flen ? M.flash[S.spi_addr] : 0xFF; S.spi_addr++; }
    break;
  case 0x20: case 0xD8: case 0x52:
    if (S.spi_n <= 3) {
      S.spi_addr = (S.spi_addr << 8) | in;
      if (S.spi_n == 3) {
        uint32_t sz = S.spi_cmd == 0x20 ? 4096 : (S.spi_cmd == 0x52 ? 32768 : 65536);
        uint32_t b = S.spi_addr & ~(sz - 1), k;
        for (k = b; k < b + sz && k < M.flen; k += SECT) {
          memset(M.flash + k, 0xFF, SECT);
          memset(M.sdram + k, 0xFF, SECT);
          flash_touch(k);
        }
      }
    }
    break;
  case 0x02:
    if (S.spi_n <= 3) S.spi_addr = (S.spi_addr << 8) | in;
    else {
      uint32_t a = (S.spi_addr & ~0xFFu) | ((S.spi_addr + S.spi_n - 4) & 0xFF);
      if (a < M.flen) {
        M.flash[a] &= in;
        M.sdram[a] &= in;
        flash_touch(a);
      }
    }
    break;
  default: break;
  }
  S.spi_n++;
  return out;
}

static uint8_t *ptr(uint32_t a);
/* ------------------------------------------------------------------------- */
/* real-time clock (C0040000): +0 seconds, +4 minutes, +8 hours (0-23).       */
/* It follows the host's local time; setting it in the game stores an offset. */

static uint32_t rtc_secs(void)
{
  int64_t t = M.wall_base + (int64_t)((M.cpu.cycles - M.wall_cyc) / MT_CLK) + S.rtc_off;
  t %= 86400;
  if (t < 0) t += 86400;
  return (uint32_t)t;
}

static void rtc_set_field(int f, uint32_t v)
{
  uint32_t now = rtc_secs(), h = now / 3600, m = now / 60 % 60, sec = now % 60, want;
  if (f == 0) sec = v % 60;
  else if (f == 1) m = v % 60;
  else h = v % 24;
  want = h * 3600 + m * 60 + sec;
  S.rtc_off += (int64_t)want - (int64_t)now;
}

void mt_set_wall(int64_t local_epoch)
{
  M.wall_base = local_epoch;
  M.wall_cyc = M.cpu.cycles;
  S.rtc_half = 0;
  if (!S.pmu_init) {
    /* a fresh battery: the PMU clock starts from zero and the game asks for the time */
    S.pmu_off = -local_epoch;
    S.pmu_init = 1;
  }
}

/* RTC interrupt flags: bit0 every half second, bit1 seconds, bit2 minutes,
 * bit3 hours, bit4 days.  IRQ 1. */
static uint64_t rtc_next(void) { return M.wall_cyc + (S.rtc_half + 1) * (MT_CLK / 2); }

static void rtc_run(void)
{
  while (M.cpu.cycles >= rtc_next()) {
    S.rtc_half++;
    S.rtc_stat |= 1;
    if (!(S.rtc_half & 1)) {
      uint32_t t = rtc_secs();
      S.rtc_stat |= 2;
      if (t % 60 == 0) S.rtc_stat |= 4;
#ifdef MT_DEBUG
      if (t % 60 == 0 && getenv("MTRTC")) { uint8_t *p = ptr(0xF800A694); fprintf(stderr, "minute t=%u en=%X cb:", t, io_get(0xC0040058)); for (int k = 0; k < 8; k++) fprintf(stderr, " %08X", p[4*k]|p[4*k+1]<<8|p[4*k+2]<<16|(uint32_t)p[4*k+3]<<24); fprintf(stderr, "\n"); }
#endif
      if (t % 3600 == 0) S.rtc_stat |= 8;
      if (t == 0) S.rtc_stat |= 16;
    }
  }
}

/* ------------------------------------------------------------------------- */
/* PMU (C0090000: +4 register, +8 data, +C command 2 read / 3 write).         */
/* Registers 0x10-0x15 hold a 32768 Hz clock (seconds << 15, days included), */
/* 0x20-0x25 the alarm in the same format, 0x40 flags, 0x50 interrupt enable */
/* (IRQ 3), 0x80 and up battery-backed RAM the game keeps its sleep state in. */

static int64_t host_secs(void)
{
  return M.wall_base + (int64_t)((M.cpu.cycles - M.wall_cyc) / MT_CLK);
}
static uint64_t pmu_time(void) { return (uint64_t)(host_secs() + S.pmu_off); }

static uint64_t pmu_alarm(void)
{
  return (uint64_t)(S.pmu[0x21] >> 7) | (uint64_t)S.pmu[0x22] << 1 | (uint64_t)S.pmu[0x23] << 9
       | (uint64_t)S.pmu[0x24] << 17 | (uint64_t)S.pmu[0x25] << 25;
}

static void pmu_check_alarm(void)
{
  if ((S.pmu[0x50] & 2) && pmu_alarm() && pmu_time() >= pmu_alarm())
    S.pmu[0x40] |= 2;
}

static uint8_t pmu_read(uint32_t r)
{
  if ((r >= 0x10 && r <= 0x15) || (r >= 0x30 && r <= 0x35)) {
    /* 0x10-0x15 set the clock, 0x30-0x35 read it back */
    uint64_t v = pmu_time() << 15;
    return (uint8_t)(v >> (8 * ((r & 0xF) - 0x0)));
  }
  if (r == 0) return S.pmu[0] & ~0x10u;
  return S.pmu[r];
}

static void pmu_write(uint32_t r, uint8_t v)
{
#ifdef MT_DEBUG
  if (getenv("MTPMU") && r >= 0x80) fprintf(stderr, "PMUW %02X=%02X pc=%08X lr=%08X t=%.1f\n", r, v, M.cpu.r[15], M.cpu.r[14], M.cpu.cycles / 48e6);
#endif
  if (r == 0x40) { S.pmu[0x40] &= v; return; }
  S.pmu[r] = v;
  if (r == 0x15) {
    uint64_t t = (uint64_t)(S.pmu[0x11] >> 7) | (uint64_t)S.pmu[0x12] << 1 | (uint64_t)S.pmu[0x13] << 9
               | (uint64_t)S.pmu[0x14] << 17 | (uint64_t)S.pmu[0x15] << 25;
    S.pmu_off = (int64_t)t - host_secs();
    S.pmu_init = 1;
  }
}

/* ------------------------------------------------------------------------- */
/* I/O                                                                        */

static uint32_t io_read(uint32_t a)
{
  switch (a) {
  case 0xC0040000: return rtc_secs() % 60;
  case 0xC0040004: return rtc_secs() / 60 % 60;
  case 0xC0040008: return rtc_secs() / 3600;
  case 0xC004005C: return 0;
  case 0xC0040054: return S.rtc_stat;
  case 0xC0060000: return uart_read();
  case 0xC0060010: return uart_status();
  case 0xC0000020:
    return (io_get(a) & ~0xE0u) | (S.keys & 0xE0);
  case 0xC0150004: return io_get(a) & ~8u;
  case 0xC015000C: return S.spi_rx;
  case 0xD0000064: return 0;
  case 0xC0020070: return (uint32_t)(M.cpu.cycles / 96) & 0xFFFF;
  case 0xC00C000C: return (io_get(a) & ~15u) | S.adc_cnt;
  case 0xC00C0010: if (S.adc_cnt) S.adc_cnt--; return BATTERY;
  case 0xD050018C: return S.ppu_stat;
  case 0xD0100028: return irq_number();
  case 0xD0100038: return 0;
  case 0xD000003C: return (io_get(0xD000001C) & 0x8000) ? 2 : 1;
  case 0xC0090010: return 1;
  case 0xC0090014: return pmu_read(io_get(0xC0090004) & 255);
  }
  if (a >= 0xC0020000 && a < 0xC00200C0) {
    timers_run();
  }
  return io_get(a);
}

/* piezo: timer 4 in PWM mode (ctl bit13 run, +4 bit14/15 output) */
static void buzzer_update(void)
{
  uint32_t ctl = io_get(0xC0020080), f = 0;
  if ((ctl & 0x2000) && (io_get(0xC0020084) & 0xC000) == 0xC000) {
    uint32_t per = 0x10000 - (io_get(0xC0020088) & 0xFFFF);
    if (per) f = MT_CLK / ((ctl & 1) ? 256 : 4) / per;
    if (f < 40 || f > 16000) f = 0;
  }
  if (f == M.cur_f) return;
  M.cur_f = f;
  if (M.nev < 512) {
    M.ev_t[M.nev] = M.cpu.cycles;
    M.ev_f[M.nev++] = f;
  }
}

static void io_written(uint32_t a, uint32_t v, uint32_t old)
{
  if (a == 0xC0060000) { uart_write((uint8_t)v); return; }
  if (a >= 0xC0040000 && a <= 0xC0040008) { rtc_set_field((int)((a - 0xC0040000) / 4), v); return; }
  if (a == 0xC0040054) { S.rtc_stat &= ~v; io_set(a, 0); return; }
  if (a >= 0xC0020080 && a < 0xC0020090) {
    if (a == 0xC0020080) {
      timers_run();
      io_set(a, (v & ~0x8000u) | ((v & 0x8000) ? 0 : (old & 0x8000)));
      if (!(v & 0x2000)) S.tacc[4] = 0;
    }
    buzzer_update();
    return;
  }
  if (a == 0xD050018C) { S.ppu_stat &= ~v; io_set(a, 0); return; }
  if (a == 0xC00C0004) {
    uint32_t nv = v & ~0x70u;
    if (v & 0x8000) nv &= ~0x8080u;
    else nv |= old & 0x8080;
    if (v & 0x40) { nv |= 0x8080; io_set(0xC00C0008, BATTERY); }
    io_set(a, nv);
    return;
  }
  if (a == 0xC00C000C && (v & 0x8000))
    S.adc_cnt = (io_get(0xC00C0004) & 0x40) ? 8 : 0;
  if (a >= 0xC0020000 && a < 0xC00200C0 && (a & 31) == 0) {
    timers_run();
    /* pending bit is write-1-to-clear */
    io_set(a, (v & ~0x8000u) | ((v & 0x8000) ? 0 : (old & 0x8000)));
    if (!(v & 0x2000)) S.tacc[(a - 0xC0020000) / 32] = 0;
  }
  if (a == 0xC0150000) {
    int cs = (v >> 6) & 1;
    if (cs != S.spi_cs) { S.spi_cs = (uint8_t)cs; S.spi_n = 0; }
  }
  if (a == 0xC0150008) S.spi_rx = spi_xfer((uint8_t)v);
  if (a == 0xC009000C && (v & 1))
    pmu_write(io_get(0xC0090004) & 255, (uint8_t)io_get(0xC0090008));
  if (a == 0xD0000078 && !(v & 1) && (old & 1))
    S.off = 1; /* power switch released: the CPU stops until a key or the alarm */
}

static uint32_t ior(uint32_t a, int sz)
{
  uint32_t v = io_read(a & ~3u) >> (8 * (a & 3));
#ifdef MT_DEBUG
  if (getenv("MTIOR") && M.cpu.cycles > strtoull(getenv("MTIOR"), 0, 10)) fprintf(stderr, "R%d %08X -> %X pc=%08X\n", sz, a, v, M.cpu.r[15]);
#endif
  if (sz == 1) v &= 0xFF;
  else if (sz == 2) v &= 0xFFFF;
  return v;
}

static void iow(uint32_t a, uint32_t v, int sz)
{
#ifdef MT_DEBUG
  if (getenv("MTIOW") && M.cpu.cycles > strtoull(getenv("MTIOW"), 0, 10)) fprintf(stderr, "W%d %08X <- %X pc=%08X\n", sz, a, v, M.cpu.r[15]);
#endif
  uint32_t w = a & ~3u, o = io_get(w), m = sz == 4 ? 0xFFFFFFFFu : (sz == 2 ? 0xFFFFu : 0xFFu);
  int sh = 8 * (a & 3);
  uint32_t n = (o & ~(m << sh)) | ((v & m) << sh);
  io_set(w, n);
  io_written(w, n, o);
}

static uint8_t *ptr(uint32_t a)
{
  if (a - SDRAM_BASE < SDRAM_SIZE) return M.sdram + (a - SDRAM_BASE);
  if (a - SRAM_BASE < SRAM_SIZE) return M.sram + (a - SRAM_BASE);
  return NULL;
}
static uint8_t r8(void *u, uint32_t a) { uint8_t *p = ptr(a); (void)u; return p ? *p : (uint8_t)ior(a, 1); }
static uint16_t r16(void *u, uint32_t a) { uint8_t *p = ptr(a); uint16_t v; (void)u; if (p) { memcpy(&v, p, 2); return v; } return (uint16_t)ior(a, 2); }
static uint32_t r32(void *u, uint32_t a) { uint8_t *p = ptr(a); uint32_t v; (void)u; if (p) { memcpy(&v, p, 4); return v; } return ior(a, 4); }
static void w8(void *u, uint32_t a, uint8_t v) { uint8_t *p = ptr(a); (void)u; if (p) *p = v; else iow(a, v, 1); }
static void w16(void *u, uint32_t a, uint16_t v) { uint8_t *p = ptr(a); (void)u; if (p) memcpy(p, &v, 2); else iow(a, v, 2); }
static void w32(void *u, uint32_t a, uint32_t v) { uint8_t *p = ptr(a); (void)u; if (p) memcpy(p, &v, 4); else iow(a, v, 4); }

/* ------------------------------------------------------------------------- */

int mt_probe(const uint8_t *d, size_t len)
{
  uint32_t vb;
  if (len < 0x200000 || len > SDRAM_SIZE) return 0;
  if (memcmp(d, "SPII", 4)) return 0;
  vb = d[4] | d[5] << 8 | d[6] << 16 | (uint32_t)d[7] << 24;
  return vb >= SDRAM_BASE && vb < SDRAM_BASE + 0x1000;
}

const char *mt_model_name(const uint8_t *d, size_t len)
{
  (void)d; (void)len;
  return "Tamagotchi Meets / On (experimental)";
}

/* the foreground idle loop: "strb r3,[r2] x3 ; ldrb r3,[r4,#8] ; cmp r3,#0 ; beq" */
static uint32_t find_idle(void)
{
  size_t i;
  for (i = 0; i + 22 <= M.flen && i < 0x400000; i += 2) {
    const uint8_t *p = M.rom + i;
    if (p[0] == 0xC0 && p[1] == 0x46 && p[2] == 0x00 && p[3] == 0x23 && p[5] == 0x4A && p[6] == 0x13 && p[7] == 0x70
        && p[9] == 0x4A && p[10] == 0x13 && p[11] == 0x70 && p[13] == 0x4A && p[14] == 0x13 && p[15] == 0x70
        && p[16] == 0x23 && p[17] == 0x7A && p[18] == 0x00 && p[19] == 0x2B && p[20] == 0xF4 && p[21] == 0xD0)
      return SDRAM_BASE + (uint32_t)i + 16;
  }
  return 0;
}

/* power on / wake-up: the boot ROM reloads the firmware into SDRAM; only the
 * flash, the PMU (its clock and RAM) and the clocks survive */
static void boot(void)
{
  uint32_t vb = M.rom[4] | M.rom[5] << 8 | M.rom[6] << 16 | (uint32_t)M.rom[7] << 24;
  uint64_t cyc = M.cpu.cycles;
  memset(S.io_a, 0, sizeof(S.io_a));
  memset(S.io_v, 0, sizeof(S.io_v));
  S.irq_pend = S.ppu_stat = S.adc_cnt = S.rtc_stat = 0;
  memset(S.tacc, 0, sizeof(S.tacc));
  S.tlast = cyc;
  S.spi_cs = S.spi_cmd = S.spi_rx = 0;
  S.spi_n = S.spi_addr = 0;
  S.off = 0;
  M.rx_n = M.rx_r = M.q_n = M.q_r = 0;
  M.tx_free = 0;
  memset(M.sdram, 0, SDRAM_SIZE);
  memset(M.sram, 0, SRAM_SIZE);
  memcpy(M.sdram, M.flash, M.flen);
  memset(&M.cpu, 0, sizeof(M.cpu));
  M.cpu.rd8 = r8; M.cpu.rd16 = r16; M.cpu.rd32 = r32;
  M.cpu.wr8 = w8; M.cpu.wr16 = w16; M.cpu.wr32 = w32;
  M.cpu.page = M.page;
  M.cpu.cp15_vbase = vb;
  arm9_reset(&M.cpu, vb);
  M.cpu.cycles = cyc;
  S.idle_pc = find_idle();
}

void mt_reset(void)
{
  boot();
}

int mt_init(const uint8_t *data, size_t len)
{
  uint32_t i;
  mt_deinit();
  M.sdram = (uint8_t *)calloc(1, SDRAM_SIZE);
  M.sram = (uint8_t *)calloc(1, SRAM_SIZE);
  M.flash = (uint8_t *)malloc(len);
  M.rom = (uint8_t *)malloc(len);
  M.page = (uint8_t **)calloc(1u << 20, sizeof(uint8_t *));
  if (!M.sdram || !M.sram || !M.flash || !M.rom || !M.page) { mt_deinit(); return 0; }
  memcpy(M.flash, data, len);
  memcpy(M.rom, data, len);
  M.flen = len;
  for (i = 0; i < SDRAM_SIZE >> 12; i++) M.page[(SDRAM_BASE >> 12) + i] = M.sdram + (i << 12);
  for (i = 0; i < SRAM_SIZE >> 12; i++) M.page[(SRAM_BASE >> 12) + i] = M.sram + (i << 12);
  memset(&S, 0, sizeof(S));
  memset(&M.cpu, 0, sizeof(M.cpu));
  S.next_vb = VB_CYCLES;
  memset(M.fb, 0, sizeof(M.fb));
  boot();
  return 1;
}

void mt_deinit(void)
{
  free(M.sdram); free(M.sram); free(M.flash); free(M.rom); free(M.page);
  M.sdram = M.sram = M.flash = M.rom = NULL;
  M.page = NULL;
}

void mt_set_buttons(unsigned mask)
{
  S.keys = (mask & 1 ? 0x20 : 0) | (mask & 2 ? 0x40 : 0) | (mask & 4 ? 0x80 : 0);
}

static void vblank(void)
{
  uint32_t fb = io_get(0xD050033C), i;
  uint8_t *p;
  S.ppu_stat |= 0x2000;
  /* backlight: timer 1 in PWM mode; when it stops the screen is dark */
  if (!(io_get(0xC0020020) & 0x2000) || !(io_get(0xC0020024) & 0x4000)) {
    memset(M.fb, 0, sizeof(M.fb));
    return;
  }
  if (!fb || !(p = ptr(fb)) || !ptr(fb + MT_LCD_W * MT_LCD_H * 2 - 1)) return;
  for (i = 0; i < MT_LCD_W * MT_LCD_H; i++)
    M.fb[i] = (uint16_t)(p[2 * i] | p[2 * i + 1] << 8);
}

static void run_until(uint64_t end);

/* start a frame; returns 0 when the console is asleep (frame already done) */
static int frame_begin(void)
{
  M.frame_start = S.next_vb - VB_CYCLES;
  M.ev_start_f = M.cur_f;
  M.nev = 0;
  if (S.off) {
    /* asleep: screen dark, CPU stopped; a button or the PMU alarm wakes it */
    M.cpu.cycles = S.next_vb;
    S.next_vb += VB_CYCLES;
    if (M.cpu.cycles >= rtc_next()) rtc_run();
    pmu_check_alarm();
    memset(M.fb, 0, sizeof(M.fb));
    M.cur_f = 0;
    if (S.keys || (S.pmu[0x40] & S.pmu[0x50]))
      boot();
    return 0;
  }
  return 1;
}

void mt_run_frame(void)
{
  if (frame_begin())
    run_until(S.next_vb);
}

static void run_until(uint64_t end)
{
#ifdef MT_DEBUG
  if (getenv("MTPC")) fprintf(stderr, "frame pc=%08X cpsr=%X cyc=%llu pend=%X mask=%X\n", M.cpu.r[15], M.cpu.cpsr, (unsigned long long)M.cpu.cycles, S.irq_pend, io_get(0xD0100030));
#endif
  while (M.cpu.cycles < end && !S.off) {
    int k;
    for (k = 0; k < 16; k++) {
      if (M.cpu.r[15] == S.idle_pc && S.idle_pc) {
        uint8_t *f = ptr(M.cpu.r[4] + 8);
        if (f && !*f) {
        /* nothing to do until the next timer or frame interrupt */
        uint64_t t;
        timers_run();
        if (irq_number()) break;
        t = next_event();
        if (t > end) t = end;
        if (t > M.cpu.cycles) M.cpu.cycles = t;
        break;
        }
      }
#ifdef MT_DEBUG
      if (M.cpu.r[15] == 0x2000CCE0 && getenv("MTPRINTF")) {
        char buf[512]; int o = 0, ai = 1; uint32_t f = M.cpu.r[0]; uint8_t *p;
        for (; o < 500 && (p = ptr(f)) && *p; f++) {
          if (*p == '%') { uint32_t v; char spec;
            f++; while ((p = ptr(f)) && ((*p >= '0' && *p <= '9') || *p == 'l' || *p == '-' || *p == ' ')) f++;
            spec = p ? (char)*p : 'd';
            v = ai < 4 ? M.cpu.r[ai] : M.cpu.rd32(0, M.cpu.r[13] + 4 * (ai - 4)); ai++;
            if (spec == 's') { uint8_t *q = ptr(v); while (q && *q && o < 500) buf[o++] = (char)*q++; }
            else o += snprintf(buf + o, 512 - o, spec == 'x' || spec == 'X' ? "%x" : "%d", v);
          } else if (*p != '\r') buf[o++] = (char)*p;
        }
        buf[o < 511 ? o : 511] = 0;
        fprintf(stderr, "PF[%.1f] %s%s", M.cpu.cycles / 48e6, buf, o && buf[o - 1] == '\n' ? "" : "\n");
      }
      static uint32_t trpc = 1;
      if (trpc == 1) trpc = getenv("MTTR") ? (uint32_t)strtoul(getenv("MTTR"), 0, 16) : 0;
      if (trpc && M.cpu.r[15] == trpc && M.cpu.cycles > 2400000000ull)
        fprintf(stderr, "T %08X r3=%08X r4=%X r5=%X cpsr=%X\n", M.cpu.r[15], M.cpu.r[3], M.cpu.r[4], M.cpu.r[5], M.cpu.cpsr);
#endif
      arm9_step(&M.cpu);
    }
    timers_run();
    if (M.q_n) uart_poll();
    if (M.cpu.cycles >= rtc_next()) rtc_run();
    if (M.cpu.cycles >= S.next_vb) {
      S.next_vb += VB_CYCLES;
      pmu_check_alarm();
      vblank();
    }
    if (irq_number()) {
      M.cpu.halted = 0;
      arm9_irq(&M.cpu);
    } else if (M.cpu.halted) {
      uint64_t t = next_event();
      if (t > end) t = end;
      if (t > M.cpu.cycles) M.cpu.cycles = t;
    }
  }
}

const uint16_t *mt_frame(void) { return M.fb; }

void mt_audio(int16_t *out, int n, int rate)
{
  /* render the tone changes recorded during the last frame */
  uint64_t t0 = M.frame_start, span = VB_CYCLES;
  int i, e = 0;
  uint32_t f = M.ev_start_f;
  for (i = 0; i < n; i++) {
    uint64_t t = t0 + span * (uint64_t)i / (uint64_t)n;
    while (e < M.nev && M.ev_t[e] <= t) f = M.ev_f[e++];
    if (f) {
      M.phase += (double)f / rate;
      if (M.phase >= 1.0) M.phase -= (double)(int)M.phase;
      out[i] = M.phase < 0.5 ? 6000 : -6000;
    } else
      out[i] = 0;
  }
}

/* ------------------------------------------------------------------------- */
/* saves: "MTSAVE01", u32 count, then count x (u32 sector, 4096 bytes)        */

static int sect_blank(uint32_t i)
{
  const uint8_t *p = M.flash + (size_t)i * SECT;
  uint32_t k;
  for (k = 0; k < SECT; k++)
    if (p[k] != 0xFF) return 0;
  return 1;
}

static uint32_t ndirty(void)
{
  uint32_t i, n = 0;
  for (i = 0; i < NSECT; i++)
    if ((S.dirty[i / 8] >> (i % 8) & 1) && (size_t)i * SECT < M.flen) n++;
  return n;
}

size_t mt_save_size(void)
{
  uint32_t i;
  size_t n = 20 + 8 + 256;
  for (i = 0; i < NSECT; i++)
    if ((S.dirty[i / 8] >> (i % 8) & 1) && (size_t)i * SECT < M.flen)
      n += 4 + (sect_blank(i) ? 0 : SECT);
  return n;
}

void mt_save(uint8_t *o)
{
  uint32_t i, n = ndirty();
  memcpy(o, "MTSAVE03", 8);
  memcpy(o + 8, &n, 4);
  memcpy(o + 12, &S.rtc_off, 8);
  memcpy(o + 20, &S.pmu_off, 8); /* PMU clock = host time + offset: it keeps running while closed */
  memcpy(o + 28, S.pmu, 256);
  /* Closing the core while the toy is awake: store it as asleep (SleepInfo[2]),
   * so the next start is a wake-up that reloads the game's last flash save
   * instead of the battery-change menu.  Only once it has slept before. */
  if (!S.off && S.pmu[0x81]) o[28 + 0x82] = 1;
  o += 20 + 8 + 256;
  for (i = 0; i < NSECT; i++) {
    if (!(S.dirty[i / 8] >> (i % 8) & 1) || (size_t)i * SECT >= M.flen) continue;
    if (sect_blank(i)) {
      uint32_t t = i | 0x80000000u;
      memcpy(o, &t, 4);
      o += 4;
      continue;
    }
    memcpy(o, &i, 4);
    memcpy(o + 4, M.flash + (size_t)i * SECT, SECT);
    o += 4 + SECT;
  }
  M.save_dirty = 0;
}

int mt_load_save(const uint8_t *in, size_t len)
{
  uint32_t n, i;
  int v2, v3;
  if (len < 12 || (memcmp(in, "MTSAVE01", 8) && memcmp(in, "MTSAVE02", 8) && memcmp(in, "MTSAVE03", 8))) return 0;
  v2 = in[7] >= '2';
  v3 = in[7] >= '3';
  memcpy(&n, in + 8, 4);
  {
    const uint8_t *end = in + len;
    if (v2) {
      if (len < 20) return 0;
      memcpy(&S.rtc_off, in + 12, 8);
      in += 8;
    }
    if (v3) {
      if (len < 20 + 8 + 256) return 0;
      memcpy(&S.pmu_off, in + 12, 8);
      memcpy(S.pmu, in + 20, 256);
      S.pmu_init = 1;
      in += 8 + 256;
    }
    in += 12;
    for (i = 0; i < n; i++) {
      uint32_t sec, blank;
      if (in + 4 > end) return 0;
      memcpy(&sec, in, 4);
      in += 4;
      blank = sec & 0x80000000u;
      sec &= 0x7FFFFFFFu;
      if (!blank && in + SECT > end) return 0;
      if ((size_t)sec * SECT + SECT <= M.flen) {
        if (blank) memset(M.flash + (size_t)sec * SECT, 0xFF, SECT);
        else memcpy(M.flash + (size_t)sec * SECT, in, SECT);
        S.dirty[sec / 8] |= 1u << (sec % 8);
      }
      if (!blank) in += SECT;
    }
  }
  M.save_dirty = 0;
  return 1;
}

int mt_save_dirty(void) { return M.save_dirty; }

/* ------------------------------------------------------------------------- */
/* save states: state struct, cpu, SRAM, SDRAM, and the flash sectors written */

size_t mt_state_size(void)
{
  return sizeof(mt_state_t) + sizeof(arm9_t) + SRAM_SIZE + SDRAM_SIZE + 4 + 0x20000;
}

void mt_state_save(uint8_t *o)
{
  memcpy(o, &S, sizeof(S)); o += sizeof(S);
  memcpy(o, &M.cpu, sizeof(M.cpu)); o += sizeof(M.cpu);
  memcpy(o, M.sram, SRAM_SIZE); o += SRAM_SIZE;
  memcpy(o, M.sdram, SDRAM_SIZE); o += SDRAM_SIZE;
  /* the save area lives in the top 128 KB of flash */
  {
    uint32_t base = M.flen > 0x20000 ? (uint32_t)M.flen - 0x20000 : 0;
    memcpy(o, &base, 4);
    memcpy(o + 4, M.flash + base, M.flen - base < 0x20000 ? M.flen - base : 0x20000);
  }
}

int mt_state_load(const uint8_t *in, size_t len)
{
  arm9_t c;
  uint32_t base;
  if (len < mt_state_size()) return 0;
  memcpy(&S, in, sizeof(S)); in += sizeof(S);
  memcpy(&c, in, sizeof(c)); in += sizeof(c);
  memcpy(M.cpu.r, c.r, sizeof(c.r));
  M.cpu.cpsr = c.cpsr;
  memcpy(M.cpu.bank_r13, c.bank_r13, sizeof(c.bank_r13));
  memcpy(M.cpu.bank_r14, c.bank_r14, sizeof(c.bank_r14));
  memcpy(M.cpu.spsr, c.spsr, sizeof(c.spsr));
  memcpy(M.cpu.fiq_r8_12, c.fiq_r8_12, sizeof(c.fiq_r8_12));
  memcpy(M.cpu.usr_r8_12, c.usr_r8_12, sizeof(c.usr_r8_12));
  M.cpu.cp15_ctrl = c.cp15_ctrl;
  M.cpu.cp15_vbase = c.cp15_vbase;
  M.cpu.halted = c.halted;
  M.cpu.cycles = c.cycles;
  M.wall_cyc = c.cycles;
  memcpy(M.sram, in, SRAM_SIZE); in += SRAM_SIZE;
  memcpy(M.sdram, in, SDRAM_SIZE); in += SDRAM_SIZE;
  memcpy(&base, in, 4);
  if (base < M.flen)
    memcpy(M.flash + base, in + 4, M.flen - base < 0x20000 ? M.flen - base : 0x20000);
  S.idle_pc = find_idle();
  M.save_dirty = 1;
  return 1;
}

/* ------------------------------------------------------------------------- */
/* two consoles linked by infrared                                            */

void mt_select(int which) { mt_cur = which ? 1 : 0; }

int mt_partner_init(const uint8_t *data, size_t len)
{
  int ok;
  mt_cur = 1;
  ok = mt_probe(data, len) && mt_init(data, len);
  mt_cur = 0;
  return ok;
}

void mt_link_start(void)
{
  if (!mt_[0].sdram || !mt_[1].sdram) return;
  mt_[0].link_base = mt_[0].cpu.cycles;
  mt_[1].link_base = mt_[1].cpu.cycles;
  mt_[0].q_n = mt_[1].q_n = 0;
  mt_[0].tx_free = mt_[1].tx_free = 0;
  mt_linked = 1;
}

void mt_link_stop(void)
{
  mt_linked = 0;
  mt_cur = 1;
  mt_deinit();
  mt_cur = 0;
}

int mt_is_linked(void) { return mt_linked; }

/* one 1/60 s frame on both consoles, in short slices so the infrared bytes
   arrive close to when they were sent */
#define LINK_SLICE 2000u
void mt_run_pair(void)
{
  int awake[2], k;
  uint64_t start[2], t;
  for (k = 0; k < 2; k++) {
    mt_cur = k;
    awake[k] = frame_begin();
    start[k] = S.next_vb - VB_CYCLES;
    if (!awake[k]) {
      /* asleep: drop what the partner sends, keep link time moving */
      M.q_n = 0;
    }
  }
  for (t = LINK_SLICE; ; t += LINK_SLICE) {
    if (t > VB_CYCLES) t = VB_CYCLES;
    for (k = 0; k < 2; k++) {
      mt_cur = k;
      if (awake[k] && !S.off) {
        uint64_t end = start[k] + t;
        if (end > S.next_vb) end = S.next_vb;
        run_until(end);
      }
    }
    if (t >= VB_CYCLES) break;
  }
  mt_cur = 0;
}
