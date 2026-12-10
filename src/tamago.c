/*
 * TamaTown Tama-Go backend: a GeneralPlus 6502 SoC with a banked ROM, a
 * 48x32 4-level LCD, three buttons and a 64 KB I2C EEPROM.
 *
 * Written for this core. The hardware behaviour (register map, clock tables,
 * LCD layout) follows what Sprite_tm documented through his TamaEmu
 * experiments; no TamaEmu code is used.
 *
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3.
 */
#include "tamago.h"
#include "m6502.h"

#include <stdlib.h>
#include <string.h>
#include <time.h>

#define PAGE_SIZE 0x8000
#define MAX_PAGES 32
#define GRAN 512 /* system clock ticks per hardware step (32 us) */

/* I/O registers, offsets from 0x3000 */
enum {
  R_BANK = 0x00, R_CLKCTL = 0x01, R_WAKEEN = 0x07, R_WAKEFL = 0x08,
  R_PADATA = 0x12, R_PBDATA = 0x16, R_PCDATA = 0x19,
  R_TIMBASE = 0x30, R_TIMCTL = 0x31, R_TM0LO = 0x32, R_TM0HI = 0x33, R_TM1LO = 0x34, R_TM1HI = 0x35,
  R_LCDSEG = 0x44, R_LCDCOM = 0x45,
  R_INTCTLLO = 0x70, R_INTCTLMI = 0x71, R_INTCLRLO = 0x73, R_INTCLRMI = 0x74,
  R_NMICTL = 0x76, R_LVCTL = 0x77,
  R_IFFPCLR = 0x90, R_IF8KCLR = 0x93, R_IF2KCLR = 0x94, R_IFTM0CLR = 0x97,
  R_IFTBLCLR = 0x9A, R_IFTBHCLR = 0x9B, R_IFTM1CLR = 0x9D
};

/* Interrupt flag bits and their vectors */
static const struct { uint16_t bit, vector; } irq_table[] = {
  { 1u << 0, 0xFFCE },  /* frame */
  { 1u << 1, 0xFFCC },  /* SPI */
  { 1u << 2, 0xFFCA },  /* SPU */
  { 1u << 3, 0xFFC8 },  /* 8 kHz */
  { 1u << 4, 0xFFC6 },  /* 2 kHz */
  { 1u << 7, 0xFFC0 },  /* timer 0 */
  { 1u << 10, 0xFFDA }, /* time base low */
  { 1u << 11, 0xFFD8 }, /* time base high */
  { 1u << 13, 0xFFD4 }, /* timer 1 */
};

/* Wake sources (R_WAKEFL bits) */
#define WAKE_KEY 0x01
#define WAKE_TBL 0x02
#define WAKE_T0  0x04
#define WAKE_TBH 0x08
#define WAKE_T1  0x10

typedef struct {
  /* I2C slave state */
  uint8_t scl, sda_in, out, state, bit, shift, reading, nack;
  uint16_t ptr;
  uint32_t count;
} i2c_t;

enum { I2C_IDLE, I2C_RX, I2C_RX_ACK, I2C_TX, I2C_TX_ACK };

/* Everything that makes up a running Tama-Go; saved as one block. */
typedef struct {
  uint32_t magic;
  m6502_t cpu; /* pointers re-bound after load */
  uint8_t ram[0x600];
  uint8_t dram[0x200];
  uint8_t io[0x100];
  uint8_t bank, porta, porta_last_read, portb, buttons;
  uint16_t iflags;
  uint8_t nmiflags, lcd_w_div8, lcd_h;
  int32_t cpu_budget;
  uint32_t tbl_ctr, tbh_ctr, c8k_ctr, c2k_ctr, fp_ctr, cpu_ctr, t0_ctr, t1_ctr;
  uint32_t tbl_div, tbh_div, t0_div, t1_div, cpu_div;
  i2c_t i2c;
  uint8_t eeprom[0x10000];
} tg_state_t;

#define TG_MAGIC 0x54474F31u /* "TGO1" */

static tg_state_t s;

/* Sound: the firmware plays samples by writing signed 8-bit values to the
 * DAC at 0x3060 (0x3062 is a second one), often many times per hardware
 * step, so the level is integrated over time at the instant of each write
 * and averaged into 32 kHz samples, then resampled for the frontend. */
#define SND_RATE 32000u
#define SND_BIN (TG_FCPU / SND_RATE) /* 500 ticks */
#define SND_BUF 8192
static int16_t snd[SND_BUF];
static unsigned snd_w, snd_r;
static uint32_t snd_pos;
static uint64_t tick_now, snd_t, bin_end; /* absolute system clock ticks */
static int64_t integ;
static int dac_level;

static void snd_integrate(uint64_t t)
{
  if (t < snd_t) return;
  while (t >= bin_end) {
    integ += (int64_t)dac_level * (int64_t)(bin_end - snd_t);
    if (((snd_w + 1) & (SND_BUF - 1)) != snd_r) {
      snd[snd_w] = (int16_t)(integ / SND_BIN);
      snd_w = (snd_w + 1) & (SND_BUF - 1);
    }
    integ = 0;
    snd_t = bin_end;
    bin_end += SND_BIN;
  }
  integ += (int64_t)dac_level * (int64_t)(t - snd_t);
  snd_t = t;
}

static void dac_write(void)
{
  snd_integrate(tick_now);
  dac_level = ((int8_t)s.io[0x60] + (int8_t)s.io[0x62]) * 96;
}
static uint8_t *rom;
static unsigned pages;

/* ------------------------------------------------------------------------- */
/* clocks                                                                    */
/* ------------------------------------------------------------------------- */

static void recalc_clocks(void)
{
  static const uint32_t tbl[4] = { TG_FCPU / 2, TG_FCPU / 8, TG_FCPU / 4, TG_FCPU / 16 };
  static const uint32_t tbh[4] = { TG_FCPU / 128, TG_FCPU / 512, TG_FCPU / 256, TG_FCPU / 1000 };
  /* Timer 0 source: direct clocks, else prescaled system clock. */
  static const uint32_t t0a[8] = { 0, 1, TG_FCPU / 32767, 1, 0, 0, 0, 0 };
  static const uint32_t t0b[8] = { 0, 0, 0, 0, TG_FCPU / 2, TG_FCPU / 8, TG_FCPU / 32, TG_FCPU / 64 };
  /* Timer 1 as measured against real units, which count faster than 32 kHz. */
  static const uint32_t t1[4] = { 0, 1, 1, 0 };
  static const uint32_t cpu[8] = { 2, 4, 8, 16, 32, 64, 128, 0 };
  uint8_t tb = s.io[R_TIMBASE], tc = s.io[R_TIMCTL];

  s.tbl_div = tbl[(tb >> 2) & 3];
  s.tbh_div = tbh[tb & 3];
  s.t0_div = t0a[(tc >> 5) & 7];
  if (!s.t0_div)
    s.t0_div = t0b[(tc >> 2) & 7];
  s.t1_div = t1[tc & 3];
  s.cpu_div = cpu[s.io[R_CLKCTL] & 7];
}

static void wake(uint8_t src)
{
  s.io[R_WAKEFL] |= src;
  if ((s.io[R_CLKCTL] & 7) == 7 && (s.io[R_WAKEEN] & src)) {
    s.io[R_CLKCTL] = (uint8_t)((s.io[R_CLKCTL] & 0xF8) | 2);
    s.cpu_div = 8;
  }
}

/* ------------------------------------------------------------------------- */
/* I2C EEPROM (64 KB, 32-byte write pages)                                   */
/* ------------------------------------------------------------------------- */

static void i2c_byte_received(void)
{
  i2c_t *b = &s.i2c;
  uint8_t v = b->shift;
  if (b->count == 0) {
    if ((v & 0xFE) != 0xA0) {
      b->state = I2C_IDLE;
      b->out = 1;
      return;
    }
    b->reading = v & 1;
  } else if (b->count == 1) {
    b->ptr = (uint16_t)(v << 8);
  } else if (b->count == 2) {
    b->ptr = (uint16_t)(b->ptr | v);
  } else {
    uint16_t page = b->ptr & 0xFFE0;
    s.eeprom[b->ptr] = v;
    b->ptr = (uint16_t)(page | ((b->ptr + 1) & 0x1F));
  }
  b->count++;
  b->out = 0; /* ACK */
  b->state = I2C_RX_ACK;
}

static void i2c_load_tx(void)
{
  i2c_t *b = &s.i2c;
  b->shift = s.eeprom[b->ptr];
  b->ptr++;
  b->bit = 0;
  b->out = (uint8_t)(b->shift >> 7);
  b->state = I2C_TX;
}

/* Called whenever the CPU writes port B: bit 1 SCL, bit 0 SDA (open drain). */
static void i2c_lines(uint8_t scl, uint8_t sda)
{
  i2c_t *b = &s.i2c;
  if (b->scl && scl && sda != b->sda_in) {
    if (!sda) { /* START */
      b->state = I2C_RX;
      b->bit = 0;
      b->shift = 0;
      b->count = 0;
      b->out = 1;
    } else { /* STOP */
      b->state = I2C_IDLE;
      b->out = 1;
    }
  } else if (!b->scl && scl) { /* rising edge: data is sampled */
    switch (b->state) {
    case I2C_RX:
      b->shift = (uint8_t)((b->shift << 1) | (sda ? 1 : 0));
      b->bit++;
      break;
    case I2C_TX:
      b->bit++;
      break;
    case I2C_TX_ACK:
      b->nack = sda ? 1 : 0;
      break;
    default:
      break;
    }
  } else if (b->scl && !scl) { /* falling edge: the device changes its output */
    switch (b->state) {
    case I2C_RX:
      if (b->bit == 8)
        i2c_byte_received();
      break;
    case I2C_RX_ACK:
      b->out = 1;
      if (b->count == 1 && b->reading) {
        i2c_load_tx();
      } else {
        b->state = I2C_RX;
        b->bit = 0;
        b->shift = 0;
      }
      break;
    case I2C_TX:
      if (b->bit >= 8) {
        b->out = 1;
        b->state = I2C_TX_ACK;
        b->nack = 0;
      } else {
        b->out = (uint8_t)((b->shift >> (7 - b->bit)) & 1);
      }
      break;
    case I2C_TX_ACK:
      if (b->nack) {
        b->state = I2C_IDLE;
        b->out = 1;
      } else {
        i2c_load_tx();
      }
      break;
    default:
      break;
    }
  }
  b->scl = scl;
  b->sda_in = sda;
}

/* ------------------------------------------------------------------------- */
/* memory map                                                                */
/* ------------------------------------------------------------------------- */

static uint8_t io_read(uint16_t r)
{
  switch (r) {
  case R_PADATA:
    s.porta_last_read = s.porta;
    return s.porta;
  case R_PBDATA:
    /* SDA reads back as the wired-AND of CPU and EEPROM */
    return (uint8_t)((s.portb & 0xFE) | ((s.portb & 1) & s.i2c.out));
  case R_PCDATA:
    return 0xFF;
  case R_INTCTLLO:
    return (uint8_t)(s.iflags & 0xFF);
  case R_INTCTLMI:
    return (uint8_t)(s.iflags >> 8);
  case R_NMICTL:
    return (uint8_t)((s.io[R_NMICTL] & 0x80) | s.nmiflags);
  case R_LVCTL:
    return s.io[R_LVCTL] & 0x83; /* battery always good */
  default:
    return s.io[r];
  }
}

static void io_write(uint16_t r, uint8_t v)
{
  switch (r) {
  case R_BANK:
    if (v < pages)
      s.bank = v;
    break;
  case R_PBDATA:
    s.portb = v;
    i2c_lines((v >> 1) & 1, v & 1);
    break;
  case R_INTCLRLO: s.iflags &= (uint16_t)~v; break;
  case R_INTCLRMI: s.iflags &= (uint16_t)~(v << 8); break;
  case R_IFFPCLR: s.iflags &= (uint16_t)~(1u << 0); break;
  case R_IF8KCLR: s.iflags &= (uint16_t)~(1u << 3); break;
  case R_IF2KCLR: s.iflags &= (uint16_t)~(1u << 4); break;
  case R_IFTM0CLR: s.iflags &= (uint16_t)~(1u << 7); break;
  case R_IFTBLCLR: s.iflags &= (uint16_t)~(1u << 10); break;
  case R_IFTBHCLR: s.iflags &= (uint16_t)~(1u << 11); break;
  case R_IFTM1CLR: s.iflags &= (uint16_t)~(1u << 13); break;
  case R_LCDSEG: s.lcd_w_div8 = (uint8_t)(v + 1); break;
  case R_LCDCOM: s.lcd_h = (uint8_t)(v + 1); break;
  case R_NMICTL:
    s.nmiflags &= v;
    break;
  case R_WAKEFL:
    v = (uint8_t)(s.io[R_WAKEFL] & ~v); /* write one to clear */
    break;
  default:
    break;
  }
  s.io[r] = v;
  if (r == 0x60 || r == 0x62)
    dac_write();
  if (r == R_TIMBASE || r == R_TIMCTL || r == R_CLKCTL) {
    recalc_clocks();
    if (!s.cpu_div && (s.io[R_WAKEFL] & s.io[R_WAKEEN])) {
      s.io[R_CLKCTL] = (uint8_t)((s.io[R_CLKCTL] & 0xF8) | 2);
      s.cpu_div = 8;
    }
  }
}

static uint8_t bus_read(void *u, uint16_t a)
{
  (void)u;
  if (a < 0x600)
    return s.ram[a];
  if (a >= 0x1000 && a < 0x1200)
    return s.dram[a - 0x1000];
  if (a >= 0x3000 && a < 0x3100)
    return io_read((uint16_t)(a - 0x3000));
  if (a >= 0x4000 && a < 0xC000)
    return rom[(size_t)s.bank * PAGE_SIZE + (a - 0x4000)];
  if (a >= 0xC000)
    return rom[a - 0xC000];
  return 0xFF;
}

static void bus_write(void *u, uint16_t a, uint8_t v)
{
  (void)u;
  if (a < 0x600)
    s.ram[a] = v;
  else if (a >= 0x1000 && a < 0x1200)
    s.dram[a - 0x1000] = v;
  else if (a >= 0x3000 && a < 0x3100)
    io_write((uint16_t)(a - 0x3000), v);
}

/* ------------------------------------------------------------------------- */
/* timing                                                                    */
/* ------------------------------------------------------------------------- */

static void count_t1(uint32_t n)
{
  uint32_t v = s.io[R_TM1LO] | (s.io[R_TM1HI] << 8);
  uint32_t overflows = (v + n) >> 16;
  v = (v + n) & 0xFFFF;
  s.io[R_TM1LO] = (uint8_t)v;
  s.io[R_TM1HI] = (uint8_t)(v >> 8);
  if (overflows) {
    s.iflags |= 1u << 13;
    wake(WAKE_T1);
    if (s.io[R_NMICTL] & 0x80) {
      s.nmiflags |= 2;
      if (s.io[R_NMICTL] & 2)
        m6502_nmi(&s.cpu, 0xFFFA);
    }
  }
}

static void count_t0(uint32_t n)
{
  uint32_t v = s.io[R_TM0LO] | (s.io[R_TM0HI] << 8);
  uint32_t overflows = (v + n) >> 16;
  v = (v + n) & 0xFFFF;
  s.io[R_TM0LO] = (uint8_t)v;
  s.io[R_TM0HI] = (uint8_t)(v >> 8);
  if (overflows) {
    s.iflags |= 1u << 7;
    wake(WAKE_T0);
    if ((s.io[R_TIMCTL] & 3) == 3)
      count_t1(overflows);
  }
}

/* Advances all clocks by `g` system ticks, raises interrupts, runs the CPU. */
static void hw_step(uint32_t g)
{
  uint32_t t0 = 0, t1 = 0;
  uint16_t pending;
  unsigned i;

  uint64_t step_start = tick_now;

  s.tbl_ctr += g;
  s.tbh_ctr += g;
  s.c8k_ctr += g;
  s.c2k_ctr += g;
  if (s.fp_ctr < TG_FCPU / 60)
    s.fp_ctr += g;
  if (s.t0_div) s.t0_ctr += g;
  if (s.t1_div) s.t1_ctr += g;

  while (s.tbl_ctr >= s.tbl_div) {
    s.tbl_ctr -= s.tbl_div;
    s.iflags |= 1u << 10;
    if (((s.io[R_TIMCTL] >> 2) & 7) == 1) t0++;
    wake(WAKE_TBL);
  }
  while (s.tbh_ctr >= s.tbh_div) {
    s.tbh_ctr -= s.tbh_div;
    s.iflags |= 1u << 11;
    if (((s.io[R_TIMCTL] >> 2) & 7) == 2) t0++;
    wake(WAKE_TBH);
  }
  if (s.c2k_ctr >= 2048) { s.c2k_ctr &= 2047; s.iflags |= 1u << 4; }
  if (s.c8k_ctr >= 8192) { s.c8k_ctr &= 8191; s.iflags |= 1u << 3; }
  /* The frame flag stays raised once the first frame period has passed. */
  if (s.fp_ctr >= TG_FCPU / 60) s.iflags |= 1u << 0;
  if (s.t0_div && s.t0_ctr >= s.t0_div) {
    t0 += s.t0_ctr / s.t0_div;
    s.t0_ctr %= s.t0_div;
  }
  if (t0) count_t0(t0);
  if (s.t1_div && s.t1_ctr >= s.t1_div) {
    t1 = s.t1_ctr / s.t1_div;
    s.t1_ctr %= s.t1_div;
  }
  if (t1) count_t1(t1);

  pending = (uint16_t)((s.io[R_INTCTLLO] | (s.io[R_INTCTLMI] << 8)) & s.iflags);
  if (pending)
    for (i = 0; i < sizeof(irq_table) / sizeof(irq_table[0]); i++)
      if (pending & irq_table[i].bit)
        m6502_irq(&s.cpu, irq_table[i].vector);

  if (s.porta_last_read != s.porta)
    wake(WAKE_KEY);

  if (s.cpu_div) {
    uint64_t used = 0;
    s.cpu_ctr += g;
    s.cpu_budget += (int32_t)(s.cpu_ctr / s.cpu_div);
    s.cpu_ctr %= s.cpu_div;
    while (s.cpu_budget > 0) {
      uint32_t c = m6502_step(&s.cpu);
      s.cpu_budget -= (int32_t)c;
      used += (uint64_t)c * s.cpu_div;
      tick_now = step_start + (used < g ? used : g);
    }
  }
  tick_now = step_start + g;
  snd_integrate(tick_now);
}

/* While the CPU is stopped, jump straight to the next event that can matter. */
static uint32_t idle_gran(uint64_t left)
{
  uint32_t g = 1u << 20, d;
  if (s.cpu_div)
    return left < GRAN ? (uint32_t)left : GRAN;
  d = s.tbl_div - s.tbl_ctr; if (d < g) g = d;
  d = s.tbh_div - s.tbh_ctr; if (d < g) g = d;
  if (s.t0_div) {
    uint32_t v = s.io[R_TM0LO] | (s.io[R_TM0HI] << 8);
    uint64_t to_ovf = (uint64_t)(0x10000 - v) * s.t0_div - s.t0_ctr;
    if (to_ovf < g) g = (uint32_t)to_ovf;
  }
  if (s.t1_div) {
    uint32_t v = s.io[R_TM1LO] | (s.io[R_TM1HI] << 8);
    uint64_t to_ovf = (uint64_t)(0x10000 - v) * s.t1_div - s.t1_ctr;
    if (to_ovf < g) g = (uint32_t)to_ovf;
  }
  if (s.porta_last_read != s.porta) g = GRAN;
  if (g < GRAN) g = GRAN;
  if (g > left) g = (uint32_t)left;
  return g;
}

/* ------------------------------------------------------------------------- */
/* API                                                                       */
/* ------------------------------------------------------------------------- */

int tg_probe(const uint8_t *data, size_t len)
{
  uint16_t reset, irq;
  if (len < 4 * PAGE_SIZE || len > MAX_PAGES * PAGE_SIZE || len % PAGE_SIZE)
    return 0;
  /* Page 0's last 16 KB is the fixed 0xC000-0xFFFF window holding the vectors. */
  reset = (uint16_t)(data[0x3FFC] | (data[0x3FFD] << 8));
  irq = (uint16_t)(data[0x3FCE] | (data[0x3FCF] << 8));
  /* The reset target must be real code in the fixed window, not erased flash. */
  return reset >= 0xC000 && reset != 0xFFFF && irq >= 0x4000 && irq != 0xFFFF
      && data[reset - 0xC000] != 0xFF;
}

void tg_reset(void)
{
  memset(s.ram, 0, sizeof(s.ram));
  memset(s.dram, 0, sizeof(s.dram));
  memset(s.io, 0, sizeof(s.io));
  s.bank = 0;
  s.porta = 0xFF;
  s.porta_last_read = 0xFF;
  s.portb = 0xFE;
  s.iflags = 0;
  s.nmiflags = 0;
  s.lcd_w_div8 = 6;
  s.lcd_h = 32;
  s.cpu_budget = 0;
  s.tbl_ctr = s.tbh_ctr = s.c8k_ctr = s.c2k_ctr = s.fp_ctr = s.cpu_ctr = s.t0_ctr = s.t1_ctr = 0;
  memset(&s.i2c, 0, sizeof(s.i2c));
  s.i2c.out = 1;
  s.io[R_CLKCTL] = 2; /* Fosc/8 */
  recalc_clocks();
  s.cpu.read = bus_read;
  s.cpu.write = bus_write;
  s.cpu.user = NULL;
  m6502_reset(&s.cpu);
  tg_set_buttons(s.buttons);
}

int tg_init(const uint8_t *data, size_t len)
{
  if (!tg_probe(data, len))
    return 0;
  pages = (unsigned)(len / PAGE_SIZE);
  rom = (uint8_t *)malloc(len);
  if (!rom)
    return 0;
  memcpy(rom, data, len);
  memset(&s, 0, sizeof(s));
  s.magic = TG_MAGIC;
  memset(s.eeprom, 0xFF, sizeof(s.eeprom));
  tg_reset();
  return 1;
}

void tg_deinit(void)
{
  free(rom);
  rom = NULL;
}

void tg_set_buttons(unsigned mask)
{
  uint8_t pa = 0xFF;
  s.buttons = (uint8_t)(mask & 7);
  if (mask & 1) pa &= (uint8_t)~1;
  if (mask & 2) pa &= (uint8_t)~2;
  if (mask & 4) pa &= (uint8_t)~4;
  s.porta = pa;
}

void tg_run(uint64_t ticks)
{
  while (ticks) {
    uint32_t g = idle_gran(ticks);
    hw_step(g);
    ticks -= g;
  }
}

uint64_t tg_run_budget(uint64_t ticks, unsigned max_ms)
{
  clock_t start = clock();
  uint64_t done = 0;
  while (done < ticks) {
    uint64_t chunk = ticks - done > TG_FCPU / 100 ? TG_FCPU / 100 : ticks - done;
    tg_run(chunk);
    done += chunk;
    if ((unsigned)((clock() - start) * 1000 / CLOCKS_PER_SEC) >= max_ms)
      break;
  }
  return done;
}

size_t tg_audio(int16_t *out, size_t n, unsigned rate)
{
  uint32_t step = (uint32_t)((uint64_t)SND_RATE * 65536 / rate);
  size_t i;
  for (i = 0; i < n; i++) {
    int32_t acc = 0, cnt = 0;
    snd_pos += step;
    while (snd_pos >= 65536) {
      snd_pos -= 65536;
      if (snd_r != snd_w) {
        acc += snd[snd_r];
        snd_r = (snd_r + 1) & (SND_BUF - 1);
      }
      cnt++;
    }
    out[i] = cnt ? (int16_t)(acc / cnt) : 0;
  }
  while (((snd_w - snd_r) & (SND_BUF - 1)) > SND_BUF / 2) snd_r = (snd_r + 1) & (SND_BUF - 1);
  return n;
}

void tg_lcd(uint8_t pix[TG_LCD_H][TG_LCD_W], uint8_t icons[TG_ICONS])
{
  /* Display memory is 2 bits per dot, 48 dots per row; rows are folded:
   * screen rows 0-15 are memory rows 16-31, screen rows 16-30 are memory rows
   * 15 down to 1, and memory row 0 carries the ten icons (dots 19-28). */
  unsigned x, y, row, p, i;
  for (y = 0; y < TG_LCD_H; y++) {
    row = y < 16 ? 16 + y : 31 - y;
    for (x = 0; x < TG_LCD_W; x++) {
      p = row * 48 + x;
      pix[y][x] = (uint8_t)((s.dram[p / 4] >> ((3 - (p & 3)) * 2)) & 3);
    }
  }
  for (i = 0; i < TG_ICONS; i++) {
    p = 19 + i;
    icons[i] = (uint8_t)(((s.dram[p / 4] >> ((3 - (p & 3)) * 2)) & 3) != 0);
  }
}

size_t tg_state_size(void)
{
  return sizeof(s);
}

void tg_state_save(uint8_t *out)
{
  memcpy(out, &s, sizeof(s));
}

int tg_state_load(const uint8_t *in, size_t len)
{
  tg_state_t tmp;
  if (len < sizeof(s))
    return 0;
  memcpy(&tmp, in, sizeof(tmp));
  if (tmp.magic != TG_MAGIC || tmp.bank >= pages)
    return 0;
  s = tmp;
  s.cpu.read = bus_read;
  s.cpu.write = bus_write;
  s.cpu.user = NULL;
  recalc_clocks();
  tg_set_buttons(0);
  return 1;
}
