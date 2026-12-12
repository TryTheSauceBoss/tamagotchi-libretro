/*
 * Tamagotchi Connection backend (the 512 KB V3-generation dumps).
 *
 * The SoC is a 6502 with its I/O registers in zero page ($00-$3F), RAM from
 * $40 and a 32x32 LCD whose controller RAM sits at $3E00. Everything here was
 * worked out by tracing the firmware for this core; there is no public
 * documentation for the chip.
 *
 *   $00        ROM bank (32 KB pages). $4000-$7FFF shows the upper half of
 *              the page, $8000-$BFFF the lower half, $C000-$FFFF is fixed to
 *              file offset $4000-$7FFF.
 *   $01        write: IRQ enable mask, read: pending IRQ flags
 *   $02        write 1s to clear IRQ flags
 *              bit 5: 32 Hz tick, bit 3: 256 Hz sound sequencer tick, bit 2: 2 Hz
 *   $08        bits 0-2: buttons A, B, C (1 = pressed)
 *   $0F/$10-$17 tone timer: $10/$11 count-up reload, $13 level, $0F bit 5 run
 *   $38        low-voltage detector (NMI): bit 7 enable, bits 0-1 level
 *   $3E        reads back the last written byte bit-reversed
 *   $3F        reads back the last written byte nibble-swapped
 *
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3.
 */
#include "conn.h"
#include "m6502.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define PAGE 0x8000
#define T32 (CN_FCPU / 32)
#define T64 (CN_FCPU / 256) /* sound sequencer tick */
#define T2 (CN_FCPU / 2)

enum { I2C_IDLE, I2C_RX, I2C_RX_ACK, I2C_TX, I2C_TX_ACK };

typedef struct {
  uint8_t scl, sda_in, out, state, bit, shift, reading, nack, dev;
  uint16_t ptr;
  uint32_t count;
} i2c_t;

#define EE_SIZE 0x800

typedef struct {
  uint32_t magic;
  m6502_t cpu;
  uint8_t ram[0x4000];
  uint8_t io[0x40];
  uint8_t ien, ist, bank, keys;
  uint64_t now, next32, next64, next2, nextnmi;
  i2c_t i2c;
  uint8_t eeprom[EE_SIZE];
} cn_state_t;

#define CN_MAGIC 0x434E5632u /* "CNV2" */

/* Two consoles can run side by side (infrared link); `s`, `rom` and `pages`
 * always mean the one selected with cn_select(). */
static cn_state_t st[2];
static int cur;
#define s (st[cur])
static uint8_t *roms[2];
static size_t rom_lens[2];
static unsigned pagesv[2];
#define rom (roms[cur])
#define rom_len (rom_lens[cur])
#define pages (pagesv[cur])

/* ------------------------------------------------------------------------- */
/* Infrared: the firmware bit-bangs it. Transmit is port $0B bit 2 (LED on    */
/* while 1 and $2B bit 2 makes it an output), toggled in software to make the */
/* carrier; receive is port $0A bit 2, low while the demodulator sees a       */
/* carrier. Linked consoles count cycles from a shared start so each can see  */
/* when the other's LED last lit.                                             */
/* ------------------------------------------------------------------------- */

#define IR_HOLD 96 /* demodulator stays low this many cycles after a carrier pulse */
static int ir_linked;
static uint64_t ir_base[2];   /* st[i].now when the link started */
static uint64_t ir_lit[2];    /* link time the LED was last on (+1; 0 = never) */
static uint64_t ir_clock;     /* link time both consoles have reached */

static uint64_t ir_time(void)
{
  return s.now - ir_base[cur];
}

/* The tone timer ($10/$11 reload, $0F bit 5 run) counts up at CPU/64. Only
 * the boot-time clock calibration reads it back: it counts over one tick of
 * the level-2 voltage detector and gets 31250 at the nominal 4 MHz, which
 * sets the infrared timing thresholds at $016C-$016F. */
static uint64_t tmr_t0[2];
static uint16_t tmr_val[2];
static int tmr_on[2];

static uint16_t tmr_now(void)
{
  uint16_t reload = (uint16_t)(s.io[0x10] | s.io[0x11] << 8);
  uint32_t span = 0x10000u - reload, n;
  if (!tmr_on[cur])
    return tmr_val[cur];
  n = (uint32_t)((s.now - tmr_t0[cur]) / 64);
  return (uint16_t)(reload + (span ? n % span : 0));
}

static void tmr_write(uint16_t a, uint8_t v)
{
  if (a == 0x0F) {
    int on = (v & 0x20) != 0;
    if (on && !tmr_on[cur]) {
      tmr_t0[cur] = s.now;
      tmr_on[cur] = 1;
    } else if (!on && tmr_on[cur]) {
      tmr_val[cur] = tmr_now();
      tmr_on[cur] = 0;
    }
  } else {
    /* reloading restarts the count */
    tmr_t0[cur] = s.now;
    tmr_val[cur] = (uint16_t)(s.io[0x10] | s.io[0x11] << 8);
  }
}

static int ir_log = -1;
static int ir_led[2], ir_seen[2];

static void ir_tx_update(void)
{
  int on = (s.io[0x0B] & s.io[0x2B] & 4) != 0;
  if (ir_log < 0)
    ir_log = getenv("CN_IRLOG") ? atoi(getenv("CN_IRLOG")) : 0;
  if (ir_linked && on)
    ir_lit[cur] = ir_time() + 1;
  if (ir_log && on != ir_led[cur] && !on)
    ; /* edges inside the carrier are too many to print */
  ir_led[cur] = on;
}

static int ir_rx_carrier(void)
{
  uint64_t lit, t;
  if (!ir_linked)
    return 0;
  lit = ir_lit[cur ^ 1];
  t = ir_time();
  {
    int c = lit && lit - 1 + IR_HOLD >= t;
    if (ir_log < 0)
      ir_log = getenv("CN_IRLOG") ? atoi(getenv("CN_IRLOG")) : 0;
    if (ir_log > 1 || (ir_log && c != ir_seen[cur]))
      fprintf(stderr, "IR %d rx %d t=%llu lit=%llu pc=%04X\n", cur, c, (unsigned long long)t, (unsigned long long)lit, s.cpu.pc);
    ir_seen[cur] = c;
    return c;
  }
}

static uint8_t rev8(uint8_t v)
{
  v = (uint8_t)((v & 0xF0) >> 4 | (v & 0x0F) << 4);
  v = (uint8_t)((v & 0xCC) >> 2 | (v & 0x33) << 2);
  return (uint8_t)((v & 0xAA) >> 1 | (v & 0x55) << 1);
}


/* ------------------------------------------------------------------------- */
/* I2C EEPROM on port $09 (bit 0 SCL, bit 1 SDA; $2D is the direction mask)   */
/* ------------------------------------------------------------------------- */

static int i2c_log = -1;
#ifdef CN_DEBUG
static unsigned dbg_pc;
static int cov_on;
static double cov_a0, cov_a1, cov_b0, cov_b1;
static uint8_t cov[17 * 0x10000];
void cn_cov_dump(void);
void cn_cov_dump(void)
{
  unsigned k;
  for (k = 0; k < sizeof(cov); k++)
    if (cov[k] == 2)
      fprintf(stderr, "new %X:%04X\n", k >> 16, k & 0xFFFF);
}
#endif

static void i2c_byte_received(void)
{
  i2c_t *b = &s.i2c;
  uint8_t v = b->shift;
  if (i2c_log > 0)
    fprintf(stderr, "i2c %s%02X t=%.2f\n", b->count == 0 ? "S " : "", v, (double)s.now / CN_FCPU);
  if (b->count == 0) {
    /* The firmware also addresses the chip as $00-$0E when clearing it,
     * so only the block bits are decoded. */
    b->reading = v & 1;
    b->dev = (uint8_t)((v >> 1) & 7);
  } else if (b->count == 1) {
    /* 24C16-style: one address byte, block number in the device address */
    b->ptr = (uint16_t)(b->dev << 8 | v);
  } else {
    uint16_t page = b->ptr & (EE_SIZE - 16);
    s.eeprom[b->ptr] = v;
    b->ptr = (uint16_t)(page | ((b->ptr + 1) & 15));
  }
  b->count++;
  b->out = 0; /* ACK */
  b->state = I2C_RX_ACK;
}

static void i2c_load_tx(void)
{
  i2c_t *b = &s.i2c;
  b->ptr &= EE_SIZE - 1;
  b->shift = s.eeprom[b->ptr];
  if (i2c_log > 0)
    fprintf(stderr, "i2c rd %04X=%02X\n", b->ptr, b->shift);
  b->ptr++;
  b->bit = 0;
  b->out = (uint8_t)(b->shift >> 7);
  b->state = I2C_TX;
}

static void i2c_lines(uint8_t scl, uint8_t sda)
{
  i2c_t *b = &s.i2c;
  if (b->scl && scl && sda != b->sda_in) {
    if (!sda) {
      b->state = I2C_RX;
      b->bit = 0;
      b->shift = 0;
      b->count = 0;
      b->out = 1;
    } else {
      b->state = I2C_IDLE;
      b->out = 1;
    }
  } else if (!b->scl && scl) {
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
  } else if (b->scl && !scl) {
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

/* Line levels: an output drives its latch, an input floats high (pull-up);
 * the EEPROM can pull SDA low. */
static void port9_update(void)
{
  uint8_t dir = s.io[0x2D], v = s.io[0x09];
  uint8_t scl = (dir & 1) ? (v & 1) : 1;
  uint8_t sda = (dir & 2) ? ((v >> 1) & 1) : 1;
  i2c_lines(scl, (uint8_t)(sda & s.i2c.out));
}

static uint8_t port9_read(void)
{
  uint8_t dir = s.io[0x2D], v = s.io[0x09];
  uint8_t sda = (uint8_t)(((dir & 2) ? ((v >> 1) & 1) : 1) & s.i2c.out);
  uint8_t scl = (dir & 1) ? (v & 1) : 1;
  return (uint8_t)((v & ~3) | sda << 1 | scl);
}

static int io_log = -1;

static void io_note(char rw, uint16_t a, uint8_t v)
{
  static unsigned recheck;
  if (io_log < 0 || (++recheck & 0xFF) == 0)
    io_log = getenv("CN_IOLOG") != NULL;
  if (!io_log)
    return;
  if (!getenv("CN_IOLOG") || getenv("CN_IOLOG")[0] != '2')
  switch (a) {
  case 0x00: case 0x01: case 0x02: case 0x08: case 0x09: case 0x2D:
  case 0x0F: case 0x10: case 0x11: case 0x12: case 0x13: case 0x3E: case 0x3F:
    return;
  }
  fprintf(stderr, "IO %c %02X=%02X pc=%04X t=%.4f\n", rw, a, v, s.cpu.pc, (double)s.now / CN_FCPU);
}

static uint8_t bus_read_io(uint16_t a);

static uint8_t bus_read(void *u, uint16_t a)
{
  (void)u;
  if (a < 0x40) {
    uint8_t v = bus_read_io(a);
    io_note('r', a, v);
    return v;
  }
  if (a < 0x4000) {
    if (a >= 0x0800 && (a < 0x3E00 || a >= 0x3F00) && io_log > 0 && getenv("CN_HILOG"))
      fprintf(stderr, "HI r %04X=%02X pc=%04X\n", a, s.ram[a], s.cpu.pc);
    return s.ram[a];
  }
  if (a < 0x8000)
    return rom[(s.bank % pages) * PAGE + a];
  if (a < 0xC000)
    return rom[(s.bank % pages) * PAGE + (a - 0x8000)];
  return rom[0x4000 + (a - 0xC000)];
}

static uint8_t bus_read_io(uint16_t a)
{
  {
    switch (a) {
    case 0x01: return s.ist;
    case 0x08: return (uint8_t)((s.io[8] & ~7) | (s.keys & 7));
    case 0x09: return port9_read();
    case 0x10: return (uint8_t)tmr_now();
    case 0x11: return (uint8_t)(tmr_now() >> 8);
    case 0x0A:
      if (s.io[0x2A] & 4)
        return s.io[0x0A];
      return (uint8_t)((s.io[0x0A] & ~4) | (ir_rx_carrier() ? 0 : 4));
    case 0x3E: return rev8(s.io[0x3E]);
    case 0x3F: return (uint8_t)(s.io[0x3F] << 4 | s.io[0x3F] >> 4);
    default: return s.io[a];
    }
  }
}

static void bus_write(void *u, uint16_t a, uint8_t v)
{
  (void)u;
  if (a < 0x40) {
    io_note('w', a, v);
    switch (a) {
    case 0x01: s.ien = v; return;
    case 0x02: s.ist &= (uint8_t)~v; return;
    case 0x00: s.bank = v; break;
    }
    s.io[a] = v;
    if (a == 0x0B || a == 0x2B)
      ir_tx_update();
    if (a == 0x0F || a == 0x10 || a == 0x11)
      tmr_write(a, v);
    if (a == 0x09 || a == 0x2D) {
      if (i2c_log > 1)
        fprintf(stderr, "p9 %s=%02X dir=%02X pc=%04X\n", a == 9 ? "out" : "dir", v, s.io[0x2D], s.cpu.pc);
      port9_update();
    }
    return;
  }
  if (a < 0x4000) {
    if (a >= 0x0800 && (a < 0x3E00 || a >= 0x3F00) && io_log > 0 && getenv("CN_HILOG"))
      fprintf(stderr, "HI w %04X=%02X pc=%04X\n", a, v, s.cpu.pc);
    s.ram[a] = v;
  }
}

/* $38 is the low-voltage detector: bit 7 enables it, the low bits pick the
 * threshold. Level 2 sits above the battery voltage and so fires
 * continually (the firmware uses that once at boot to time its clock); at the
 * normal level 1 a healthy battery never trips it. Four trips in a row show
 * the "battery low" screen. */
static int nmi_active(void)
{
  return (s.io[0x38] & 0x80) && (s.io[0x38] & 3) == 2;
}

static uint64_t nmi_period(void)
{
  return T2;
}

int cn_probe(const uint8_t *r, size_t len)
{
  uint16_t rst, nmi, irq;
  if (len != 512 * 1024)
    return 0;
  rst = (uint16_t)(r[0x7FFC] | r[0x7FFD] << 8);
  nmi = (uint16_t)(r[0x7FFA] | r[0x7FFB] << 8);
  irq = (uint16_t)(r[0x7FFE] | r[0x7FFF] << 8);
  if (rst < 0xC000 || nmi < 0xC000 || irq < 0xC000 || rst == 0xFFFF)
    return 0;
  /* the reset code starts with SEI / CLD in some order */
  if (r[0x4000 + rst - 0xC000] != 0x78 && r[0x4000 + rst - 0xC000] != 0xD8)
    return 0;
  return 1;
}

int cn_init(const uint8_t *r, size_t len)
{
  cn_deinit();
  cur = 0;
  rom = (uint8_t *)malloc(len);
  if (!rom)
    return 0;
  memcpy(rom, r, len);
  rom_len = len;
  pages = (unsigned)(len / PAGE);
  cn_reset();
  return 1;
}

void cn_deinit(void)
{
  int i;
  for (i = 0; i < 2; i++) {
    st[i].magic = 0;
    free(roms[i]);
    roms[i] = NULL;
    rom_lens[i] = 0;
  }
  cur = 0;
  ir_linked = 0;
}

void cn_select(int which)
{
  cur = which ? 1 : 0;
}

int cn_partner_init(const uint8_t *r, size_t len)
{
  int was = cur;
  if (!cn_probe(r, len))
    return 0;
  cur = 1;
  free(rom);
  rom = (uint8_t *)malloc(len);
  if (!rom) {
    cur = was;
    return 0;
  }
  memcpy(rom, r, len);
  rom_len = len;
  pages = (unsigned)(len / PAGE);
  s.magic = 0;
  cn_reset();
  cur = was;
  return 1;
}

void cn_link_start(void)
{
  ir_base[0] = st[0].now;
  ir_base[1] = st[1].now;
  ir_lit[0] = ir_lit[1] = 0;
  ir_clock = 0;
  ir_linked = roms[0] && roms[1];
  if (getenv("CN_IRLOG")) fprintf(stderr, "IR link start %d\n", ir_linked);
}

void cn_link_stop(void)
{
  ir_linked = 0;
}

static void run_to(uint64_t end);

#define IR_SLICE 24 /* cycles each console runs before the other catches up */

void cn_run_pair(uint64_t cycles)
{
  uint64_t done = 0;
  int was = cur;
  if (!ir_linked) {
    cn_run(cycles);
    return;
  }
  /* each console runs to the same link time, so instruction overshoot
     never lets one drift ahead of the other */
  while (done < cycles) {
    uint64_t n = cycles - done < IR_SLICE ? cycles - done : IR_SLICE;
    ir_clock += n;
    cur = 0;
    run_to(ir_base[0] + ir_clock);
    cur = 1;
    run_to(ir_base[1] + ir_clock);
    done += n;
  }
  cur = was;
}

void cn_reset(void)
{
  static uint8_t keep[EE_SIZE];
  int had = s.magic == CN_MAGIC;
  if (had)
    memcpy(keep, s.eeprom, EE_SIZE);
  memset(&s, 0, sizeof(s));
  s.magic = CN_MAGIC;
  s.cpu.read = bus_read;
  s.cpu.write = bus_write;
  s.next32 = T32;
  s.next64 = T64;
  s.next2 = T2;
  s.i2c.out = 1;
  s.i2c.scl = 1;
  s.i2c.sda_in = 1;
  if (had)
    memcpy(s.eeprom, keep, EE_SIZE);
  else
    memset(s.eeprom, 0xFF, sizeof(s.eeprom));
#ifdef CN_DEBUG
  if (getenv("CN_COV")) {
    cov_on = sscanf(getenv("CN_COV"), "%lf,%lf,%lf,%lf", &cov_a0, &cov_a1, &cov_b0, &cov_b1) == 4;
  if (cov_on) {
    static int registered;
    if (!registered++) atexit(cn_cov_dump);
  }
  }
  if (getenv("CN_PC"))
    dbg_pc = (unsigned)strtol(getenv("CN_PC"), NULL, 16);
#endif
  if (i2c_log < 0)
    i2c_log = getenv("CN_I2CLOG") ? atoi(getenv("CN_I2CLOG")) : 0;
  m6502_reset(&s.cpu);
}

void cn_set_buttons(unsigned mask)
{
  s.keys = (uint8_t)(mask & 7);
}

static uint64_t next_event(void)
{
  uint64_t n = s.next32;
  if (s.next64 < n) n = s.next64;
  if (s.next2 < n) n = s.next2;
  if (nmi_active() && s.nextnmi < n) n = s.nextnmi;
  return n;
}

static void events(void)
{
  if (s.now >= s.next32) { s.ist |= 0x20; s.next32 += T32; }
  if (s.now >= s.next64) { s.ist |= 0x08; s.next64 += T64; }
  if (s.now >= s.next2) { s.ist |= 0x04; s.next2 += T2; }
  if (nmi_active()) {
    if (s.now >= s.nextnmi) {
      if (s.nextnmi)
        m6502_nmi(&s.cpu, 0xFFFA);
      s.nextnmi = s.now + nmi_period();
    }
  } else {
    s.nextnmi = 0;
  }
  if ((s.ist & s.ien) && !(s.cpu.p & M6502_I))
    m6502_irq(&s.cpu, 0xFFFE);
}

/* The firmware waits for its tick with "LDA zp / BEQ *-2"; skip to the next
 * interrupt instead of spinning. */
static int idle_loop(void)
{
  uint16_t pc = s.cpu.pc;
  uint8_t zp;
  if (s.cpu.p & M6502_I || pc < 0xC000 || pc > 0xFFFC)
    return 0;
  if (bus_read(0, pc) != 0xA5 || bus_read(0, (uint16_t)(pc + 2)) != 0xF0 ||
      bus_read(0, (uint16_t)(pc + 3)) != 0xFC)
    return 0;
  zp = bus_read(0, (uint16_t)(pc + 1));
  return zp >= 0x40 && s.ram[zp] == 0;
}

void cn_run(uint64_t cycles)
{
  run_to(s.now + cycles);
}

static void run_to(uint64_t end)
{
  if (!rom)
    return;
  while (s.now < end) {
    if (idle_loop()) {
      uint64_t n = next_event();
      s.now = n < end ? n : end;
    } else {
#ifdef CN_DEBUG
      if (dbg_pc && s.cpu.pc == dbg_pc) {
        unsigned i;
        fprintf(stderr, "@%04X b%u A=%02X X=%02X Y=%02X S=%02X zp40:", s.cpu.pc, s.bank, s.cpu.a, s.cpu.x, s.cpu.y, s.cpu.s);
        for (i = 0x40; i < 0x60; i++) fprintf(stderr, " %02X", s.ram[i]);
        fprintf(stderr, " 70=%02X 71=%02X 6A=%02X 67=%02X 76=%02X 4F8=%02X 4F9=%02X 4FE=%02X 4FF=%02X", s.ram[0x70], s.ram[0x71], s.ram[0x6A], s.ram[0x67], s.ram[0x76], s.ram[0x4F8], s.ram[0x4F9], s.ram[0x4FE], s.ram[0x4FF]);
        fprintf(stderr, " stack:");
        for (i = s.cpu.s + 1u; i < 0x100 && i < s.cpu.s + 13u; i++) fprintf(stderr, " %02X", s.ram[0x100 + i]);
        fprintf(stderr, "\n");
      }
      {
        /* CN_TRACE=t0,t1: every instruction (bank:pc A X Y) in that window */
        static int tr = -1;
        static double t0, t1;
        static uint64_t tbase = (uint64_t)-1;
        if (tr < 0)
          tr = getenv("CN_TRACE") && sscanf(getenv("CN_TRACE"), "%lf,%lf", &t0, &t1) == 2;
        if (tr) {
          double tt;
          if (tbase == (uint64_t)-1) tbase = s.now;
          tt = (double)(s.now - tbase) / CN_FCPU;
          if (tt >= t0 && tt < t1)
            fprintf(stderr, "T %X:%04X A=%02X X=%02X Y=%02X\n", s.cpu.pc >= 0x4000 && s.cpu.pc < 0xC000 ? (s.bank & 15) : 16, s.cpu.pc, s.cpu.a, s.cpu.x, s.cpu.y);
        }
      }
      if (cov_on) {
        static uint64_t cov_base = (uint64_t)-1;
        double tt;
        if (cov_base == (uint64_t)-1) cov_base = s.now; /* windows count from the first run */
        tt = (double)(s.now - cov_base) / CN_FCPU;
        unsigned key = (s.cpu.pc >= 0x4000 && s.cpu.pc < 0xC000 ? (s.bank & 15) : 16) * 0x10000u + s.cpu.pc;
        if (tt >= cov_a0 && tt < cov_a1) cov[key] |= 1;
        if (tt >= cov_b0 && tt < cov_b1) cov[key] |= 2;
      }
#endif
      s.now += (uint64_t)m6502_step(&s.cpu);
    }
    events();
  }
}

uint64_t cn_run_budget(uint64_t cycles, unsigned max_ms)
{
  uint64_t done = 0, chunk = CN_FCPU / 16;
  clock_t start = clock();
  while (done < cycles) {
    uint64_t n = cycles - done < chunk ? cycles - done : chunk;
    cn_run(n);
    done += n;
    if ((uint64_t)(clock() - start) * 1000 / CLOCKS_PER_SEC >= max_ms)
      break;
  }
  return done;
}

/* LCD RAM layout as written by the firmware's blitter: logical rows 0-7 at
 * line stride 16 (bytes 0-3, bit-reversed), rows 8-15 counting down from line
 * 15, rows 16-31 the same in bytes 7..4 and mirrored vertically. */
void cn_lcd(uint8_t pix[CN_LCD_H][CN_LCD_W])
{
  static const uint8_t T[32] = {
    0x00, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0xf0, 0xe0, 0xd0, 0xc0, 0xb0, 0xa0, 0x90, 0x80,
    0x07, 0x17, 0x27, 0x37, 0x47, 0x57, 0x67, 0x77, 0xf7, 0xe7, 0xd7, 0xc7, 0xb7, 0xa7, 0x97, 0x87
  };
  const uint8_t *f = s.ram + 0x3E00;
  unsigned r, k;
  for (r = 0; r < 32; r++) {
    uint8_t b[4];
    unsigned x = T[r], y = r < 16 ? r : 47 - r;
    if (x & 4) {
      b[0] = f[x]; b[1] = f[x - 1]; b[2] = f[x - 2]; b[3] = f[x - 3];
    } else {
      b[0] = rev8(f[x]); b[1] = rev8(f[x + 1]); b[2] = rev8(f[x + 2]); b[3] = rev8(f[x + 3]);
    }
    for (k = 0; k < 32; k++)
      pix[y][k] = (uint8_t)((b[k >> 3] >> (7 - (k & 7))) & 1);
  }
}

int cn_tone(double *hz)
{
  unsigned period = (unsigned)(0x10000 - (s.io[0x10] | s.io[0x11] << 8));
  if (!(s.io[0x0F] & 0x20) || !s.io[0x13] || period < 64 || period >= 0xF000)
    return 0;
  *hz = (double)CN_FCPU / 2.0 / period;
  return 1;
}

size_t cn_state_size(void)
{
  return sizeof(s);
}

void cn_state_save(uint8_t *out)
{
  memcpy(out, &s, sizeof(s));
}

int cn_state_load(const uint8_t *in, size_t len)
{
  cn_state_t tmp;
  if (len < sizeof(s))
    return 0;
  memcpy(&tmp, in, sizeof(tmp));
  if (tmp.magic != CN_MAGIC)
    return 0;
  s = tmp;
  /* saves made before the tone timer could be read back booted with a clock
     calibration of 0, which leaves the infrared thresholds at 0; put in the
     values the nominal clock gives */
  if (!s.ram[0x16C] && !s.ram[0x16D] && !s.ram[0x16E] && !s.ram[0x16F]) {
    s.ram[0x16C] = 0x7A;
    s.ram[0x16D] = 0xB8;
    s.ram[0x16E] = 0xDF;
    s.ram[0x16F] = 0xD4;
    s.ram[0x3A4] = 0xE8;
    s.ram[0x3A5] = 0x03;
  }
  s.cpu.read = bus_read;
  s.cpu.write = bus_write;
  s.cpu.user = NULL;
  return 1;
}

/* test hook: poke the Connection's RAM (test/drive.c "cnpoke") */
void cn_test_poke(uint16_t addr, uint8_t v)
{
  if (addr < 0x4000)
    s.ram[addr] = v;
}

uint8_t cn_test_peek(uint16_t addr)
{
  return addr < 0x40 ? s.io[addr] : addr < 0x4000 ? s.ram[addr] : 0;
}

#ifdef CN_DEBUG
uint8_t *cn_debug_ram(void);
uint8_t *cn_debug_ram(void)
{
  return s.ram;
}
#endif
