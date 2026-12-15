/*
 * NXP PN512 NFC front end (the Tamagotchi 4U's "touch" chip), driven over its
 * UART: the host sends an address byte (bit 7 set = read, bits 5-0 the
 * register) and, for a write, a data byte; the chip answers a read with the
 * register's value and a write with the address it wrote.
 *
 * What goes over the air is modelled one frame at a time: a frame one chip
 * sends (initiator or target) is picked up whole by the other one. The
 * ISO 14443A anticollision a target does by itself (AutoColl) is played out
 * here, from the NFCID and answers its Config command loaded.
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "pn512.h"

enum {
  R_COMMAND = 0x01, R_COMIEN, R_DIVIEN, R_COMIRQ, R_DIVIRQ, R_ERROR, R_STATUS1, R_STATUS2,
  R_FIFODATA, R_FIFOLEVEL, R_WATERLEVEL, R_CONTROL, R_BITFRAMING, R_COLL,
  R_MODE = 0x11, R_TXMODE, R_RXMODE, R_TXCONTROL, R_TXAUTO, R_TXSEL, R_RXSEL,
  R_RXTHRESH, R_DEMOD, R_FELNFC1, R_FELNFC2, R_MIFNFC, R_MANUALRCV, R_TYPEB, R_SERIALSPEED,
  R_CRCH = 0x21, R_CRCL, R_TMODE = 0x2A, R_TPRESCALER, R_TRELOADH, R_TRELOADL,
  R_TCOUNTH, R_TCOUNTL, R_VERSION = 0x37
};

/* ComIrqReg bits */
#define I_TX 0x40
#define I_RX 0x20
#define I_IDLE 0x10
#define I_HIALERT 0x08
#define I_LOALERT 0x04
#define I_ERR 0x02
#define I_TIMER 0x01
/* DivIrqReg bits */
#define D_MFINACT 0x10
#define D_CRC 0x04

static int pn_log = -1;
int pn_log_id;
#define LOG(...) do { if (pn_log) { fprintf(stderr, "%d ", pn_log_id); fprintf(stderr, __VA_ARGS__); } } while (0)

static const uint8_t defaults[64] = {
  [R_COMMAND] = 0x20, [R_COMIEN] = 0x80, [R_COMIRQ] = 0x14, [R_STATUS1] = 0x21,
  [R_WATERLEVEL] = 0x08, [R_CONTROL] = 0x10, [R_COLL] = 0xA0, [R_MODE] = 0x3B,
  [R_TXCONTROL] = 0x80, [R_TXSEL] = 0x10, [R_RXSEL] = 0x84, [R_RXTHRESH] = 0x84,
  [R_DEMOD] = 0x4D, [R_MIFNFC] = 0x62, [R_SERIALSPEED] = 0xEB, [R_CRCH] = 0xFF, [R_CRCL] = 0xFF,
  [0x23] = 0x88, [0x24] = 0x26, [0x25] = 0x87, [0x26] = 0x48, [0x27] = 0x88,
  [0x28] = 0x20, [0x29] = 0x20, [R_VERSION] = 0x82,
};

void pn_reset(pn512_t *p)
{
  if (pn_log < 0) pn_log = getenv("PNLOG") != NULL;
  memset(p, 0, sizeof(*p));
  memcpy(p->reg, defaults, sizeof(defaults));
}

static uint16_t crc_a(const uint8_t *d, int n, uint16_t c)
{
  int i;
  for (i = 0; i < n; i++) {
    uint8_t b = (uint8_t)(d[i] ^ (c & 0xFF));
    b ^= (uint8_t)(b << 4);
    c = (uint16_t)((c >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4));
  }
  return c;
}

static uint16_t crc_preset(const pn512_t *p)
{
  static const uint16_t pre[4] = { 0x0000, 0x6363, 0xA671, 0xFFFF };
  return pre[p->reg[R_MODE] & 3];
}

static void status_update(pn512_t *p)
{
  uint8_t s1 = (uint8_t)(p->reg[R_STATUS1] & 0x20); /* CRCReady */
  unsigned wl = p->reg[R_WATERLEVEL] & 0x3F;
  if (p->fn <= wl) s1 |= 0x01;               /* LoAlert */
  if (64 - p->fn <= wl) s1 |= 0x02;          /* HiAlert */
  if (p->timer_left) s1 |= 0x08;             /* TRunning */
  if (p->ext_rf) s1 |= 0x04;                 /* RFOn: someone else's field */
  if ((p->reg[R_COMIRQ] & p->reg[R_COMIEN] & 0x7F) || (p->reg[R_DIVIRQ] & p->reg[R_DIVIEN] & 0x1F))
    s1 |= 0x10;                              /* IRq */
  p->reg[R_STATUS1] = s1;
  p->reg[R_FIFOLEVEL] = p->fn;
}

int pn_irq(const pn512_t *p)
{
  int act = (p->reg[R_STATUS1] & 0x10) != 0;
  return (p->reg[R_COMIEN] & 0x80) ? !act : act; /* IRqInv */
}

static void irq(pn512_t *p, uint8_t com)
{
  p->reg[R_COMIRQ] |= com;
  status_update(p);
}

static uint32_t timer_period(const pn512_t *p)
{
  uint32_t pre = (uint32_t)((p->reg[R_TMODE] & 0x0F) << 8 | p->reg[R_TPRESCALER]);
  uint32_t rel = (uint32_t)(p->reg[R_TRELOADH] << 8 | p->reg[R_TRELOADL]);
  return (2 * pre + 1) * (rel + 1);
}

static void timer_start(pn512_t *p)
{
  p->timer_left = timer_period(p);
}

static void command_done(pn512_t *p)
{
  p->reg[R_COMMAND] = (uint8_t)(p->reg[R_COMMAND] & 0xF0);
  p->state = PN_IDLE;
  irq(p, I_IDLE);
}

static void transmit(pn512_t *p)
{
  pn_frame_t *f = &p->tx;
  memcpy(f->data, p->fifo, p->fn);
  f->len = p->fn;
  f->bits = (uint8_t)(p->reg[R_BITFRAMING] & 7);
  if (p->reg[R_TXMODE] & 0x80 && f->len + 2 <= PN_FRAME_MAX) {
    uint16_t c = crc_a(f->data, f->len, crc_preset(p));
    f->data[f->len++] = (uint8_t)c;
    f->data[f->len++] = (uint8_t)(c >> 8);
  }
  p->fn = 0;
  p->tx_ready = 1;
  if (pn_log) {
    int i;
    fprintf(stderr, "%d PN tx", pn_log_id);
    for (i = 0; i < f->len; i++) fprintf(stderr, " %02X", f->data[i]);
    fprintf(stderr, " bits=%d\n", f->bits);
  }
  p->reg[R_BITFRAMING] &= 0x7F;
  irq(p, I_TX);
  if (p->reg[R_TMODE] & 0x80)
    timer_start(p);
}

/* a frame arriving from the air */
static void receive(pn512_t *p, const pn_frame_t *f)
{
  int n = f->len;
  p->reg[R_ERROR] = 0;
  if (p->reg[R_RXMODE] & 0x80) {
    if (n < 2 || crc_a(f->data, n, crc_preset(p)) != 0) {
      p->reg[R_ERROR] |= 0x04; /* CRCErr */
    }
    if (n >= 2) n -= 2;
  }
  if (n > 64 - p->fn) n = 64 - p->fn;
  memcpy(p->fifo + p->fn, f->data, (size_t)n);
  p->fn = (uint8_t)(p->fn + n);
  p->reg[R_CONTROL] = (uint8_t)((p->reg[R_CONTROL] & ~7) | (f->bits & 7));
  p->timer_left = 0;
  if (pn_log) {
    int i;
    fprintf(stderr, "%d PN rx", pn_log_id);
    for (i = 0; i < f->len; i++) fprintf(stderr, " %02X", f->data[i]);
    fprintf(stderr, " err=%02X\n", p->reg[R_ERROR]);
  }
  irq(p, (uint8_t)(I_RX | (p->reg[R_ERROR] ? I_ERR : 0)));
}

static void run_command(pn512_t *p, uint8_t cmd)
{
  LOG("PN cmd %X fifo=%d\n", cmd, p->fn);
  switch (cmd) {
  case 0x0: /* Idle */
    p->state = PN_IDLE;
    p->timer_left = 0;
    break;
  case 0x1: /* Config: 25 bytes from the FIFO (or the FIFO is filled from them) */
    if (p->fn >= 25) {
      memcpy(p->cfg, p->fifo, 25);
      p->fn = 0;
    } else if (p->fn == 0) {
      memcpy(p->fifo, p->cfg, 25);
      p->fn = 25;
    }
    command_done(p);
    break;
  case 0x2: /* GenerateRandomID */
    { int i; for (i = 0; i < 10; i++) p->rid[i] = getenv("PNRID") ? (uint8_t)atoi(getenv("PNRID")) : (uint8_t)rand(); }
    command_done(p);
    break;
  case 0x3: /* CalcCRC */
    {
      uint16_t c = crc_a(p->fifo, p->fn, crc_preset(p));
      p->reg[R_CRCL] = (uint8_t)c;
      p->reg[R_CRCH] = (uint8_t)(c >> 8);
      p->fn = 0;
      p->reg[R_STATUS1] |= 0x20;
      p->reg[R_DIVIRQ] |= D_CRC;
      status_update(p);
    }
    break;
  case 0x4: /* Transmit */
    transmit(p);
    command_done(p);
    break;
  case 0x7: /* NoCmdChange */
    break;
  case 0x8: /* Receive */
    p->state = PN_RX_WAIT;
    break;
  case 0xC: /* Transceive: sends when StartSend is set */
    p->state = PN_TX_WAIT;
    if (p->reg[R_BITFRAMING] & 0x80) {
      transmit(p);
      p->state = PN_RX_WAIT;
    }
    break;
  case 0xD: /* AutoColl: wait as a target */
    p->state = PN_AUTOCOLL;
    p->selected = 0;
    break;
  case 0xF: /* SoftReset */
    {
      uint8_t cfg[25];
      memcpy(cfg, p->cfg, sizeof(cfg));
      pn_reset(p);
      memcpy(p->cfg, cfg, sizeof(cfg));
    }
    break;
  default:
    command_done(p);
    break;
  }
}

static uint8_t reg_read(pn512_t *p, uint8_t a)
{
  uint8_t v;
  if (a == R_FIFODATA) {
    v = p->fn ? p->fifo[0] : 0;
    if (p->fn) {
      memmove(p->fifo, p->fifo + 1, --p->fn);
      status_update(p);
    }
    return v;
  }
  if (a == R_TCOUNTH || a == R_TCOUNTL) {
    uint32_t pre = (uint32_t)((p->reg[R_TMODE] & 0x0F) << 8 | p->reg[R_TPRESCALER]);
    uint32_t c = p->timer_left / (2 * pre + 1);
    return (uint8_t)(a == R_TCOUNTH ? c >> 8 : c);
  }
  if (a == R_STATUS2) {
    /* ModemState: 0 idle, 1 wait for StartSend, 5 wait for data */
    static const uint8_t ms[] = { 0, 1, 5, 5, 5 };
    p->reg[a] = (uint8_t)((p->reg[a] & ~7) | ms[p->state]);
  }
  status_update(p);
  return p->reg[a];
}

static void reg_write(pn512_t *p, uint8_t a, uint8_t v)
{
  switch (a) {
  case R_COMMAND:
    p->reg[a] = (uint8_t)((p->reg[a] & 0x0F) | (v & 0x30));
    if ((v & 0x0F) != 0x7) {
      p->reg[a] = (uint8_t)((p->reg[a] & 0xF0) | (v & 0x0F));
      run_command(p, (uint8_t)(v & 0x0F));
    }
    return;
  case R_COMIRQ:
    if (v & 0x80) p->reg[a] |= (uint8_t)(v & 0x7F);
    else p->reg[a] &= (uint8_t)~v;
    status_update(p);
    return;
  case R_DIVIRQ:
    if (v & 0x80) p->reg[a] |= (uint8_t)(v & 0x7F);
    else p->reg[a] &= (uint8_t)~v;
    status_update(p);
    return;
  case R_FIFODATA:
    if (p->fn < 64) p->fifo[p->fn++] = v;
    status_update(p);
    return;
  case R_FIFOLEVEL:
    if (v & 0x80) p->fn = 0;
    status_update(p);
    return;
  case R_CONTROL:
    if (v & 0x80) p->timer_left = 0;      /* TStopNow */
    if (v & 0x40) timer_start(p);         /* TStartNow */
    if (v & 0x20) {                       /* WrNFCIDtoFIFO */
      int i;
      for (i = 0; i < 10 && p->fn < 64; i++)
        p->fifo[p->fn++] = p->rid[i];
      status_update(p);
    }
    p->reg[a] = (uint8_t)((p->reg[a] & 0x07) | (v & 0x30));
    return;
  case R_BITFRAMING:
    p->reg[a] = v;
    if ((v & 0x80) && (p->reg[R_COMMAND] & 0x0F) == 0xC && p->state == PN_TX_WAIT) {
      transmit(p);
      p->state = PN_RX_WAIT;
    }
    return;
  case R_STATUS1: case R_FIFOLEVEL + 0x30: case R_VERSION:
    return;
  default:
    p->reg[a] = v;
    if (a == R_COMIEN || a == R_DIVIEN || a == R_WATERLEVEL)
      status_update(p);
    return;
  }
}

void pn_uart_in(pn512_t *p, uint8_t b)
{
  if (p->want_data) {
    p->want_data = 0;
    LOG("PN w %02X <- %02X\n", p->addr, b);
    reg_write(p, p->addr, b);
    if (p->on < sizeof(p->out)) p->out[p->on++] = p->addr;
    return;
  }
  if (b & 0x80) {
    uint8_t v = reg_read(p, b & 0x3F);
    LOG("PN r %02X -> %02X\n", b & 0x3F, v);
    if (p->on < sizeof(p->out)) p->out[p->on++] = v;
    return;
  }
  p->addr = b & 0x3F;
  p->want_data = 1;
}

int pn_uart_out(pn512_t *p, uint8_t *b)
{
  if (p->oh >= p->on) {
    p->oh = p->on = 0;
    return 0;
  }
  *b = p->out[p->oh++];
  return 1;
}

void pn_tick(pn512_t *p, uint32_t ticks)
{
  p->clock += ticks;
  if (!p->timer_left)
    return;
  if (p->timer_left > ticks) {
    p->timer_left -= ticks;
    return;
  }
  p->timer_left = 0;
  irq(p, I_TIMER);
}

/* ------------------------------------------------------------------------- */
/* the air                                                                   */
/* ------------------------------------------------------------------------- */

int pn_field(const pn512_t *p)
{
  return (p->reg[R_TXCONTROL] & 3) != 0;
}

int pn_pop_tx(pn512_t *p, pn_frame_t *f)
{
  if (!p->tx_ready)
    return 0;
  p->tx_ready = 0;
  *f = p->tx;
  return 1;
}

int pn_listening(const pn512_t *p)
{
  return p->state == PN_RX_WAIT || p->state == PN_AUTOCOLL;
}

void pn_rx_frame(pn512_t *p, const pn_frame_t *f)
{
  receive(p, f);
  if ((p->reg[R_COMMAND] & 0x0F) == 0x8)
    command_done(p);
  else if ((p->reg[R_COMMAND] & 0x0F) == 0xC)
    p->state = PN_TX_WAIT;
}

void pn_ext_field(pn512_t *p, int on)
{
  {
    /* debug: PNEXTRF=ms puts an outside field on for that long, then off */
    static long fake = -2;
    static uint64_t t0;
    if (fake == -2) fake = getenv("PNEXTRF") ? atol(getenv("PNEXTRF")) : -1;
    if (fake > 0) {
      if (!t0) t0 = p->clock + 1;
      if (p->clock - t0 < (uint64_t)fake * 13560) on = 1;
      else { fake = -1; LOG("PN fake field off\n"); }
    }
  }
  if (on == p->ext_rf)
    return;
  p->ext_rf = (uint8_t)on;
  p->reg[R_DIVIRQ] |= on ? 0x02 : 0x01; /* RfOnIRq / RfOffIRq */
  LOG("PN outside field %s\n", on ? "on" : "off");
  status_update(p);
}
