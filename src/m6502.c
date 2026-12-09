/* Small NMOS 6502 interpreter written for this core.
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3. */
#include "m6502.h"

#define RD(a)    c->read(c->user, (uint16_t)(a))
#define WR(a, v) c->write(c->user, (uint16_t)(a), (uint8_t)(v))

static uint16_t rd16(m6502_t *c, uint16_t a)
{
  return (uint16_t)(RD(a) | (RD((uint16_t)(a + 1)) << 8));
}

/* JMP (ind) page wrap bug of the NMOS part */
static uint16_t rd16_bug(m6502_t *c, uint16_t a)
{
  uint16_t hi = (uint16_t)((a & 0xFF00) | ((a + 1) & 0x00FF));
  return (uint16_t)(RD(a) | (RD(hi) << 8));
}

static void push(m6502_t *c, uint8_t v) { WR(0x100 | c->s, v); c->s--; }
static uint8_t pop(m6502_t *c) { c->s++; return RD(0x100 | c->s); }

static void setnz(m6502_t *c, uint8_t v)
{
  c->p = (uint8_t)((c->p & ~(M6502_N | M6502_Z)) | (v & 0x80) | (v ? 0 : M6502_Z));
}

static uint8_t fetch(m6502_t *c) { return RD(c->pc++); }
static uint16_t fetch16(m6502_t *c) { uint16_t v = rd16(c, c->pc); c->pc += 2; return v; }

void m6502_reset(m6502_t *c)
{
  c->a = c->x = c->y = 0;
  c->s = 0xFD;
  c->p = M6502_I | M6502_U;
  c->pc = rd16(c, 0xFFFC);
}

int m6502_irq(m6502_t *c, uint16_t vector)
{
  if (c->p & M6502_I)
    return 0;
  push(c, (uint8_t)(c->pc >> 8));
  push(c, (uint8_t)c->pc);
  push(c, (uint8_t)((c->p & ~M6502_B) | M6502_U));
  c->p |= M6502_I;
  c->pc = rd16(c, vector);
  return 1;
}

void m6502_nmi(m6502_t *c, uint16_t vector)
{
  push(c, (uint8_t)(c->pc >> 8));
  push(c, (uint8_t)c->pc);
  push(c, (uint8_t)((c->p & ~M6502_B) | M6502_U));
  c->p |= M6502_I;
  c->pc = rd16(c, vector);
}

static void adc(m6502_t *c, uint8_t v)
{
  unsigned carry = c->p & M6502_C;
  if (c->p & M6502_D) {
    unsigned lo = (c->a & 0x0F) + (v & 0x0F) + carry;
    unsigned hi = (c->a >> 4) + (v >> 4);
    unsigned bin = (unsigned)c->a + v + carry;
    if (lo > 9) { lo += 6; hi++; }
    c->p &= (uint8_t)~(M6502_Z | M6502_N | M6502_V | M6502_C);
    if (!(bin & 0xFF)) c->p |= M6502_Z;
    if (hi & 0x08) c->p |= M6502_N;
    if (~(c->a ^ v) & (c->a ^ (hi << 4)) & 0x80) c->p |= M6502_V;
    if (hi > 9) hi += 6;
    if (hi > 15) c->p |= M6502_C;
    c->a = (uint8_t)((hi << 4) | (lo & 0x0F));
  } else {
    unsigned r = (unsigned)c->a + v + carry;
    c->p &= (uint8_t)~(M6502_V | M6502_C);
    if (~(c->a ^ v) & (c->a ^ r) & 0x80) c->p |= M6502_V;
    if (r > 0xFF) c->p |= M6502_C;
    c->a = (uint8_t)r;
    setnz(c, c->a);
  }
}

static void sbc(m6502_t *c, uint8_t v)
{
  unsigned borrow = (c->p & M6502_C) ? 0 : 1;
  unsigned r = (unsigned)c->a - v - borrow;
  uint8_t flags = c->p & (uint8_t)~(M6502_V | M6502_C | M6502_N | M6502_Z);
  if ((c->a ^ v) & (c->a ^ r) & 0x80) flags |= M6502_V;
  if (r < 0x100) flags |= M6502_C;
  if (!(r & 0xFF)) flags |= M6502_Z;
  if (r & 0x80) flags |= M6502_N;
  if (c->p & M6502_D) {
    int lo = (c->a & 0x0F) - (v & 0x0F) - (int)borrow;
    int hi = (c->a >> 4) - (v >> 4);
    if (lo < 0) { lo -= 6; hi--; }
    if (hi < 0) hi -= 6;
    c->a = (uint8_t)(((hi & 0x0F) << 4) | (lo & 0x0F));
  } else {
    c->a = (uint8_t)r;
  }
  c->p = flags;
}

static void cmp(m6502_t *c, uint8_t reg, uint8_t v)
{
  unsigned r = (unsigned)reg - v;
  c->p = (uint8_t)((c->p & ~M6502_C) | (reg >= v ? M6502_C : 0));
  setnz(c, (uint8_t)r);
}

static uint8_t asl(m6502_t *c, uint8_t v)
{
  c->p = (uint8_t)((c->p & ~M6502_C) | (v >> 7));
  v = (uint8_t)(v << 1);
  setnz(c, v);
  return v;
}
static uint8_t lsr(m6502_t *c, uint8_t v)
{
  c->p = (uint8_t)((c->p & ~M6502_C) | (v & 1));
  v >>= 1;
  setnz(c, v);
  return v;
}
static uint8_t rol(m6502_t *c, uint8_t v)
{
  uint8_t r = (uint8_t)((v << 1) | (c->p & M6502_C));
  c->p = (uint8_t)((c->p & ~M6502_C) | (v >> 7));
  setnz(c, r);
  return r;
}
static uint8_t ror(m6502_t *c, uint8_t v)
{
  uint8_t r = (uint8_t)((v >> 1) | ((c->p & M6502_C) << 7));
  c->p = (uint8_t)((c->p & ~M6502_C) | (v & 1));
  setnz(c, r);
  return r;
}

static int branch(m6502_t *c, int cond)
{
  int8_t off = (int8_t)fetch(c);
  if (!cond)
    return 2;
  {
    uint16_t old = c->pc;
    c->pc = (uint16_t)(c->pc + off);
    return ((old ^ c->pc) & 0xFF00) ? 4 : 3;
  }
}

/* Addressing modes: compute effective address, add page-cross penalty to *extra. */
static uint16_t a_zp(m6502_t *c) { return fetch(c); }
static uint16_t a_zpx(m6502_t *c) { return (uint8_t)(fetch(c) + c->x); }
static uint16_t a_zpy(m6502_t *c) { return (uint8_t)(fetch(c) + c->y); }
static uint16_t a_abs(m6502_t *c) { return fetch16(c); }
static uint16_t a_absx(m6502_t *c, int *extra)
{
  uint16_t b = fetch16(c), a = (uint16_t)(b + c->x);
  if (extra && ((a ^ b) & 0xFF00)) (*extra)++;
  return a;
}
static uint16_t a_absy(m6502_t *c, int *extra)
{
  uint16_t b = fetch16(c), a = (uint16_t)(b + c->y);
  if (extra && ((a ^ b) & 0xFF00)) (*extra)++;
  return a;
}
static uint16_t a_indx(m6502_t *c)
{
  uint8_t z = (uint8_t)(fetch(c) + c->x);
  return (uint16_t)(RD(z) | (RD((uint8_t)(z + 1)) << 8));
}
static uint16_t a_indy(m6502_t *c, int *extra)
{
  uint8_t z = fetch(c);
  uint16_t b = (uint16_t)(RD(z) | (RD((uint8_t)(z + 1)) << 8));
  uint16_t a = (uint16_t)(b + c->y);
  if (extra && ((a ^ b) & 0xFF00)) (*extra)++;
  return a;
}

/* Effective address for the common "group 1" column layout. */
static uint16_t g1_addr(m6502_t *c, uint8_t op, int *cyc, int *extra, int store)
{
  switch ((op >> 2) & 7) {
  case 0: *cyc = 6; return a_indx(c);
  case 1: *cyc = 3; return a_zp(c);
  case 3: *cyc = 4; return a_abs(c);
  case 4: *cyc = store ? 6 : 5; return a_indy(c, store ? 0 : extra);
  case 5: *cyc = 4; return a_zpx(c);
  case 6: *cyc = store ? 5 : 4; return a_absy(c, store ? 0 : extra);
  case 7: *cyc = store ? 5 : 4; return a_absx(c, store ? 0 : extra);
  }
  return 0;
}

int m6502_step(m6502_t *c)
{
  uint8_t op = fetch(c), v;
  uint16_t a;
  int cyc = 2, extra = 0;

  switch (op) {
  /* ---- group 1: ORA AND EOR ADC STA LDA CMP SBC ---- */
  case 0x09: setnz(c, c->a |= fetch(c)); return 2;
  case 0x29: setnz(c, c->a &= fetch(c)); return 2;
  case 0x49: setnz(c, c->a ^= fetch(c)); return 2;
  case 0x69: adc(c, fetch(c)); return 2;
  case 0xA9: setnz(c, c->a = fetch(c)); return 2;
  case 0xC9: cmp(c, c->a, fetch(c)); return 2;
  case 0xE9: sbc(c, fetch(c)); return 2;
  case 0x01: case 0x05: case 0x0D: case 0x11: case 0x15: case 0x19: case 0x1D:
    a = g1_addr(c, op, &cyc, &extra, 0); setnz(c, c->a |= RD(a)); return cyc + extra;
  case 0x21: case 0x25: case 0x2D: case 0x31: case 0x35: case 0x39: case 0x3D:
    a = g1_addr(c, op, &cyc, &extra, 0); setnz(c, c->a &= RD(a)); return cyc + extra;
  case 0x41: case 0x45: case 0x4D: case 0x51: case 0x55: case 0x59: case 0x5D:
    a = g1_addr(c, op, &cyc, &extra, 0); setnz(c, c->a ^= RD(a)); return cyc + extra;
  case 0x61: case 0x65: case 0x6D: case 0x71: case 0x75: case 0x79: case 0x7D:
    a = g1_addr(c, op, &cyc, &extra, 0); adc(c, RD(a)); return cyc + extra;
  case 0x81: case 0x85: case 0x8D: case 0x91: case 0x95: case 0x99: case 0x9D:
    a = g1_addr(c, op, &cyc, &extra, 1); WR(a, c->a); return cyc;
  case 0xA1: case 0xA5: case 0xAD: case 0xB1: case 0xB5: case 0xB9: case 0xBD:
    a = g1_addr(c, op, &cyc, &extra, 0); setnz(c, c->a = RD(a)); return cyc + extra;
  case 0xC1: case 0xC5: case 0xCD: case 0xD1: case 0xD5: case 0xD9: case 0xDD:
    a = g1_addr(c, op, &cyc, &extra, 0); cmp(c, c->a, RD(a)); return cyc + extra;
  case 0xE1: case 0xE5: case 0xED: case 0xF1: case 0xF5: case 0xF9: case 0xFD:
    a = g1_addr(c, op, &cyc, &extra, 0); sbc(c, RD(a)); return cyc + extra;

  /* ---- shifts / inc / dec ---- */
  case 0x0A: c->a = asl(c, c->a); return 2;
  case 0x4A: c->a = lsr(c, c->a); return 2;
  case 0x2A: c->a = rol(c, c->a); return 2;
  case 0x6A: c->a = ror(c, c->a); return 2;
  case 0x06: case 0x16: case 0x0E: case 0x1E:
  case 0x46: case 0x56: case 0x4E: case 0x5E:
  case 0x26: case 0x36: case 0x2E: case 0x3E:
  case 0x66: case 0x76: case 0x6E: case 0x7E:
  case 0xC6: case 0xD6: case 0xCE: case 0xDE:
  case 0xE6: case 0xF6: case 0xEE: case 0xFE:
    switch (op & 0x1C) {
    case 0x04: a = a_zp(c); cyc = 5; break;
    case 0x14: a = a_zpx(c); cyc = 6; break;
    case 0x0C: a = a_abs(c); cyc = 6; break;
    default: a = a_absx(c, 0); cyc = 7; break;
    }
    v = RD(a);
    switch (op & 0xE0) {
    case 0x00: v = asl(c, v); break;
    case 0x40: v = lsr(c, v); break;
    case 0x20: v = rol(c, v); break;
    case 0x60: v = ror(c, v); break;
    case 0xC0: v--; setnz(c, v); break;
    default: v++; setnz(c, v); break;
    }
    WR(a, v);
    return cyc;

  /* ---- loads / stores X Y ---- */
  case 0xA2: setnz(c, c->x = fetch(c)); return 2;
  case 0xA6: setnz(c, c->x = RD(a_zp(c))); return 3;
  case 0xB6: setnz(c, c->x = RD(a_zpy(c))); return 4;
  case 0xAE: setnz(c, c->x = RD(a_abs(c))); return 4;
  case 0xBE: a = a_absy(c, &extra); setnz(c, c->x = RD(a)); return 4 + extra;
  case 0xA0: setnz(c, c->y = fetch(c)); return 2;
  case 0xA4: setnz(c, c->y = RD(a_zp(c))); return 3;
  case 0xB4: setnz(c, c->y = RD(a_zpx(c))); return 4;
  case 0xAC: setnz(c, c->y = RD(a_abs(c))); return 4;
  case 0xBC: a = a_absx(c, &extra); setnz(c, c->y = RD(a)); return 4 + extra;
  case 0x86: WR(a_zp(c), c->x); return 3;
  case 0x96: WR(a_zpy(c), c->x); return 4;
  case 0x8E: WR(a_abs(c), c->x); return 4;
  case 0x84: WR(a_zp(c), c->y); return 3;
  case 0x94: WR(a_zpx(c), c->y); return 4;
  case 0x8C: WR(a_abs(c), c->y); return 4;

  /* ---- compares X Y, BIT ---- */
  case 0xE0: cmp(c, c->x, fetch(c)); return 2;
  case 0xE4: cmp(c, c->x, RD(a_zp(c))); return 3;
  case 0xEC: cmp(c, c->x, RD(a_abs(c))); return 4;
  case 0xC0: cmp(c, c->y, fetch(c)); return 2;
  case 0xC4: cmp(c, c->y, RD(a_zp(c))); return 3;
  case 0xCC: cmp(c, c->y, RD(a_abs(c))); return 4;
  case 0x24: case 0x2C:
    v = RD(op == 0x24 ? a_zp(c) : a_abs(c));
    c->p = (uint8_t)((c->p & ~(M6502_N | M6502_V | M6502_Z)) | (v & 0xC0) | ((c->a & v) ? 0 : M6502_Z));
    return op == 0x24 ? 3 : 4;

  /* ---- register ops ---- */
  case 0xAA: setnz(c, c->x = c->a); return 2;
  case 0x8A: setnz(c, c->a = c->x); return 2;
  case 0xA8: setnz(c, c->y = c->a); return 2;
  case 0x98: setnz(c, c->a = c->y); return 2;
  case 0xBA: setnz(c, c->x = c->s); return 2;
  case 0x9A: c->s = c->x; return 2;
  case 0xE8: setnz(c, ++c->x); return 2;
  case 0xCA: setnz(c, --c->x); return 2;
  case 0xC8: setnz(c, ++c->y); return 2;
  case 0x88: setnz(c, --c->y); return 2;

  /* ---- stack ---- */
  case 0x48: push(c, c->a); return 3;
  case 0x68: setnz(c, c->a = pop(c)); return 4;
  case 0x08: push(c, (uint8_t)(c->p | M6502_B | M6502_U)); return 3;
  case 0x28: c->p = (uint8_t)((pop(c) & ~M6502_B) | M6502_U); return 4;

  /* ---- flags ---- */
  case 0x18: c->p &= (uint8_t)~M6502_C; return 2;
  case 0x38: c->p |= M6502_C; return 2;
  case 0x58: c->p &= (uint8_t)~M6502_I; return 2;
  case 0x78: c->p |= M6502_I; return 2;
  case 0xB8: c->p &= (uint8_t)~M6502_V; return 2;
  case 0xD8: c->p &= (uint8_t)~M6502_D; return 2;
  case 0xF8: c->p |= M6502_D; return 2;

  /* ---- branches ---- */
  case 0x10: return branch(c, !(c->p & M6502_N));
  case 0x30: return branch(c, c->p & M6502_N);
  case 0x50: return branch(c, !(c->p & M6502_V));
  case 0x70: return branch(c, c->p & M6502_V);
  case 0x90: return branch(c, !(c->p & M6502_C));
  case 0xB0: return branch(c, c->p & M6502_C);
  case 0xD0: return branch(c, !(c->p & M6502_Z));
  case 0xF0: return branch(c, c->p & M6502_Z);

  /* ---- jumps ---- */
  case 0x4C: c->pc = fetch16(c); return 3;
  case 0x6C: a = fetch16(c); c->pc = rd16_bug(c, a); return 5;
  case 0x20:
    a = fetch16(c);
    c->pc--;
    push(c, (uint8_t)(c->pc >> 8));
    push(c, (uint8_t)c->pc);
    c->pc = a;
    return 6;
  case 0x60:
    v = pop(c);
    c->pc = (uint16_t)(v | (pop(c) << 8));
    c->pc++;
    return 6;
  case 0x40:
    c->p = (uint8_t)((pop(c) & ~M6502_B) | M6502_U);
    c->pc = pop(c);
    c->pc |= (uint16_t)(pop(c) << 8);
    return 6;
  case 0x00: /* BRK */
    c->pc++;
    push(c, (uint8_t)(c->pc >> 8));
    push(c, (uint8_t)c->pc);
    push(c, (uint8_t)(c->p | M6502_B | M6502_U));
    c->p |= M6502_I;
    c->pc = rd16(c, 0xFFFE);
    return 7;
  case 0xEA: return 2;

  default:
    /* Undocumented opcodes: skip their operand bytes and carry on. */
    switch (op & 0x1F) {
    case 0x00: case 0x02: case 0x09: case 0x0B: case 0x04: case 0x14: case 0x01: case 0x03:
    case 0x05: case 0x06: case 0x07: case 0x11: case 0x13: case 0x15: case 0x16: case 0x17:
      c->pc++; break;
    case 0x0C: case 0x0D: case 0x0E: case 0x0F: case 0x19: case 0x1B: case 0x1C:
    case 0x1D: case 0x1E: case 0x1F:
      c->pc += 2; break;
    default: break;
    }
    return 2;
  }
}
