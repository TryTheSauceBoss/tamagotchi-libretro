/*
 * ARMv5TE interpreter (ARM and Thumb instruction sets), written for this core.
 *
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3.
 */
#include "arm9.h"

#include <string.h>

#define R c->r
#define PCREG 15

static inline uint32_t rd32(arm9_t *c, uint32_t a)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  uint32_t v;
  a &= ~3u;
  if (p) { memcpy(&v, p + (a & 0xFFF), 4); return v; }
  return c->rd32(c->user, a);
}
static inline uint16_t rd16(arm9_t *c, uint32_t a)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  uint16_t v;
  a &= ~1u;
  if (p) { memcpy(&v, p + (a & 0xFFF), 2); return v; }
  return c->rd16(c->user, a);
}
static inline uint8_t rd8(arm9_t *c, uint32_t a)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  if (p) return p[a & 0xFFF];
  return c->rd8(c->user, a);
}
static inline void wr32(arm9_t *c, uint32_t a, uint32_t v)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  a &= ~3u;
  if (p) { memcpy(p + (a & 0xFFF), &v, 4); return; }
  c->wr32(c->user, a, v);
}
static inline void wr16(arm9_t *c, uint32_t a, uint16_t v)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  a &= ~1u;
  if (p) { memcpy(p + (a & 0xFFF), &v, 2); return; }
  c->wr16(c->user, a, v);
}
static inline void wr8(arm9_t *c, uint32_t a, uint8_t v)
{
  uint8_t *p = c->page ? c->page[a >> 12] : NULL;
  if (p) { p[a & 0xFFF] = v; return; }
  c->wr8(c->user, a, v);
}

/* Unaligned word loads rotate (ARMv5 behaviour). */
static inline uint32_t ldr_rot(arm9_t *c, uint32_t a)
{
  uint32_t v = rd32(c, a), sh = (a & 3) * 8;
  return sh ? (v >> sh) | (v << (32 - sh)) : v;
}

static int bank_of(uint32_t mode)
{
  switch (mode & 0x1F) {
  case ARM_FIQ: return 1;
  case ARM_IRQ: return 2;
  case ARM_SVC: return 3;
  case ARM_ABT: return 4;
  case ARM_UND: return 5;
  default: return 0;
  }
}

void arm9_set_mode(arm9_t *c, uint32_t mode)
{
  int from = bank_of(c->cpsr), to = bank_of(mode);
  mode &= 0x1F;
  if (from != to) {
    c->bank_r13[from] = R[13];
    c->bank_r14[from] = R[14];
    if (from == 1) {
      memcpy(c->fiq_r8_12, &R[8], sizeof(c->fiq_r8_12));
      memcpy(&R[8], c->usr_r8_12, sizeof(c->usr_r8_12));
    }
    if (to == 1) {
      memcpy(c->usr_r8_12, &R[8], sizeof(c->usr_r8_12));
      memcpy(&R[8], c->fiq_r8_12, sizeof(c->fiq_r8_12));
    }
    R[13] = c->bank_r13[to];
    R[14] = c->bank_r14[to];
  }
  c->cpsr = (c->cpsr & ~0x1Fu) | mode;
}

static void set_cpsr(arm9_t *c, uint32_t v)
{
  arm9_set_mode(c, v & 0x1F);
  c->cpsr = v;
}

static uint32_t *spsr_ptr(arm9_t *c)
{
  int b = bank_of(c->cpsr);
  return b ? &c->spsr[b] : NULL;
}

static void exception(arm9_t *c, uint32_t mode, uint32_t vec, uint32_t ret, int mask_fiq)
{
  uint32_t old = c->cpsr;
  arm9_set_mode(c, mode);
  c->spsr[bank_of(mode)] = old;
  R[14] = ret;
  c->cpsr &= ~ARM_T;
  c->cpsr |= ARM_I;
  if (mask_fiq) c->cpsr |= ARM_F;
  R[15] = c->cp15_vbase + vec;
  c->halted = 0;
}

void arm9_reset(arm9_t *c, uint32_t pc)
{
  memset(c->r, 0, sizeof(c->r));
  memset(c->bank_r13, 0, sizeof(c->bank_r13));
  memset(c->bank_r14, 0, sizeof(c->bank_r14));
  memset(c->spsr, 0, sizeof(c->spsr));
  c->cpsr = ARM_SVC | ARM_I | ARM_F;
  c->halted = 0;
  R[15] = pc;
}

int arm9_irq(arm9_t *c)
{
  if (c->cpsr & ARM_I) {
    return 0;
  }
  /* return address is the next instruction + 4 (handlers use SUBS pc, lr, #4) */
  exception(c, ARM_IRQ, 0x18, R[15] + 4, 0);
  return 1;
}

int arm9_fiq(arm9_t *c)
{
  if (c->cpsr & ARM_F)
    return 0;
  exception(c, ARM_FIQ, 0x1C, R[15] + 4, 1);
  return 1;
}

static inline int cond_ok(uint32_t cpsr, unsigned cond)
{
  unsigned n = cpsr >> 31, z = (cpsr >> 30) & 1, cc = (cpsr >> 29) & 1, v = (cpsr >> 28) & 1;
  switch (cond) {
  case 0: return z;
  case 1: return !z;
  case 2: return cc;
  case 3: return !cc;
  case 4: return n;
  case 5: return !n;
  case 6: return v;
  case 7: return !v;
  case 8: return cc && !z;
  case 9: return !cc || z;
  case 10: return n == v;
  case 11: return n != v;
  case 12: return !z && n == v;
  case 13: return z || n != v;
  case 14: return 1;
  default: return 0;
  }
}

static inline void set_nz(arm9_t *c, uint32_t v)
{
  c->cpsr = (c->cpsr & ~(ARM_N | ARM_Z)) | (v & ARM_N) | (v ? 0 : ARM_Z);
}

static inline uint32_t add_flags(arm9_t *c, uint32_t a, uint32_t b, uint32_t cin, int s)
{
  uint64_t r = (uint64_t)a + b + cin;
  uint32_t v = (uint32_t)r;
  if (s) {
    c->cpsr &= ~(ARM_N | ARM_Z | ARM_C | ARM_V);
    c->cpsr |= (v & ARM_N) | (v ? 0 : ARM_Z) | ((r >> 32) ? ARM_C : 0) |
               (((~(a ^ b) & (a ^ v)) >> 31) ? ARM_V : 0);
  }
  return v;
}

/* a - b - !cin with ARM carry (C = no borrow) */
static inline uint32_t sub_flags(arm9_t *c, uint32_t a, uint32_t b, uint32_t cin, int s)
{
  return add_flags(c, a, ~b, cin, s);
}

/* Barrel shifter. `carry` in/out. */
static inline uint32_t shift_imm(uint32_t v, unsigned type, unsigned amt, uint32_t *carry)
{
  switch (type) {
  case 0:
    if (amt) { *carry = (v >> (32 - amt)) & 1; v <<= amt; }
    return v;
  case 1:
    if (!amt) { *carry = v >> 31; return 0; }
    *carry = (v >> (amt - 1)) & 1;
    return v >> amt;
  case 2:
    if (!amt) { *carry = v >> 31; return (uint32_t)((int32_t)v >> 31); }
    *carry = (v >> (amt - 1)) & 1;
    return (uint32_t)((int32_t)v >> amt);
  default:
    if (!amt) { /* RRX */
      uint32_t o = (*carry << 31) | (v >> 1);
      *carry = v & 1;
      return o;
    }
    *carry = (v >> (amt - 1)) & 1;
    return (v >> amt) | (v << (32 - amt));
  }
}

static inline uint32_t shift_reg(uint32_t v, unsigned type, unsigned amt, uint32_t *carry)
{
  amt &= 0xFF;
  if (!amt) return v;
  switch (type) {
  case 0:
    if (amt < 32) { *carry = (v >> (32 - amt)) & 1; return v << amt; }
    *carry = amt == 32 ? (v & 1) : 0;
    return 0;
  case 1:
    if (amt < 32) { *carry = (v >> (amt - 1)) & 1; return v >> amt; }
    *carry = amt == 32 ? (v >> 31) : 0;
    return 0;
  case 2:
    if (amt < 32) { *carry = (v >> (amt - 1)) & 1; return (uint32_t)((int32_t)v >> amt); }
    *carry = v >> 31;
    return (uint32_t)((int32_t)v >> 31);
  default:
    amt &= 31;
    if (!amt) { *carry = v >> 31; return v; }
    *carry = (v >> (amt - 1)) & 1;
    return (v >> amt) | (v << (32 - amt));
  }
}

static void undefined(arm9_t *c, uint32_t op, uint32_t pc)
{
  c->last_undef = op;
  c->undef_pc = pc;
  exception(c, ARM_UND, 0x04, pc + ((c->cpsr & ARM_T) ? 2 : 4), 0);
}

static void cp15(arm9_t *c, uint32_t op)
{
  unsigned crn = (op >> 16) & 15, rd = (op >> 12) & 15, crm = op & 15, op2 = (op >> 5) & 7;
  if (op & (1u << 20)) { /* MRC */
    uint32_t v = 0;
    if (crn == 0) v = op2 == 1 ? 0x1D152152u : 0x41069265u; /* ARM926EJ-S id / cache type */
    else if (crn == 1) v = c->cp15_ctrl;
    if (rd == 15) c->cpsr = (c->cpsr & 0x0FFFFFFFu) | (v & 0xF0000000u);
    else R[rd] = v;
  } else {
    uint32_t v = R[rd];
    if (crn == 1) c->cp15_ctrl = v;
    else if (crn == 7 && crm == 0 && op2 == 4) c->halted = 1; /* wait for interrupt */
  }
}

/* ------------------------------------------------------------------------- */
/* ARM                                                                       */
/* ------------------------------------------------------------------------- */

static int arm_ldm_stm(arm9_t *c, uint32_t op)
{
  unsigned rn = (op >> 16) & 15, list = op & 0xFFFF, n = 0, i;
  int p = (op >> 24) & 1, u = (op >> 23) & 1, sbit = (op >> 22) & 1, w = (op >> 21) & 1, l = (op >> 20) & 1;
  uint32_t base = R[rn], addr, wb;
  int user_bank = sbit && !(l && (list & 0x8000));
  uint32_t saved_mode = c->cpsr & 0x1F;
  for (i = 0; i < 16; i++) n += (list >> i) & 1;
  if (!list) { list = 0x8000; n = 16; } /* empty list: v5 transfers r15, base += 0x40 */
  if (u) { addr = base + (p ? 4 : 0); wb = base + 4 * n; }
  else { addr = base - 4 * n + (p ? 0 : 4); wb = base - 4 * n; }
  if (user_bank) arm9_set_mode(c, ARM_USR);
  if (l) {
    uint32_t vals[16];
    unsigned k = 0;
    for (i = 0; i < 16; i++)
      if (list >> i & 1) { vals[i] = rd32(c, addr); addr += 4; k++; }
    if (w && !((list >> rn) & 1)) R[rn] = wb;
    else if (w && (list >> rn & 1) && (list & ~((2u << rn) - 1))) { /* base in list, not last: v5 writes back loaded value */ }
    for (i = 0; i < 15; i++)
      if (list >> i & 1) R[i] = vals[i];
    if (user_bank) arm9_set_mode(c, saved_mode);
    if (list & 0x8000) {
      uint32_t v = vals[15];
      if (sbit) {
        uint32_t *sp = spsr_ptr(c);
        if (sp) set_cpsr(c, *sp);
        R[15] = (c->cpsr & ARM_T) ? v & ~1u : v & ~3u;
      } else {
        if (v & 1) { c->cpsr |= ARM_T; R[15] = v & ~1u; }
        else { c->cpsr &= ~ARM_T; R[15] = v & ~3u; }
      }
    }
    (void)k;
  } else {
    int first = 1;
    for (i = 0; i < 16; i++) {
      if (!(list >> i & 1)) continue;
      {
        uint32_t v = i == 15 ? R[15] + 8 : R[i];
        if (i == rn && !first && w) v = wb;
        wr32(c, addr, v);
      }
      addr += 4;
      first = 0;
    }
    if (user_bank) arm9_set_mode(c, saved_mode);
    if (w) R[rn] = wb;
  }
  return (int)n + 1;
}

static int arm_exec(arm9_t *c, uint32_t op, uint32_t pc)
{
  unsigned cond = op >> 28;
  uint32_t pcv = pc + 8; /* value of r15 as an operand */
  if (cond == 15) {
    /* unconditional space: BLX imm, PLD */
    if ((op & 0x0E000000) == 0x0A000000) {
      int32_t off = (int32_t)(op << 8) >> 6;
      off |= (int32_t)((op >> 23) & 2);
      R[14] = pc + 4;
      c->cpsr |= ARM_T;
      R[15] = pcv + (uint32_t)off;
      return 3;
    }
    if ((op & 0x0D70F000) == 0x0550F000) return 1; /* PLD */
    if ((op & 0x0F000010) == 0x0E000010 || (op & 0x0E000000) == 0x0C000000) return 1; /* MCR2 etc */
    undefined(c, op, pc);
    return 1;
  }
  if (!cond_ok(c->cpsr, cond)) return 1;

  switch ((op >> 25) & 7) {
  case 0:
  case 1: {
    /* misc / multiply / extra load-store / data processing */
    if ((op & 0x0FFFFFF0) == 0x012FFF10 || (op & 0x0FFFFFF0) == 0x012FFF30) { /* BX / BLX reg */
      uint32_t t = R[op & 15];
      if ((op & 15) == 15) t = pcv;
      if (op & 0x20) R[14] = pc + 4;
      if (t & 1) { c->cpsr |= ARM_T; R[15] = t & ~1u; }
      else { c->cpsr &= ~ARM_T; R[15] = t & ~3u; }
      return 3;
    }
    if ((op & 0x0FFF0FF0) == 0x016F0F10) { /* CLZ */
      uint32_t v = R[op & 15], n = 0;
      if (!v) n = 32;
      else while (!(v & 0x80000000u)) { v <<= 1; n++; }
      R[(op >> 12) & 15] = n;
      return 1;
    }
    if ((op & 0x0F9000F0) == 0x01000050) { /* QADD/QSUB/QDADD/QDSUB */
      int64_t a = (int32_t)R[op & 15], b = (int32_t)R[(op >> 16) & 15], r;
      unsigned o = (op >> 21) & 3;
      if (o & 2) {
        b *= 2;
        if (b > 0x7FFFFFFF) { b = 0x7FFFFFFF; c->cpsr |= ARM_Q; }
        if (b < -0x80000000LL) { b = -0x80000000LL; c->cpsr |= ARM_Q; }
      }
      r = (o & 1) ? a - b : a + b;
      if (r > 0x7FFFFFFF) { r = 0x7FFFFFFF; c->cpsr |= ARM_Q; }
      if (r < -0x80000000LL) { r = -0x80000000LL; c->cpsr |= ARM_Q; }
      R[(op >> 12) & 15] = (uint32_t)r;
      return 1;
    }
    if ((op & 0x0F900090) == 0x01000080) { /* SMLAxy / SMLAWy / SMULWy / SMLALxy / SMULxy */
      unsigned o = (op >> 21) & 3, rd = (op >> 16) & 15, rn = (op >> 12) & 15, rs = (op >> 8) & 15, rm = op & 15;
      int x = (op >> 5) & 1, y = (op >> 6) & 1;
      int32_t a = x ? (int32_t)R[rm] >> 16 : (int16_t)R[rm];
      int32_t b = y ? (int32_t)R[rs] >> 16 : (int16_t)R[rs];
      switch (o) {
      case 0: { /* SMLAxy: wraps, sets Q on overflow */
        int64_t sum = (int64_t)(a * b) + (int32_t)R[rn];
        R[rd] = (uint32_t)sum;
        if (sum != (int32_t)sum) c->cpsr |= ARM_Q;
        break;
      }
      case 1: {
        int64_t p = ((int64_t)(int32_t)R[rm] * b) >> 16;
        if (x) R[rd] = (uint32_t)p; /* SMULWy */
        else {
          int64_t s = p + (int32_t)R[rn];
          R[rd] = (uint32_t)s;
          if (s != (int32_t)s) c->cpsr |= ARM_Q;
        }
        break;
      }
      case 2: {
        int64_t acc = (int64_t)((uint64_t)R[rd] << 32 | R[rn]);
        acc += (int64_t)a * b;
        R[rn] = (uint32_t)acc;
        R[rd] = (uint32_t)((uint64_t)acc >> 32);
        break;
      }
      default: R[rd] = (uint32_t)(a * b); break;
      }
      return 2;
    }
    if ((op & 0x0FB00000) == 0x01000000 && !(op & 0x90)) { /* MRS */
      uint32_t *sp = spsr_ptr(c);
      R[(op >> 12) & 15] = (op & (1u << 22)) ? (sp ? *sp : c->cpsr) : c->cpsr;
      return 1;
    }
    if ((op & 0x0DB0F000) == 0x0120F000 && ((op & 0x02000000) || !(op & 0x90))) { /* MSR */
      uint32_t v, mask = 0;
      if (op & 0x02000000) { unsigned rot = ((op >> 8) & 15) * 2; v = op & 0xFF; v = rot ? (v >> rot) | (v << (32 - rot)) : v; }
      else v = R[op & 15];
      if (op & (1u << 16)) mask |= 0xFF;
      if (op & (1u << 17)) mask |= 0xFF00;
      if (op & (1u << 18)) mask |= 0xFF0000;
      if (op & (1u << 19)) mask |= 0xFF000000u;
      if (op & (1u << 22)) {
        uint32_t *sp = spsr_ptr(c);
        if (sp) *sp = (*sp & ~mask) | (v & mask);
      } else {
        if ((c->cpsr & 0x1F) == ARM_USR) mask &= 0xFF000000u;
        set_cpsr(c, (c->cpsr & ~mask) | (v & mask));
      }
      return 1;
    }
    if (!(op & 0x02000000) && (op & 0x90) == 0x90) {
      unsigned rd = (op >> 12) & 15, rn = (op >> 16) & 15, rm = op & 15, rs = (op >> 8) & 15;
      if ((op & 0x0FC000F0) == 0x00000090) { /* MUL/MLA */
        uint32_t v = R[rm] * R[rs];
        if (op & (1u << 21)) v += R[rd];
        R[rn] = v;
        if (op & (1u << 20)) set_nz(c, v);
        return 3;
      }
      if ((op & 0x0F8000F0) == 0x00800090) { /* long multiply */
        uint64_t r;
        if (op & (1u << 22)) r = (uint64_t)((int64_t)(int32_t)R[rm] * (int32_t)R[rs]);
        else r = (uint64_t)R[rm] * R[rs];
        if (op & (1u << 21)) r += (uint64_t)R[rn] << 32 | R[rd];
        R[rd] = (uint32_t)r;
        R[rn] = (uint32_t)(r >> 32);
        if (op & (1u << 20))
          c->cpsr = (c->cpsr & ~(ARM_N | ARM_Z)) | ((uint32_t)(r >> 32) & ARM_N) | (r ? 0 : ARM_Z);
        return 4;
      }
      if ((op & 0x0FB00FF0) == 0x01000090) { /* SWP / SWPB */
        uint32_t a = R[rn];
        if (op & (1u << 22)) { uint8_t t = rd8(c, a); wr8(c, a, (uint8_t)R[rm]); R[rd] = t; }
        else { uint32_t t = ldr_rot(c, a); wr32(c, a, R[rm]); R[rd] = t; }
        return 4;
      }
      { /* extra load/store: LDRH STRH LDRSB LDRSH LDRD STRD */
        int p = (op >> 24) & 1, u = (op >> 23) & 1, imm = (op >> 22) & 1, w = (op >> 21) & 1, l = (op >> 20) & 1;
        unsigned sh = (op >> 5) & 3;
        uint32_t off = imm ? ((op >> 4) & 0xF0) | (op & 15) : R[rm];
        uint32_t base = rn == 15 ? pcv : R[rn];
        uint32_t addr = p ? (u ? base + off : base - off) : base;
        uint32_t wbv = u ? base + off : base - off;
        if (l) {
          uint32_t v;
          if (sh == 1) v = rd16(c, addr);
          else if (sh == 2) v = (uint32_t)(int8_t)rd8(c, addr);
          else v = (uint32_t)(int16_t)rd16(c, addr);
          if (!p || w) R[rn] = wbv;
          R[rd] = v;
          if (rd == 15) R[15] &= ~1u;
        } else if (sh == 1) {
          wr16(c, addr, (uint16_t)(rd == 15 ? pcv + 4 : R[rd]));
          if (!p || w) R[rn] = wbv;
        } else if (sh == 2) { /* LDRD */
          uint32_t lo = rd32(c, addr), hi = rd32(c, addr + 4);
          if (!p || w) R[rn] = wbv;
          R[rd & ~1u] = lo;
          R[rd | 1u] = hi;
        } else { /* STRD */
          wr32(c, addr, R[rd & ~1u]);
          wr32(c, addr + 4, R[rd | 1u]);
          if (!p || w) R[rn] = wbv;
        }
        return 2;
      }
    }
    /* data processing */
    {
      unsigned opc = (op >> 21) & 15, rn = (op >> 16) & 15, rd = (op >> 12) & 15;
      int s = (op >> 20) & 1;
      uint32_t carry = (c->cpsr >> 29) & 1, b, a, res = 0;
      int logical;
      if (op & 0x02000000) {
        unsigned rot = ((op >> 8) & 15) * 2;
        b = op & 0xFF;
        if (rot) { b = (b >> rot) | (b << (32 - rot)); carry = b >> 31; }
        a = rn == 15 ? pcv : R[rn];
      } else if (op & 0x10) {
        unsigned rm = op & 15;
        uint32_t v = rm == 15 ? pcv + 4 : R[rm];
        b = shift_reg(v, (op >> 5) & 3, R[(op >> 8) & 15], &carry);
        a = rn == 15 ? pcv + 4 : R[rn];
      } else {
        unsigned rm = op & 15;
        uint32_t v = rm == 15 ? pcv : R[rm];
        b = shift_imm(v, (op >> 5) & 3, (op >> 7) & 31, &carry);
        a = rn == 15 ? pcv : R[rn];
      }
      logical = 0;
      switch (opc) {
      case 0: res = a & b; logical = 1; break;
      case 1: res = a ^ b; logical = 1; break;
      case 2: res = sub_flags(c, a, b, 1, s); break;
      case 3: res = sub_flags(c, b, a, 1, s); break;
      case 4: res = add_flags(c, a, b, 0, s); break;
      case 5: res = add_flags(c, a, b, (c->cpsr >> 29) & 1, s); break;
      case 6: res = sub_flags(c, a, b, (c->cpsr >> 29) & 1, s); break;
      case 7: res = sub_flags(c, b, a, (c->cpsr >> 29) & 1, s); break;
      case 8: res = a & b; logical = 1; break;
      case 9: res = a ^ b; logical = 1; break;
      case 10: sub_flags(c, a, b, 1, 1); break;
      case 11: add_flags(c, a, b, 0, 1); break;
      case 12: res = a | b; logical = 1; break;
      case 13: res = b; logical = 1; break;
      case 14: res = a & ~b; logical = 1; break;
      case 15: res = ~b; logical = 1; break;
      }
      if (logical && s) {
        set_nz(c, res);
        c->cpsr = (c->cpsr & ~ARM_C) | (carry ? ARM_C : 0);
      }
      if (opc >= 8 && opc <= 11) return 1; /* TST TEQ CMP CMN */
      if (rd == 15) {
        if (s) {
          uint32_t *sp = spsr_ptr(c);
          if (sp) set_cpsr(c, *sp);
          R[15] = (c->cpsr & ARM_T) ? res & ~1u : res & ~3u;
        } else {
          R[15] = res & ~3u;
        }
        return 3;
      }
      R[rd] = res;
      return 1;
    }
  }
  case 2:
  case 3: {
    /* LDR / STR / LDRB / STRB */
    unsigned rn = (op >> 16) & 15, rd = (op >> 12) & 15;
    int p = (op >> 24) & 1, u = (op >> 23) & 1, bb = (op >> 22) & 1, w = (op >> 21) & 1, l = (op >> 20) & 1;
    uint32_t off, base, addr, wbv;
    if (op & 0x02000000) {
      uint32_t carry = (c->cpsr >> 29) & 1;
      if (op & 0x10) { undefined(c, op, pc); return 1; }
      off = shift_imm(R[op & 15], (op >> 5) & 3, (op >> 7) & 31, &carry);
    } else {
      off = op & 0xFFF;
    }
    base = rn == 15 ? pcv : R[rn];
    wbv = u ? base + off : base - off;
    addr = p ? wbv : base;
    if (l) {
      uint32_t v = bb ? rd8(c, addr) : ldr_rot(c, addr);
      if (!p || w) R[rn] = wbv;
      if (rd == 15) {
        if (v & 1) { c->cpsr |= ARM_T; R[15] = v & ~1u; }
        else R[15] = v & ~3u;
        return 5;
      }
      R[rd] = v;
      return 3;
    } else {
      uint32_t v = rd == 15 ? pcv + 4 : R[rd];
      if (bb) wr8(c, addr, (uint8_t)v);
      else wr32(c, addr, v);
      if (!p || w) R[rn] = wbv;
      return 2;
    }
  }
  case 4:
    return arm_ldm_stm(c, op);
  case 5: { /* B / BL */
    int32_t off = (int32_t)(op << 8) >> 6;
    if (op & (1u << 24)) R[14] = pc + 4;
    R[15] = pcv + (uint32_t)off;
    return 3;
  }
  case 6:
    return 1; /* LDC/STC: no coprocessors */
  case 7:
    if (op & (1u << 24)) { /* SWI */
      exception(c, ARM_SVC, 0x08, pc + 4, 0);
      return 3;
    }
    if ((op & 0x10) && ((op >> 8) & 15) == 15) { cp15(c, op); return 1; }
    if (op & 0x10) return 1; /* other coprocessor register transfers */
    return 1;
  }
  return 1;
}

/* ------------------------------------------------------------------------- */
/* Thumb                                                                     */
/* ------------------------------------------------------------------------- */

static int thumb_exec(arm9_t *c, uint16_t op, uint32_t pc)
{
  uint32_t pcv = pc + 4;
  switch (op >> 11) {
  case 0: case 1: case 2: { /* shift by immediate */
    unsigned rd = op & 7, rm = (op >> 3) & 7, amt = (op >> 6) & 31;
    uint32_t carry = (c->cpsr >> 29) & 1, v = shift_imm(R[rm], op >> 11, amt, &carry);
    R[rd] = v;
    set_nz(c, v);
    c->cpsr = (c->cpsr & ~ARM_C) | (carry ? ARM_C : 0);
    return 1;
  }
  case 3: { /* add/sub */
    unsigned rd = op & 7, rn = (op >> 3) & 7;
    uint32_t b = (op & 0x400) ? (uint32_t)((op >> 6) & 7) : R[(op >> 6) & 7];
    R[rd] = (op & 0x200) ? sub_flags(c, R[rn], b, 1, 1) : add_flags(c, R[rn], b, 0, 1);
    return 1;
  }
  case 4: R[(op >> 8) & 7] = op & 0xFF; set_nz(c, op & 0xFF); return 1;
  case 5: sub_flags(c, R[(op >> 8) & 7], op & 0xFF, 1, 1); return 1;
  case 6: R[(op >> 8) & 7] = add_flags(c, R[(op >> 8) & 7], op & 0xFF, 0, 1); return 1;
  case 7: R[(op >> 8) & 7] = sub_flags(c, R[(op >> 8) & 7], op & 0xFF, 1, 1); return 1;
  case 8: {
    if (!(op & 0x400)) { /* ALU */
      unsigned rd = op & 7, rm = (op >> 3) & 7, o = (op >> 6) & 15;
      uint32_t a = R[rd], b = R[rm], r, carry = (c->cpsr >> 29) & 1;
      switch (o) {
      case 0: r = a & b; break;
      case 1: r = a ^ b; break;
      case 2: r = shift_reg(a, 0, b, &carry); break;
      case 3: r = shift_reg(a, 1, b, &carry); break;
      case 4: r = shift_reg(a, 2, b, &carry); break;
      case 5: R[rd] = add_flags(c, a, b, (c->cpsr >> 29) & 1, 1); return 1;
      case 6: R[rd] = sub_flags(c, a, b, (c->cpsr >> 29) & 1, 1); return 1;
      case 7: r = shift_reg(a, 3, b, &carry); break;
      case 8: set_nz(c, a & b); return 1;
      case 9: R[rd] = sub_flags(c, 0, b, 1, 1); return 1;
      case 10: sub_flags(c, a, b, 1, 1); return 1;
      case 11: add_flags(c, a, b, 0, 1); return 1;
      case 12: r = a | b; break;
      case 13: r = a * b; set_nz(c, r); R[rd] = r; return 2;
      case 14: r = a & ~b; break;
      default: r = ~b; break;
      }
      R[rd] = r;
      set_nz(c, r);
      c->cpsr = (c->cpsr & ~ARM_C) | (carry ? ARM_C : 0);
      return 1;
    } else { /* hi register ops, BX, BLX */
      unsigned rd = (op & 7) | ((op >> 4) & 8), rm = (op >> 3) & 15, o = (op >> 8) & 3;
      uint32_t b = rm == 15 ? pcv : R[rm];
      switch (o) {
      case 0: {
        uint32_t a = rd == 15 ? pcv : R[rd];
        if (rd == 15) { R[15] = (a + b) & ~1u; return 3; }
        R[rd] = a + b;
        return 1;
      }
      case 1: sub_flags(c, rd == 15 ? pcv : R[rd], b, 1, 1); return 1;
      case 2:
        if (rd == 15) { R[15] = b & ~1u; return 3; }
        R[rd] = b;
        return 1;
      default:
        if (op & 0x80) R[14] = (pc + 2) | 1; /* BLX */
        if (b & 1) R[15] = b & ~1u;
        else { c->cpsr &= ~ARM_T; R[15] = b & ~3u; }
        return 3;
      }
    }
  }
  case 9: R[(op >> 8) & 7] = rd32(c, (pcv & ~3u) + (op & 0xFF) * 4); return 3;
  case 10: case 11: { /* load/store register offset */
    unsigned rd = op & 7, rb = (op >> 3) & 7, ro = (op >> 6) & 7;
    uint32_t a = R[rb] + R[ro];
    switch ((op >> 9) & 7) {
    case 0: wr32(c, a, R[rd]); break;
    case 1: wr16(c, a, (uint16_t)R[rd]); break;
    case 2: wr8(c, a, (uint8_t)R[rd]); break;
    case 3: R[rd] = (uint32_t)(int8_t)rd8(c, a); break;
    case 4: R[rd] = ldr_rot(c, a); break;
    case 5: R[rd] = rd16(c, a); break;
    case 6: R[rd] = rd8(c, a); break;
    default: R[rd] = (uint32_t)(int16_t)rd16(c, a); break;
    }
    return 2;
  }
  case 12: wr32(c, R[(op >> 3) & 7] + ((op >> 6) & 31) * 4, R[op & 7]); return 2;
  case 13: R[op & 7] = ldr_rot(c, R[(op >> 3) & 7] + ((op >> 6) & 31) * 4); return 3;
  case 14: wr8(c, R[(op >> 3) & 7] + ((op >> 6) & 31), (uint8_t)R[op & 7]); return 2;
  case 15: R[op & 7] = rd8(c, R[(op >> 3) & 7] + ((op >> 6) & 31)); return 3;
  case 16: wr16(c, R[(op >> 3) & 7] + ((op >> 6) & 31) * 2, (uint16_t)R[op & 7]); return 2;
  case 17: R[op & 7] = rd16(c, R[(op >> 3) & 7] + ((op >> 6) & 31) * 2); return 3;
  case 18: wr32(c, R[13] + (op & 0xFF) * 4, R[(op >> 8) & 7]); return 2;
  case 19: R[(op >> 8) & 7] = ldr_rot(c, R[13] + (op & 0xFF) * 4); return 3;
  case 20: R[(op >> 8) & 7] = (pcv & ~3u) + (op & 0xFF) * 4; return 1;
  case 21: R[(op >> 8) & 7] = R[13] + (op & 0xFF) * 4; return 1;
  case 22: case 23: {
    unsigned sub = (op >> 8) & 15;
    if (sub == 0) { /* add/sub sp */
      if (op & 0x80) R[13] -= (op & 0x7F) * 4;
      else R[13] += (op & 0x7F) * 4;
      return 1;
    }
    if (sub == 4 || sub == 5) { /* push */
      unsigned i, n = 0;
      uint32_t a;
      for (i = 0; i < 8; i++) n += (op >> i) & 1;
      if (op & 0x100) n++;
      a = R[13] - 4 * n;
      R[13] = a;
      for (i = 0; i < 8; i++) if (op >> i & 1) { wr32(c, a, R[i]); a += 4; }
      if (op & 0x100) wr32(c, a, R[14]);
      return (int)n + 1;
    }
    if (sub == 12 || sub == 13) { /* pop */
      unsigned i, n = 0;
      uint32_t a = R[13];
      for (i = 0; i < 8; i++) if (op >> i & 1) { R[i] = rd32(c, a); a += 4; n++; }
      if (op & 0x100) {
        uint32_t v = rd32(c, a);
        a += 4;
        if (v & 1) R[15] = v & ~1u;
        else { c->cpsr &= ~ARM_T; R[15] = v & ~3u; }
      }
      R[13] = a;
      return (int)n + 2;
    }
    if (sub == 14) return 1; /* BKPT */
    undefined(c, op, pc);
    return 1;
  }
  case 24: case 25: { /* stmia / ldmia */
    unsigned rb = (op >> 8) & 7, i;
    uint32_t a = R[rb];
    if (op & 0x800) {
      for (i = 0; i < 8; i++) if (op >> i & 1) { R[i] = rd32(c, a); a += 4; }
      if (!((op >> rb) & 1)) R[rb] = a;
    } else {
      for (i = 0; i < 8; i++) if (op >> i & 1) { wr32(c, a, R[i]); a += 4; }
      R[rb] = a;
    }
    return 3;
  }
  case 26: case 27: { /* conditional branch / swi */
    unsigned cond = (op >> 8) & 15;
    if (cond == 15) { exception(c, ARM_SVC, 0x08, pc + 2, 0); return 3; }
    if (cond == 14) { undefined(c, op, pc); return 1; }
    if (cond_ok(c->cpsr, cond)) {
      R[15] = pcv + (uint32_t)((int32_t)(int8_t)(op & 0xFF) * 2);
      return 3;
    }
    return 1;
  }
  case 28: R[15] = pcv + (uint32_t)(((int32_t)(op << 21) >> 20)); return 3;
  case 29: { /* BLX suffix */
    uint32_t t = R[14] + (op & 0x7FF) * 2;
    R[14] = (pc + 2) | 1;
    c->cpsr &= ~ARM_T;
    R[15] = t & ~3u;
    return 3;
  }
  case 30: R[14] = pcv + (uint32_t)(((int32_t)(op << 21) >> 9)); return 1;
  default: { /* BL suffix */
    uint32_t t = R[14] + (op & 0x7FF) * 2;
    R[14] = (pc + 2) | 1;
    R[15] = t & ~1u;
    return 3;
  }
  }
}

int arm9_step(arm9_t *c)
{
  uint32_t pc = R[15];
  int cyc;
  if (c->halted)
    return 1;
  if (c->cpsr & ARM_T) {
    uint16_t op = rd16(c, pc);
    R[15] = pc + 2;
    cyc = thumb_exec(c, op, pc);
  } else {
    uint32_t op = rd32(c, pc);
    R[15] = pc + 4;
    cyc = arm_exec(c, op, pc);
  }
  c->cycles += (uint64_t)cyc;
  return cyc;
}
