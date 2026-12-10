/*
 * Epson S1C33 CPU interpreter (C33 STD instruction set plus the C33 PE
 * additions), written for this core from Epson's public core manuals.
 *
 * Copyright (C) 2026 the tamagotchi-libretro authors. GPLv3.
 */
#include "s1c33.h"

#include <string.h>

#define R c->r

static inline int32_t sx(uint32_t v, unsigned bits)
{
  uint32_t m = 1u << (bits - 1);
  v &= (bits >= 32) ? 0xFFFFFFFFu : ((1u << bits) - 1);
  return (int32_t)((v ^ m) - m);
}

static inline uint32_t rd32(s33_t *c, uint32_t a) { return c->rd32(c->user, a & 0x0FFFFFFCu & 0xFFFFFFFCu); }
static inline uint16_t rd16(s33_t *c, uint32_t a) { return c->rd16(c->user, a & 0xFFFFFFFEu); }
static inline uint8_t rd8(s33_t *c, uint32_t a) { return c->rd8(c->user, a); }
static inline void wr32(s33_t *c, uint32_t a, uint32_t v) { c->wr32(c->user, a & 0xFFFFFFFCu, v); }
static inline void wr16(s33_t *c, uint32_t a, uint16_t v) { c->wr16(c->user, a & 0xFFFFFFFEu, v); }
static inline void wr8(s33_t *c, uint32_t a, uint8_t v) { c->wr8(c->user, a, v); }

static inline void push(s33_t *c, uint32_t v)
{
  c->sp -= 4;
  wr32(c, c->sp, v);
}

static inline uint32_t pop(s33_t *c)
{
  uint32_t v = rd32(c, c->sp);
  c->sp += 4;
  return v;
}

static inline void nz(s33_t *c, uint32_t v)
{
  c->psr &= ~(uint32_t)(S33_N | S33_Z);
  if (v & 0x80000000u) c->psr |= S33_N;
  if (!v) c->psr |= S33_Z;
}

static uint32_t do_add(s33_t *c, uint32_t a, uint32_t b, uint32_t cin)
{
  uint64_t r = (uint64_t)a + b + cin;
  uint32_t v = (uint32_t)r;
  nz(c, v);
  c->psr &= ~(uint32_t)(S33_V | S33_C);
  if (r >> 32) c->psr |= S33_C;
  if ((~(a ^ b) & (a ^ v)) & 0x80000000u) c->psr |= S33_V;
  return v;
}

static uint32_t do_sub(s33_t *c, uint32_t a, uint32_t b, uint32_t bin)
{
  uint32_t v = a - b - bin;
  nz(c, v);
  c->psr &= ~(uint32_t)(S33_V | S33_C);
  if ((uint64_t)a < (uint64_t)b + bin) c->psr |= S33_C;
  if (((a ^ b) & (a ^ v)) & 0x80000000u) c->psr |= S33_V;
  return v;
}

static uint32_t logic(s33_t *c, uint32_t v)
{
  nz(c, v);
  c->psr &= ~(uint32_t)S33_V;
  return v;
}

static uint32_t shift(s33_t *c, unsigned op, uint32_t v, unsigned n)
{
  n &= 63;
  if (n > 32) n = 32;
  switch (op) {
  case 2: v = n >= 32 ? 0 : v >> n; break;                       /* srl */
  case 3: case 5: v = n >= 32 ? 0 : v << n; break;               /* sll, sla */
  case 4: v = (uint32_t)(n >= 32 ? ((int32_t)v >> 31) : ((int32_t)v >> n)); break; /* sra */
  case 6: n &= 31; v = n ? (v >> n) | (v << (32 - n)) : v; break; /* rr */
  case 7: n &= 31; v = n ? (v << n) | (v >> (32 - n)) : v; break; /* rl */
  }
  nz(c, v);
  return v;
}

void s33_reset(s33_t *c, uint32_t ttbr)
{
  memset(c->r, 0, sizeof(c->r));
  c->psr = 0;
  c->sp = 0;
  c->alr = c->ahr = 0;
  c->ttbr = ttbr;
  c->halted = 0;
  c->pc = rd32(c, ttbr);
}

void s33_trap(s33_t *c, unsigned vector)
{
  push(c, c->pc);
  push(c, c->psr);
  c->psr &= ~(uint32_t)S33_IE;
  c->pc = rd32(c, c->ttbr + vector * 4);
  c->halted = 0;
}

int s33_interrupt(s33_t *c, unsigned vector, unsigned level)
{
  if (!(c->psr & S33_IE) || level <= ((c->psr >> 8) & 15))
    return 0;
  s33_trap(c, vector);
  c->psr = (c->psr & ~0xF00u) | (level & 15) << 8;
  return 1;
}

static uint32_t sreg_get(s33_t *c, unsigned n, uint32_t pc)
{
  switch (n) {
  case 0: return c->psr;
  case 1: return c->sp;
  case 2: return c->alr;
  case 3: return c->ahr;
  case 8: return c->ttbr;
  case 10: return 0x06000000u;
  case 11: return 0x00060000u;
  case 15: return pc + 2;
  default: return 0;
  }
}

static void sreg_set(s33_t *c, unsigned n, uint32_t v)
{
  switch (n) {
  case 0: c->psr = v & 0xFDFu; break;
  case 1: c->sp = v & ~3u; break;
  case 2: c->alr = v; break;
  case 3: c->ahr = v; break;
  case 8: c->ttbr = v & ~0x3FFu; break;
  default: break;
  }
}

static void div_signed_setup(s33_t *c, uint32_t divisor)
{
  int64_t a = (int32_t)c->alr, b = (int32_t)divisor;
  if (b == 0) {
    c->div_q = 0;
    c->div_r = a;
  } else {
    c->div_q = a / b;
    c->div_r = a % b;
  }
}

/* Executes the instruction at c->pc whose ext prefixes are `e`/`ne`. Returns
 * a new pc, or 0xFFFFFFFF to fall through. `slot` is 1 inside a delay slot. */
static int exec(s33_t *c, uint16_t w, const uint32_t *e, int ne, uint32_t pc, int slot);

static int run_delay_slot(s33_t *c, uint32_t at)
{
  uint16_t w = rd16(c, at);
  return exec(c, w, NULL, 0, at, 1);
}

static uint32_t ext_imm(const uint32_t *e, int ne, uint32_t low, unsigned lowbits)
{
  if (ne == 1) return e[0] << lowbits | low;
  if (ne >= 2) return e[0] << (13 + lowbits) | e[1] << lowbits | low;
  return low;
}

static uint32_t mem_disp(const uint32_t *e, int ne)
{
  if (ne == 1) return e[0];
  if (ne >= 2) return e[0] << 13 | e[1];
  return 0;
}

static uint32_t next_pc;

static int exec(s33_t *c, uint16_t w, const uint32_t *e, int ne, uint32_t pc, int slot)
{
  unsigned cls = w >> 13, rd = w & 15, rs = (w >> 4) & 15;
  next_pc = pc + 2;
  switch (cls) {
  case 0: {
    unsigned op1 = (w >> 9) & 15, d = (w >> 8) & 1, op2 = (w >> 6) & 3;
    if (op1 >= 4) {
      int32_t off;
      uint32_t s8 = w & 0xFF, tgt;
      int take;
      unsigned f = c->psr, N = f & 1, Z = (f >> 1) & 1, V = (f >> 2) & 1, C = (f >> 3) & 1;
      if (ne == 0) off = sx(s8 << 1, 9);
      else if (ne == 1) off = sx(e[0] << 9 | s8 << 1, 22);
      else off = (int32_t)((e[0] >> 3) << 22 | e[1] << 9 | s8 << 1);
      tgt = pc + (uint32_t)off;
      switch (op1) {
      case 4: take = !Z && !(N ^ V); break;
      case 5: take = !(N ^ V); break;
      case 6: take = N ^ V; break;
      case 7: take = Z || (N ^ V); break;
      case 8: take = !Z && !C; break;
      case 9: take = !C; break;
      case 10: take = C; break;
      case 11: take = Z || C; break;
      case 12: take = Z; break;
      case 13: take = !Z; break;
      default: take = 1; break;
      }
      if (slot)
        return 1;
      if (d) {
        uint32_t ret = pc + 4;
        if (op1 == 14 && take)
          push(c, ret);
        run_delay_slot(c, pc + 2);
        next_pc = take ? tgt : pc + 4;
      } else {
        if (op1 == 14)
          push(c, pc + 2);
        next_pc = take ? tgt : pc + 2;
      }
      return 1;
    }
    switch (op1) {
    case 0:
      if (op2 == 0) {
        if ((w & 0xFF) == 0) return 1; /* nop */
        /* PE: push/pop/pushs/pops in 0x0010-0x00DF */
        switch (w & 0xF0) {
        case 0x10: push(c, R[rd]); return 1;
        case 0x50: R[rd] = pop(c); return 1;
        case 0x90: /* pushs: ALR, or AHR then ALR */
          if ((rd & 3) == 3) push(c, c->ahr);
          push(c, c->alr);
          return 1;
        case 0xD0:
          if ((w & 0xFF) == 0xD0 && 0) return 1;
          c->alr = pop(c);
          if ((rd & 3) == 3) c->ahr = pop(c);
          return 1;
        }
        return 1;
      }
      if (op2 == 1 || op2 == 2) { /* slp, halt */
        c->halted = 1;
        return 1;
      }
      break;
    case 1:
      if (op2 == 0) { /* pushn %rs: rs..r0 */
        int i;
        for (i = (int)rd; i >= 0; i--) push(c, R[i]);
        return 1;
      }
      if (op2 == 1) { /* popn %rd: r0..rd */
        unsigned i;
        for (i = 0; i <= rd; i++) R[i] = pop(c);
        return 1;
      }
      if ((w & 0xFFF0) == 0x01D0) return 1; /* ld.cf */
      break;
    case 2:
      if (op2 == 0) { /* brk: treat as nop */
        return 1;
      }
      if (op2 == 1) { /* retd */
        c->psr = pop(c);
        next_pc = pop(c);
        return 1;
      }
      if (op2 == 2) { /* int imm2 */
        c->pc = pc + 2;
        s33_trap(c, 12 + (w & 3));
        next_pc = c->pc;
        return 1;
      }
      /* reti */
      c->psr = pop(c);
      next_pc = pop(c);
      return 1;
    case 3: {
      uint32_t tgt;
      if (op2 == 1) { /* ret / ret.d */
        tgt = pop(c);
        if (d) run_delay_slot(c, pc + 2);
        next_pc = tgt;
        return 1;
      }
      if (slot) return 1;
      if (op2 == 0) { /* call %rb */
        tgt = R[rd];
        push(c, pc + (d ? 4 : 2));
        if (d) run_delay_slot(c, pc + 2);
        next_pc = tgt;
        return 1;
      }
      if (op2 == 2) { /* jp %rb */
        tgt = R[rd];
        if (d) run_delay_slot(c, pc + 2);
        next_pc = tgt;
        return 1;
      }
      /* jpr %rb (PE) */
      tgt = pc + R[rd];
      if (d) run_delay_slot(c, pc + 2);
      next_pc = tgt;
      return 1;
    }
    }
    break;
  }
  case 1: {
    unsigned op1 = (w >> 10) & 7, op2 = (w >> 8) & 3;
    if (op2 <= 1) {
      uint32_t a = R[rs] + (op2 == 0 ? mem_disp(e, ne) : 0);
      static const uint8_t size[8] = { 1, 1, 2, 2, 4, 1, 2, 4 };
      switch (op1) {
      case 0: R[rd] = (uint32_t)(int8_t)rd8(c, a); break;
      case 1: R[rd] = rd8(c, a); break;
      case 2: R[rd] = (uint32_t)(int16_t)rd16(c, a); break;
      case 3: R[rd] = rd16(c, a); break;
      case 4: R[rd] = rd32(c, a); break;
      case 5: wr8(c, a, (uint8_t)R[rd]); break;
      case 6: wr16(c, a, (uint16_t)R[rd]); break;
      case 7: wr32(c, a, R[rd]); break;
      }
      if (op2 == 1 && !(op1 < 5 && rd == rs))
        R[rs] += size[op1];
      return 2;
    }
    if (op2 == 2) {
      uint32_t src = R[rs];
      int x = ne > 0;
      uint32_t imm = ne == 1 ? e[0] : (ne >= 2 ? (e[0] << 13 | e[1]) : 0);
      switch (op1) {
      case 0: R[rd] = x ? do_add(c, src, imm, 0) : do_add(c, R[rd], src, 0); break;
      case 1: R[rd] = x ? do_sub(c, src, imm, 0) : do_sub(c, R[rd], src, 0); break;
      case 2: if (x) do_sub(c, src, imm, 0); else do_sub(c, R[rd], src, 0); break;
      case 3: R[rd] = src; break;
      case 4: R[rd] = logic(c, x ? src & imm : R[rd] & src); break;
      case 5: R[rd] = logic(c, x ? src | imm : R[rd] | src); break;
      case 6: R[rd] = logic(c, x ? src ^ imm : R[rd] ^ src); break;
      case 7: R[rd] = logic(c, ~src); break;
      }
      return 1;
    }
    /* op2 == 3: PE shifts by 16-31 */
    {
      static const uint8_t map[8] = { 2, 3, 4, 5, 6, 7, 0, 0 };
      if (map[op1]) {
        R[rd] = shift(c, map[op1], R[rd], 16 + rs);
        return 1;
      }
    }
    break;
  }
  case 2: {
    unsigned op1 = (w >> 10) & 7, imm = (w >> 4) & 63;
    static const uint8_t sc[8] = { 1, 1, 2, 2, 4, 1, 2, 4 };
    uint32_t disp;
    if (ne == 0) disp = imm * sc[op1];
    else {
      uint32_t lo = imm & ~(uint32_t)(sc[op1] - 1);
      disp = ne == 1 ? (e[0] << 6 | lo) : (e[0] << 19 | e[1] << 6 | lo);
    }
    {
      uint32_t a = c->sp + disp;
      switch (op1) {
      case 0: R[rd] = (uint32_t)(int8_t)rd8(c, a); break;
      case 1: R[rd] = rd8(c, a); break;
      case 2: R[rd] = (uint32_t)(int16_t)rd16(c, a); break;
      case 3: R[rd] = rd16(c, a); break;
      case 4: R[rd] = rd32(c, a); break;
      case 5: wr8(c, a, (uint8_t)R[rd]); break;
      case 6: wr16(c, a, (uint16_t)R[rd]); break;
      case 7: wr32(c, a, R[rd]); break;
      }
    }
    return 2;
  }
  case 3: {
    unsigned op1 = (w >> 10) & 7;
    uint32_t imm6 = (w >> 4) & 63, v;
    if (op1 < 2) {
      v = ext_imm(e, ne, imm6, 6);
    } else {
      if (ne == 0) v = (uint32_t)sx(imm6, 6);
      else if (ne == 1) v = (uint32_t)sx(e[0] << 6 | imm6, 19);
      else v = e[0] << 19 | e[1] << 6 | imm6;
    }
    switch (op1) {
    case 0: R[rd] = do_add(c, R[rd], v, 0); break;
    case 1: R[rd] = do_sub(c, R[rd], v, 0); break;
    case 2: do_sub(c, R[rd], v, 0); break;
    case 3: R[rd] = v; break;
    case 4: R[rd] = logic(c, R[rd] & v); break;
    case 5: R[rd] = logic(c, R[rd] | v); break;
    case 6: R[rd] = logic(c, R[rd] ^ v); break;
    case 7: R[rd] = logic(c, ~v); break;
    }
    return 1;
  }
  case 4: {
    unsigned op1 = (w >> 10) & 7, op2 = (w >> 8) & 3;
    if (op1 == 0) { c->sp += (w & 0x3FFu) * 4; return 1; }
    if (op1 == 1) { c->sp -= (w & 0x3FFu) * 4; return 1; }
    if (op2 == 0) { R[rd] = shift(c, op1, R[rd], rs); return 1; }
    if (op2 == 1) { R[rd] = shift(c, op1, R[rd], R[rs] & 63); return 1; }
    if (op2 == 2) {
      uint32_t v = R[rs];
      switch (op1) {
      case 2: case 3: { /* scan0, scan1 over the top byte */
        unsigned n, want = op1 == 3;
        for (n = 0; n < 8; n++)
          if (((v >> (31 - n)) & 1) == want) break;
        R[rd] = n;
        c->psr &= ~(uint32_t)(S33_Z | S33_C | S33_N);
        if (n == 0) c->psr |= S33_Z;
        if (n == 8) c->psr |= S33_C;
        return 1;
      }
      case 4: /* swap */
        R[rd] = (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24);
        return 1;
      case 5: { /* mirror: reverse bits within each byte */
        uint32_t o = 0;
        int i, b;
        for (i = 0; i < 4; i++) {
          uint32_t byte = (v >> (8 * i)) & 0xFF, r = 0;
          for (b = 0; b < 8; b++) if (byte & (1u << b)) r |= 0x80u >> b;
          o |= r << (8 * i);
        }
        R[rd] = o;
        return 1;
      }
      case 6: /* swaph (PE): swap bytes within each halfword */
        R[rd] = ((v >> 8) & 0x00FF00FFu) | ((v << 8) & 0xFF00FF00u);
        return 1;
      }
      break;
    }
    /* op2 == 3: step division */
    switch (op1) {
    case 2: /* div0s */
      div_signed_setup(c, R[rs]);
      c->div_steps = 0x80000000u;
      return 1;
    case 3: /* div0u */
      c->ahr = 0;
      c->div_steps = 0;
      return 1;
    case 4: /* div1 */
      if (c->div_steps & 0x80000000u) return 1;
      {
        uint64_t rem = ((uint64_t)c->ahr << 1) | (c->alr >> 31);
        c->alr <<= 1;
        if (rem >= R[rs]) { rem -= R[rs]; c->alr |= 1; }
        c->ahr = (uint32_t)rem;
      }
      return 1;
    case 5: /* div2s */
      return 1;
    case 6: /* div3s */
      if (c->div_steps & 0x80000000u) {
        c->alr = (uint32_t)c->div_q;
        c->ahr = (uint32_t)c->div_r;
      }
      return 1;
    }
    break;
  }
  case 5: {
    unsigned op1 = (w >> 10) & 7, op2 = (w >> 8) & 3;
    if (op2 == 0) {
      switch (op1) {
      case 0: sreg_set(c, rd, R[rs]); return 1;
      case 1: R[rd] = sreg_get(c, rs, pc); return 1;
      case 2: case 3: case 4: case 5: {
        uint32_t a = R[rs] + mem_disp(e, ne);
        uint8_t v = rd8(c, a), m = (uint8_t)(1u << (w & 7));
        if (op1 == 2) {
          c->psr &= ~(uint32_t)S33_Z;
          if (!(v & m)) c->psr |= S33_Z;
          return 2;
        }
        if (op1 == 3) v &= (uint8_t)~m;
        else if (op1 == 4) v |= m;
        else v ^= m;
        wr8(c, a, v);
        return 3;
      }
      case 6: R[rd] = do_add(c, R[rd], R[rs], (c->psr >> 3) & 1); return 1;
      case 7: R[rd] = do_sub(c, R[rd], R[rs], (c->psr >> 3) & 1); return 1;
      }
    }
    if (op2 == 1) {
      switch (op1) {
      case 0: R[rd] = (uint32_t)(int8_t)R[rs]; return 1;
      case 1: R[rd] = R[rs] & 0xFF; return 1;
      case 2: R[rd] = (uint32_t)(int16_t)R[rs]; return 1;
      case 3: R[rd] = R[rs] & 0xFFFF; return 1;
      case 4: case 5: return 1; /* ld.c: no coprocessor */
      }
      break;
    }
    if (op2 == 2) {
      switch (op1) {
      case 0: c->alr = (uint32_t)((int32_t)(int16_t)R[rd] * (int32_t)(int16_t)R[rs]); return 2;
      case 1: c->alr = (uint32_t)((uint16_t)R[rd] * (uint32_t)(uint16_t)R[rs]); return 2;
      case 2: {
        int64_t p = (int64_t)(int32_t)R[rd] * (int32_t)R[rs];
        c->alr = (uint32_t)p;
        c->ahr = (uint32_t)((uint64_t)p >> 32);
        return 5;
      }
      case 3: {
        uint64_t p = (uint64_t)R[rd] * R[rs];
        c->alr = (uint32_t)p;
        c->ahr = (uint32_t)(p >> 32);
        return 5;
      }
      case 4: { /* mac: R[rs] times, halfwords at r13/r14 (post-incremented) */
        uint32_t n = R[rs];
        int64_t acc = (int64_t)((uint64_t)c->ahr << 32 | c->alr);
        while (n--) {
          int16_t a = (int16_t)rd16(c, R[13]), b = (int16_t)rd16(c, R[14]);
          R[13] += 2;
          R[14] += 2;
          acc += (int32_t)a * b;
        }
        R[rs] = 0;
        c->alr = (uint32_t)acc;
        c->ahr = (uint32_t)((uint64_t)acc >> 32);
        return 2;
      }
      }
      break;
    }
    /* op2 == 3: psrset / psrclr (PE) */
    if ((w & 0xFFE0) == 0xBF40) { c->psr |= 1u << (w & 31); return 1; }
    if ((w & 0xFFE0) == 0xBF80) { c->psr &= ~(1u << (w & 31)); return 1; }
    break;
  }
  default:
    break;
  }
  c->last_bad = w;
  return 1;
}

int s33_step(s33_t *c)
{
  uint32_t e[2];
  int ne = 0, cyc = 0;
  uint32_t pc = c->pc;
  uint16_t w;
  if (c->halted)
    return 1;
  for (;;) {
    w = rd16(c, pc);
    if ((w >> 13) != 6)
      break;
    if (ne < 2) e[ne] = w & 0x1FFF;
    else e[1] = w & 0x1FFF; /* three or more: first and last are used */
    ne++;
    pc += 2;
    cyc++;
  }
  if (ne > 2) ne = 2;
  cyc += exec(c, w, e, ne, pc, 0);
  /* exec may have trapped (int) and set c->pc itself through next_pc */
  c->pc = next_pc;
  c->cycles += (uint64_t)cyc;
  return cyc;
}
