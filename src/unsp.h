/* SunPlus / GeneralPlus u'nSP (ISA 2.0) interpreter.
 *
 * Converted to C for tamagotchi-libretro from MAME's u'nSP core
 * (src/devices/cpu/unsp, license GPL-2.0-or-later; copyright Segher
 * Boessenkool, Ryan Holtz, David Haywood).  Used here under GPLv3. */
#ifndef TAMA_UNSP_H
#define TAMA_UNSP_H
#include <stdint.h>

enum { UNSP_FIQ_LINE = 0, UNSP_IRQ0_LINE, UNSP_IRQ1_LINE, UNSP_IRQ2_LINE, UNSP_IRQ3_LINE,
       UNSP_IRQ4_LINE, UNSP_IRQ5_LINE, UNSP_IRQ6_LINE, UNSP_IRQ7_LINE };

typedef struct unsp {
  uint32_t m_r[16];
  uint32_t m_secbank[4];
  uint32_t m_enable_irq, m_enable_fiq, m_fir_move, m_fiq, m_irq, m_sirq;
  uint32_t m_sb, m_aq, m_fra, m_bnk, m_ine, m_pri;
  uint32_t m_divq_bit, m_divq_dividend, m_divq_divisor, m_divq_a;
  int m_icount;
  int iso, numregs;
  uint32_t bad_op;
  uint16_t vectorbase;
  /* optional: supplies the vector at vectorbase + n (n = 5..15) instead of a memory read */
  uint16_t (*vec)(void *user, unsigned n);
  uint64_t cycles;
  /* memory: 16-bit words, 22-bit word address (not saved) */
  void *user;
  uint16_t (*rd)(void *user, uint32_t addr);
  void (*wr)(void *user, uint32_t addr, uint16_t v);
  uint16_t (*irq_vector)(void *user, int line); /* optional: returns vector offset */
  void (*trace)(void *user, uint32_t pc); /* optional, called before each instruction */
} unsp_t;

void unsp_reset(unsp_t *c);
void unsp_set_irq(unsp_t *c, int line, int state);
/* run until icount cycles are spent; returns cycles used */
int unsp_run(unsp_t *c, int cycles);
uint32_t unsp_pc(const unsp_t *c);
/* instruction cycles run per 100 clock cycles, for every core (default 100) */
void unsp_set_speed(int percent);
#endif
