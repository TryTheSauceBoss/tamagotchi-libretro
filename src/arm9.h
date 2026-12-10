/* ARMv5TE (ARM + Thumb) interpreter, written for this core (GPLv3). */
#ifndef TAMA_ARM9_H
#define TAMA_ARM9_H
#include <stdint.h>

enum { ARM_USR = 0x10, ARM_FIQ = 0x11, ARM_IRQ = 0x12, ARM_SVC = 0x13,
       ARM_ABT = 0x17, ARM_UND = 0x1B, ARM_SYS = 0x1F };

#define ARM_N 0x80000000u
#define ARM_Z 0x40000000u
#define ARM_C 0x20000000u
#define ARM_V 0x10000000u
#define ARM_Q 0x08000000u
#define ARM_I 0x80u
#define ARM_F 0x40u
#define ARM_T 0x20u

typedef struct arm9 {
  uint32_t r[16];
  uint32_t cpsr;
  /* banked: index 0 usr/sys, 1 fiq, 2 irq, 3 svc, 4 abt, 5 und */
  uint32_t bank_r13[6], bank_r14[6], spsr[6];
  uint32_t fiq_r8_12[5], usr_r8_12[5];
  uint32_t cp15_ctrl, cp15_vbase;
  int halted;      /* wait-for-interrupt */
  uint64_t cycles;
  void *user;
  uint8_t (*rd8)(void *u, uint32_t a);
  uint16_t (*rd16)(void *u, uint32_t a);
  uint32_t (*rd32)(void *u, uint32_t a);
  void (*wr8)(void *u, uint32_t a, uint8_t v);
  void (*wr16)(void *u, uint32_t a, uint16_t v);
  void (*wr32)(void *u, uint32_t a, uint32_t v);
  /* optional direct pointers for fast fetch/load: page[a >> 12] or NULL */
  uint8_t **page;
  uint32_t last_undef; /* last undefined instruction, for debugging */
  uint32_t undef_pc;
} arm9_t;

void arm9_reset(arm9_t *c, uint32_t pc);
/* Runs one instruction; returns cycles. */
int arm9_step(arm9_t *c);
/* Raises IRQ/FIQ if unmasked; returns 1 if taken. */
int arm9_irq(arm9_t *c);
int arm9_fiq(arm9_t *c);
void arm9_set_mode(arm9_t *c, uint32_t mode);

#endif
