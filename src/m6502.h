/* Small NMOS 6502 interpreter written for this core (GPLv3).
 * Documented opcodes, decimal mode, IRQ/NMI. Undocumented opcodes act as NOPs. */
#ifndef TAMA_M6502_H
#define TAMA_M6502_H
#include <stdint.h>

#define M6502_C 0x01
#define M6502_Z 0x02
#define M6502_I 0x04
#define M6502_D 0x08
#define M6502_B 0x10
#define M6502_U 0x20
#define M6502_V 0x40
#define M6502_N 0x80

typedef struct m6502 {
  uint16_t pc;
  uint8_t a, x, y, s, p;
  void *user;
  uint8_t (*read)(void *user, uint16_t addr);
  void (*write)(void *user, uint16_t addr, uint8_t val);
} m6502_t;

void m6502_reset(m6502_t *c);
/* Executes one instruction, returns cycles used. */
int m6502_step(m6502_t *c);
/* Requests an IRQ through `vector` (address of the 16-bit handler pointer).
 * Ignored while the I flag is set. Returns 1 if taken. */
int m6502_irq(m6502_t *c, uint16_t vector);
void m6502_nmi(m6502_t *c, uint16_t vector);

#endif
