/* Tamagotchi Connection (V3-era, 6502 SoC with zero-page I/O) backend.
 * Written for this core (GPLv3). */
#ifndef TAMA_CONN_H
#define TAMA_CONN_H
#include <stddef.h>
#include <stdint.h>

#define CN_LCD_W 32
#define CN_LCD_H 32
#define CN_FCPU 4000000u

/* 1 if this looks like a Connection ROM (512 KB, vectors at 0x7FFA). */
int cn_probe(const uint8_t *rom, size_t len);
int cn_init(const uint8_t *rom, size_t len);
void cn_deinit(void);
void cn_reset(void);
/* Buttons: bit 0 A (left), 1 B (middle), 2 C (right). */
void cn_set_buttons(unsigned mask);
/* Runs `cycles` CPU cycles (CN_FCPU per second). */
void cn_run(uint64_t cycles);
/* Like cn_run but stops after about `max_ms` of host time; returns cycles done. */
uint64_t cn_run_budget(uint64_t cycles, unsigned max_ms);
/* 1 = dark pixel. */
void cn_lcd(uint8_t pix[CN_LCD_H][CN_LCD_W]);
/* Current buzzer tone; returns 0 when silent. */
int cn_tone(double *hz);
size_t cn_state_size(void);
void cn_state_save(uint8_t *out);
int cn_state_load(const uint8_t *in, size_t len);

/* A second console for the infrared link. cn_select(0/1) picks which one the
 * other calls act on (buttons, LCD, tone, state). */
int cn_partner_init(const uint8_t *rom, size_t len);
void cn_select(int which);
/* Join the two consoles' infrared ports; cn_run_pair runs both in lock step. */
void cn_link_start(void);
void cn_link_stop(void);
void cn_run_pair(uint64_t cycles);

void cn_test_poke(uint16_t addr, uint8_t v);
uint8_t cn_test_peek(uint16_t addr);

#endif
