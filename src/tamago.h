/* TamaTown Tama-Go (GeneralPlus 6502 SoC) backend, written for this core (GPLv3). */
#ifndef TAMA_TAMAGO_H
#define TAMA_TAMAGO_H
#include <stddef.h>
#include <stdint.h>

#define TG_LCD_W 48
#define TG_LCD_H 31
#define TG_ICONS 10

/* 1 if this looks like a banked GeneralPlus Tamagotchi ROM we can try. */
int tg_probe(const uint8_t *rom, size_t len);
int tg_init(const uint8_t *rom, size_t len);
void tg_deinit(void);
void tg_reset(void);
/* Buttons: bit 0 left, 1 middle, 2 right. */
void tg_set_buttons(unsigned mask);
/* Runs `ticks` of the 16 MHz system clock. */
void tg_run(uint64_t ticks);
/* Runs up to `ticks`, returning early (with the count done) after `max_ms` of host time. */
uint64_t tg_run_budget(uint64_t ticks, unsigned max_ms);
/* 2-bit grey level per pixel (0 = clear .. 3 = darkest), icons on/off. */
void tg_lcd(uint8_t pix[TG_LCD_H][TG_LCD_W], uint8_t icons[TG_ICONS]);
size_t tg_state_size(void);
void tg_state_save(uint8_t *out);
int tg_state_load(const uint8_t *in, size_t len);
/* Mono sound produced since the last call, resampled to `rate`. */
size_t tg_audio(int16_t *out, size_t n, unsigned rate);

#define TG_FCPU 16000000u

#endif
