/* Tamagotchi Meets / On (GeneralPlus ARM SoC) board model, written for this
 * core (GPLv3). */
#ifndef TAMA_MEETS_H
#define TAMA_MEETS_H
#include <stddef.h>
#include <stdint.h>

#define MT_LCD_W 128
#define MT_LCD_H 128
#define MT_CLK 48000000u

int mt_probe(const uint8_t *data, size_t len);
int mt_init(const uint8_t *data, size_t len);
void mt_deinit(void);
void mt_reset(void);
const char *mt_model_name(const uint8_t *data, size_t len);

void mt_set_wall(int64_t local_epoch); /* host local time, seconds */
void mt_set_buttons(unsigned mask); /* bit0 A (left), bit1 B (middle), bit2 C (right) */
void mt_run_frame(void);            /* runs 1/60 s */
const uint16_t *mt_frame(void);
/* infrared link: a second console, selected with mt_select(1) */
void mt_select(int which);
int mt_partner_init(const uint8_t *data, size_t len);
void mt_link_start(void);
void mt_link_stop(void);
int mt_is_linked(void);
void mt_run_pair(void);     /* RGB565, 128x128 */
void mt_audio(int16_t *out, int n, int rate);

/* battery-backed save: the sectors of SPI flash the game has written */
size_t mt_save_size(void);
void mt_save(uint8_t *out);
int mt_load_save(const uint8_t *in, size_t len);
int mt_save_dirty(void);

size_t mt_state_size(void);
void mt_state_save(uint8_t *out);
int mt_state_load(const uint8_t *in, size_t len);

#endif
