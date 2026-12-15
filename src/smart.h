/* Tamagotchi Smart (GeneralPlus GPL951, u'nSP 2.0) board model, written for
 * this core (GPLv3). */
#ifndef TAMA_SMART_H
#define TAMA_SMART_H
#include <stddef.h>
#include <stdint.h>

#define SM_LCD_W 128
#define SM_LCD_H 128

int sm_boot_ok(void); /* the dump's boot checksum matches */
int sm_probe(const uint8_t *data, size_t len);
int sm_init(const uint8_t *data, size_t len);
void sm_deinit(void);
void sm_reset(void);
void sm_set_wall(int64_t local_epoch);

/* touch: bit0 upper left, bit1 upper right, bit2 lower left, bit3 lower right;
 * home: the one real button */
void sm_set_input(unsigned touch, int home);
void sm_run_frame(void);
uint16_t sm_test_peek(uint32_t a); /* test hook */
const uint16_t *sm_frame(void); /* RGB565 128x128 */
void sm_audio(int16_t *out, int n, int rate);

size_t sm_save_size(void);
void sm_save(uint8_t *out);
int sm_load_save(const uint8_t *in, size_t len);
int sm_save_dirty(void);

/* a second Smart, its speaker held to the first one's microphone and back */
void sm_select(int which);
int sm_partner_init(const uint8_t *data, size_t len);
void sm_link_start(void);
void sm_link_stop(void);
int sm_is_linked(void);

size_t sm_state_size(void);
void sm_state_save(uint8_t *out);
int sm_state_load(const uint8_t *in, size_t len);
#endif
