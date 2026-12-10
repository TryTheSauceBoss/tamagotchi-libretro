/*
 * GeneralPlus / Sunplus SPU (sound processing unit), as found in the SPG2xx
 * family and the GPL951 of the Tamagotchi Smart: 16 sample channels with
 * PCM / ADPCM playback, envelopes, ramp-down and the beat counter.
 *
 * Converted to C from MAME's spg2xx_audio.cpp (BSD-3-Clause, Ryan Holtz,
 * David Haywood), simplified for this core.
 */
#ifndef GPL_SPU_H
#define GPL_SPU_H

#include <stdint.h>

#define SPU_RATE 70312.5 /* samples per second the hardware runs at */

typedef struct {
  uint16_t ctrl[0x40];
  uint16_t ch[0x100];
  uint16_t ph[0x100];
  /* per channel */
  uint32_t rate_fx[16];     /* phase increment, 16.16 of a 70312.5 Hz step */
  uint32_t rate_acc[16];
  uint32_t env_addr[16];
  uint16_t rampdown_frame[16], envclk_frame[16];
  uint8_t sample_shift[16];
  int16_t adpcm_signal[16];
  int16_t adpcm_step[16];
  uint16_t beat_base;
  uint8_t beat_irq;  /* line state */
  uint8_t fiq;       /* channel FIQ line state */
} gpl_spu_t;

/* the SPU reads sample and envelope words through this */
typedef uint16_t (*spu_read_fn)(uint32_t word_addr);

void spu_reset(gpl_spu_t *s);
uint16_t spu_ctrl_r(gpl_spu_t *s, unsigned off);
void spu_ctrl_w(gpl_spu_t *s, unsigned off, uint16_t v);
uint16_t spu_ch_r(gpl_spu_t *s, unsigned off);
void spu_ch_w(gpl_spu_t *s, unsigned off, uint16_t v);
uint16_t spu_ph_r(gpl_spu_t *s, unsigned off);
void spu_ph_w(gpl_spu_t *s, unsigned off, uint16_t v);
/* one 70312.5 Hz tick: returns the mono mix */
int16_t spu_tick(gpl_spu_t *s, spu_read_fn rd);

#endif
