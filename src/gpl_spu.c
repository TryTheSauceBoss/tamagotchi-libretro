/*
 * GeneralPlus / Sunplus SPU. Converted to C from MAME's spg2xx_audio.cpp
 * (BSD-3-Clause, Ryan Holtz, David Haywood); see gpl_spu.h.
 */
#include "gpl_spu.h"

#include <string.h>

/* control registers */
enum {
  C_ENABLE = 0x00, C_MAINVOL = 0x01, C_FIQEN = 0x02, C_FIQST = 0x03,
  C_BEATBASE = 0x04, C_BEAT = 0x05, C_ENVCLK0 = 0x06, C_ENVCLK0H = 0x07,
  C_ENVCLK1 = 0x08, C_ENVCLK1H = 0x09, C_RAMPDOWN = 0x0a, C_STOP = 0x0b,
  C_ZC = 0x0c, C_CONTROL = 0x0d, C_COMPRESS = 0x0e, C_STATUS = 0x0f,
  C_WAVE_IN_L = 0x10, C_WAVE_IN_R = 0x11, C_REPEAT = 0x14, C_ENVMODE = 0x15,
  C_TONEREL = 0x16, C_ENVIRQ = 0x17, C_PITCHBEND = 0x18
};
#define BIS 0x4000
#define BIE 0x8000

/* channel registers */
enum {
  R_WADDR = 0x0, R_MODE = 0x1, R_LADDR = 0x2, R_PANVOL = 0x3, R_ENV0 = 0x4,
  R_ENVDATA = 0x5, R_ENV1 = 0x6, R_EADDRH = 0x7, R_EADDR = 0x8, R_WPREV = 0x9,
  R_ENVLOOP = 0xa, R_WDATA = 0xb, R_ADPCMSEL = 0xd
};
/* phase registers */
enum { P_PHASEH = 0x0, P_RAMPCLK = 0x3, P_PHASE = 0x4 };

#define CH(s, c, r) ((s)->ch[((c) << 4) | (r)])
#define PH(s, c, r) ((s)->ph[((c) << 4) | (r)])

static uint32_t wave_addr(gpl_spu_t *s, unsigned c) { return ((uint32_t)(CH(s, c, R_MODE) & 0x3f) << 16) | CH(s, c, R_WADDR); }
static uint32_t loop_addr(gpl_spu_t *s, unsigned c) { return ((uint32_t)((CH(s, c, R_MODE) >> 6) & 0x3f) << 16) | CH(s, c, R_LADDR); }
static uint32_t env_addr_reg(gpl_spu_t *s, unsigned c) { return ((uint32_t)(CH(s, c, R_EADDRH) & 0x3f) << 16) | CH(s, c, R_EADDR); }
static void set_wave_addr(gpl_spu_t *s, unsigned c, uint32_t a)
{
  CH(s, c, R_WADDR) = (uint16_t)a;
  CH(s, c, R_MODE) = (uint16_t)((CH(s, c, R_MODE) & ~0x3fu) | ((a >> 16) & 0x3f));
}
static unsigned tone_mode(gpl_spu_t *s, unsigned c) { return (CH(s, c, R_MODE) >> 12) & 3; }
static int is_adpcm(gpl_spu_t *s, unsigned c) { return (CH(s, c, R_MODE) & 0x8000) != 0; }
static int is_16bit(gpl_spu_t *s, unsigned c) { return (CH(s, c, R_MODE) & 0x4000) != 0; }
static unsigned edd(gpl_spu_t *s, unsigned c) { return CH(s, c, R_ENVDATA) & 0x7f; }
static void set_edd(gpl_spu_t *s, unsigned c, unsigned v) { CH(s, c, R_ENVDATA) = (uint16_t)((CH(s, c, R_ENVDATA) & ~0x7fu) | (v & 0x7f)); }
static unsigned env_count(gpl_spu_t *s, unsigned c) { return CH(s, c, R_ENVDATA) >> 8; }
static void set_env_count(gpl_spu_t *s, unsigned c, unsigned v) { CH(s, c, R_ENVDATA) = (uint16_t)((CH(s, c, R_ENVDATA) & 0xff) | ((v & 0xff) << 8)); }
static unsigned env_load(gpl_spu_t *s, unsigned c) { return CH(s, c, R_ENV1) & 0xff; }

static uint32_t phase(gpl_spu_t *s, unsigned c) { return ((uint32_t)(PH(s, c, P_PHASEH) & 7) << 16) | PH(s, c, P_PHASE); }
static void update_rate(gpl_spu_t *s, unsigned c)
{
  /* MAME: rate = phase * 281250 / 2^19 samples/s; one tick is 1/70312.5 s */
  s->rate_fx[c] = phase(s, c) >> 1;
  s->rate_acc[c] = 0;
}

static unsigned envclk(gpl_spu_t *s, unsigned c)
{
  static const uint8_t reg[4] = { C_ENVCLK0, C_ENVCLK0H, C_ENVCLK1, C_ENVCLK1H };
  return (s->ctrl[reg[c >> 2]] >> ((c & 3) << 2)) & 15;
}
static uint16_t envclk_frames(gpl_spu_t *s, unsigned c)
{
  static const uint16_t n[16] = { 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 8192, 8192, 8192, 8192 };
  return n[envclk(s, c)];
}
static uint16_t rampdown_frames(gpl_spu_t *s, unsigned c)
{
  static const uint16_t n[8] = { 13 * 4, 13 * 16, 13 * 64, 13 * 256, 13 * 1024, 13 * 4096, 13 * 8192 > 65535 ? 65535 : 13 * 8192, 65535 };
  return n[PH(s, c, P_RAMPCLK) & 7];
}

/* OKI / Dialogic ADPCM, as MAME's oki_adpcm_state */
static const int16_t oki_steps[49] = {
  16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143,
  157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
  1060, 1166, 1282, 1411, 1552
};
static int16_t oki_clock(gpl_spu_t *s, unsigned c, unsigned nib)
{
  static const int8_t idx_shift[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
  int step = oki_steps[s->adpcm_step[c]];
  int diff = step / 8;
  if (nib & 1) diff += step / 4;
  if (nib & 2) diff += step / 2;
  if (nib & 4) diff += step;
  if (nib & 8) diff = -diff;
  diff += s->adpcm_signal[c];
  if (diff > 2047) diff = 2047;
  if (diff < -2048) diff = -2048;
  s->adpcm_signal[c] = (int16_t)diff;
  s->adpcm_step[c] = (int16_t)(s->adpcm_step[c] + idx_shift[nib & 7]);
  if (s->adpcm_step[c] < 0) s->adpcm_step[c] = 0;
  if (s->adpcm_step[c] > 48) s->adpcm_step[c] = 48;
  return (int16_t)diff;
}

static void start_channel(gpl_spu_t *s, unsigned c)
{
  s->ctrl[C_STATUS] |= (uint16_t)(1u << c);
  s->env_addr[c] = env_addr_reg(s, c);
  set_env_count(s, c, env_load(s, c));
  s->adpcm_signal[c] = 0;
  s->adpcm_step[c] = 0;
  s->sample_shift[c] = 0;
  s->envclk_frame[c] = envclk_frames(s, c);
  s->rampdown_frame[c] = rampdown_frames(s, c);
}

static void stop_channel(gpl_spu_t *s, unsigned c)
{
  uint16_t m = (uint16_t)(1u << c);
  s->ctrl[C_STATUS] &= (uint16_t)~m;
  CH(s, c, R_MODE) &= 0x7fff;
  s->ctrl[C_TONEREL] &= (uint16_t)~m;
  s->ctrl[C_RAMPDOWN] &= (uint16_t)~m;
}

void spu_reset(gpl_spu_t *s)
{
  memset(s, 0, sizeof(*s));
  s->ctrl[C_REPEAT] = 0x3f;
  s->ctrl[C_ENVMODE] = 0x3f;
}

uint16_t spu_ctrl_r(gpl_spu_t *s, unsigned off) { return s->ctrl[off & 0x3f]; }
uint16_t spu_ch_r(gpl_spu_t *s, unsigned off) { return s->ch[off & 0xff]; }
uint16_t spu_ph_r(gpl_spu_t *s, unsigned off) { return s->ph[off & 0xff]; }

void spu_ctrl_w(gpl_spu_t *s, unsigned off, uint16_t v)
{
  unsigned c;
  off &= 0x3f;
  switch (off) {
  case C_ENABLE: {
    uint16_t changed = s->ctrl[off] ^ v;
    s->ctrl[off] = v;
    for (c = 0; c < 16; c++) {
      uint16_t m = (uint16_t)(1u << c);
      if (!(changed & m)) continue;
      if (v & m) {
        if (!(s->ctrl[C_STOP] & m) && !(s->ctrl[C_STATUS] & m)) start_channel(s, c);
      } else if (s->ctrl[C_STATUS] & m) {
        stop_channel(s, c);
      }
    }
    return;
  }
  case C_MAINVOL: s->ctrl[off] = v & 0x7f; return;
  case C_FIQST: s->ctrl[off] &= (uint16_t)~v; s->fiq = s->ctrl[off] != 0; return;
  case C_BEATBASE: s->ctrl[off] = v & 0x7ff; s->beat_base = s->ctrl[off]; return;
  case C_BEAT:
    s->ctrl[off] &= (uint16_t)~(v & BIS);
    s->ctrl[off] &= BIS;
    s->ctrl[off] |= v & (uint16_t)~BIS;
    s->beat_irq = (s->ctrl[off] & (BIS | BIE)) == (BIS | BIE);
    return;
  case C_RAMPDOWN:
    s->ctrl[off] = v & s->ctrl[C_STATUS];
    for (c = 0; c < 16; c++)
      if (v & (1u << c)) s->rampdown_frame[c] = rampdown_frames(s, c);
    return;
  case C_STOP: {
    uint16_t old = s->ctrl[off];
    s->ctrl[off] &= (uint16_t)~v;
    for (c = 0; c < 16; c++) {
      uint16_t m = (uint16_t)(1u << c);
      if (!((old ^ s->ctrl[off]) & m)) continue;
      if ((s->ctrl[C_ENABLE] & m) && !(s->ctrl[C_STATUS] & m)) start_channel(s, c);
    }
    return;
  }
  case C_STATUS: return; /* read only */
  case C_ENVIRQ: s->ctrl[off] &= (uint16_t)~v; return;
  default: s->ctrl[off] = v; return;
  }
}

void spu_ch_w(gpl_spu_t *s, unsigned off, uint16_t v)
{
  off &= 0xff;
  switch (off & 15) {
  case R_PANVOL: v &= 0x7f7f; break;
  case R_ENVDATA: v &= 0xff7f; break;
  case R_ADPCMSEL: v &= 0xfe00; break;
  }
  s->ch[off] = v;
}

void spu_ph_w(gpl_spu_t *s, unsigned off, uint16_t v)
{
  off &= 0xff;
  switch (off & 15) {
  case P_PHASEH: v &= 7; s->ph[off] = v; update_rate(s, off >> 4); return;
  case 1: case 2: case P_RAMPCLK: v &= 7; break;
  case P_PHASE: s->ph[off] = v; update_rate(s, off >> 4); return;
  }
  s->ph[off] = v;
}

static void loop_channel(gpl_spu_t *s, unsigned c)
{
  set_wave_addr(s, c, loop_addr(s, c));
  s->sample_shift[c] = 0;
}

/* fetch the next sample into WDATA; 0 when the channel stopped */
static int fetch_sample(gpl_spu_t *s, unsigned c, spu_read_fn rd)
{
  unsigned tm = tone_mode(s, c);
  uint16_t raw;
  CH(s, c, R_WPREV) = CH(s, c, R_WDATA);
  raw = tm ? rd(wave_addr(s, c)) : CH(s, c, R_WDATA);
  if (is_adpcm(s, c)) {
    if (tm && raw == 0xffff) {
      if (tm == 1) { s->ctrl[C_STOP] |= (uint16_t)(1u << c); stop_channel(s, c); return 0; }
      loop_channel(s, c);
      CH(s, c, R_MODE) &= 0x7fff; /* the loop part is plain PCM */
    } else {
      CH(s, c, R_WDATA) = (uint16_t)(oki_clock(s, c, (raw >> s->sample_shift[c]) & 15) ^ 0x8000);
    }
  } else if (is_16bit(s, c)) {
    if (tm && raw == 0xffff) {
      if (tm == 1) { s->ctrl[C_STOP] |= (uint16_t)(1u << c); stop_channel(s, c); return 0; }
      loop_channel(s, c);
    } else {
      CH(s, c, R_WDATA) = raw;
    }
  } else if (tm) {
    if (s->sample_shift[c]) raw &= 0xff00;
    else raw = (uint16_t)(raw << 8);
    raw |= raw >> 8;
    if (raw == 0xffff) {
      if (tm == 1) { s->ctrl[C_STOP] |= (uint16_t)(1u << c); stop_channel(s, c); return 0; }
      loop_channel(s, c);
    } else {
      CH(s, c, R_WDATA) = raw;
    }
  }
  return 1;
}

static int advance_channel(gpl_spu_t *s, unsigned c, spu_read_fn rd)
{
  uint32_t n;
  s->rate_acc[c] += s->rate_fx[c];
  n = s->rate_acc[c] >> 16;
  s->rate_acc[c] &= 0xffff;
  while (n--) {
    if (!fetch_sample(s, c, rd)) return 0;
    if (is_adpcm(s, c)) {
      s->sample_shift[c] += 4;
      if (s->sample_shift[c] >= 16) { s->sample_shift[c] = 0; set_wave_addr(s, c, wave_addr(s, c) + 1); }
    } else if (is_16bit(s, c)) {
      set_wave_addr(s, c, wave_addr(s, c) + 1);
    } else {
      s->sample_shift[c] += 8;
      if (s->sample_shift[c] >= 16) { s->sample_shift[c] = 0; set_wave_addr(s, c, wave_addr(s, c) + 1); }
    }
  }
  return 1;
}

static void rampdown_tick(gpl_spu_t *s, unsigned c)
{
  unsigned old = edd(s, c), off = CH(s, c, R_ENVLOOP) >> 9;
  unsigned n = old >= off ? old - off : 0;
  if (n) {
    set_edd(s, c, n);
    s->rampdown_frame[c] = rampdown_frames(s, c);
  } else {
    s->ctrl[C_STOP] |= (uint16_t)(1u << c);
    stop_channel(s, c);
  }
}

static void envelope_tick(gpl_spu_t *s, unsigned c, spu_read_fn rd)
{
  unsigned count = env_count(s, c), cur = edd(s, c);
  if (count > 0) set_env_count(s, c, --count);
  if (count == 0) {
    uint16_t e0 = CH(s, c, R_ENV0);
    unsigned target = (e0 >> 8) & 0x7f, inc = e0 & 0x7f, n = cur;
    if (n != target) {
      if (e0 & 0x80) {
        n = cur >= inc ? cur - inc : 0;
        if (n < target) n = target;
        if (n == 0) { s->ctrl[C_STOP] |= (uint16_t)(1u << c); stop_channel(s, c); return; }
      } else {
        n = cur + inc;
        if (n >= target) n = target;
      }
    }
    if (n == target) {
      if (CH(s, c, R_ENV1) & 0x100) { /* repeat */
        unsigned rc = ((CH(s, c, R_ENV1) >> 9) & 0x7f) - 1;
        if (rc == 0) {
          CH(s, c, R_ENV0) = rd(s->env_addr[c]);
          CH(s, c, R_ENV1) = rd(s->env_addr[c] + 1);
          CH(s, c, R_ENVLOOP) = rd(s->env_addr[c] + 2);
          s->env_addr[c] = env_addr_reg(s, c) + (CH(s, c, R_ENVLOOP) & 0x1ff);
        } else {
          CH(s, c, R_ENV1) = (uint16_t)((CH(s, c, R_ENV1) & 0x1ff) | ((rc & 0x7f) << 9));
        }
      } else {
        CH(s, c, R_ENV0) = rd(s->env_addr[c]);
        CH(s, c, R_ENV1) = rd(s->env_addr[c] + 1);
        s->env_addr[c] += 2;
      }
    }
    set_env_count(s, c, env_load(s, c));
    set_edd(s, c, n);
  }
}

int16_t spu_tick(gpl_spu_t *s, spu_read_fn rd)
{
  int32_t left = 0, right = 0;
  unsigned c;
  /* beat counter */
  if (s->beat_base > 0) s->beat_base--;
  if (s->beat_base == 0) {
    uint16_t bc;
    s->beat_base = s->ctrl[C_BEATBASE];
    bc = s->ctrl[C_BEAT] & 0x3fff;
    if (bc > 0) {
      bc--;
      s->ctrl[C_BEAT] = (uint16_t)((s->ctrl[C_BEAT] & ~0x3fffu) | bc);
    }
    if (bc == 0 && (s->ctrl[C_BEAT] & BIE)) {
      s->ctrl[C_BEAT] |= BIS;
      s->beat_irq = 1;
    }
  }
  if (!s->ctrl[C_STATUS]) return 0;
  for (c = 0; c < 16; c++) {
    uint16_t m = (uint16_t)(1u << c);
    int32_t smp, vol, pan, pl, pr;
    if (!(s->ctrl[C_STATUS] & m)) continue;
    if (!advance_channel(s, c, rd)) continue;
    smp = (int16_t)(CH(s, c, R_WDATA) ^ 0x8000);
    if (!(s->ctrl[C_CONTROL] & 0x0200)) {
      int32_t prev = (int16_t)(CH(s, c, R_WPREV) ^ 0x8000);
      int32_t f = (int32_t)(s->rate_acc[c] >> 8);
      smp = ((prev * (0x100 - f)) >> 8) + ((smp * f) >> 8);
    }
    smp = (smp * (int32_t)edd(s, c)) >> 7;
    vol = CH(s, c, R_PANVOL) & 0x7f;
    pan = (CH(s, c, R_PANVOL) >> 8) & 0x7f;
    if (pan < 0x40) { pl = 0x7f * vol; pr = pan * 2 * vol; }
    else { pl = (0x7f - pan) * 2 * vol; pr = 0x7f * vol; }
    left += (smp * pl) >> 14;
    right += (smp * pr) >> 14;
    if (s->ctrl[C_RAMPDOWN] & m) {
      if (s->rampdown_frame[c] > 0) s->rampdown_frame[c]--;
      if (s->rampdown_frame[c] == 0) rampdown_tick(s, c);
    } else if (!(s->ctrl[C_ENVMODE] & m)) {
      if (s->envclk_frame[c] > 0) s->envclk_frame[c]--;
      if (s->envclk_frame[c] == 0) {
        envelope_tick(s, c, rd);
        s->envclk_frame[c] = envclk_frames(s, c);
      }
    }
  }
  if (((s->ctrl[C_CONTROL] >> 6) & 3) == 0) { left >>= 4; right >>= 4; }
  else { left >>= 2; right >>= 2; }
  left = (left * (int32_t)s->ctrl[C_MAINVOL]) >> 7;
  right = (right * (int32_t)s->ctrl[C_MAINVOL]) >> 7;
  left = (left + right) / 2;
  if (left > 32767) left = 32767;
  if (left < -32768) left = -32768;
  return (int16_t)left;
}
