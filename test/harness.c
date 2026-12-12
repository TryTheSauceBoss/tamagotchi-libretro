/* Headless libretro frontend for testing: loads the core, runs frames with a
 * scripted button sequence, writes PPM snapshots.
 * usage: harness core.so rom outprefix seconds [script]
 * script: comma list of "sec:button" (button = Y B A X L R START), each held 6 frames. */
#include <dlfcn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "libretro.h"

static unsigned W, H;
static const uint16_t *FB;
static size_t PITCH;
static int pressed[16];
static const char *sysdir = "/tmp/tama_sys", *savedir = "/tmp/tama_save";

static void logp(enum retro_log_level l, const char *fmt, ...)
{
  va_list ap; (void)l;
  va_start(ap, fmt); vfprintf(stderr, fmt, ap); va_end(ap);
}
static bool env(unsigned cmd, void *data)
{
  switch (cmd) {
  case RETRO_ENVIRONMENT_GET_LOG_INTERFACE: ((struct retro_log_callback *)data)->log = logp; return true;
  case RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY: *(const char **)data = sysdir; return true;
  case RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY: *(const char **)data = savedir; return true;
  case RETRO_ENVIRONMENT_SET_PIXEL_FORMAT: return true;
  case RETRO_ENVIRONMENT_SET_MESSAGE: fprintf(stderr, "OSD: %s\n", ((struct retro_message *)data)->msg); return true;
  case RETRO_ENVIRONMENT_GET_VARIABLE: {
    /* core options from the environment: tama_link=enabled ... */
    struct retro_variable *v = (struct retro_variable *)data;
    v->value = getenv(v->key);
    return v->value != NULL;
  }
  case RETRO_ENVIRONMENT_SET_GEOMETRY: return true;
  default: return false;
  }
}
static void video(const void *d, unsigned w, unsigned h, size_t p) { if (d) { FB = d; W = w; H = h; PITCH = p; } }
static long nz;
static FILE *wav;
static size_t audio(const int16_t *d, size_t n) { size_t i; for (i = 0; i < 2*n; i++) if (d[i]) nz++; if (wav) fwrite(d, 4, n, wav); return n; }
static void poll(void) {}
static int16_t state(unsigned port, unsigned dev, unsigned idx, unsigned id) { (void)port; (void)dev; (void)idx; return id < 16 ? pressed[id] : 0; }

static void dump(const char *prefix, unsigned sec)
{
  char name[512];
  FILE *f;
  unsigned x, y;
  snprintf(name, sizeof(name), "%s_%03u.ppm", prefix, sec);
  f = fopen(name, "wb");
  fprintf(f, "P6 %u %u 255\n", W, H);
  for (y = 0; y < H; y++)
    for (x = 0; x < W; x++) {
      uint16_t p = ((const uint16_t *)((const uint8_t *)FB + y * PITCH))[x];
      unsigned char c[3] = { (unsigned char)((p >> 11) * 255 / 31), (unsigned char)(((p >> 5) & 63) * 255 / 63), (unsigned char)((p & 31) * 255 / 31) };
      fwrite(c, 1, 3, f);
    }
  fclose(f);
}

static int button_id(const char *s)
{
  if (!strcmp(s, "Y")) return RETRO_DEVICE_ID_JOYPAD_Y;
  if (!strcmp(s, "B")) return RETRO_DEVICE_ID_JOYPAD_B;
  if (!strcmp(s, "A")) return RETRO_DEVICE_ID_JOYPAD_A;
  if (!strcmp(s, "X")) return RETRO_DEVICE_ID_JOYPAD_X;
  if (!strcmp(s, "L")) return RETRO_DEVICE_ID_JOYPAD_L;
  if (!strcmp(s, "R")) return RETRO_DEVICE_ID_JOYPAD_R;
  if (!strcmp(s, "SEL")) return RETRO_DEVICE_ID_JOYPAD_SELECT;
  if (!strcmp(s, "U")) return RETRO_DEVICE_ID_JOYPAD_UP;
  if (!strcmp(s, "D")) return RETRO_DEVICE_ID_JOYPAD_DOWN;
  if (!strcmp(s, "LEFT")) return RETRO_DEVICE_ID_JOYPAD_LEFT;
  if (!strcmp(s, "RIGHT")) return RETRO_DEVICE_ID_JOYPAD_RIGHT;
  return RETRO_DEVICE_ID_JOYPAD_START;
}

int main(int argc, char **argv)
{
  void *h = dlopen(argv[1], RTLD_NOW);
  FILE *f;
  long n;
  void *buf;
  struct retro_game_info gi;
  unsigned secs = (unsigned)atoi(argv[4]), every = argc > 6 ? (unsigned)atoi(argv[6]) : 1, frame;
  int ev_sec[512], ev_btn[512], nev = 0, i;
  static char script[8192];
#define S(name) typeof(&name) p_##name = dlsym(h, #name)
  S(retro_set_environment); S(retro_set_video_refresh); S(retro_set_audio_sample_batch);
  S(retro_set_input_poll); S(retro_set_input_state); S(retro_init); S(retro_load_game);
  S(retro_run); S(retro_unload_game); S(retro_deinit);
  if (!h) { fprintf(stderr, "%s\n", dlerror()); return 1; }
  if (argc > 5 && argv[5][0]) {
    char *tok;
    snprintf(script, sizeof(script), "%s", argv[5]);
    for (tok = strtok(script, ","); tok && nev < 512; tok = strtok(NULL, ",")) {
      char b[8];
      if (sscanf(tok, "%d:%7s", &ev_sec[nev], b) == 2) ev_btn[nev++] = button_id(b);
    }
  }
  if (getenv("WAV")) wav = fopen(getenv("WAV"), "wb");
  p_retro_set_environment(env); p_retro_set_video_refresh(video); p_retro_set_audio_sample_batch(audio);
  p_retro_set_input_poll(poll); p_retro_set_input_state(state);
  p_retro_init();
  f = fopen(argv[2], "rb"); fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
  buf = malloc(n); fread(buf, 1, n, f); fclose(f);
  gi.path = argv[2]; gi.data = buf; gi.size = n; gi.meta = NULL;
  if (!p_retro_load_game(&gi)) { fprintf(stderr, "LOAD FAILED\n"); return 2; }
  for (frame = 0; frame < secs * 60; frame++) {
    unsigned sec = frame / 60, sub = frame % 60;
    memset(pressed, 0, sizeof(pressed));
    for (i = 0; i < nev; i++)
      if ((unsigned)ev_sec[i] == sec && sub < (getenv("PRESS") ? (unsigned)atoi(getenv("PRESS")) : 6u)) pressed[ev_btn[i]] = 1;
    p_retro_run();
    if (getenv("REALTIME")) { struct timespec ts = {0, 16666666}; nanosleep(&ts, NULL); }
    if (sub == 59 && (sec + 1) % every == 0) dump(argv[3], sec + 1);
  }
  fprintf(stderr, "AUDIO nonzero samples: %ld\n", nz);
  p_retro_unload_game();
  p_retro_deinit();
  return 0;
}
