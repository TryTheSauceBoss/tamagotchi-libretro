/* Interactive headless frontend: reads commands on stdin.
 *   run N            run N frames
 *   press BTN N      hold BTN (Y B A X L R U D LEFT RIGHT SEL START) N frames, then release
 *   shot FILE        write current frame as PPM
 *   quit
 * prints "ok" after each command. */
#include <dlfcn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libretro.h"
static unsigned W, H; static const uint16_t *FB; static size_t PITCH; static int pressed[16];
static void logp(enum retro_log_level l, const char *fmt, ...) { va_list ap; (void)l; va_start(ap, fmt); vfprintf(stderr, fmt, ap); va_end(ap); }
static bool env(unsigned cmd, void *data)
{
  switch (cmd) {
  case RETRO_ENVIRONMENT_GET_LOG_INTERFACE: ((struct retro_log_callback *)data)->log = logp; return true;
  case RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY: *(const char **)data = "/tmp/tama_sys"; return true;
  case RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY: *(const char **)data = "/tmp/tama_save"; return true;
  case RETRO_ENVIRONMENT_SET_PIXEL_FORMAT: case RETRO_ENVIRONMENT_SET_GEOMETRY: return true;
  case RETRO_ENVIRONMENT_SET_MESSAGE: fprintf(stderr, "OSD: %s\n", ((struct retro_message *)data)->msg); return true;
  case RETRO_ENVIRONMENT_GET_VARIABLE: { struct retro_variable *v = data; v->value = getenv(v->key); return v->value != NULL; }
  default: return false;
  }
}
static void video(const void *d, unsigned w, unsigned h, size_t p) { if (d) { FB = d; W = w; H = h; PITCH = p; } }
static size_t audio(const int16_t *d, size_t n) { (void)d; return n; }
static void poll_(void) {}
static int16_t state(unsigned port, unsigned dev, unsigned idx, unsigned id) { (void)port; (void)dev; (void)idx; return id < 16 ? pressed[id] : 0; }
static int bid(const char *s)
{
  static const char *n[] = {"B","Y","SEL","START","U","D","LEFT","RIGHT","A","X","L","R"};
  int i; for (i = 0; i < 12; i++) if (!strcmp(s, n[i])) return i; return 3;
}
int main(int argc, char **argv)
{
  void *h = dlopen(argv[1], RTLD_NOW); FILE *f; long n; void *buf; struct retro_game_info gi; char line[512];
#define S(name) typeof(&name) p_##name = dlsym(h, #name)
  S(retro_set_environment); S(retro_set_video_refresh); S(retro_set_audio_sample_batch);
  S(retro_set_input_poll); S(retro_set_input_state); S(retro_init); S(retro_load_game);
  S(retro_run); S(retro_unload_game); S(retro_deinit);
  (void)argc;
  p_retro_set_environment(env); p_retro_set_video_refresh(video); p_retro_set_audio_sample_batch(audio);
  p_retro_set_input_poll(poll_); p_retro_set_input_state(state); p_retro_init();
  f = fopen(argv[2], "rb"); fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
  buf = malloc(n); fread(buf, 1, n, f); fclose(f);
  gi.path = argv[2]; gi.data = buf; gi.size = n; gi.meta = NULL;
  if (!p_retro_load_game(&gi)) { printf("LOAD FAILED\n"); return 2; }
  printf("ok\n"); fflush(stdout);
  while (fgets(line, sizeof(line), stdin)) {
    char a[64] = "", b[256] = ""; int k = 0, i;
    sscanf(line, "%63s %255s %d", a, b, &k);
    if (!strcmp(a, "run")) { k = atoi(b); for (i = 0; i < k; i++) p_retro_run(); }
    else if (!strcmp(a, "press")) { int id = bid(b); pressed[id] = 1; for (i = 0; i < k; i++) p_retro_run(); pressed[id] = 0; p_retro_run(); }
    else if (!strcmp(a, "shot")) {
      unsigned x, y; FILE *o = fopen(b, "wb"); fprintf(o, "P6 %u %u 255\n", W, H);
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        uint16_t p = FB[y * (PITCH / 2) + x];
        unsigned char c[3] = { (unsigned char)((p >> 11) * 255 / 31), (unsigned char)(((p >> 5) & 63) * 255 / 63), (unsigned char)((p & 31) * 255 / 31) };
        fwrite(c, 1, 3, o);
      }
      fclose(o);
    }
    else if (!strcmp(a, "quit")) break;
    printf("ok\n"); fflush(stdout);
  }
  p_retro_unload_game(); p_retro_deinit();
  return 0;
}
