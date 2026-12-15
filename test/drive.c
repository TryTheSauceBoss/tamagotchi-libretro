/* Interactive headless frontend: reads commands on stdin.
 *   run N            run N frames
 *   press BTN N      hold BTN (Y B A X L R U D LEFT RIGHT SEL START) N frames, then release (Y+A holds both)
 *   shot FILE        write current frame as PPM
 *   give TEXT        bytes for the main console's link line (\r \n \xHH escapes)
 *   take             print what the main console sent on its link line
 *   env NAME VALUE   set (or with -, unset) an environment variable
 *   cnpoke ADDR VAL  write a byte of the Connection's RAM (hex)
 *   mark TEXT        print a marker line on stderr
 *   shift N          move the Paradise wall clock forward N seconds
 *   snap N / load N  keep / restore an in-memory snapshot (Paradise models)
 *   dump N FILE      console N (0 main, 1 partner) flash to FILE; FILE@ADDR+LEN (hex) dumps memory as the CPU sees it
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
static int16_t state(unsigned port, unsigned dev, unsigned idx, unsigned id) { (void)port; (void)idx; return (dev == 1 && id < 16) ? pressed[id] : 0; } /* joypad only */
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
    else if (!strcmp(a, "press")) {
      /* BTN may combine buttons with '+', e.g. Y+A */
      char *t, *save = NULL;
      for (t = strtok_r(b, "+", &save); t; t = strtok_r(NULL, "+", &save)) pressed[bid(t)] = 1;
      for (i = 0; i < k; i++) p_retro_run();
      memset(pressed, 0, sizeof(pressed));
      p_retro_run();
    }
    else if (!strcmp(a, "shot")) {
      unsigned x, y; FILE *o = fopen(b, "wb"); fprintf(o, "P6 %u %u 255\n", W, H);
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        uint16_t p = FB[y * (PITCH / 2) + x];
        unsigned char c[3] = { (unsigned char)((p >> 11) * 255 / 31), (unsigned char)(((p >> 5) & 63) * 255 / 63), (unsigned char)((p & 31) * 255 / 31) };
        fwrite(c, 1, 3, o);
      }
      fclose(o);
    }
    else if (!strcmp(a, "snap") || !strcmp(a, "load")) {
      int (*snap)(int, int) = (int (*)(int, int))dlsym(h, "retro_tama_test_snapshot");
      if (!snap || !snap(atoi(b), a[0] == 'l')) fprintf(stderr, "snapshot %s %s failed\n", a, b);
    }
    else if (!strcmp(a, "ssave") || !strcmp(a, "sload")) {
      /* ssave FILE / sload FILE: RetroArch-style save state */
      size_t (*sz)(void) = (size_t (*)(void))dlsym(h, "retro_serialize_size");
      bool (*ser)(void *, size_t) = (bool (*)(void *, size_t))dlsym(h, "retro_serialize");
      bool (*unser)(const void *, size_t) = (bool (*)(const void *, size_t))dlsym(h, "retro_unserialize");
      size_t n = sz ? sz() : 0;
      void *mem = n ? malloc(n) : NULL;
      FILE *sf;
      if (mem && a[1] == 's' && ser(mem, n) && (sf = fopen(b, "wb"))) { fwrite(mem, 1, n, sf); fclose(sf); }
      else if (mem && a[1] == 'l' && (sf = fopen(b, "rb"))) {
        /* the file may be shorter (an older state) or longer (a linked pair) */
        long fl;
        fseek(sf, 0, SEEK_END); fl = ftell(sf); fseek(sf, 0, SEEK_SET);
        if (fl > 0 && (size_t)fl != n) { free(mem); n = (size_t)fl; mem = malloc(n); }
        if (!mem || fread(mem, 1, n, sf) != n || !unser(mem, n)) fprintf(stderr, "sload %s failed\n", b);
        fclose(sf);
      }
      free(mem);
    }
    else if (!strcmp(a, "smstate") || !strcmp(a, "smsave")) {
      /* smstate N FILE / smsave N FILE: load/save Smart console N's state */
      int (*f)(int, const char *, int) = (int (*)(int, const char *, int))dlsym(h, "retro_tama_test_smstate");
      char fn[256] = "";
      sscanf(line, "%*s %*s %255s", fn);
      if (!f || !f(atoi(b), fn, !strcmp(a, "smsave"))) fprintf(stderr, "%s %s failed\n", a, fn);
    }
    else if (!strcmp(a, "costate") || !strcmp(a, "cosave")) {
      /* costate N FILE / cosave N FILE: load/save colour console N's state */
      int (*f)(int, const char *, int) = (int (*)(int, const char *, int))dlsym(h, "retro_tama_test_costate");
      char fn[256] = "";
      sscanf(line, "%*s %*s %255s", fn);
      if (!f || !f(atoi(b), fn, !strcmp(a, "cosave"))) fprintf(stderr, "%s %s failed\n", a, fn);
    }
    else if (!strcmp(a, "coshift")) {
      /* coshift N SECONDS: move colour console N's RTC */
      void (*f)(int, long) = (void (*)(int, long))dlsym(h, "retro_tama_test_coshift");
      if (f) f(atoi(b), (long)k);
    }
    else if (!strcmp(a, "shift")) {
      /* move the consoles' wall clock forward by N seconds */
      static long total;
      char v[32];
      total += atol(b);
      snprintf(v, sizeof(v), "%ld", total);
      setenv("TAMA_TEST_CLOCK_SHIFT", v, 1);
    }
    else if (!strcmp(a, "give")) {
      /* give TEXT: bytes for the main console's link line; \r \n \xHH escapes */
      void (*give)(const uint8_t *, size_t) = (void (*)(const uint8_t *, size_t))dlsym(h, "retro_tama_test_give");
      uint8_t out[256]; size_t n = 0; const char *p = line + 5;
      while (*p && *p != '\n' && n < sizeof(out)) {
        if (p[0] == '\\' && p[1] == 'r') { out[n++] = '\r'; p += 2; }
        else if (p[0] == '\\' && p[1] == 'n') { out[n++] = '\n'; p += 2; }
        else if (p[0] == '\\' && p[1] == 'x') { unsigned v; sscanf(p + 2, "%2x", &v); out[n++] = (uint8_t)v; p += 4; }
        else out[n++] = (uint8_t)*p++;
      }
      if (give) give(out, n);
    }
    else if (!strcmp(a, "take")) {
      size_t (*take)(uint8_t *, size_t) = (size_t (*)(uint8_t *, size_t))dlsym(h, "retro_tama_test_take");
      uint8_t buf[4096]; size_t n = take ? take(buf, sizeof(buf)) : 0, j;
      fprintf(stderr, "TAKE %u:", (unsigned)n);
      for (j = 0; j < n && j < 200; j++) fputc(buf[j] >= 32 && buf[j] < 127 ? buf[j] : '.', stderr);
      fputc('\n', stderr);
    }
    else if (!strcmp(a, "env")) {
      /* env NAME VALUE (VALUE "-" unsets) */
      char v[128] = "";
      sscanf(line, "%*s %*s %127s", v);
      if (!strcmp(v, "-")) unsetenv(b); else setenv(b, v, 1);
    }
    else if (!strcmp(a, "dump")) {
      /* dump N FILE: flash of console N (0 main, 1 linked partner) */
      int (*dump)(int, const char *) = (int (*)(int, const char *))dlsym(h, "retro_tama_test_dump");
      char f[256] = "";
      sscanf(line, "%*s %*s %255s", f);
      if (!dump || !dump(atoi(b), f)) fprintf(stderr, "dump failed\n");
    }
    else if (!strcmp(a, "cnpoke")) {
      /* cnpoke ADDR VALUE (hex): Connection RAM */
      void (*poke)(unsigned, unsigned) = (void (*)(unsigned, unsigned))dlsym(h, "retro_tama_test_cnpoke");
      unsigned ad = 0, vv = 0;
      sscanf(line, "%*s %x %x", &ad, &vv);
      if (poke) poke(ad, vv);
    }
    else if (!strcmp(a, "mark")) fprintf(stderr, "MARK %s\n", b);
    else if (!strcmp(a, "quit")) break;
    printf("ok\n"); fflush(stdout);
  }
  p_retro_unload_game(); p_retro_deinit();
  return 0;
}
