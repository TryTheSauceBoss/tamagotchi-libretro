/*
 * Bandai - Tamagotchi (multi-model) libretro core
 *
 * Classic models (P1, P2, Angel, Mothra, other E0C6S46/S48 devices) run on
 * TamaLIB by Jean-Christophe Rona. Tamagotchi Paradise and My Lab run on
 * Capybara's SNC73410 models by infinition, through the Rust backend in
 * paradise/. The model is picked from the ROM itself.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License version 3.
 */
#include <libretro.h>

#include <cpu.h>
#include <hal.h>
#include <hw.h>
#include <tamalib.h>

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#include <direct.h>
#define mkdir_p(p) _mkdir(p)
#else
#include <unistd.h>
#include <sys/stat.h>
#include <dirent.h>
#define mkdir_p(p) mkdir(p, 0755)
#endif

#include "font.h"
#include "icons.h"
#include "paradise.h"
#include "tamago.h"
#include "conn.h"
#include "colour.h"
#include "meets.h"
#include "smart.h"
#include "unzip.h"

#define CORE_NAME    "Tamagotchi"
#define CORE_VERSION "1.0.0"
#define FPS          60
#define AUDIO_RATE   44100
#define AUDIO_FRAME  (AUDIO_RATE / FPS)

/* Largest frame any backend produces. */
#define MAX_W 320 /* room for two linked Paradise / My Lab screens */
#define MAX_H 160

/* Classic layout: 32x16 LCD at 6x, icon rows above and below. */
#define CL_SCALE 6
#define CL_W     (32 * CL_SCALE)
#define CL_ICON_H 32
#define CL_H     (CL_ICON_H + 16 * CL_SCALE + CL_ICON_H)

static retro_environment_t environ_cb;
static retro_video_refresh_t video_cb;
static retro_audio_sample_batch_t audio_batch_cb;
static retro_input_poll_t input_poll_cb;
static retro_input_state_t input_state_cb;
static retro_log_printf_t log_cb;

enum backend { BE_NONE, BE_CLASSIC, BE_PARADISE, BE_TAMAGO, BE_CONN, BE_COLOUR, BE_MEETS, BE_SMART };
enum pdz_phase { PDZ_KEY_SEARCH, PDZ_RUNNING, PDZ_FAILED };

static struct {
  enum backend be;
  char model[48];
  char save_path[1024];
  char content_path[1024];
  char system_dir[1024];
  uint16_t fb[MAX_W * MAX_H];
  unsigned w, h;
  int16_t audio[AUDIO_FRAME * 2];
  unsigned frames;

  /* options */
  int keep_time;          /* time keeps running while the core is closed */
  uint16_t lcd_bg, lcd_on, lcd_off;

  /* classic */
  u12_t rom[8192];
  uint32_t rom_crc;
  hal_t hal;
  bool_t lcd[16][32];
  bool_t icons[8];
  uint32_t freq_dhz;
  int playing;
  double phase;
  double tick_frac;
  uint64_t catchup_ticks; /* emulated ticks still owed for time spent closed */
  unsigned last_save_frame;

  /* tama-go */
  uint64_t tg_catchup; /* system ticks owed for time spent closed */
  uint64_t cn_catchup; /* Connection CPU cycles owed */
  uint64_t cn_catchup2; /* the same for the infrared partner */
  int cn_linked;        /* a second Connection is running beside the first */
  int co_linked;        /* the same for the colour models */
  int mt_linked;        /* and for the Meets / On */
  int sm_linked;        /* and the Smart (by sound) */
  double cn_phase;

  /* paradise */
  Paradise *pdz;
  enum pdz_phase phase_pdz;
  uint8_t *dump;
  size_t dump_len;
  uint32_t dump_crc;
  KeySearch *search;
  time_t search_started;
  uint64_t saved_revision;
  unsigned revision_changed_frame;
  unsigned dial_hold;
  int prev_dial_dir;
  int prev_dial_btn_l, prev_dial_btn_r;
  uint8_t prev_mask;

  /* Paradise / My Lab link: a second console next to the first, prongs joined */
  int link_opt;            /* option: look for a partner */
  Paradise *pdz2;          /* the partner, NULL when not linked */
  char save_path2[1024];
  char link_name[128];
  uint64_t saved_revision2;
  unsigned revision_changed_frame2;
  int focus;               /* which console the buttons drive: 0 left, 1 right */
  int prev_select;
  unsigned w1, h1, w2, h2; /* each console's screen */
} g;

/* ------------------------------------------------------------------------- */
/* helpers                                                                   */
/* ------------------------------------------------------------------------- */

static void logf_(enum retro_log_level lvl, const char *fmt, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (log_cb)
    log_cb(lvl, "[Tamagotchi] %s\n", buf);
}

static void osd(const char *msg, unsigned frames)
{
  struct retro_message m = { msg, frames };
  environ_cb(RETRO_ENVIRONMENT_SET_MESSAGE, &m);
}

static uint32_t crc32_buf(const uint8_t *d, size_t n)
{
  uint32_t c = 0xFFFFFFFFu;
  size_t i;
  int k;
  for (i = 0; i < n; i++) {
    c ^= d[i];
    for (k = 0; k < 8; k++)
      c = (c & 1) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
  }
  return ~c;
}

static uint16_t rgb(unsigned r, unsigned gg, unsigned b)
{
  return (uint16_t)(((r >> 3) << 11) | ((gg >> 2) << 5) | (b >> 3));
}

static void fill(uint16_t c)
{
  unsigned i;
  for (i = 0; i < g.w * g.h; i++)
    g.fb[i] = c;
}

static void text(int x, int y, const char *s, uint16_t c, int scale)
{
  for (; *s; s++, x += 6 * scale) {
    const uint8_t *gl = tama_glyph(*s);
    int r, col, sx, sy;
    for (r = 0; r < 7; r++)
      for (col = 0; col < 5; col++)
        if (gl[r] & (0x10 >> col))
          for (sy = 0; sy < scale; sy++)
            for (sx = 0; sx < scale; sx++) {
              int px = x + col * scale + sx, py = y + r * scale + sy;
              if (px >= 0 && py >= 0 && px < (int)g.w && py < (int)g.h)
                g.fb[py * g.w + px] = c;
            }
  }
}

static void text_center(int y, const char *s, uint16_t c, int scale)
{
  int w = (int)strlen(s) * 6 * scale - scale;
  text(((int)g.w - w) / 2, y, s, c, scale);
}

static int read_file(const char *path, uint8_t **out, size_t *len)
{
  FILE *f = fopen(path, "rb");
  long n;
  if (!f)
    return 0;
  fseek(f, 0, SEEK_END);
  n = ftell(f);
  fseek(f, 0, SEEK_SET);
  if (n <= 0 || n > 64 * 1024 * 1024) {
    fclose(f);
    return 0;
  }
  *out = (uint8_t *)malloc((size_t)n);
  if (!*out || fread(*out, 1, (size_t)n, f) != (size_t)n) {
    free(*out);
    *out = NULL;
    fclose(f);
    return 0;
  }
  fclose(f);
  *len = (size_t)n;
  return 1;
}

static int write_file(const char *path, const void *data, size_t len)
{
  char tmp[1100];
  FILE *f;
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  f = fopen(tmp, "wb");
  if (!f)
    return 0;
  if (fwrite(data, 1, len, f) != len) {
    fclose(f);
    remove(tmp);
    return 0;
  }
  fclose(f);
  remove(path);
  return rename(tmp, path) == 0;
}

static const char *base_name(const char *p)
{
  const char *a = strrchr(p, '/'), *b = strrchr(p, '\\');
  if (b > a)
    a = b;
  return a ? a + 1 : p;
}

static void make_save_path(const char *ext)
{
  const char *dir = NULL;
  char name[512];
  char *dot;
  snprintf(name, sizeof(name), "%s", g.content_path[0] ? base_name(g.content_path) : "tamagotchi");
  dot = strrchr(name, '.');
  if (dot)
    *dot = 0;
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  snprintf(g.save_path, sizeof(g.save_path), "%s/%s.%s", dir, name, ext);
}

static unsigned cpu_count(void)
{
#ifdef _WIN32
  SYSTEM_INFO si;
  GetSystemInfo(&si);
  return si.dwNumberOfProcessors ? si.dwNumberOfProcessors : 1;
#else
  long n = sysconf(_SC_NPROCESSORS_ONLN);
  return n > 0 ? (unsigned)n : 1;
#endif
}

static int joy(unsigned id)
{
  return input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, id) != 0;
}

/* ------------------------------------------------------------------------- */
/* options                                                                   */
/* ------------------------------------------------------------------------- */

static struct retro_variable option_defs[] = {
  { "tama_keep_time", "Keep time running while closed; enabled|disabled" },
  { "tama_lcd_palette", "Classic LCD colours; Greenish|Grey|White|Inverted" },
  { "tama_link", "Link a second console (Paradise / My Lab prongs, infrared, 4U NFC, Smart sound; restart content); disabled|enabled" },
  { NULL, NULL },
};

static void read_options(void)
{
  struct retro_variable v;
  v.key = "tama_keep_time";
  v.value = NULL;
  g.keep_time = !(environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &v) && v.value && !strcmp(v.value, "disabled"));

  v.key = "tama_link";
  v.value = NULL;
  g.link_opt = environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &v) && v.value && !strcmp(v.value, "enabled");

  v.key = "tama_lcd_palette";
  v.value = NULL;
  g.lcd_bg = rgb(0xC8, 0xD2, 0xB4);
  g.lcd_on = rgb(0x22, 0x2A, 0x1E);
  g.lcd_off = rgb(0xBA, 0xC4, 0xA6);
  if (environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &v) && v.value) {
    if (!strcmp(v.value, "Grey")) {
      g.lcd_bg = rgb(0xC4, 0xC4, 0xC0); g.lcd_on = rgb(0x24, 0x24, 0x28); g.lcd_off = rgb(0xB6, 0xB6, 0xB2);
    } else if (!strcmp(v.value, "White")) {
      g.lcd_bg = rgb(0xFF, 0xFF, 0xFF); g.lcd_on = rgb(0, 0, 0); g.lcd_off = rgb(0xF0, 0xF0, 0xF0);
    } else if (!strcmp(v.value, "Inverted")) {
      g.lcd_bg = rgb(0x10, 0x14, 0x10); g.lcd_on = rgb(0xB8, 0xF0, 0xA0); g.lcd_off = rgb(0x1C, 0x22, 0x1C);
    }
  }
}

/* ------------------------------------------------------------------------- */
/* classic backend (TamaLIB)                                                 */
/* ------------------------------------------------------------------------- */

#define CL_MAGIC "TAMACL01"

static void *h_malloc(u32_t s) { return malloc(s); }
static void h_free(void *p) { free(p); }
static void h_halt(void) {}
static bool_t h_log_on(log_level_t l) { (void)l; return 0; }
static void h_log(log_level_t l, char *fmt, ...)
{
  char buf[256];
  va_list ap;
  if (l != LOG_ERROR)
    return;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logf_(RETRO_LOG_WARN, "TamaLIB: %s", buf);
}
static void h_sleep(timestamp_t t) { (void)t; }
static timestamp_t h_ts(void) { return 0; }
static void h_screen(void) {}
static void h_matrix(u8_t x, u8_t y, bool_t v) { if (x < 32 && y < 16) g.lcd[y][x] = v; }
static void h_icon(u8_t i, bool_t v) { if (i < 8) g.icons[i] = v; }
static void h_freq(u32_t f) { g.freq_dhz = f; }
static void h_play(bool_t en) { g.playing = en; }
static int h_handler(void) { return 0; }

/* State fields in file order: pointer, size. */
#define CL_FIELDS(X) \
  X(s->pc, sizeof(u13_t)) X(s->x, sizeof(u12_t)) X(s->y, sizeof(u12_t)) \
  X(s->a, sizeof(u4_t)) X(s->b, sizeof(u4_t)) X(s->np, sizeof(u5_t)) \
  X(s->sp, sizeof(u8_t)) X(s->flags, sizeof(u4_t)) X(s->tick_counter, 4) \
  X(s->clk_timer_2hz_timestamp, 4) X(s->clk_timer_4hz_timestamp, 4) \
  X(s->clk_timer_8hz_timestamp, 4) X(s->clk_timer_16hz_timestamp, 4) \
  X(s->clk_timer_32hz_timestamp, 4) X(s->clk_timer_64hz_timestamp, 4) \
  X(s->clk_timer_128hz_timestamp, 4) X(s->clk_timer_256hz_timestamp, 4) \
  X(s->prog_timer_timestamp, 4) X(s->prog_timer_enabled, sizeof(bool_t)) \
  X(s->prog_timer_data, sizeof(u8_t)) X(s->prog_timer_rld, sizeof(u8_t)) \
  X(s->call_depth, 4) X(s->interrupts, sizeof(interrupt_t) * INT_SLOT_NUM) \
  X(s->cpu_halted, sizeof(bool_t)) X(s->memory, MEM_BUFFER_SIZE)

static size_t cl_state_size(void)
{
  size_t n = 0;
#define SZ(p, sz) n += (sz);
  state_t *s = cpu_get_state();
  (void)s;
  CL_FIELDS(SZ)
#undef SZ
  return n;
}

static void cl_state_save(uint8_t *out)
{
  state_t *s = cpu_get_state();
#define PUT(p, sz) memcpy(out, (p), (sz)); out += (sz);
  CL_FIELDS(PUT)
#undef PUT
}

static void cl_state_load(const uint8_t *in)
{
  state_t *s = cpu_get_state();
#define GET(p, sz) memcpy((p), in, (sz)); in += (sz);
  CL_FIELDS(GET)
#undef GET
  tamalib_refresh_hw();
}

/* Save file: magic, rom crc, unix time written, state. */
static void cl_write_save(void)
{
  size_t n = cl_state_size();
  uint8_t *buf = (uint8_t *)malloc(20 + n);
  uint64_t now = (uint64_t)time(NULL);
  if (!buf)
    return;
  memcpy(buf, CL_MAGIC, 8);
  memcpy(buf + 8, &g.rom_crc, 4);
  memcpy(buf + 12, &now, 8);
  cl_state_save(buf + 20);
  write_file(g.save_path, buf, 20 + n);
  free(buf);
}

static void cl_read_save(void)
{
  uint8_t *buf = NULL;
  size_t len = 0;
  uint32_t crc;
  uint64_t saved;
  if (!read_file(g.save_path, &buf, &len))
    return;
  if (len == 20 + cl_state_size() && !memcmp(buf, CL_MAGIC, 8)) {
    memcpy(&crc, buf + 8, 4);
    memcpy(&saved, buf + 12, 8);
    if (crc == g.rom_crc) {
      uint64_t now = (uint64_t)time(NULL);
      cl_state_load(buf + 20);
      if (g.keep_time && now > saved) {
        uint64_t away = now - saved;
        if (away > 7 * 24 * 3600)
          away = 7 * 24 * 3600;
        g.catchup_ticks = away * 32768ull;
      }
      logf_(RETRO_LOG_INFO, "restored classic save (%s)", g.save_path);
    }
  }
  free(buf);
}

static const char *cl_identify(uint32_t crc, size_t len)
{
  switch (crc) {
  case 0x5c864cb1: return "Tamagotchi P1";
  case 0x9f97539e: return "Tamagotchi P2";
  case 0x87bcb59f: return "Tamagotchi Angel";
  case 0x85e4bee9: return "Mothra Tamagotchi";
  case 0x08ffac1b: return "Digital Monster";
  case 0x19a9e54e: return "Digital Monster Ver.2";
  case 0x3000cf30: return "Digital Monster Ver.3";
  default: return len == 12288 ? "E0C6S46 device" : "E0C6S48 device";
  }
}

static int cl_load(const uint8_t *data, size_t len)
{
  size_t i, words = len / 2;
  if (len != 12288 && len != 16384)
    return 0;
  memset(g.rom, 0, sizeof(g.rom));
  /* Dumps store each 12-bit word big-endian in two bytes. */
  for (i = 0; i < words; i++)
    g.rom[i] = (u12_t)(data[2 * i + 1] | ((data[2 * i] & 0xF) << 8));
  g.rom_crc = crc32_buf(data, len);
  snprintf(g.model, sizeof(g.model), "%s", cl_identify(g.rom_crc, len));

  memset(&g.hal, 0, sizeof(g.hal));
  g.hal.malloc = h_malloc;
  g.hal.free = h_free;
  g.hal.halt = h_halt;
  g.hal.is_log_enabled = h_log_on;
  g.hal.log = h_log;
  g.hal.sleep_until = h_sleep;
  g.hal.get_timestamp = h_ts;
  g.hal.update_screen = h_screen;
  g.hal.set_lcd_matrix = h_matrix;
  g.hal.set_lcd_icon = h_icon;
  g.hal.set_frequency = h_freq;
  g.hal.play_frequency = h_play;
  g.hal.handler = h_handler;
  tamalib_register_hal(&g.hal);
  if (tamalib_init(g.rom, NULL, 1000000))
    return 0;
  tamalib_set_speed(0);
  tamalib_set_exec_mode(EXEC_MODE_RUN);

  g.be = BE_CLASSIC;
  g.w = CL_W;
  g.h = CL_H;
  make_save_path("tama");
  cl_read_save();
  return 1;
}

static void cl_run_ticks(uint32_t ticks)
{
  const state_t *s = cpu_get_state();
  uint32_t start = *s->tick_counter;
  while ((uint32_t)(*s->tick_counter - start) < ticks) {
    tamalib_set_exec_mode(EXEC_MODE_RUN);
    tamalib_step();
  }
}

static void cl_draw(void)
{
  unsigned x, y, i, sx, sy;
  fill(g.lcd_bg);
  for (y = 0; y < 16; y++)
    for (x = 0; x < 32; x++) {
      uint16_t c = g.lcd[y][x] ? g.lcd_on : g.lcd_off;
      for (sy = 0; sy < CL_SCALE - 1; sy++)
        for (sx = 0; sx < CL_SCALE - 1; sx++)
          g.fb[(CL_ICON_H + y * CL_SCALE + sy) * g.w + x * CL_SCALE + sx] = c;
    }
  for (i = 0; i < 8; i++) {
    unsigned ox = 8 + (i % 4) * 48, oy = i < 4 ? 0 : CL_ICON_H + 16 * CL_SCALE;
    uint16_t c = g.icons[i] ? g.lcd_on : g.lcd_off;
    for (y = 0; y < 16; y++)
      for (x = 0; x < 16; x++)
        if (tama_icons[i][y][x] == '#')
          for (sy = 0; sy < 2; sy++)
            for (sx = 0; sx < 2; sx++)
              g.fb[(oy + y * 2 + sy) * g.w + ox + x * 2 + sx] = c;
  }
}

static void cl_audio(void)
{
  unsigned i;
  double f = g.freq_dhz / 10.0;
  for (i = 0; i < AUDIO_FRAME; i++) {
    int16_t v = 0;
    if (g.playing && f > 20.0) {
      g.phase += f / AUDIO_RATE;
      if (g.phase >= 1.0)
        g.phase -= (double)(int)g.phase;
      v = g.phase < 0.5 ? 0x1800 : -0x1800;
    }
    g.audio[2 * i] = g.audio[2 * i + 1] = v;
  }
}

static void cl_frame(void)
{
  uint32_t ticks;
  clock_t t0;

  hw_set_button(BTN_LEFT, joy(RETRO_DEVICE_ID_JOYPAD_Y) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT));
  hw_set_button(BTN_MIDDLE, joy(RETRO_DEVICE_ID_JOYPAD_B) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN));
  hw_set_button(BTN_RIGHT, joy(RETRO_DEVICE_ID_JOYPAD_A) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT));

  /* Pay back time spent closed in slices, so the frontend stays responsive. */
  if (g.catchup_ticks) {
    t0 = clock();
    while (g.catchup_ticks && (clock() - t0) < CLOCKS_PER_SEC / 80) {
      uint32_t n = g.catchup_ticks > 32768 ? 32768 : (uint32_t)g.catchup_ticks;
      cl_run_ticks(n);
      g.catchup_ticks -= n;
    }
  }

  g.tick_frac += 32768.0 / FPS;
  ticks = (uint32_t)g.tick_frac;
  g.tick_frac -= ticks;
  cl_run_ticks(ticks);

  cl_draw();
  if (g.catchup_ticks) {
    char line[32];
    snprintf(line, sizeof(line), "CATCHING UP %luH", (unsigned long)(g.catchup_ticks / 32768 / 3600));
    text_center(2, line, g.lcd_on, 1);
  }
  cl_audio();

  /* The toy has no save button: keep the state on disk once a minute. */
  if (g.frames - g.last_save_frame >= 60 * FPS) {
    g.last_save_frame = g.frames;
    cl_write_save();
  }
}

/* ------------------------------------------------------------------------- */
/* Paradise / My Lab backend (Capybara)                                      */
/* ------------------------------------------------------------------------- */

static void key_cache_path_for(char *out, size_t n, uint32_t crc)
{
  snprintf(out, n, "%s/tamagotchi/keys/%08x.key", g.system_dir[0] ? g.system_dir : ".", (unsigned)crc);
}

static void key_cache_path(char *out, size_t n)
{
  key_cache_path_for(out, n, g.dump_crc);
}

static int parse_key(const char *path, uint32_t *key)
{
  uint8_t *buf = NULL;
  size_t len = 0;
  char s[32];
  if (!read_file(path, &buf, &len))
    return 0;
  if (len >= sizeof(s))
    len = sizeof(s) - 1;
  memcpy(s, buf, len);
  s[len] = 0;
  free(buf);
  *key = (uint32_t)strtoul(s, NULL, 16);
  return 1;
}

/* ------------------------------------------------------------------------- */
/* Paradise / My Lab link: a partner console, its prongs joined to ours      */
/* ------------------------------------------------------------------------- */

/* the consoles trade link bytes this many times a frame; each slice runs both
   at once on two threads */
#define LINK_SLICES 2
#define LINK_GAP 6 /* pixels between the two screens */
#define LINK_BAR 4 /* strip under the screens that marks which one has the buttons */

static int is_rom_name(const char *n)
{
  const char *dot = strrchr(n, '.');
  if (!dot) return 0;
  return !strcmp(dot, ".bin") || !strcmp(dot, ".BIN") || !strcmp(dot, ".Bin") || !strcmp(dot, ".zip") || !strcmp(dot, ".ZIP");
}

static long file_size_of(const char *path)
{
  FILE *f = fopen(path, "rb");
  long n;
  if (!f) return -1;
  fseek(f, 0, SEEK_END);
  n = ftell(f);
  fclose(f);
  return n;
}

static int find_partner_range(char *out, size_t n, long lo, long hi);
/* when set, a partner ROM must also pass this check */
static int (*partner_filter)(const char *path);
static int find_partner_sized(char *out, size_t n, long want)
{
  return find_partner_range(out, n, want, want);
}

/* First ROM (by name) in <system>/tamagotchi/link/ */
static int find_partner(char *out, size_t n)
{
  return find_partner_sized(out, n, 0);
}

/* First ROM (by name) in <system>/tamagotchi/link/ whose size is in [lo, hi]
   (any size when lo is 0) */
static int find_partner_range(char *out, size_t n, long lo, long hi)
{
  char dir[1100], best[512];
  best[0] = 0;
  snprintf(dir, sizeof(dir), "%s/tamagotchi/link", g.system_dir[0] ? g.system_dir : ".");
#ifdef _WIN32
  {
    WIN32_FIND_DATAA fd;
    char pat[1200];
    HANDLE h;
    snprintf(pat, sizeof(pat), "%s\\*", dir);
    h = FindFirstFileA(pat, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0;
    do {
      if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) && is_rom_name(fd.cFileName) &&
          (!best[0] || strcmp(fd.cFileName, best) < 0)) {
        char full[1400];
        snprintf(full, sizeof(full), "%s/%s", dir, fd.cFileName);
        long sz = lo ? file_size_of(full) : 0;
        if ((!lo || (sz >= lo && sz <= hi)) && (!partner_filter || partner_filter(full)))
          snprintf(best, sizeof(best), "%s", fd.cFileName);
      }
    } while (FindNextFileA(h, &fd));
    FindClose(h);
  }
#else
  {
    DIR *d = opendir(dir);
    struct dirent *e;
    if (!d) return 0;
    while ((e = readdir(d)) != NULL)
      if (e->d_name[0] != '.' && is_rom_name(e->d_name) && (!best[0] || strcmp(e->d_name, best) < 0)) {
        char full[1400];
        snprintf(full, sizeof(full), "%s/%s", dir, e->d_name);
        long sz = lo ? file_size_of(full) : 0;
        if ((!lo || (sz >= lo && sz <= hi)) && (!partner_filter || partner_filter(full)))
          snprintf(best, sizeof(best), "%s", e->d_name);
      }
    closedir(d);
  }
#endif
  if (!best[0]) return 0;
  snprintf(out, n, "%s/%s", dir, best);
  return 1;
}

/* The device key for a dump: <file>.key, the cache, or a known key. */
static int lookup_key(const uint8_t *data, size_t len, const char *file, uint32_t crc, uint32_t *key)
{
  char path[1200];
  uint8_t *list = NULL;
  size_t list_len = 0;
  int have = 0;
  snprintf(path, sizeof(path), "%s.key", file);
  if (parse_key(path, key) && pdz_key_works(data, len, *key)) return 1;
  key_cache_path_for(path, sizeof(path), crc);
  if (parse_key(path, key) && pdz_key_works(data, len, *key)) return 1;
  snprintf(path, sizeof(path), "%s/tamagotchi/keys/known.txt", g.system_dir[0] ? g.system_dir : ".");
  if (read_file(path, &list, &list_len)) {
    char *txt = (char *)realloc(list, list_len + 1), *line;
    if (!txt) { free(list); return 0; }
    txt[list_len] = 0;
    for (line = strtok(txt, "\r\n"); line && !have; line = strtok(NULL, "\r\n")) {
      *key = (uint32_t)strtoul(line, NULL, 16);
      have = pdz_key_works(data, len, *key);
    }
    free(txt);
  }
  return have;
}

static int same_name_ci(const char *a, const char *b)
{
  for (; *a && *b; a++, b++) {
    char x = *a >= 'A' && *a <= 'Z' ? (char)(*a + 32) : *a;
    char y = *b >= 'A' && *b <= 'Z' ? (char)(*b + 32) : *b;
    if (x != y) return 0;
  }
  return *a == *b;
}

static uint64_t pdz_wall(void);
static int link_start(void)
{
  char path[1100], name[512], *dot;
  uint8_t *data = NULL, *save = NULL;
  size_t len = 0, save_len = 0;
  uint32_t key = 0, crc, sz;
  int has_key = 0, same;
  const char *dir = NULL;

  if (!find_partner(path, sizeof(path))) {
    osd("Link: put the partner's ROM in system/tamagotchi/link/", 360);
    return 0;
  }
  if (!read_file(path, &data, &len)) return 0;
  if (unzip_is_zip(data, len)) {
    size_t ulen = 0;
    uint8_t *u = unzip_largest(data, len, 8 * 1024, 32u << 20, &ulen);
    free(data);
    if (!u) return 0;
    data = u;
    len = ulen;
  }
  if (!pdz_probe(data, len)) {
    free(data);
    osd("Link: the partner ROM is not a Paradise or My Lab dump", 360);
    return 0;
  }
  crc = crc32_buf(data, len < (1u << 20) ? len : (1u << 20));
  if (pdz_needs_key(data, len)) {
    has_key = lookup_key(data, len, path, crc, &key);
    if (!has_key) {
      free(data);
      osd("Link: load the partner ROM on its own once first, to find its key", 420);
      return 0;
    }
  }
  g.pdz2 = pdz_create(data, len, key, has_key);
  free(data);
  if (!g.pdz2) return 0;

  /* its own save; a second copy of the same ROM gets a separate one */
  snprintf(name, sizeof(name), "%s", base_name(path));
  dot = strrchr(name, '.');
  if (dot) *dot = 0;
  snprintf(g.link_name, sizeof(g.link_name), "%s", name);
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  {
    /* same dump as the main console (same name, or same size and contents start) */
    char mine[512], *d2;
    snprintf(mine, sizeof(mine), "%s", base_name(g.content_path));
    d2 = strrchr(mine, '.');
    if (d2) *d2 = 0;
    same = same_name_ci(mine, name);
  }
  if (same)
    snprintf(g.save_path2, sizeof(g.save_path2), "%s/%s.link.pdzsav", dir, name);
  else
    snprintf(g.save_path2, sizeof(g.save_path2), "%s/%s.pdzsav", dir, name);
  if (read_file(g.save_path2, &save, &save_len)) {
    if (pdz_restore(g.pdz2, save, save_len, g.keep_time ? pdz_wall() : 0))
      logf_(RETRO_LOG_INFO, "restored link partner save (%s)", g.save_path2);
    else
      logf_(RETRO_LOG_WARN, "link partner save not usable (%s)", g.save_path2);
    free(save);
  }
  {
    char lower[512];
    size_t i;
    snprintf(lower, sizeof(lower), "%s", name);
    for (i = 0; lower[i]; i++)
      if (lower[i] >= 'A' && lower[i] <= 'Z') lower[i] = (char)(lower[i] - 'A' + 'a');
    pdz_set_jade_forest(g.pdz2, strstr(lower, "jade") || strstr(lower, "forest"));
  }
  pdz_clock(g.pdz2, pdz_wall());
  g.saved_revision2 = pdz_flash_revision(g.pdz2);
  g.revision_changed_frame2 = 0;
  sz = pdz_frame_size(g.pdz2);
  g.w2 = sz & 0xFFFF;
  g.h2 = sz >> 16;
  g.focus = 0;
  {
    char msg[200];
    snprintf(msg, sizeof(msg), "Linked with %s. Select switches which one the buttons control", name);
    osd(msg, 420);
  }
  return 1;
}

static void link_write_save(void)
{
  size_t n;
  uint8_t *buf;
  uint64_t now = pdz_wall();
  if (!g.pdz2) return;
  n = pdz_save(g.pdz2, now, NULL, 0);
  buf = (uint8_t *)malloc(n);
  if (!buf) return;
  pdz_save(g.pdz2, now, buf, n);
  write_file(g.save_path2, buf, n);
  free(buf);
  g.saved_revision2 = pdz_flash_revision(g.pdz2);
}

/* carry what each console sent over to the other */
static unsigned link_ticks;

static void link_trace(char dir, const uint8_t *b, size_t n)
{
  size_t i;
  const char *mode = getenv("TAMA_LINK_TRACE");
  fprintf(stderr, "LINK %c %u @%u:", dir, (unsigned)n, link_ticks);
  for (i = 0; i < n && i < 48; i++)
    fputc(b[i] >= 32 && b[i] < 127 ? b[i] : '.', stderr);
  if (mode && !strcmp(mode, "hex")) {
    fputs(" |", stderr);
    for (i = 0; i < n && i < 64; i++)
      fprintf(stderr, "%02x", b[i]);
  }
  fputc('\n', stderr);
}

static void link_exchange(void)
{
  uint8_t buf[4096];
  size_t n;
  static int trace = -1;
  if (trace < 0) trace = getenv("TAMA_LINK_TRACE") != NULL;
  link_ticks++;
  while ((n = pdz_link_take(g.pdz, buf, sizeof(buf))) > 0) {
    if (trace) link_trace('>', buf, n);
    pdz_link_give(g.pdz2, buf, n);
  }
  while ((n = pdz_link_take(g.pdz2, buf, sizeof(buf))) > 0) {
    if (trace) link_trace('<', buf, n);
    pdz_link_give(g.pdz, buf, n);
  }
}

/* both screens side by side, a bar under the one the buttons drive */
static void link_compose(void)
{
  static uint16_t a[MAX_W * MAX_H], b[MAX_W * MAX_H];
  unsigned x, y, h = g.h - LINK_BAR, x2 = g.w1 + LINK_GAP;
  uint16_t bg = rgb(0x20, 0x20, 0x28), on = rgb(0xFF, 0x8C, 0xD8), off = rgb(0x40, 0x40, 0x50);
  pdz_frame(g.pdz, a, sizeof(a) / sizeof(a[0]));
  pdz_frame(g.pdz2, b, sizeof(b) / sizeof(b[0]));
  for (y = 0; y < g.h; y++)
    for (x = 0; x < g.w; x++)
      g.fb[y * g.w + x] = bg;
  for (y = 0; y < g.h1 && y < h; y++)
    memcpy(&g.fb[(y + (h - g.h1) / 2) * g.w], &a[y * g.w1], g.w1 * 2);
  for (y = 0; y < g.h2 && y < h; y++)
    memcpy(&g.fb[(y + (h - g.h2) / 2) * g.w + x2], &b[y * g.w2], g.w2 * 2);
  for (y = h + 1; y < g.h; y++) {
    for (x = 0; x < g.w1; x++) g.fb[y * g.w + x] = g.focus == 0 ? on : off;
    for (x = 0; x < g.w2; x++) g.fb[y * g.w + x2 + x] = g.focus == 1 ? on : off;
  }
}


static void pdz_start(uint32_t key, int has_key)
{
  uint8_t *save = NULL;
  size_t save_len = 0;
  uint32_t sz;

  g.pdz = pdz_create(g.dump, g.dump_len, key, has_key);
  if (!g.pdz) {
    g.phase_pdz = PDZ_FAILED;
    return;
  }
  free(g.dump);
  g.dump = NULL;
  {
    /* Jade Forest moves its sound flag; like Capybara, recognise it by name. */
    char lower[1024];
    size_t i;
    snprintf(lower, sizeof(lower), "%s", base_name(g.content_path));
    for (i = 0; lower[i]; i++)
      if (lower[i] >= 'A' && lower[i] <= 'Z')
        lower[i] = (char)(lower[i] - 'A' + 'a');
    pdz_set_jade_forest(g.pdz, strstr(lower, "jade") || strstr(lower, "forest"));
  }

  if (read_file(g.save_path, &save, &save_len)) {
    if (pdz_restore(g.pdz, save, save_len, g.keep_time ? pdz_wall() : 0))
      logf_(RETRO_LOG_INFO, "restored Paradise save (%s)", g.save_path);
    free(save);
  }
  pdz_clock(g.pdz, pdz_wall());
  g.saved_revision = pdz_flash_revision(g.pdz);
  g.phase_pdz = PDZ_RUNNING;

  sz = pdz_frame_size(g.pdz);
  g.w1 = sz & 0xFFFF;
  g.h1 = sz >> 16;
  if (g.link_opt && link_start())
    sz = (g.w1 + LINK_GAP + g.w2) | ((uint32_t)((g.h1 > g.h2 ? g.h1 : g.h2) + LINK_BAR) << 16);
  if ((sz & 0xFFFF) != g.w || (sz >> 16) != g.h) {
    struct retro_game_geometry geo;
    g.w = sz & 0xFFFF;
    g.h = sz >> 16;
    memset(&geo, 0, sizeof(geo));
    geo.base_width = g.w;
    geo.base_height = g.h;
    geo.max_width = MAX_W;
    geo.max_height = MAX_H;
    geo.aspect_ratio = (float)g.w / (float)g.h;
    environ_cb(RETRO_ENVIRONMENT_SET_GEOMETRY, &geo);
  }
  if (pdz_is_my_lab(g.pdz))
    snprintf(g.model, sizeof(g.model), "My Lab Tamagotchi");
  if (pdz_is_pix(g.pdz)) {
    snprintf(g.model, sizeof(g.model), "Tamagotchi Pix (experimental)");
    osd("Tamagotchi Pix: experimental (no camera or touch yet)", 300);
  }
  fill(0);
}

static void pdz_write_save(void)
{
  size_t n;
  uint8_t *buf;
  uint64_t now = pdz_wall();
  if (!g.pdz)
    return;
  n = pdz_save(g.pdz, now, NULL, 0);
  buf = (uint8_t *)malloc(n);
  if (!buf)
    return;
  pdz_save(g.pdz, now, buf, n);
  write_file(g.save_path, buf, n);
  free(buf);
  g.saved_revision = pdz_flash_revision(g.pdz);
}

static int pdz_load(const uint8_t *data, size_t len)
{
  uint32_t key = 0;
  char path[1100];
  int have = 0;

  if (!pdz_probe(data, len))
    return 0;
  g.be = BE_PARADISE;
  snprintf(g.model, sizeof(g.model), "Tamagotchi Paradise");
  g.dump = (uint8_t *)malloc(len);
  if (!g.dump)
    return 0;
  memcpy(g.dump, data, len);
  g.dump_len = len;
  g.dump_crc = crc32_buf(data, len < (1u << 20) ? len : (1u << 20));
  g.w = 128;
  g.h = 128;
  make_save_path("pdzsav");

  if (!pdz_needs_key(data, len)) {
    pdz_start(0, 0);
    return g.phase_pdz != PDZ_FAILED;
  }
  /* 1. <rom>.key next to the ROM  2. cached key from an earlier search */
  if (g.content_path[0]) {
    snprintf(path, sizeof(path), "%s.key", g.content_path);
    have = parse_key(path, &key) && pdz_key_works(data, len, key);
  }
  if (!have) {
    key_cache_path(path, sizeof(path));
    have = parse_key(path, &key) && pdz_key_works(data, len, key);
  }
  if (!have) {
    /* 3. any key found earlier for another dump: devices often share one */
    uint8_t *list = NULL;
    size_t list_len = 0;
    snprintf(path, sizeof(path), "%s/tamagotchi/keys/known.txt", g.system_dir[0] ? g.system_dir : ".");
    if (read_file(path, &list, &list_len)) {
      char *txt = (char *)realloc(list, list_len + 1), *line;
      if (txt) {
        txt[list_len] = 0;
        for (line = strtok(txt, "\r\n"); line && !have; line = strtok(NULL, "\r\n")) {
          key = (uint32_t)strtoul(line, NULL, 16);
          have = pdz_key_works(data, len, key);
        }
        free(txt);
      } else {
        free(list);
      }
    }
    if (have) {
      char hex[16];
      key_cache_path(path, sizeof(path));
      snprintf(hex, sizeof(hex), "%08x\n", (unsigned)key);
      write_file(path, hex, strlen(hex));
    }
  }
  if (have) {
    pdz_start(key, 1);
    return g.phase_pdz != PDZ_FAILED;
  }
  /* 4. find it: runs in the background, the screen shows progress */
  g.search = pdz_key_search_start(data, len, cpu_count());
  g.search_started = time(NULL);
  g.phase_pdz = PDZ_KEY_SEARCH;
  osd("First boot: finding this Tamagotchi's device key (one time only)", 300);
  return 1;
}

static void pdz_search_screen(uint64_t done)
{
  char line[48];
  unsigned pct = (unsigned)(done * 100 / 0x100000000ull);
  long secs = (long)(time(NULL) - g.search_started);
  unsigned bar, x, y;
  fill(rgb(0x18, 0x1C, 0x3A));
  text_center(14, "TAMAGOTCHI", rgb(0xFF, 0x8C, 0xD8), 2);
  text_center(32, "PARADISE", rgb(0x8C, 0xE0, 0xFF), 2);
  text_center(56, "FIRST BOOT:", 0xFFFF, 1);
  text_center(66, "FINDING DEVICE KEY", 0xFFFF, 1);
  if (pct > 100)
    pct = 100;
  bar = (g.w - 20) * pct / 100;
  for (y = 82; y < 92; y++)
    for (x = 10; x < g.w - 10; x++)
      g.fb[y * g.w + x] = x - 10 < bar ? rgb(0xFF, 0x8C, 0xD8) : rgb(0x40, 0x44, 0x70);
  snprintf(line, sizeof(line), "%u%%  %lds", pct, secs);
  text_center(98, line, 0xFFFF, 1);
  text_center(112, "ONLY HAPPENS ONCE", rgb(0xA0, 0xA0, 0xC0), 1);
}

/* Wall clock for the running Paradise consoles. test/drive.c can move it
   forward (TAMA_TEST_CLOCK_SHIFT, seconds) to skip naps and nights. */
static uint64_t pdz_frames;
static uint64_t pdz_wall(void)
{
  const char *shift = getenv("TAMA_TEST_CLOCK_SHIFT");
  /* TAMA_TEST_VCLOCK: time follows emulated frames, not the host clock,
     so a test driver that pauses between commands does not jump time. */
  const char *vc = getenv("TAMA_TEST_VCLOCK");
  uint64_t base = vc ? (uint64_t)atoll(vc) + pdz_frames / 60 : (uint64_t)time(NULL);
  return base + (uint64_t)(shift ? atol(shift) : 0);
}

static void pdz_frame_run(void)
{
  uint8_t mask = 0;
  int dir;

  pdz_frames++;

  if (g.phase_pdz == PDZ_KEY_SEARCH) {
    uint32_t key = 0;
    uint64_t done = 0;
    int r = pdz_key_search_poll(g.search, &key, &done);
    if (r == 0) {
      pdz_search_screen(done);
      return;
    }
    pdz_key_search_free(g.search);
    g.search = NULL;
    if (r == 1) {
      char path[1100], hex[16];
      snprintf(path, sizeof(path), "%s/tamagotchi", g.system_dir);
      mkdir_p(path);
      snprintf(path, sizeof(path), "%s/tamagotchi/keys", g.system_dir);
      mkdir_p(path);
      key_cache_path(path, sizeof(path));
      snprintf(hex, sizeof(hex), "%08x\n", (unsigned)key);
      write_file(path, hex, strlen(hex));
      {
        FILE *known;
        snprintf(path, sizeof(path), "%s/tamagotchi/keys/known.txt", g.system_dir);
        known = fopen(path, "ab");
        if (known) {
          fputs(hex, known);
          fclose(known);
        }
      }
      logf_(RETRO_LOG_INFO, "device key %08x saved", (unsigned)key);
      osd("Device key found and saved", 180);
      pdz_start(key, 1);
    } else {
      g.phase_pdz = PDZ_FAILED;
    }
  }
  if (g.phase_pdz == PDZ_FAILED) {
    fill(rgb(0x30, 0, 0));
    text_center(40, "THIS DUMP", 0xFFFF, 1);
    text_center(52, "DID NOT BOOT", 0xFFFF, 1);
    text_center(72, "CHECK THAT IT IS A", 0xFFFF, 1);
    text_center(84, "FULL 16MB FLASH DUMP", 0xFFFF, 1);
    return;
  }

  /* Select switches which linked console the buttons drive */
  {
    int sel = joy(RETRO_DEVICE_ID_JOYPAD_SELECT);
    if (g.pdz2 && sel && !g.prev_select) {
      g.focus ^= 1;
      g.dial_hold = 0;
      pdz_buttons(g.focus ? g.pdz : g.pdz2, 0);
    }
    g.prev_select = sel;
  }
  {
    Paradise *in = g.pdz2 && g.focus ? g.pdz2 : g.pdz;
    /* A, B, C like the toy (left, middle, right); X presses the dial. */
    if (joy(RETRO_DEVICE_ID_JOYPAD_Y)) mask |= 1;
    if (joy(RETRO_DEVICE_ID_JOYPAD_B)) mask |= 2;
    if (joy(RETRO_DEVICE_ID_JOYPAD_A)) mask |= 4;
    if (joy(RETRO_DEVICE_ID_JOYPAD_X) || joy(RETRO_DEVICE_ID_JOYPAD_START)) mask |= 8;
    pdz_buttons(in, mask);

    /* Dial: L/R shoulder or d-pad left/right, one detent per press, repeats when held. */
    dir = 0;
    if (joy(RETRO_DEVICE_ID_JOYPAD_L) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT) || joy(RETRO_DEVICE_ID_JOYPAD_UP))
      dir = -1;
    if (joy(RETRO_DEVICE_ID_JOYPAD_R) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN))
      dir = dir ? 0 : 1;
    if (dir != g.prev_dial_dir) {
      g.dial_hold = 0;
      if (dir)
        pdz_dial(in, dir);
    } else if (dir && ++g.dial_hold > 24 && g.dial_hold % 8 == 0) {
      pdz_dial(in, dir);
    }
    g.prev_dial_dir = dir;
  }

  pdz_clock(g.pdz, pdz_wall());
  if (g.pdz2)
    pdz_clock(g.pdz2, pdz_wall());
  {
    /* Wall clock for the Pix RTC chip, in local time. */
    time_t now = time(NULL);
    struct tm lt, ut;
#ifdef _WIN32
    localtime_s(&lt, &now);
    gmtime_s(&ut, &now);
#else
    localtime_r(&now, &lt);
    gmtime_r(&now, &ut);
#endif
    lt.tm_isdst = 0;
    ut.tm_isdst = 0;
    pdz_set_wall(g.pdz, (int64_t)now, (int32_t)difftime(mktime(&lt), mktime(&ut)));
  }
  if (!g.pdz2) {
    pdz_run(g.pdz, 1000000 / FPS);
    pdz_frame(g.pdz, g.fb, sizeof(g.fb) / sizeof(g.fb[0]));
    {
      int16_t mono[AUDIO_FRAME];
      size_t i, n = pdz_audio(g.pdz, mono, AUDIO_FRAME);
      for (i = 0; i < n; i++)
        g.audio[2 * i] = g.audio[2 * i + 1] = mono[i];
    }
  } else {
    /* linked: run both in short slices, passing the prongs' bytes between them */
    int k;
    for (k = 0; k < LINK_SLICES; k++) {
      pdz_run_pair(g.pdz, g.pdz2, 1000000 / FPS / LINK_SLICES);
      link_exchange();
    }
    link_compose();
    {
      int16_t m1[AUDIO_FRAME], m2[AUDIO_FRAME];
      size_t i, n1, n2;
      memset(m1, 0, sizeof(m1));
      memset(m2, 0, sizeof(m2));
      n1 = pdz_audio(g.pdz, m1, AUDIO_FRAME);
      n2 = pdz_audio(g.pdz2, m2, AUDIO_FRAME);
      (void)n1; (void)n2;
      for (i = 0; i < AUDIO_FRAME; i++) {
        /* left console on the left channel, the partner on the right, a little of each in both */
        int l = m1[i] + m2[i] / 3, r = m2[i] + m1[i] / 3;
        g.audio[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
        g.audio[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
      }
    }
    if (pdz_flash_revision(g.pdz2) != g.saved_revision2) {
      if (!g.revision_changed_frame2)
        g.revision_changed_frame2 = g.frames;
      else if (g.frames - g.revision_changed_frame2 > 2 * FPS) {
        link_write_save();
        g.revision_changed_frame2 = 0;
      }
    }
  }

  /* The game writes its save to flash; mirror it to disk shortly after. */
  if (pdz_flash_revision(g.pdz) != g.saved_revision) {
    if (!g.revision_changed_frame)
      g.revision_changed_frame = g.frames;
    else if (g.frames - g.revision_changed_frame > 2 * FPS) {
      pdz_write_save();
      g.revision_changed_frame = 0;
    }
  }
}


/* ------------------------------------------------------------------------- */
/* TamaTown Tama-Go backend (own 6502 + GeneralPlus hardware model)          */
/* ------------------------------------------------------------------------- */

#define TG_MAGIC_FILE "TAMATG01"
#define TG_SCALE 4
#define TG_ICON_H 18

static const char *const tg_icon_names[TG_ICONS] = {
  "INFO", "FOOD", "TOILET", "DOOR", "FIGURE", "TRAIN", "MEDIC", "IR", "ALBUM", "!"
};

static void tg_write_save(void)
{
  size_t n = tg_state_size();
  uint8_t *buf = (uint8_t *)malloc(16 + n);
  uint64_t now = (uint64_t)time(NULL);
  if (!buf)
    return;
  memcpy(buf, TG_MAGIC_FILE, 8);
  memcpy(buf + 8, &now, 8);
  tg_state_save(buf + 16);
  write_file(g.save_path, buf, 16 + n);
  free(buf);
}

static void tg_read_save(void)
{
  uint8_t *buf = NULL;
  size_t len = 0;
  uint64_t saved, now = (uint64_t)time(NULL);
  if (!read_file(g.save_path, &buf, &len))
    return;
  if (len >= 16 && !memcmp(buf, TG_MAGIC_FILE, 8) && tg_state_load(buf + 16, len - 16)) {
    memcpy(&saved, buf + 8, 8);
    if (g.keep_time && now > saved) {
      uint64_t away = now - saved;
      if (away > 7 * 24 * 3600)
        away = 7 * 24 * 3600;
      g.tg_catchup = away * (uint64_t)TG_FCPU;
    }
    logf_(RETRO_LOG_INFO, "restored Tama-Go save (%s)", g.save_path);
  }
  free(buf);
}

static int tgo_load(const uint8_t *data, size_t len)
{
  if (!tg_probe(data, len) || !tg_init(data, len))
    return 0;
  g.be = BE_TAMAGO;
  snprintf(g.model, sizeof(g.model), "TamaTown Tama-Go");
  g.w = TG_LCD_W * TG_SCALE;
  g.h = TG_ICON_H + TG_LCD_H * TG_SCALE + TG_ICON_H;
  make_save_path("tgo");
  tg_read_save();
  return 1;
}

static uint16_t mix565(uint16_t a, uint16_t b, unsigned num, unsigned den)
{
  unsigned ra = a >> 11, ga = (a >> 5) & 63, ba = a & 31;
  unsigned rb = b >> 11, gb = (b >> 5) & 63, bb = b & 31;
  unsigned r = (ra * (den - num) + rb * num) / den;
  unsigned gg = (ga * (den - num) + gb * num) / den;
  unsigned bl = (ba * (den - num) + bb * num) / den;
  return (uint16_t)((r << 11) | (gg << 5) | bl);
}

static void tgo_frame(void)
{
  uint8_t pix[TG_LCD_H][TG_LCD_W], icons[TG_ICONS];
  uint16_t shade[4];
  unsigned x, y, sx, sy, i, mask = 0;

  if (joy(RETRO_DEVICE_ID_JOYPAD_Y) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT)) mask |= 1;
  if (joy(RETRO_DEVICE_ID_JOYPAD_B) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN)) mask |= 2;
  if (joy(RETRO_DEVICE_ID_JOYPAD_A) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT)) mask |= 4;

  if (g.tg_catchup) {
    tg_set_buttons(0);
    g.tg_catchup -= tg_run_budget(g.tg_catchup, 12);
  }
  tg_set_buttons(mask);
  tg_run(TG_FCPU / FPS);
  {
    int16_t mono[AUDIO_FRAME];
    tg_audio(mono, AUDIO_FRAME, AUDIO_RATE);
    for (i = 0; i < AUDIO_FRAME; i++)
      g.audio[2 * i] = g.audio[2 * i + 1] = mono[i];
  }

  tg_lcd(pix, icons);
  for (i = 0; i < 4; i++)
    shade[i] = mix565(g.lcd_off, g.lcd_on, i, 3);
  fill(g.lcd_bg);
  for (y = 0; y < TG_LCD_H; y++)
    for (x = 0; x < TG_LCD_W; x++)
      for (sy = 0; sy < TG_SCALE - 1; sy++)
        for (sx = 0; sx < TG_SCALE - 1; sx++)
          g.fb[(TG_ICON_H + y * TG_SCALE + sy) * g.w + x * TG_SCALE + sx] = shade[pix[y][x]];
  for (i = 0; i < TG_ICONS; i++) {
    const char *name = tg_icon_names[i];
    int w = (int)strlen(name) * 6 - 1;
    int cx = 19 + (int)(i % 5) * 38;
    int top = i < 5 ? 5 : TG_ICON_H + TG_LCD_H * TG_SCALE + 5;
    text(cx - w / 2, top, name, icons[i] ? g.lcd_on : g.lcd_off, 1);
  }
  if (g.tg_catchup) {
    char line[32];
    snprintf(line, sizeof(line), "CATCHING UP %luH", (unsigned long)(g.tg_catchup / TG_FCPU / 3600));
    text_center(TG_ICON_H + 2, line, g.lcd_on, 1);
  }
  if (g.frames - g.last_save_frame >= 60 * FPS) {
    g.last_save_frame = g.frames;
    tg_write_save();
  }
}

/* ------------------------------------------------------------------------- */
/* Tamagotchi Connection                                                     */
/* ------------------------------------------------------------------------- */

#define CN_MAGIC_FILE "TAMACN01"
#define CN_SCALE 4
#define CN_PAD 8

static void cn_write_save_slot(int which, const char *path)
{
  size_t n = cn_state_size();
  uint8_t *buf = (uint8_t *)malloc(16 + n);
  uint64_t now = (uint64_t)time(NULL);
  if (!buf)
    return;
  cn_select(which);
  memcpy(buf, CN_MAGIC_FILE, 8);
  memcpy(buf + 8, &now, 8);
  cn_state_save(buf + 16);
  cn_select(0);
  write_file(path, buf, 16 + n);
  free(buf);
}

static void cn_write_save(void)
{
  cn_write_save_slot(0, g.save_path);
  if (g.cn_linked)
    cn_write_save_slot(1, g.save_path2);
}

static void cn_read_save_slot(int which, const char *path, uint64_t *catchup)
{
  uint8_t *buf = NULL;
  size_t len = 0;
  uint64_t saved, now = (uint64_t)time(NULL);
  if (!read_file(path, &buf, &len))
    return;
  cn_select(which);
  if (len >= 16 && !memcmp(buf, CN_MAGIC_FILE, 8) && cn_state_load(buf + 16, len - 16)) {
    memcpy(&saved, buf + 8, 8);
    if (g.keep_time && now > saved) {
      uint64_t away = now - saved;
      if (away > 7 * 24 * 3600)
        away = 7 * 24 * 3600;
      *catchup = away * (uint64_t)CN_FCPU;
    }
    logf_(RETRO_LOG_INFO, "restored Connection save (%s)", path);
  }
  cn_select(0);
  free(buf);
}

static void cn_read_save(void)
{
  cn_read_save_slot(0, g.save_path, &g.cn_catchup);
}

/* Infrared link: a second Connection from system/tamagotchi/link/ */
static void cn_link_begin(void)
{
  char path[1100], name[512], mine[512], *dot;
  const char *dir = NULL;
  uint8_t *data = NULL;
  size_t len = 0;
  if (!find_partner_sized(path, sizeof(path), 512 * 1024)) {
    osd("Link: put the partner's Connection ROM in system/tamagotchi/link/", 360);
    return;
  }
  if (!read_file(path, &data, &len)) return;
  if (!cn_partner_init(data, len)) {
    free(data);
    osd("Link: the partner ROM is not a Connection dump", 360);
    return;
  }
  free(data);
  snprintf(name, sizeof(name), "%s", base_name(path));
  dot = strrchr(name, '.');
  if (dot) *dot = 0;
  snprintf(mine, sizeof(mine), "%s", base_name(g.content_path));
  dot = strrchr(mine, '.');
  if (dot) *dot = 0;
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  snprintf(g.save_path2, sizeof(g.save_path2), same_name_ci(mine, name) ? "%s/%s.link.cnv" : "%s/%s.cnv", dir, name);
  g.cn_catchup2 = 0;
  cn_read_save_slot(1, g.save_path2, &g.cn_catchup2);
  snprintf(g.link_name, sizeof(g.link_name), "%s", name);
  g.cn_linked = 1;
  g.focus = 0;
  cn_link_start();
  {
    char msg[200];
    snprintf(msg, sizeof(msg), "Linked with %s by infrared. Select switches which one the buttons control", name);
    osd(msg, 420);
  }
}

static int cn_load(const uint8_t *data, size_t len)
{
  if (!cn_probe(data, len) || !cn_init(data, len))
    return 0;
  g.be = BE_CONN;
  snprintf(g.model, sizeof(g.model), "Tamagotchi Connection");
  g.w = CN_LCD_W * CN_SCALE + 2 * CN_PAD;
  g.h = CN_LCD_H * CN_SCALE + 2 * CN_PAD;
  make_save_path("cnv");
  cn_read_save();
  g.cn_linked = 0;
  if (g.link_opt) {
    cn_link_begin();
    if (g.cn_linked)
      g.w = 2 * CN_LCD_W * CN_SCALE + 3 * CN_PAD;
  }
  return 1;
}

static void cn_draw(int which, unsigned ox)
{
  uint8_t pix[CN_LCD_H][CN_LCD_W];
  unsigned x, y, sx, sy;
  cn_select(which);
  cn_lcd(pix);
  cn_select(0);
  for (y = 0; y < CN_LCD_H; y++)
    for (x = 0; x < CN_LCD_W; x++)
      for (sy = 0; sy < CN_SCALE - 1; sy++)
        for (sx = 0; sx < CN_SCALE - 1; sx++)
          g.fb[(CN_PAD + y * CN_SCALE + sy) * g.w + ox + x * CN_SCALE + sx] =
              pix[y][x] ? g.lcd_on : g.lcd_off;
}

static void cn_frame(void)
{
  unsigned i, mask = 0;
  double hz;
  int tone = 0;

  if (joy(RETRO_DEVICE_ID_JOYPAD_Y) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT)) mask |= 1;
  if (joy(RETRO_DEVICE_ID_JOYPAD_B) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN)) mask |= 2;
  if (joy(RETRO_DEVICE_ID_JOYPAD_A) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT)) mask |= 4;
  if (g.cn_linked) {
    int sel = joy(RETRO_DEVICE_ID_JOYPAD_SELECT);
    if (sel && !g.prev_select)
      g.focus ^= 1;
    g.prev_select = sel;
  }

  if (g.cn_catchup || g.cn_catchup2) {
    /* time away runs unlinked, each console on its own */
    if (g.cn_catchup) {
      cn_set_buttons(0);
      g.cn_catchup -= cn_run_budget(g.cn_catchup, 12);
    }
    if (g.cn_catchup2) {
      cn_select(1);
      cn_set_buttons(0);
      g.cn_catchup2 -= cn_run_budget(g.cn_catchup2, 12);
      cn_select(0);
    }
    if (g.cn_linked && !g.cn_catchup && !g.cn_catchup2)
      cn_link_start();
  }
  if (!g.cn_linked) {
    cn_set_buttons(mask);
    cn_run(CN_FCPU / FPS);
  } else if (!g.cn_catchup && !g.cn_catchup2) {
    cn_select(0);
    cn_set_buttons(g.focus == 0 ? mask : 0);
    cn_select(1);
    cn_set_buttons(g.focus == 1 ? mask : 0);
    cn_select(0);
    cn_run_pair(CN_FCPU / FPS);
  }

  /* sound: the console with the buttons, or the other if only it beeps */
  cn_select(g.cn_linked ? g.focus : 0);
  tone = cn_tone(&hz);
  if (!tone && g.cn_linked) {
    cn_select(g.focus ^ 1);
    tone = cn_tone(&hz);
  }
  cn_select(0);
  if (tone && !g.cn_catchup && !g.cn_catchup2) {
    for (i = 0; i < AUDIO_FRAME; i++) {
      int16_t v;
      g.cn_phase += hz / AUDIO_RATE;
      if (g.cn_phase >= 1.0)
        g.cn_phase -= (double)(int)g.cn_phase;
      v = g.cn_phase < 0.5 ? 0x1400 : -0x1400;
      g.audio[2 * i] = g.audio[2 * i + 1] = v;
    }
  }

  fill(g.lcd_bg);
  cn_draw(0, CN_PAD);
  if (g.cn_linked) {
    unsigned x, y, x2 = CN_PAD * 2 + CN_LCD_W * CN_SCALE;
    uint16_t on = rgb(0xFF, 0x8C, 0xD8);
    cn_draw(1, x2);
    /* a bar under the screen the buttons drive */
    for (y = g.h - CN_PAD + 2; y < g.h - CN_PAD + 5 && y < g.h; y++)
      for (x = 0; x < CN_LCD_W * CN_SCALE; x++)
        g.fb[y * g.w + (g.focus ? x2 : CN_PAD) + x] = on;
  }
  if (g.cn_catchup || g.cn_catchup2) {
    char line[32];
    uint64_t c = g.cn_catchup > g.cn_catchup2 ? g.cn_catchup : g.cn_catchup2;
    snprintf(line, sizeof(line), "CATCHING UP %luH", (unsigned long)(c / CN_FCPU / 3600));
    text_center(1, line, g.lcd_on, 1);
  }
  if (g.frames - g.last_save_frame >= 60 * FPS) {
    g.last_save_frame = g.frames;
    cn_write_save();
  }
}

/* ------------------------------------------------------------------------- */
/* Colour Tamagotchi (iD, iD L, P's, 4U)                                     */
/* ------------------------------------------------------------------------- */

static time_t local_now(void)
{
  time_t now = time(NULL);
  struct tm lt, ut;
#ifdef _WIN32
  localtime_s(&lt, &now);
  gmtime_s(&ut, &now);
#else
  localtime_r(&now, &lt);
  gmtime_r(&now, &ut);
#endif
  lt.tm_isdst = 0;
  ut.tm_isdst = 0;
  {
    /* test/drive.c "shift" moves the clock forward (seconds) */
    const char *shift = getenv("TAMA_TEST_CLOCK_SHIFT");
    return now + (time_t)difftime(mktime(&lt), mktime(&ut)) + (time_t)(shift ? atol(shift) : 0);
  }
}

static void co_write_save_slot(int which, const char *path)
{
  size_t n;
  uint8_t *buf;
  co_select(which);
  n = co_save_size();
  buf = (uint8_t *)malloc(n);
  if (buf) {
    co_save(buf);
    write_file(path, buf, n);
    free(buf);
  }
  co_select(0);
}

static void co_write_save(void)
{
  co_write_save_slot(0, g.save_path);
  if (g.co_linked)
    co_write_save_slot(1, g.save_path2);
}

static void co_read_save_slot(int which, const char *path)
{
  uint8_t *buf = NULL;
  size_t blen = 0;
  co_select(which);
  if (read_file(path, &buf, &blen)) {
    if (co_load_save(buf, blen)) {
      co_reset();
      logf_(RETRO_LOG_INFO, "restored colour Tamagotchi save (%s)", path);
    }
    free(buf);
  }
  co_set_wall(local_now());
  if (g.keep_time && co_saved_wall() && (int64_t)local_now() > co_saved_wall())
    co_catch_up((int64_t)local_now() - co_saved_wall());
  co_select(0);
}

#define CO_GAP 6
#define CO_BAR 4

/* Infrared link: a second colour Tamagotchi from system/tamagotchi/link/ */
static void colour_link_begin(void)
{
  char path[1100], name[512], mine[512], *dot;
  const char *dir = NULL;
  uint8_t *data = NULL;
  size_t len = 0;
  /* the colour dumps are 1-8 MB (Connection is 512 KB, Paradise 16 MB) */
  if (!find_partner_range(path, sizeof(path), 1024 * 1024, 8 * 1024 * 1024)) {
    osd("Link: put the partner's ROM (iD, iD L, P's or 4U) in system/tamagotchi/link/", 360);
    return;
  }
  if (!read_file(path, &data, &len)) return;
  if (unzip_is_zip(data, len)) {
    size_t ulen = 0;
    uint8_t *u = unzip_largest(data, len, 64 * 1024, 32u << 20, &ulen);
    free(data);
    if (!u) return;
    data = u;
    len = ulen;
  }
  if (!co_partner_init(data, len)) {
    free(data);
    osd("Link: the partner ROM is not an iD, iD L, P's or 4U dump", 360);
    return;
  }
  free(data);
  snprintf(name, sizeof(name), "%s", base_name(path));
  dot = strrchr(name, '.');
  if (dot) *dot = 0;
  snprintf(mine, sizeof(mine), "%s", base_name(g.content_path));
  dot = strrchr(mine, '.');
  if (dot) *dot = 0;
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  snprintf(g.save_path2, sizeof(g.save_path2), same_name_ci(mine, name) ? "%s/%s.link.colsav" : "%s/%s.colsav", dir, name);
  co_read_save_slot(1, g.save_path2);
  co_link_start();
  if (!co_is_linked()) {
    osd("Link: the partner must be the same kind (m!x with m!x; iD, iD L, P's or 4U with each other)", 360);
    return;
  }
  g.co_linked = 1;
  g.focus = 0;
  g.w = 2 * CO_LCD_W + CO_GAP;
  g.h = CO_LCD_H + CO_BAR;
  {
    char msg[200];
    snprintf(msg, sizeof(msg), "Linked with %s (infrared, or NFC between 4Us). Select switches which one the buttons control", name);
    osd(msg, 420);
  }
}

static int colour_load(const uint8_t *data, size_t len)
{
  if (!co_probe(data, len) || !co_init(data, len))
    return 0;
  g.be = BE_COLOUR;
  snprintf(g.model, sizeof(g.model), "%s", co_model_name(data, len));
  g.w = CO_LCD_W;
  g.h = CO_LCD_H;
  make_save_path("colsav");
  co_read_save_slot(0, g.save_path);
  g.co_linked = 0;
  if (g.link_opt)
    colour_link_begin();
  return 1;
}

static void colour_frame(void)
{
  unsigned mask = 0, i;
  const uint16_t *src;
  if (joy(RETRO_DEVICE_ID_JOYPAD_Y) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT)) mask |= 1;
  if (joy(RETRO_DEVICE_ID_JOYPAD_B) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN)) mask |= 2;
  if (joy(RETRO_DEVICE_ID_JOYPAD_A) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT)) mask |= 4;
  if (!g.co_linked) {
    co_set_buttons(mask);
    co_run_budget(CO_FCLK / FPS, 40);
    {
      int16_t mono[AUDIO_FRAME];
      co_audio(mono, AUDIO_FRAME, AUDIO_RATE);
      for (i = 0; i < AUDIO_FRAME; i++)
        g.audio[2 * i] = g.audio[2 * i + 1] = mono[i];
    }
    src = co_frame();
    for (i = 0; i < CO_LCD_W * CO_LCD_H; i++)
      g.fb[i] = src[i];
  } else {
    int sel = joy(RETRO_DEVICE_ID_JOYPAD_SELECT), k;
    unsigned x, y;
    uint16_t on = rgb(0xFF, 0x8C, 0xD8), off = rgb(0x40, 0x40, 0x50);
    int16_t m1[AUDIO_FRAME], m2[AUDIO_FRAME];
    if (sel && !g.prev_select)
      g.focus ^= 1;
    g.prev_select = sel;
    for (k = 0; k < 2; k++) {
      co_select(k);
      co_set_buttons(g.focus == k ? mask : 0);
    }
    co_select(0);
    co_run_pair(CO_FCLK / FPS);
    co_select(0);
    co_audio(m1, AUDIO_FRAME, AUDIO_RATE);
    co_select(1);
    co_audio(m2, AUDIO_FRAME, AUDIO_RATE);
    co_select(0);
    for (i = 0; i < AUDIO_FRAME; i++) {
      int l = m1[i] + m2[i] / 3, r = m2[i] + m1[i] / 3;
      g.audio[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
      g.audio[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
    }
    for (i = 0; i < g.w * g.h; i++)
      g.fb[i] = rgb(0x20, 0x20, 0x28);
    for (k = 0; k < 2; k++) {
      unsigned ox = k ? CO_LCD_W + CO_GAP : 0;
      co_select(k);
      src = co_frame();
      for (y = 0; y < CO_LCD_H; y++)
        memcpy(&g.fb[y * g.w + ox], &src[y * CO_LCD_W], CO_LCD_W * 2);
      for (y = CO_LCD_H + 1; y < g.h; y++)
        for (x = 0; x < CO_LCD_W; x++)
          g.fb[y * g.w + ox + x] = g.focus == k ? on : off;
    }
    co_select(0);
  }
  if (co_catching_up())
    text_center(2, "CATCHING UP", 0xFFFF, 1);
  if (g.frames - g.last_save_frame >= 60 * FPS) {
    g.last_save_frame = g.frames;
    co_write_save();
  }
}


/* ------------------------------------------------------------------------- */
/* Tamagotchi Meets / On (GeneralPlus ARM)                                   */

static void mt_write_save_slot(int which, const char *path)
{
  size_t n;
  uint8_t *buf;
  mt_select(which);
  n = mt_save_size();
  if (n > 20 + 8 + 256 && (buf = (uint8_t *)malloc(n)) != NULL) {
    mt_save(buf);
    write_file(path, buf, n);
    free(buf);
  }
  mt_select(0);
}

static void mt_write_save(void)
{
  mt_write_save_slot(0, g.save_path);
  if (g.mt_linked)
    mt_write_save_slot(1, g.save_path2);
}

static void mt_read_save_slot(int which, const char *path)
{
  uint8_t *buf = NULL;
  size_t blen = 0;
  mt_select(which);
  if (read_file(path, &buf, &blen)) {
    if (mt_load_save(buf, blen)) {
      mt_reset();
      logf_(RETRO_LOG_INFO, "restored Meets/On save (%s)", path);
    }
    free(buf);
  }
  mt_set_wall((int64_t)local_now());
  mt_select(0);
}

static int meets_partner_ok(const char *path)
{
  uint8_t *data = NULL;
  size_t len = 0;
  int ok;
  if (!read_file(path, &data, &len)) return 0;
  ok = mt_probe(data, len);
  free(data);
  return ok;
}

/* Infrared link: a second Meets / On from system/tamagotchi/link/ */
static void meets_link_begin(void)
{
  char path[1100], name[512], mine[512], *dot;
  const char *dir = NULL;
  uint8_t *data = NULL;
  size_t len = 0;
  int found;
  partner_filter = meets_partner_ok;
  found = find_partner_range(path, sizeof(path), 2 * 1024 * 1024, 16 * 1024 * 1024);
  partner_filter = NULL;
  if (!found) {
    osd("Link: put the partner's Meets / On firmware in system/tamagotchi/link/", 360);
    return;
  }
  if (!read_file(path, &data, &len)) return;
  if (!mt_partner_init(data, len)) {
    free(data);
    return;
  }
  free(data);
  snprintf(name, sizeof(name), "%s", base_name(path));
  dot = strrchr(name, '.');
  if (dot) *dot = 0;
  snprintf(mine, sizeof(mine), "%s", base_name(g.content_path));
  dot = strrchr(mine, '.');
  if (dot) *dot = 0;
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  snprintf(g.save_path2, sizeof(g.save_path2), same_name_ci(mine, name) ? "%s/%s.link.mtsav" : "%s/%s.mtsav", dir, name);
  mt_read_save_slot(1, g.save_path2);
  mt_link_start();
  g.mt_linked = 1;
  g.focus = 0;
  g.w = 2 * MT_LCD_W + CO_GAP;
  g.h = MT_LCD_H + CO_BAR;
  {
    char msg[200];
    snprintf(msg, sizeof(msg), "Linked with %s by infrared. Select switches which one the buttons control", name);
    osd(msg, 420);
  }
}

static int meets_load(const uint8_t *data, size_t len)
{
  mt_select(0);
  if (!mt_probe(data, len) || !mt_init(data, len))
    return 0;
  g.be = BE_MEETS;
  snprintf(g.model, sizeof(g.model), "%s", mt_model_name(data, len));
  g.w = MT_LCD_W;
  g.h = MT_LCD_H;
  make_save_path("mtsav");
  mt_read_save_slot(0, g.save_path);
  g.mt_linked = 0;
  if (g.link_opt)
    meets_link_begin();
  return 1;
}

static void meets_frame(void)
{
  unsigned mask = 0, i;
  const uint16_t *src;
  if (joy(RETRO_DEVICE_ID_JOYPAD_Y) || joy(RETRO_DEVICE_ID_JOYPAD_LEFT)) mask |= 1;
  if (joy(RETRO_DEVICE_ID_JOYPAD_B) || joy(RETRO_DEVICE_ID_JOYPAD_DOWN)) mask |= 2;
  if (joy(RETRO_DEVICE_ID_JOYPAD_A) || joy(RETRO_DEVICE_ID_JOYPAD_RIGHT)) mask |= 4;
  if (!g.mt_linked) {
    mt_set_buttons(mask);
    mt_run_frame();
    {
      int16_t mono[AUDIO_FRAME];
      mt_audio(mono, AUDIO_FRAME, AUDIO_RATE);
      for (i = 0; i < AUDIO_FRAME; i++)
        g.audio[2 * i] = g.audio[2 * i + 1] = mono[i];
    }
    src = mt_frame();
    for (i = 0; i < MT_LCD_W * MT_LCD_H; i++)
      g.fb[i] = src[i];
  } else {
    int sel = joy(RETRO_DEVICE_ID_JOYPAD_SELECT), k;
    unsigned x, y;
    uint16_t on = rgb(0xFF, 0x8C, 0xD8), off = rgb(0x40, 0x40, 0x50);
    int16_t m1[AUDIO_FRAME], m2[AUDIO_FRAME];
    if (sel && !g.prev_select)
      g.focus ^= 1;
    g.prev_select = sel;
    for (k = 0; k < 2; k++) {
      mt_select(k);
      mt_set_buttons(g.focus == k ? mask : 0);
    }
    mt_run_pair();
    mt_select(0);
    mt_audio(m1, AUDIO_FRAME, AUDIO_RATE);
    mt_select(1);
    mt_audio(m2, AUDIO_FRAME, AUDIO_RATE);
    mt_select(0);
    for (i = 0; i < AUDIO_FRAME; i++) {
      int l = m1[i] + m2[i] / 3, r = m2[i] + m1[i] / 3;
      g.audio[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
      g.audio[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
    }
    for (i = 0; i < g.w * g.h; i++)
      g.fb[i] = rgb(0x20, 0x20, 0x28);
    for (k = 0; k < 2; k++) {
      unsigned ox = k ? MT_LCD_W + CO_GAP : 0;
      mt_select(k);
      src = mt_frame();
      for (y = 0; y < MT_LCD_H; y++)
        memcpy(&g.fb[y * g.w + ox], &src[y * MT_LCD_W], MT_LCD_W * 2);
      for (y = MT_LCD_H + 1; y < g.h; y++)
        for (x = 0; x < MT_LCD_W; x++)
          g.fb[y * g.w + ox + x] = g.focus == k ? on : off;
    }
    mt_select(0);
  }
  /* the game rewrites its save sector often; write the file at most every 30 s */
  if (g.frames - g.last_save_frame >= 30 * FPS) {
    int dirty = mt_save_dirty();
    if (g.mt_linked) { mt_select(1); dirty |= mt_save_dirty(); mt_select(0); }
    if (dirty) {
      g.last_save_frame = g.frames;
      mt_write_save();
    }
  }
}


/* ------------------------------------------------------------------------- */
/* Tamagotchi Smart (GeneralPlus GPL951, u'nSP)                              */

static void sm_write_save_slot(int which, const char *path)
{
  size_t n;
  uint8_t *buf;
  sm_select(which);
  n = sm_save_size();
  buf = (uint8_t *)malloc(n);
  if (buf) {
    sm_save(buf);
    write_file(path, buf, n);
    free(buf);
  }
  sm_select(0);
}

static void sm_write_save(void)
{
  sm_write_save_slot(0, g.save_path);
  if (g.sm_linked)
    sm_write_save_slot(1, g.save_path2);
}

static void sm_read_save_slot(int which, const char *path)
{
  uint8_t *buf = NULL;
  size_t blen = 0;
  sm_select(which);
  if (read_file(path, &buf, &blen)) {
    if (sm_load_save(buf, blen)) {
      sm_reset();
      logf_(RETRO_LOG_INFO, "restored Smart save (%s)", path);
    }
    free(buf);
  }
  sm_set_wall((int64_t)local_now());
  sm_select(0);
}

static int smart_partner_ok(const char *path)
{
  uint8_t *data = NULL;
  size_t len = 0;
  int ok;
  if (!read_file(path, &data, &len)) return 0;
  ok = sm_probe(data, len);
  free(data);
  return ok;
}

/* Sound link: a second Smart from system/tamagotchi/link/, each one's
   speaker held to the other's microphone */
static void smart_link_begin(void)
{
  char path[1100], name[512], mine[512], *dot;
  const char *dir = NULL;
  uint8_t *data = NULL;
  size_t len = 0;
  int found;
  partner_filter = smart_partner_ok;
  found = find_partner_range(path, sizeof(path), 1024 * 1024, 16 * 1024 * 1024);
  partner_filter = NULL;
  if (!found) {
    osd("Link: put the partner's Smart dump in system/tamagotchi/link/", 360);
    return;
  }
  if (!read_file(path, &data, &len)) return;
  if (!sm_partner_init(data, len)) {
    free(data);
    return;
  }
  free(data);
  snprintf(name, sizeof(name), "%s", base_name(path));
  dot = strrchr(name, '.');
  if (dot) *dot = 0;
  snprintf(mine, sizeof(mine), "%s", base_name(g.content_path));
  dot = strrchr(mine, '.');
  if (dot) *dot = 0;
  if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || !*dir)
    dir = g.system_dir[0] ? g.system_dir : ".";
  snprintf(g.save_path2, sizeof(g.save_path2), same_name_ci(mine, name) ? "%s/%s.link.smsav" : "%s/%s.smsav", dir, name);
  sm_read_save_slot(1, g.save_path2);
  sm_link_start();
  g.sm_linked = 1;
  g.focus = 0;
  g.w = 2 * SM_LCD_W + CO_GAP;
  g.h = SM_LCD_H + CO_BAR;
  {
    char msg[200];
    snprintf(msg, sizeof(msg), "Linked with %s by sound. Select switches which one you touch", name);
    osd(msg, 420);
  }
}

static int smart_load(const uint8_t *data, size_t len)
{
  sm_select(0);
  if (!sm_probe(data, len) || !sm_init(data, len))
    return 0;
  g.be = BE_SMART;
  snprintf(g.model, sizeof(g.model), "Tamagotchi Smart");
  g.w = SM_LCD_W;
  g.h = SM_LCD_H;
  make_save_path("smsav");
  if (!sm_boot_ok())
    osd("This Smart dump looks damaged: its boot checksum doesn't match, so it may not start", 600);
  sm_read_save_slot(0, g.save_path);
  g.sm_linked = 0;
  if (g.link_opt)
    smart_link_begin();
  return 1;
}

/* The Smart's screen is touch sensitive in four corners: 1 upper left,
 * 2 upper right, 4 lower left, 8 lower right.  Face buttons touch the
 * corners (Y X / B A), the d-pad swipes, the pointer touches where it is. */
static struct { unsigned from, to; int left; int prev; } sm_swipe;

static void smart_frame(void)
{
  unsigned touch = 0, i;
  int home, dir = 0;
  const uint16_t *src;
  if (joy(RETRO_DEVICE_ID_JOYPAD_Y)) touch |= 1;
  if (joy(RETRO_DEVICE_ID_JOYPAD_X)) touch |= 2;
  if (joy(RETRO_DEVICE_ID_JOYPAD_B)) touch |= 4;
  if (joy(RETRO_DEVICE_ID_JOYPAD_A)) touch |= 8;
  if (input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_PRESSED)) {
    int px = input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_X);
    int py = input_state_cb(0, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_Y);
    touch |= (py < 0) ? (px < 0 ? 1u : 2u) : (px < 0 ? 4u : 8u);
  }
  /* d-pad: swipe along the top row (left/right) or the right column (up/down) */
  if (joy(RETRO_DEVICE_ID_JOYPAD_RIGHT)) dir = 1;
  else if (joy(RETRO_DEVICE_ID_JOYPAD_LEFT)) dir = 2;
  else if (joy(RETRO_DEVICE_ID_JOYPAD_DOWN)) dir = 3;
  else if (joy(RETRO_DEVICE_ID_JOYPAD_UP)) dir = 4;
  if (dir && dir != sm_swipe.prev && !sm_swipe.left) {
    /* right/left along the top row, down/up along the right column; the
       firmware takes the first pad as a tap if it is held much longer */
    static const unsigned from[5] = { 0, 1, 2, 2, 8 }, to[5] = { 0, 2, 1, 8, 2 };
    sm_swipe.from = from[dir];
    sm_swipe.to = to[dir];
    sm_swipe.left = 21;
  }
  sm_swipe.prev = dir;
  /* the firmware scans the pads in turn and misses a touch shorter than
     about 10 frames on some of them: keep every tap for at least 12 */
  {
    static int hold[4];
    for (i = 0; i < 4; i++) {
      if (touch & (1u << i)) hold[i] = 12;
      else if (hold[i] > 0) { hold[i]--; touch |= 1u << i; }
    }
  }
  if (sm_swipe.left) {
    /* 4 frames on the first pad, a frame off, then 16 on the second */
    if (sm_swipe.left > 17) touch |= sm_swipe.from;
    else if (sm_swipe.left < 17) touch |= sm_swipe.to;
    sm_swipe.left--;
  }
  home = joy(RETRO_DEVICE_ID_JOYPAD_START) || joy(RETRO_DEVICE_ID_JOYPAD_L) || joy(RETRO_DEVICE_ID_JOYPAD_R);
  if (!g.sm_linked) {
    home |= joy(RETRO_DEVICE_ID_JOYPAD_SELECT);
    sm_set_input(touch, home);
    sm_run_frame();
    {
      int16_t mono[AUDIO_FRAME];
      sm_audio(mono, AUDIO_FRAME, AUDIO_RATE);
      for (i = 0; i < AUDIO_FRAME; i++)
        g.audio[2 * i] = g.audio[2 * i + 1] = mono[i];
    }
    src = sm_frame();
    for (i = 0; i < SM_LCD_W * SM_LCD_H; i++)
      g.fb[i] = src[i];
  } else {
    /* Select switches which one the touches go to; both run each frame */
    int sel = joy(RETRO_DEVICE_ID_JOYPAD_SELECT), k;
    unsigned x, y;
    uint16_t on = rgb(0xFF, 0x8C, 0xD8), off = rgb(0x40, 0x40, 0x50);
    int16_t m1[AUDIO_FRAME], m2[AUDIO_FRAME];
    if (sel && !g.prev_select)
      g.focus ^= 1;
    g.prev_select = sel;
    for (k = 0; k < 2; k++) {
      sm_select(k);
      sm_set_input(g.focus == k ? touch : 0, g.focus == k ? home : 0);
      sm_run_frame();
    }
    sm_select(0);
    sm_audio(m1, AUDIO_FRAME, AUDIO_RATE);
    sm_select(1);
    sm_audio(m2, AUDIO_FRAME, AUDIO_RATE);
    sm_select(0);
    for (i = 0; i < AUDIO_FRAME; i++) {
      int l = m1[i] + m2[i] / 3, r = m2[i] + m1[i] / 3;
      g.audio[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
      g.audio[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
    }
    for (i = 0; i < g.w * g.h; i++)
      g.fb[i] = rgb(0x20, 0x20, 0x28);
    for (k = 0; k < 2; k++) {
      unsigned ox = k ? SM_LCD_W + CO_GAP : 0;
      sm_select(k);
      src = sm_frame();
      for (y = 0; y < SM_LCD_H; y++)
        memcpy(&g.fb[y * g.w + ox], &src[y * SM_LCD_W], SM_LCD_W * 2);
      for (y = SM_LCD_H + 1; y < g.h; y++)
        for (x = 0; x < SM_LCD_W; x++)
          g.fb[y * g.w + ox + x] = g.focus == k ? on : off;
    }
    sm_select(0);
  }
  if (g.frames - g.last_save_frame >= 30 * FPS) {
    int dirty = sm_save_dirty();
    if (g.sm_linked) { sm_select(1); dirty |= sm_save_dirty(); sm_select(0); }
    if (dirty) {
      g.last_save_frame = g.frames;
      sm_write_save();
    }
  }
}

/* ------------------------------------------------------------------------- */
/* models we recognise but cannot run                                        */


/* ------------------------------------------------------------------------- */

static const char *unsupported_reason(const uint8_t *data, size_t len)
{
  if (len == 512 * 1024)
    return "Tamagotchi Connection: this dump is not one the core knows how to start";
  if (len >= 4 * 1024 * 1024)
    return "This colour Tamagotchi is not emulated yet";
  (void)data;
  return "Unrecognised Tamagotchi ROM";
}

/* ------------------------------------------------------------------------- */
/* libretro API                                                              */
/* ------------------------------------------------------------------------- */

void retro_set_environment(retro_environment_t cb)
{
  static const struct retro_controller_description port[] = {
    { "Tamagotchi", RETRO_DEVICE_JOYPAD },
    { 0, 0 },
  };
  static const struct retro_controller_info ports[] = {
    { port, 1 },
    { NULL, 0 },
  };
  bool no_game = false;
  environ_cb = cb;
  cb(RETRO_ENVIRONMENT_SET_VARIABLES, option_defs);
  cb(RETRO_ENVIRONMENT_SET_CONTROLLER_INFO, (void *)ports);
  cb(RETRO_ENVIRONMENT_SET_SUPPORT_NO_GAME, &no_game);
}

void retro_set_video_refresh(retro_video_refresh_t cb) { video_cb = cb; }
void retro_set_audio_sample(retro_audio_sample_t cb) { (void)cb; }
void retro_set_audio_sample_batch(retro_audio_sample_batch_t cb) { audio_batch_cb = cb; }
void retro_set_input_poll(retro_input_poll_t cb) { input_poll_cb = cb; }
void retro_set_input_state(retro_input_state_t cb) { input_state_cb = cb; }

/* Test hook (test/drive.c): keeps in-memory snapshots of the running Paradise
   consoles. Not part of the libretro API; frontends never call it. */
RETRO_API int retro_tama_test_snapshot(int slot, int load);
RETRO_API int retro_tama_test_snapshot(int slot, int load)
{
  static Paradise *snaps[8][2];
  int i;
  Paradise *m[2];
  if (slot < 0 || slot >= 8 || !g.pdz) return 0;
  m[0] = g.pdz; m[1] = g.pdz2;
  for (i = 0; i < 2; i++) {
    if (!m[i]) continue;
    if (load) {
      if (!snaps[slot][i]) return 0;
      pdz_snapshot_load(m[i], snaps[slot][i]);
    } else {
      pdz_snapshot_free(snaps[slot][i]);
      snaps[slot][i] = pdz_snapshot(m[i]);
    }
  }
  return 1;
}

/* Test hooks (test/drive.c): put bytes on the main console's link line and
   read what it sent, for a console running alone. */
RETRO_API int retro_tama_test_dump(int which, const char *path);
RETRO_API int retro_tama_test_dump(int which, const char *path)
{
  /* "path@hexaddr+hexlen": memory as the CPU sees it; plain path: raw flash */
  const char *at = strchr(path, '@');
  if (at) {
    char file[256];
    unsigned long addr = 0, len = 0;
    uint8_t *buf;
    FILE *f;
    snprintf(file, sizeof(file), "%.*s", (int)(at - path), path);
    sscanf(at + 1, "%lx+%lx", &addr, &len);
    buf = (uint8_t *)malloc(len ? len : 1);
    if (!buf) return 0;
    if (g.pdz)
      pdz_debug_read(which ? g.pdz2 : g.pdz, (uint32_t)addr, buf, len);
    else if (g.be == BE_COLOUR) {
      unsigned long i;
      co_select(which);
      for (i = 0; i < len; i++) buf[i] = co_test_peek((uint32_t)(addr + i));
      co_select(0);
    } else if (g.be == BE_SMART) {
      unsigned long i;
      for (i = 0; i + 1 < len; i += 2) {
        uint16_t w = sm_test_peek((uint32_t)(addr + i / 2));
        buf[i] = (uint8_t)w; buf[i + 1] = (uint8_t)(w >> 8);
      }
    } else {
      unsigned long i;
      for (i = 0; i < len; i++) buf[i] = cn_test_peek((uint16_t)(addr + i));
    }
    f = fopen(file, "wb");
    if (f) { fwrite(buf, 1, len, f); fclose(f); }
    free(buf);
    return f != NULL;
  }
  return pdz_debug_dump_flash(which ? g.pdz2 : g.pdz, path);
}

RETRO_API int retro_tama_test_costate(int which, const char *path, int save);
RETRO_API int retro_tama_test_costate(int which, const char *path, int save)
{
  /* save (1) or load (0) one colour console's machine state, in the
     retro_serialize layout (8-byte tag, then the state) */
  size_t n = 8 + co_state_size();
  uint8_t *buf;
  int ok = 0;
  if (g.be != BE_COLOUR) return 0;
  buf = (uint8_t *)malloc(n);
  if (!buf) return 0;
  co_select(which);
  if (save) {
    memcpy(buf, "TAMACO01", 8);
    co_state_save(buf + 8);
    ok = write_file(path, buf, n);
  } else {
    FILE *f = fopen(path, "rb");
    if (f) {
      ok = fread(buf, 1, n, f) == n && co_state_load(buf + 8, n - 8);
      fclose(f);
    }
  }
  co_select(0);
  if (ok && !save && g.co_linked)
    co_link_start(); /* the clocks moved: line the link up again */
  free(buf);
  return ok;
}

RETRO_API int retro_tama_test_smstate(int which, const char *path, int save);
RETRO_API int retro_tama_test_smstate(int which, const char *path, int save)
{
  /* save (1) or load (0) one Smart's machine state, in the retro_serialize
     layout (8-byte tag, then the state) */
  size_t n = 8 + sm_state_size();
  uint8_t *buf;
  int ok = 0;
  if (g.be != BE_SMART) return 0;
  buf = (uint8_t *)malloc(n);
  if (!buf) return 0;
  sm_select(which);
  if (save) {
    memcpy(buf, "TAMASM01", 8);
    sm_state_save(buf + 8);
    ok = write_file(path, buf, n);
  } else {
    FILE *f = fopen(path, "rb");
    if (f) {
      ok = fread(buf, 1, n, f) == n && !memcmp(buf, "TAMASM01", 8) && sm_state_load(buf + 8, n - 8);
      fclose(f);
    }
  }
  sm_select(0);
  if (ok && !save && g.sm_linked)
    sm_link_start();
  free(buf);
  return ok;
}

RETRO_API void retro_tama_test_coshift(int which, long seconds);
RETRO_API void retro_tama_test_coshift(int which, long seconds)
{
  co_select(which);
  co_test_shift(seconds);
  co_select(0);
}

RETRO_API void retro_tama_test_cnpoke(unsigned addr, unsigned v);
RETRO_API void retro_tama_test_cnpoke(unsigned addr, unsigned v)
{
  if (g.be == BE_COLOUR) {
    /* bit 31 of the address picks the linked partner */
    co_select(addr >> 31);
    co_test_poke(addr & 0x7FFFFFFFu, (uint8_t)v);
    co_select(0);
    return;
  }
  cn_test_poke((uint16_t)addr, (uint8_t)v);
}

RETRO_API void retro_tama_test_give(const uint8_t *data, size_t len);
RETRO_API void retro_tama_test_give(const uint8_t *data, size_t len)
{
  if (g.pdz) pdz_link_give(g.pdz, data, len);
}

RETRO_API size_t retro_tama_test_take(uint8_t *out, size_t cap);
RETRO_API size_t retro_tama_test_take(uint8_t *out, size_t cap)
{
  return g.pdz && !g.pdz2 ? pdz_link_take(g.pdz, out, cap) : 0;
}

void retro_init(void)
{
  struct retro_log_callback logging;
  const char *dir = NULL;
  memset(&g, 0, sizeof(g));
  if (environ_cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &logging))
    log_cb = logging.log;
  if (environ_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &dir) && dir)
    snprintf(g.system_dir, sizeof(g.system_dir), "%s", dir);
}

void retro_deinit(void) {}

unsigned retro_api_version(void) { return RETRO_API_VERSION; }

void retro_get_system_info(struct retro_system_info *info)
{
  memset(info, 0, sizeof(*info));
  info->library_name = CORE_NAME;
  info->library_version = CORE_VERSION;
  info->valid_extensions = "bin|b|rom|u5|u4";
  info->need_fullpath = false;
  info->block_extract = false;
}

void retro_get_system_av_info(struct retro_system_av_info *info)
{
  memset(info, 0, sizeof(*info));
  info->geometry.base_width = g.w ? g.w : CL_W;
  info->geometry.base_height = g.h ? g.h : CL_H;
  info->geometry.max_width = MAX_W;
  info->geometry.max_height = MAX_H;
  info->geometry.aspect_ratio = (float)info->geometry.base_width / (float)info->geometry.base_height;
  info->timing.fps = FPS;
  info->timing.sample_rate = AUDIO_RATE;
}

void retro_set_controller_port_device(unsigned port, unsigned device) { (void)port; (void)device; }

bool retro_load_game(const struct retro_game_info *game)
{
  enum retro_pixel_format fmt = RETRO_PIXEL_FORMAT_RGB565;
  struct retro_input_descriptor desc[] = {
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_Y, "A (left button)" },
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_B, "B (middle button)" },
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_A, "C (right button)" },
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_X, "Dial press (Paradise)" },
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_L, "Dial left (Paradise)" },
    { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_R, "Dial right (Paradise)" },
    { 0, 0, 0, 0, NULL },
  };
  const uint8_t *data;
  size_t len;
  uint8_t *owned = NULL;

  if (!game)
    return false;
  if (!environ_cb(RETRO_ENVIRONMENT_SET_PIXEL_FORMAT, &fmt))
    return false;
  environ_cb(RETRO_ENVIRONMENT_SET_INPUT_DESCRIPTORS, desc);
  read_options();
  if (game->path)
    snprintf(g.content_path, sizeof(g.content_path), "%s", game->path);

  data = (const uint8_t *)game->data;
  len = game->size;
  if ((!data || !len) && game->path && read_file(game->path, &owned, &len))
    data = owned;
  if (!data || !len)
    return false;
  if (unzip_is_zip(data, len)) {
    /* a ZIP archive with a .bin name: load the ROM inside it */
    size_t ulen = 0;
    uint8_t *u = unzip_largest(data, len, 8 * 1024, 32u << 20, &ulen);
    if (u) {
      free(owned);
      owned = u;
      data = u;
      len = ulen;
      logf_(RETRO_LOG_INFO, "unpacked the ROM from a ZIP archive (%u bytes)", (unsigned)len);
    }
  }

  if (cl_load(data, len) || tgo_load(data, len) || cn_load(data, len) || colour_load(data, len) || meets_load(data, len) || smart_load(data, len) || pdz_load(data, len)) {
    char msg[96];
    snprintf(msg, sizeof(msg), "%s", g.model);
    logf_(RETRO_LOG_INFO, "loaded %s (%u bytes)", g.model, (unsigned)len);
    if (g.be != BE_PARADISE)
      osd(msg, 180);
    free(owned);
    return true;
  }
  osd(unsupported_reason(data, len), 600);
  logf_(RETRO_LOG_ERROR, "%s", unsupported_reason(data, len));
  free(owned);
  g.be = BE_NONE;
  return false;
}

bool retro_load_game_special(unsigned t, const struct retro_game_info *i, size_t n)
{
  (void)t; (void)i; (void)n;
  return false;
}

void retro_unload_game(void)
{
  if (g.be == BE_CLASSIC) {
    cl_write_save();
    tamalib_release();
  } else if (g.be == BE_TAMAGO) {
    tg_write_save();
    tg_deinit();
  } else if (g.be == BE_CONN) {
    cn_write_save();
    cn_deinit();
    g.cn_linked = 0;
  } else if (g.be == BE_COLOUR) {
    co_write_save();
    co_deinit();
    g.co_linked = 0;
  } else if (g.be == BE_MEETS) {
    mt_write_save();
    if (g.mt_linked)
      mt_link_stop();
    g.mt_linked = 0;
    mt_select(0);
    mt_deinit();
  } else if (g.be == BE_SMART) {
    sm_write_save();
    if (g.sm_linked)
      sm_link_stop();
    g.sm_linked = 0;
    sm_select(0);
    sm_deinit();
  } else if (g.be == BE_PARADISE) {
    if (g.search)
      pdz_key_search_free(g.search);
    if (g.pdz) {
      pdz_write_save();
      pdz_destroy(g.pdz);
    }
    if (g.pdz2) {
      link_write_save();
      pdz_destroy(g.pdz2);
    }
    free(g.dump);
  }
  g.pdz2 = NULL;
  g.search = NULL;
  g.pdz = NULL;
  g.dump = NULL;
  g.be = BE_NONE;
}

void retro_run(void)
{
  bool updated = false;
  if (environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE_UPDATE, &updated) && updated)
    read_options();
  input_poll_cb();
  memset(g.audio, 0, sizeof(g.audio));

  if (g.be == BE_CLASSIC)
    cl_frame();
  else if (g.be == BE_TAMAGO)
    tgo_frame();
  else if (g.be == BE_CONN)
    cn_frame();
  else if (g.be == BE_COLOUR)
    colour_frame();
  else if (g.be == BE_MEETS)
    meets_frame();
  else if (g.be == BE_SMART)
    smart_frame();
  else if (g.be == BE_PARADISE)
    pdz_frame_run();

  g.frames++;
  video_cb(g.fb, g.w, g.h, g.w * sizeof(uint16_t));
  audio_batch_cb(g.audio, AUDIO_FRAME);
}

void retro_reset(void)
{
  if (g.be == BE_CLASSIC)
    tamalib_reset();
  else if (g.be == BE_TAMAGO)
    tg_reset();
  else if (g.be == BE_CONN)
    cn_reset();
  else if (g.be == BE_COLOUR)
    co_reset();
  else if (g.be == BE_MEETS) {
    mt_reset();
    mt_set_wall((int64_t)local_now());
  } else if (g.be == BE_SMART) {
    sm_reset();
    sm_set_wall((int64_t)local_now());
    if (g.sm_linked) {
      sm_select(1);
      sm_reset();
      sm_set_wall((int64_t)local_now());
      sm_select(0);
      sm_link_start();
    }
  }
  else if (g.be == BE_PARADISE && g.pdz) {
    pdz_reset(g.pdz);
    if (g.pdz2)
      pdz_reset(g.pdz2);
  }
}

unsigned retro_get_region(void) { return RETRO_REGION_NTSC; }

/* Save states: classic models only (Paradise keeps its own flash save). */
size_t retro_serialize_size(void)
{
  if (g.be == BE_CLASSIC)
    return 8 + cl_state_size();
  if (g.be == BE_TAMAGO)
    return 8 + tg_state_size();
  if (g.be == BE_CONN)
    return 8 + cn_state_size();
  if (g.be == BE_COLOUR)
    return 8 + co_state_size();
  if (g.be == BE_MEETS)
    return 8 + mt_state_size();
  if (g.be == BE_SMART)
    return 8 + sm_state_size();
  return 0;
}

bool retro_serialize(void *data, size_t size)
{
  if (g.be == BE_SMART && size >= retro_serialize_size()) {
    memcpy(data, "TAMASM01", 8);
    sm_state_save((uint8_t *)data + 8);
    return true;
  }
  if (g.be == BE_MEETS && size >= retro_serialize_size()) {
    memcpy(data, "TAMAMT01", 8);
    mt_state_save((uint8_t *)data + 8);
    return true;
  }
  if (g.be == BE_COLOUR && size >= retro_serialize_size()) {
    memcpy(data, "TAMACO01", 8);
    co_state_save((uint8_t *)data + 8);
    return true;
  }
  if (g.be == BE_CONN && size >= retro_serialize_size()) {
    memcpy(data, CN_MAGIC_FILE, 8);
    cn_state_save((uint8_t *)data + 8);
    return true;
  }
  if (g.be == BE_TAMAGO && size >= retro_serialize_size()) {
    memcpy(data, TG_MAGIC_FILE, 8);
    tg_state_save((uint8_t *)data + 8);
    return true;
  }
  if (g.be != BE_CLASSIC || size < retro_serialize_size())
    return false;
  memcpy(data, CL_MAGIC, 8);
  cl_state_save((uint8_t *)data + 8);
  return true;
}

bool retro_unserialize(const void *data, size_t size)
{
  if (g.be == BE_SMART)
    return size >= retro_serialize_size() && !memcmp(data, "TAMASM01", 8)
        && sm_state_load((const uint8_t *)data + 8, size - 8);
  if (g.be == BE_MEETS)
    return size >= retro_serialize_size() && !memcmp(data, "TAMAMT01", 8)
        && mt_state_load((const uint8_t *)data + 8, size - 8);
  if (g.be == BE_COLOUR)
    return size > 8 && !memcmp(data, "TAMACO01", 8) /* older, shorter states load too */
        && co_state_load((const uint8_t *)data + 8, size - 8);
  if (g.be == BE_CONN)
    return size >= retro_serialize_size() && !memcmp(data, CN_MAGIC_FILE, 8)
        && cn_state_load((const uint8_t *)data + 8, size - 8);
  if (g.be == BE_TAMAGO)
    return size >= retro_serialize_size() && !memcmp(data, TG_MAGIC_FILE, 8)
        && tg_state_load((const uint8_t *)data + 8, size - 8);
  if (g.be != BE_CLASSIC || size < retro_serialize_size() || memcmp(data, CL_MAGIC, 8))
    return false;
  cl_state_load((const uint8_t *)data + 8);
  return true;
}

void *retro_get_memory_data(unsigned id)
{
  if (g.be == BE_CLASSIC && id == RETRO_MEMORY_SYSTEM_RAM)
    return cpu_get_state()->memory;
  return NULL;
}

size_t retro_get_memory_size(unsigned id)
{
  if (g.be == BE_CLASSIC && id == RETRO_MEMORY_SYSTEM_RAM)
    return MEM_BUFFER_SIZE;
  return 0;
}

void retro_cheat_reset(void) {}
void retro_cheat_set(unsigned i, bool e, const char *c) { (void)i; (void)e; (void)c; }
