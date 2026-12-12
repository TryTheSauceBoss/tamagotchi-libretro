/* C interface of the Rust Paradise / My Lab backend (paradise/src/lib.rs). */
#ifndef TAMA_PARADISE_H
#define TAMA_PARADISE_H
#include <stddef.h>
#include <stdint.h>

typedef struct Paradise Paradise;
typedef struct KeySearch KeySearch;

int32_t pdz_probe(const uint8_t *data, size_t len);
int32_t pdz_needs_key(const uint8_t *data, size_t len);
int32_t pdz_key_works(const uint8_t *data, size_t len, uint32_t key);
KeySearch *pdz_key_search_start(const uint8_t *data, size_t len, uint32_t threads);
int32_t pdz_key_search_poll(KeySearch *s, uint32_t *key, uint64_t *done);
void pdz_key_search_free(KeySearch *s);

Paradise *pdz_create(const uint8_t *data, size_t len, uint32_t key, int32_t has_key);
void pdz_destroy(Paradise *m);
int32_t pdz_is_my_lab(const Paradise *m);
void pdz_run(Paradise *m, uint32_t micros);
/* two linked consoles at once, on two threads */
Paradise *pdz_snapshot(const Paradise *m);
void pdz_snapshot_load(Paradise *m, const Paradise *snap);
void pdz_snapshot_free(Paradise *snap);
void pdz_debug_read(Paradise *m, uint32_t addr, uint8_t *out, size_t len);
int pdz_debug_dump_flash(const Paradise *m, const char *path);
void pdz_run_pair(Paradise *a, Paradise *b, uint32_t micros);
void pdz_buttons(Paradise *m, uint8_t mask);
void pdz_dial(Paradise *m, int32_t delta);
uint32_t pdz_frame_size(const Paradise *m);
int32_t pdz_frame(Paradise *m, uint16_t *out, size_t capacity);
int32_t pdz_sleeping(const Paradise *m);
void pdz_clock(Paradise *m, uint64_t now);
size_t pdz_save(const Paradise *m, uint64_t now, uint8_t *out, size_t capacity);
int32_t pdz_restore(Paradise *m, const uint8_t *data, size_t len, uint64_t now);
uint64_t pdz_flash_revision(const Paradise *m);
void pdz_reset(Paradise *m);
void pdz_set_jade_forest(Paradise *m, int32_t jade);
size_t pdz_audio(Paradise *m, int16_t *out, size_t max);
void pdz_set_wall(Paradise *m, int64_t unix_time, int32_t utc_offset);
int32_t pdz_is_pix(const Paradise *m);
/* link port (the prongs): bytes sent by this console / bytes arriving at it */
size_t pdz_link_take(Paradise *m, uint8_t *out, size_t capacity);
void pdz_link_give(Paradise *m, const uint8_t *data, size_t len);

#endif
