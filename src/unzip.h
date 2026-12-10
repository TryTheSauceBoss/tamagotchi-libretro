/*
 * Minimal ZIP reader (stored and deflated entries). GPLv3.
 */
#ifndef UNZIP_H
#define UNZIP_H

#include <stddef.h>
#include <stdint.h>

/* the data starts with a ZIP local file header */
int unzip_is_zip(const uint8_t *data, size_t len);
/* The largest entry whose size is within [min, max] (preferring names with a
 * ROM extension), unpacked into a new
 * buffer (free() it); NULL if there is none or it can't be read. */
uint8_t *unzip_largest(const uint8_t *data, size_t len, size_t min, size_t max, size_t *out_len);

#endif
