/*
 * Minimal ZIP reader with a small DEFLATE decoder, so a ROM that is really
 * a ZIP archive (some dumps circulate that way, with a .bin name that keeps
 * RetroArch from unpacking them) can still be loaded.
 *
 * Written for tamagotchi-libretro, GPLv3.
 */
#include "unzip.h"

#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* inflate (RFC 1951)                                                        */

typedef struct {
  const uint8_t *in;
  size_t inlen, inpos;
  uint32_t bitbuf;
  int bitcnt;
  uint8_t *out;
  size_t outlen, outpos;
  int err;
} inf_t;

static int bits(inf_t *s, int n)
{
  uint32_t v = s->bitbuf;
  while (s->bitcnt < n) {
    if (s->inpos >= s->inlen) { s->err = 1; return 0; }
    v |= (uint32_t)s->in[s->inpos++] << s->bitcnt;
    s->bitcnt += 8;
  }
  s->bitbuf = v >> n;
  s->bitcnt -= n;
  return (int)(v & ((1u << n) - 1));
}

typedef struct { short count[16]; short symbol[288]; } huff_t;

static int build(huff_t *h, const short *len, int n)
{
  short offs[16];
  int i, left = 1;
  memset(h->count, 0, sizeof(h->count));
  for (i = 0; i < n; i++) h->count[len[i]]++;
  if (h->count[0] == n) return 0;
  for (i = 1; i < 16; i++) {
    left <<= 1;
    left -= h->count[i];
    if (left < 0) return -1;
  }
  offs[1] = 0;
  for (i = 1; i < 15; i++) offs[i + 1] = (short)(offs[i] + h->count[i]);
  for (i = 0; i < n; i++)
    if (len[i]) h->symbol[offs[len[i]]++] = (short)i;
  return left;
}

static int decode(inf_t *s, const huff_t *h)
{
  int code = 0, first = 0, index = 0, len;
  for (len = 1; len < 16; len++) {
    int count;
    code |= bits(s, 1);
    if (s->err) return -1;
    count = h->count[len];
    if (code - count < first) return h->symbol[index + (code - first)];
    index += count;
    first += count;
    first <<= 1;
    code <<= 1;
  }
  s->err = 1;
  return -1;
}

static int codes(inf_t *s, const huff_t *lc, const huff_t *dc)
{
  static const short lbase[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
  static const short lext[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
  static const short dbase[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577 };
  static const short dext[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };
  for (;;) {
    int sym = decode(s, lc);
    if (s->err || sym < 0) return -1;
    if (sym < 256) {
      if (s->outpos >= s->outlen) return -1;
      s->out[s->outpos++] = (uint8_t)sym;
    } else if (sym == 256) {
      return 0;
    } else {
      int len, dist;
      sym -= 257;
      if (sym >= 29) return -1;
      len = lbase[sym] + bits(s, lext[sym]);
      sym = decode(s, dc);
      if (s->err || sym < 0 || sym >= 30) return -1;
      dist = dbase[sym] + bits(s, dext[sym]);
      if (s->err || (size_t)dist > s->outpos || s->outpos + (size_t)len > s->outlen) return -1;
      while (len--) {
        s->out[s->outpos] = s->out[s->outpos - (size_t)dist];
        s->outpos++;
      }
    }
  }
}

static int fixed_block(inf_t *s)
{
  static huff_t lc, dc;
  static int built;
  if (!built) {
    short len[288];
    int i;
    for (i = 0; i < 144; i++) len[i] = 8;
    for (; i < 256; i++) len[i] = 9;
    for (; i < 280; i++) len[i] = 7;
    for (; i < 288; i++) len[i] = 8;
    build(&lc, len, 288);
    for (i = 0; i < 30; i++) len[i] = 5;
    build(&dc, len, 30);
    built = 1;
  }
  return codes(s, &lc, &dc);
}

static int dynamic_block(inf_t *s)
{
  static const short order[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
  short len[320];
  huff_t lc, dc;
  int nlen = bits(s, 5) + 257, ndist = bits(s, 5) + 1, ncode = bits(s, 4) + 4, i;
  if (s->err || nlen > 286 || ndist > 30) return -1;
  for (i = 0; i < ncode; i++) len[order[i]] = (short)bits(s, 3);
  for (; i < 19; i++) len[order[i]] = 0;
  if (build(&lc, len, 19) != 0) return -1;
  for (i = 0; i < nlen + ndist;) {
    int sym = decode(s, &lc), n, v = 0;
    if (s->err || sym < 0) return -1;
    if (sym < 16) { len[i++] = (short)sym; continue; }
    if (sym == 16) { if (!i) return -1; v = len[i - 1]; n = 3 + bits(s, 2); }
    else if (sym == 17) n = 3 + bits(s, 3);
    else n = 11 + bits(s, 7);
    if (i + n > nlen + ndist) return -1;
    while (n--) len[i++] = (short)v;
  }
  if (build(&lc, len, nlen) < 0 || build(&dc, len + nlen, ndist) < 0) return -1;
  return codes(s, &lc, &dc);
}

static int inflate_raw(const uint8_t *in, size_t inlen, uint8_t *out, size_t outlen)
{
  inf_t s;
  int last;
  memset(&s, 0, sizeof(s));
  s.in = in; s.inlen = inlen; s.out = out; s.outlen = outlen;
  do {
    int type, r;
    last = bits(&s, 1);
    type = bits(&s, 2);
    if (s.err) return -1;
    if (type == 0) {
      unsigned n;
      s.bitbuf = 0; s.bitcnt = 0;
      if (s.inpos + 4 > s.inlen) return -1;
      n = s.in[s.inpos] | s.in[s.inpos + 1] << 8;
      s.inpos += 4;
      if (s.inpos + n > s.inlen || s.outpos + n > s.outlen) return -1;
      memcpy(s.out + s.outpos, s.in + s.inpos, n);
      s.inpos += n; s.outpos += n;
      r = 0;
    } else if (type == 1) {
      r = fixed_block(&s);
    } else if (type == 2) {
      r = dynamic_block(&s);
    } else {
      return -1;
    }
    if (r) return -1;
  } while (!last);
  return s.outpos == outlen ? 0 : -1;
}

/* ------------------------------------------------------------------------- */
/* ZIP                                                                       */

static uint32_t rd16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }

/* a name with a ROM extension (.bin .rom .u4 .u5 .b) */
static int rom_name(const uint8_t *name, uint32_t n)
{
  static const char *ext[] = { ".bin", ".rom", ".u4", ".u5", ".b" };
  unsigned i;
  for (i = 0; i < sizeof(ext) / sizeof(ext[0]); i++) {
    uint32_t el = (uint32_t)strlen(ext[i]), j;
    if (n < el) continue;
    for (j = 0; j < el; j++) {
      uint8_t c = name[n - el + j];
      if (c >= 'A' && c <= 'Z') c = (uint8_t)(c + 32);
      if (c != (uint8_t)ext[i][j]) break;
    }
    if (j == el) return 1;
  }
  return 0;
}
static uint32_t rd32(const uint8_t *p) { return rd16(p) | rd16(p + 2) << 16; }

int unzip_is_zip(const uint8_t *data, size_t len)
{
  return len >= 30 && rd32(data) == 0x04034b50u;
}

uint8_t *unzip_largest(const uint8_t *data, size_t len, size_t min, size_t max, size_t *out_len)
{
  /* walk the central directory: sizes in local headers can be deferred */
  size_t eocd = (size_t)-1, i, best_off = 0, best_csize = 0;
  uint32_t best_size = 0, best_method = 0;
  int best_rom = -1;
  uint32_t n, cd, k;
  uint8_t *out;
  if (len < 22) return NULL;
  for (i = len - 22; ; i--) {
    if (rd32(data + i) == 0x06054b50u) { eocd = i; break; }
    if (i == 0 || len - i > 65557) break;
  }
  if (eocd == (size_t)-1) return NULL;
  n = rd16(data + eocd + 10);
  cd = rd32(data + eocd + 16);
  for (k = 0; k < n && cd + 46 <= len; k++) {
    uint32_t method = rd16(data + cd + 10), csize = rd32(data + cd + 20), size = rd32(data + cd + 24);
    uint32_t nlen = rd16(data + cd + 28), elen = rd16(data + cd + 30), clen = rd16(data + cd + 32);
    uint32_t loff = rd32(data + cd + 42);
    int isrom = cd + 46 + nlen <= len && rom_name(data + cd + 46, nlen);
    if ((method == 0 || method == 8) && size >= min && size <= max &&
        (isrom > best_rom || (isrom == best_rom && size > best_size)) && (size_t)loff + 30 <= len) {
      size_t lname = rd16(data + loff + 26), lextra = rd16(data + loff + 28);
      size_t off = loff + 30 + lname + lextra;
      if (off + csize <= len) {
        best_off = off; best_csize = csize; best_size = size; best_method = method; best_rom = isrom;
      }
    }
    cd += 46 + nlen + elen + clen;
  }
  if (!best_size) return NULL;
  out = (uint8_t *)malloc(best_size);
  if (!out) return NULL;
  if (best_method == 0) {
    if (best_csize != best_size) { free(out); return NULL; }
    memcpy(out, data + best_off, best_size);
  } else if (inflate_raw(data + best_off, best_csize, out, best_size)) {
    free(out);
    return NULL;
  }
  *out_len = best_size;
  return out;
}
