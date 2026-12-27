/*
 * tint_ew.h - Embedded Wizard LZW bitmap stream codec for the OSD tint hook.
 * Self-contained copy of the encoder/decoder from tinkerglass's OSD Fonts
 * dpf.h (AGPL-3.0-or-later); no OSD Fonts mod files are needed at build time.
 */
#ifndef EVAN_ZUBOV_HUD_TINT_EW_H
#define EVAN_ZUBOV_HUD_TINT_EW_H

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
static struct { unsigned short prefix, len; unsigned char suffix, first; } g_dict[4096];

/* write the string of `code` at dst, return its length */
static int dict_write(unsigned char *dst, int code) {
    int n = g_dict[code].len, c = code;
    for (int k = n - 1; k >= 0; k--) {
        if (g_dict[c].prefix == 0xFFFF) { dst[k] = (unsigned char)c; break; }
        dst[k] = g_dict[c].suffix;
        c = g_dict[c].prefix;
    }
    return n;
}

/* Decode `len` stream bytes into exactly `want` bytes. 0 = ok; a stream that is damaged, ends
 * early or would write past `want` is -1, and nothing is written beyond `want`. */
static int tint_ew_unpack(const unsigned char *src, size_t len, unsigned char *dst, size_t want) {
    for (int i = 0; i < 256; i++) {
        g_dict[i].prefix = 0xFFFF;
        g_dict[i].len = 1;
        g_dict[i].suffix = (unsigned char)i;
        g_dict[i].first = (unsigned char)i;
    }
    size_t words = len / 4, bitpos = 0, out = 0;
    int free_code = 0x102, width = 9, prev = -1;

    while (out < want) {
        int c = 0;
        for (int i = 0; i < width; i++, bitpos++) {
            if (bitpos >= words * 32) { c = -1; break; }
            c |= ((src[(bitpos >> 5) * 4 + ((bitpos >> 3) & 3)] >> (bitpos & 7)) & 1) << i;
        }
        if (c < 0 || c == 0x101) break;
        if (c == 0x100) { free_code = 0x102; width = 9; prev = -1; continue; }
        if (c > free_code || (c == free_code && prev < 0)) return -1;
        int kwk = c == free_code;                   /* the KwKwK case: string(prev) + its first */
        int from = kwk ? prev : c;
        if (g_dict[from].len + (size_t)kwk > want - out) return -1;
        int n = dict_write(dst + out, from);
        if (kwk) {
            dst[out + n] = g_dict[prev].first;
            n++;
        }
        out += (size_t)n;
        if (prev >= 0 && free_code < 4096) {
            g_dict[free_code].prefix = (unsigned short)prev;
            g_dict[free_code].len = (unsigned short)(g_dict[prev].len + 1);
            g_dict[free_code].suffix = dst[out - (size_t)n];   /* first byte just emitted */
            g_dict[free_code].first = g_dict[prev].first;
            free_code++;
            if (free_code == (1 << width) && width < 12) width++;
        }
        prev = c;
    }
    return out == want ? 0 : -1;
}

/* Decode one frame from a resource whose compressed byte length is known from the ELF
 * symbol. `offset` is the frame's byte offset into that stream. The whole source range is
 * verified before the decoder reads any of it: the descriptor's pixel dimensions only give
 * the decoded size, not how many compressed bytes are actually readable. */
static int tint_ew_unpack_at(const unsigned char *src, size_t stream_len, size_t offset,
                             unsigned char *dst, size_t want) {
    if (!src || !dst || (offset & 3u) != 0 || offset >= stream_len) return -1;
    size_t len = stream_len - offset;
    if (len < 4 || (len & 3u) != 0) return -1;
    return tint_ew_unpack(src + offset, len, dst, want);
}

typedef struct { unsigned char *buf; size_t len, cap, bitpos; } bitwr;

static int bits_put(bitwr *w, int code, int n) {
    if ((w->bitpos + (size_t)n + 7) / 8 + 4 > w->cap) {
        size_t cap = w->cap ? w->cap * 2 : 131072;
        while (cap < (w->bitpos + (size_t)n + 7) / 8 + 4) cap *= 2;
        unsigned char *nb = realloc(w->buf, cap);
        if (!nb) return -1;
        memset(nb + w->cap, 0, cap - w->cap);
        w->buf = nb;
        w->cap = cap;
    }
    for (int i = 0; i < n; i++, w->bitpos++)
        if ((code >> i) & 1) w->buf[w->bitpos >> 3] |= (unsigned char)(1u << (w->bitpos & 7));
    return 0;
}

/* Encode `len` bytes of coverage into a malloc'd stream (word padded), *out_len set. */
static unsigned char *tint_ew_pack(const unsigned char *src, size_t len, size_t *out_len) {
    enum { HASH = 1 << 14 };
    static unsigned int hkey[HASH];
    static unsigned short hval[HASH];
    memset(hkey, 0, sizeof hkey);

    bitwr w = { 0, 0, 0, 0 };
    /* `emitted`: the decoder only starts adding table entries from the second code after a
     * CLEAR, so the first emit after one must not advance its counter (that off-by-one is what
     * makes a naive encoder produce a stream the decoder rejects) */
    int width = 9, dec_free = 0x102, nxt = 0x102, cur = -1, emitted = 0;
    int bad = 0;

    if (bits_put(&w, 0x100, width) < 0) return NULL;    /* CLEAR */
    for (size_t i = 0; i < len && !bad; i++) {
        unsigned char byte = src[i];
        if (cur < 0) { cur = byte; continue; }
        unsigned int key = ((unsigned int)cur << 8 | byte) + 1;
        unsigned int slot = (key * 2654435761u) & (HASH - 1);
        int found = 0;
        while (hkey[slot]) {
            if (hkey[slot] == key) { cur = hval[slot]; found = 1; break; }
            slot = (slot + 1) & (HASH - 1);
        }
        if (found) continue;
        if (bits_put(&w, cur, width) < 0) { bad = 1; break; }
        if (emitted && dec_free < 4096) {
            dec_free++;
            if (dec_free == (1 << width) && width < 12) width++;
        }
        emitted = 1;
        if (nxt < 4096) {
            hkey[slot] = key;
            hval[slot] = (unsigned short)nxt;
            nxt++;
        } else {                                        /* full: reset, as the decoder expects */
            if (bits_put(&w, 0x100, width) < 0) { bad = 1; break; }
            memset(hkey, 0, sizeof hkey);
            nxt = 0x102;
            width = 9;
            dec_free = 0x102;
            emitted = 0;
        }
        cur = byte;
    }
    if (bad) { free(w.buf); return NULL; }
    if (cur >= 0 && bits_put(&w, cur, width) < 0) { free(w.buf); return NULL; }
    if (cur >= 0 && emitted && dec_free < 4096) dec_free++;   /* same bookkeeping as above */
    if (bits_put(&w, 0x101, width) < 0) { free(w.buf); return NULL; }   /* END */
    *out_len = ((w.bitpos + 31) / 32) * 4;              /* the decoder reads 32-bit words */
    memset(w.buf + (w.bitpos + 7) / 8, 0, *out_len - (w.bitpos + 7) / 8);
    return w.buf;
}


#endif /* EVAN_ZUBOV_HUD_TINT_EW_H */
