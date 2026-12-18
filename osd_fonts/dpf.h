/*
 * osd_fonts: the parts that need no goggles - EW's compressed bitmap stream (both ways), the .dpf
 * pack format and its loading, and the composition of an atlas from a text layer and an icons
 * layer. Header-only and free of tg.h and Embedded Wizard, so a host driver (test/driver.c) runs
 * exactly this code.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef OSD_FONTS_DPF_H
#define OSD_FONTS_DPF_H

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

enum { TEXT_LO = 0x20, TEXT_HI = 0x5F };          /* the ASCII slots of the overlay */
static int is_text(int code) { return code >= TEXT_LO && code <= TEXT_HI; }

/* ---- EW's compressed bitmap stream ------------------------------------------- */

/* GIF-style LZW: 9..12-bit codes, least significant bit first over 32-bit little-endian words,
 * CLEAR 0x100, END 0x101 — and the decoder adds its table entry one code later than a naive
 * encoder, so `ew_pack` tracks the decoder's counter, not its own. Re-encoding a stock satellite
 * frame with it reproduces DJI's own stream byte for byte (gen_dpf.py, same algorithm). */

/* prefix/suffix chain per code: the string is walked back through `prefix`, taking one `suffix`
 * per step; `first` and `len` are what the KwKwK case needs. */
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
static int ew_unpack(const unsigned char *src, size_t len, unsigned char *dst, size_t want) {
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
        if (out + g_dict[from].len + (size_t)kwk > want) return -1;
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
static unsigned char *ew_pack(const unsigned char *src, size_t len, size_t *out_len) {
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

/* ---- packs ---------------------------------------------------------------------- */

/* DPF1, u16 version, u16 count, then per sheet a 64-byte header:
 *   char name[32]; u16 cell_w, cell_h, frame_w, frame_h, cols, rows; u32 data_off */
enum { DPF_HEADER = 64, DPF_MAX_SHEETS = 8 };

typedef struct {
    char name[32];
    unsigned short cell_w, cell_h, frame_w, frame_h, cols, rows;
    unsigned int off;
    size_t end;
} dsheet;

typedef struct {
    char path[384];
    unsigned char *file;
    size_t len;
    int count;
    dsheet s[DPF_MAX_SHEETS];
} dpack;

static unsigned short rd16(const unsigned char *p) { return (unsigned short)(p[0] | (p[1] << 8)); }
static unsigned int rd32(const unsigned char *p) {
    return (unsigned int)p[0] | ((unsigned int)p[1] << 8) | ((unsigned int)p[2] << 16) |
           ((unsigned int)p[3] << 24);
}

/* Read the headers of the `len` bytes at `buf` into `p` (which keeps `buf`). 0 = a pack whose
 * every sheet is a 16-column grid of whole cells with its stream inside the file. */
static int dpf_parse(dpack *p, unsigned char *buf, size_t len) {
    if (len < 8 + DPF_HEADER || memcmp(buf, "DPF1", 4) != 0 || rd16(buf + 4) != 1) return -1;
    int count = rd16(buf + 6);
    if (count < 1 || count > DPF_MAX_SHEETS || 8 + (size_t)DPF_HEADER * count > len) return -1;
    p->file = buf;
    p->len = len;
    p->count = count;
    for (int i = 0; i < count; i++) {
        const unsigned char *h = buf + 8 + (size_t)DPF_HEADER * i;
        dsheet *s = &p->s[i];
        memcpy(s->name, h, 32);
        s->name[31] = 0;
        s->cell_w = rd16(h + 32);
        s->cell_h = rd16(h + 34);
        s->frame_w = rd16(h + 36);
        s->frame_h = rd16(h + 38);
        s->cols = rd16(h + 40);
        s->rows = rd16(h + 42);
        s->off = rd32(h + 44);
        s->end = (i + 1 < count) ? rd32(buf + 8 + (size_t)DPF_HEADER * (i + 1) + 44) : len;
        if (s->off < 8 + (size_t)DPF_HEADER * count || s->off >= len || s->end > len ||
            s->end <= s->off)
            return -1;
        if (s->cols != 16 || !s->rows || !s->cell_w || !s->cell_h ||
            (size_t)s->cell_w * s->cols != s->frame_w || (size_t)s->cell_h * s->rows != s->frame_h)
            return -1;
    }
    return 0;
}

static dsheet *pack_sheet(dpack *p, const char *name) {
    for (int i = 0; i < p->count; i++)
        if (!strcmp(p->s[i].name, name)) return &p->s[i];
    return NULL;
}

/* A text layer carries only the two BF sheets: the ASCII cells are the same on both canvases, so
 * the INAV descriptors fall back to the sheet of their cell size. */
static dsheet *find_sheet(dpack *p, const char *name, int fallback) {
    dsheet *s = pack_sheet(p, name);
    if (s || !fallback) return s;
    return pack_sheet(p, strstr(name, "Auto") ? "MxDisplayPortBFAutoFont" : "MxDisplayPortBFHDFont");
}

/* Decode one sheet of a pack into a fresh RGBA buffer (malloc'd), or NULL. */
static unsigned char *sheet_pixels(dpack *p, const char *name, dsheet **out, int fallback) {
    dsheet *s = find_sheet(p, name, fallback);
    if (!s) return NULL;
    size_t bytes = (size_t)s->frame_w * s->frame_h * 4;
    unsigned char *px = malloc(bytes);
    if (!px) return NULL;
    if (ew_unpack(p->file + s->off, s->end - s->off, px, bytes) != 0) {
        free(px);
        return NULL;
    }
    if (out) *out = s;
    return px;
}

/* ---- loaded packs ---------------------------------------------------------------- */

/* One entry per path. A pack is never freed in the mod (the UI thread may still be composing from
 * it), but a file is read whole on every load and compared with its entry: different bytes (an
 * upload replaced, even with the same size and timestamp) are parsed into a new pack that takes the
 * path's slot. So an unchanged file is the same entry, and the table never fills up. */
enum { MAX_PACKS = 32 };

static dpack *g_pack[MAX_PACKS];
static int g_npack;

/* The pack at `path` as the file is now, or NULL (missing, unreadable or not a pack). An entry it
 * replaces goes to *displaced, if given, for the caller to free; the mod passes NULL and keeps it. */
static dpack *pack_load(const char *path, dpack **displaced) {
    if (displaced) *displaced = NULL;
    struct stat st;
    if (stat(path, &st) != 0 || st.st_size < 8 + DPF_HEADER) return NULL;
    unsigned char *buf = malloc((size_t)st.st_size);
    if (!buf) return NULL;
    int fd = open(path, O_RDONLY);
    if (fd < 0) { free(buf); return NULL; }
    size_t got = 0;
    while (got < (size_t)st.st_size) {
        ssize_t n = read(fd, buf + got, (size_t)st.st_size - got);
        if (n <= 0) break;
        got += (size_t)n;
    }
    close(fd);
    if (got != (size_t)st.st_size) { free(buf); return NULL; }

    int slot = -1;
    for (int i = 0; i < g_npack; i++)
        if (!strcmp(g_pack[i]->path, path)) { slot = i; break; }
    if (slot >= 0 && g_pack[slot]->len == got && !memcmp(g_pack[slot]->file, buf, got)) {
        free(buf);
        return g_pack[slot];
    }
    if (slot < 0 && g_npack >= MAX_PACKS) { free(buf); return NULL; }

    dpack *p = calloc(1, sizeof *p);
    if (!p || dpf_parse(p, buf, got) != 0) {
        free(buf);
        free(p);
        return NULL;
    }
    snprintf(p->path, sizeof p->path, "%s", path);
    if (slot < 0) {
        g_pack[g_npack++] = p;
    } else {
        if (displaced) *displaced = g_pack[slot];
        g_pack[slot] = p;
    }
    return p;
}

/* ---- composition ---------------------------------------------------------------- */

/* Whether text sheet `ts` can fill the ASCII cells of atlas `s`: the same cell size, and either a
 * sparse text layer (its four rows are 0x20-0x5F) or a full sheet that reaches row 5 (0x5F). */
static int text_fits(const dsheet *ts, const dsheet *s) {
    return ts->cols == 16 && ts->cell_w == s->cell_w && ts->cell_h == s->cell_h &&
           (ts->rows == 4 || ts->rows > TEXT_HI / 16) && s->cols == 16 && s->rows > TEXT_HI / 16;
}

/* Atlas `s` into `dst` (s->frame_w x s->frame_h RGBA): the ASCII cells from `text` (laid out as
 * `ts`), every other cell from `icons` (laid out as `s`). Call only when text_fits(ts, s). */
static void compose(unsigned char *dst, const unsigned char *text, const dsheet *ts,
                    const unsigned char *icons, const dsheet *s) {
    size_t row = (size_t)s->frame_w * 4, cell = (size_t)s->cell_w * 4;
    size_t trow = (size_t)ts->frame_w * 4;
    int sparse = ts->rows == 4;                 /* see gen_dpf.py: text layers are 4 rows */
    memcpy(dst, icons, row * s->frame_h);       /* also the padding the cell grid leaves */
    for (int code = 0; code < s->cols * s->rows; code++) {
        if (!is_text(code)) continue;
        int tx = sparse ? code - TEXT_LO : code;
        size_t src_x = (size_t)(tx % 16) * cell;
        size_t src_y = (size_t)(tx / 16) * s->cell_h;
        size_t xoff = (size_t)(code % 16) * cell;
        size_t y0 = (size_t)(code / 16) * s->cell_h;
        for (int y = 0; y < s->cell_h; y++)
            memcpy(dst + (y0 + (size_t)y) * row + xoff,
                   text + (src_y + (size_t)y) * trow + src_x, cell);
    }
}

#endif
