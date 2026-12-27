// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tg_popup.h"
#include "tg_evan_zubov_hud_contract.h"

#define TG_LOG(...) ((void)0)
static uint64_t tick = 1000000;
static uint64_t now_us(void) { return tick; }
static int ion, g_enabled = 1, g_hide_sources = 1;
static const void *H;
static size_t mock_stream_len;
static const void *mock_stream_addr;
static size_t tint_elf_addr_size(const void *addr) {
    return addr == mock_stream_addr ? mock_stream_len : 0;
}
#include "memory.h"
static struct { tg_popup_hdr *map; } g_ov;
static uint64_t g_frame_prev_bits[TG_PITCH_LADDER_OVERLAY_H];
#include "hud.inc"
#include "panel.h"

static int step, fail;
static int allocate(void *ctx, void **mem, uint32_t size, uint32_t flags, uint32_t x, uint32_t y) {
    if (++step == fail) return -1;
    *mem = malloc(size);
    return *mem ? 0 : -1;
}
static int map(void *mem, void **va) {
    if (++step == fail) return -1;
    *va = mem;
    return 0;
}

static void send_row(int row, int col, const char *s) {
    duss_ev *e = calloc(1, sizeof(*e) + 4 + strlen(s));
    e->len = 4 + strlen(s);
    e->data[0] = OSD_CMD_WRITE;
    e->data[1] = row;
    e->data[2] = col;
    memcpy(e->data + 4, s, strlen(s));
    osd_feed(e);
    free(e);
}

static void test_osd(void) {
    send_row(0, 0, "4.0\006");
    send_row(1, 0, "\004 73");
    send_row(2, 0, "\160 42\236");
    send_row(3, 0, "\177-1.5\014");
    send_row(4, 0, "\025 2.0");
    send_row(5, 0, "\024-3.0");
    send_row(6, 0, "\140359");
    telemetry t = osd_snapshot();
    assert(t.fields == 63 && t.batt == 88 && t.thr == 73 && t.hdg == 359);
    assert(t.alt_d100 == -150 && t.alt_unit == ALT_UNIT_M && t.alt_dec == 1);
    assert(t.speed == 42 && t.speed_unit == SPEED_UNIT_KMH && t.pitch == -2 && t.roll == -3);
    send_row(2, 2, "50\235");
    t = osd_snapshot();
    assert(t.speed == 50 && t.speed_unit == SPEED_UNIT_MPH && t.hdg == 359);
    uint8_t buf[] = {3,0,0,0,OSD_THR_LABEL,' ','7','3',OSD_SPEED_LABEL,'4','2',OSD_UNIT_KPH};
    assert(!osd_filter_write(buf, sizeof buf));
    g_presented = HUD_SPEED;
    assert(!osd_filter_write(buf, sizeof buf)); /* no recent frame */
    g_last_present_us = tick;
    assert(osd_filter_write(buf, sizeof buf) && buf[4] == OSD_THR_LABEL && buf[8] == ' ');
    tick += STALE_US + 1;
    send_row(2, 2, "51");
    assert(!(osd_snapshot().fields & HUD_ATT));
    send_row(4, 0, "\025 2.0");
    assert(!(osd_snapshot().fields & HUD_ATT));
    send_row(5, 0, "\024-3.0");
    assert(osd_snapshot().fields & HUD_ATT);
    duss_ev *e = calloc(1, sizeof(*e) + 1);
    e->len = 1;
    e->data[0] = OSD_CMD_CLEAR;
    osd_feed(e);
    free(e);
    assert(osd_snapshot().fields == 63);
    tick += STALE_US + 1;
    send_row(2, 0, "\160 12\236");
    assert(osd_snapshot().fields == HUD_SPEED);
    tick += OSD_STALE_US + 1;
    assert(!osd_snapshot().fields);
    send_row(1, 0, "\004 12");
    assert(osd_snapshot().fields == HUD_THR);
}

static void test_osd_bounds(void) {
    send_row(OSD_ROWS - 1, OSD_COLS - 1, "1234");
    assert(g_osd[OSD_ROWS - 1][OSD_COLS - 1] == '1');
    uint64_t count = g_latest.count;
    send_row(OSD_ROWS, 0, "x");
    send_row(0, OSD_COLS, "x");
    assert(g_latest.count == count);

    const size_t size = sizeof(duss_ev) + OSD_FWD_MAX;
    duss_ev *e = calloc(1, size);
    uint8_t storage[sizeof(duss_ev) + OSD_FWD_MAX + 1];
    memset(storage, 0xa5, sizeof storage);
    g_presented = HUD_SPEED;
    g_last_present_us = tick;
    e->data[0] = OSD_CMD_WRITE;
    e->len = OSD_FWD_MAX;
    e->data[e->len - 2] = OSD_SPEED_LABEL;
    e->data[e->len - 1] = '7';
    assert(!osd_filter_event(e, storage, size - 1));
    assert(storage[0] == 0xa5);
    duss_ev *filtered = osd_filter_event(e, storage, size);
    assert(filtered && filtered->data[e->len - 1] == ' ');
    assert(e->data[e->len - 1] == '7' && storage[size] == 0xa5);
    e->len++;
    assert(!osd_filter_event(e, storage, sizeof storage));
    free(e);
    g_presented = 0;
}

static void test_overlay(void) {
    size_t bytes = sizeof(tg_popup_hdr) + CARD_W * CARD_H * 4;
    tg_popup_hdr *sdk = calloc(1, bytes), *h = g_ov.map = calloc(1, bytes);
    sdk->w = h->w = CARD_W;
    sdk->h = h->h = CARD_H;
    uint32_t *px = calloc(CARD_W * CARD_H, 4);
    for (int n = 0; n < 40; n++) {
        if (n == 20) sdk->seq = h->seq = UINT32_MAX - 1;
        if (n % 4 != 1) {
            memset(px, 0, CARD_W * CARD_H * 4);
            memset(g_frame_prev_bits, 0, sizeof g_frame_prev_bits);
            for (int j = 0; j < 128 && n % 4 != 3; ++j) {
                int x = j ? rand() % CARD_W : CARD_W - 1, y = j ? rand() % CARD_H : CARD_H - 1;
                px[y * CARD_W + x] = ((uint32_t)rand() << 16) ^ (uint32_t)rand();
                g_frame_prev_bits[y] |= 1ULL << (x / 16);
            }
        }
        tg_popup_write_card(sdk, px, CARD_W, 0);
        overlay_write(px);
        assert(!memcmp(h, sdk, bytes));
    }
    free(h); free(sdk); free(px);
}

static void test_tint(void) {
    enum { FW = 16, FH = 16 };
    const size_t bytes = (size_t)FW * FH * 4;
    unsigned char *src = calloc(1, bytes);
    for (size_t i = 0; i < bytes; i++) src[i] = (unsigned char)((i % 64) < 48 ? 0 : (i * 37u + 11u));
    size_t slen = 0;
    unsigned char *packed = tint_ew_pack(src, bytes, &slen);
    assert(packed && slen >= 8 && slen < bytes);
    unsigned char *stream = malloc(slen);
    memcpy(stream, packed, slen);
    free(packed);
    unsigned char *back = malloc(bytes);
    memset(back, 0xa5, bytes);
    assert(tint_ew_unpack_at(stream, slen, 0, back, bytes) == 0);
    assert(!memcmp(src, back, bytes));
    free(src);

    tint_bmp bmp;
    tint_frame frame;
    tint_entry entry;
    tint_variant variant;
    memset(&bmp, 0, sizeof bmp);
    memset(&frame, 0, sizeof frame);
    memset(&entry, 0, sizeof entry);
    memset(&variant, 0, sizeof variant);
    bmp.magic = 0x626D7064u;
    bmp.format = 1;
    bmp.frame_w = FW;
    bmp.frame_h = FH;
    bmp.frames = 1;
    bmp.compressed = 1;
    bmp.frame_res = &frame;
    bmp.pixel1 = stream;
    bmp.pixel2 = stream;
    bmp.name = "MxDisplayPortBFHDFont";
    entry.block = &bmp;
    variant.entries = &entry;
    variant.count = 1;
    g_tint_stock[0] = &variant;

    for (int k = 0; k < 7; k++) {
        free(g_tat[0].stream);
        memset(&g_tat[0], 0, sizeof g_tat[0]);
        frame.pixel1 = 0;
        bmp.pixel1 = stream;
        mock_stream_addr = stream;
        mock_stream_len = slen;
        if (k == 1) mock_stream_len = 0;               /* symbol size unavailable */
        if (k == 2) mock_stream_addr = stream + 4;     /* different symbol at this address */
        if (k == 3) mock_stream_len = slen - 4;        /* one compressed word short */
        if (k == 4) frame.pixel1 = (unsigned int)slen; /* frame offset outside stream */
        if (k == 5) { frame.pixel1 = 1; }              /* unaligned frame offset */
        unsigned char *offset_stream = NULL;
        if (k == 6) {
            offset_stream = malloc(slen + 4);
            memcpy(offset_stream + 4, stream, slen);
            bmp.pixel1 = offset_stream;
            frame.pixel1 = 4;
            mock_stream_addr = offset_stream;
            mock_stream_len = slen + 4;
        }
        int ok = tint_build_atlas(0, TINT_GREEN);
        assert(ok == (k == 0 || k == 6));
        assert(ok ? g_tat[0].stream != NULL : g_tat[0].stream == NULL);
        free(offset_stream);
    }
    free(g_tat[0].stream);
    memset(&g_tat[0], 0, sizeof g_tat[0]);
    free(back);
    free(stream);
}

int main(int argc, char **argv) {
    fail = atoi(argv[1]);
    g_hal_ion_dev = &ion;
    if (!fail) { test_hal(); test_codec(); test_tint(); }
    g_dir.mem_alloc = allocate;
    g_dir.mem_map = map;
    assert(direct_alloc() == (fail ? -1 : 0));
    assert(direct_alloc() == (fail ? -1 : 0));
    assert(step == (fail ? fail : 6));
    if (fail) return 0;
    for (int i = 0; i < DIRECT_BUFS; ++i) assert(g_dir.desc[i] && g_dir.va[i]);
    const uint64_t periods[] = { 9967, 9992, 10000, 16667, 16683 };
    for (unsigned i = 0; i < sizeof periods / sizeof periods[0]; i++) {
        uint64_t period = periods[i], last = 0;
        int count = 0;
        for (int j = 0; j < 600; j++) {
            uint64_t now = 1000000 + j * period + (j % 3) * 400;
            if (hud_due(period, last, now)) { last = now; ++count; }
        }
        assert(count == (i < 3 ? 300 : 600));
    }
    assert(!hud_due(9967, 1000000, 1011000));
    assert(hud_due(9967, 1000000, 1019800));
    assert(hud_due(9967, 1000000, 1030000));
    assert(hud_due(16683, 1000000, 1010000));
    assert(hud_due(9967, 0, 1000));
    test_osd();
    test_osd_bounds();
    test_overlay();
    for (int sign = -1; sign <= 1; sign += 2) {
        alt_track a = {0};
        alt_push(&a, 100, 1000000);
        alt_push(&a, 100 + sign * 5, 1500000);
        assert(alt_at(&a, 1500000) == 100);
        assert(fabsf(alt_at(&a, 4000000) - a.v) < 0.001f);
    }
    assert(hud_priority_value("HUD") && hud_priority_value(""));
    assert(!hud_priority_value("DVR") && !hud_priority_value("VIDEO"));
    test_panel();
    return 0;
}
