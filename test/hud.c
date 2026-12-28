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
static int g_enabled = 1, g_hide_sources = 1;
static int g_speed_tape = 1, g_altitude_tape = 1, g_heading_tape = 1;
static const void *H;
static size_t mock_stream_len;
static const void *mock_stream_addr;
static size_t tint_elf_addr_size(const void *addr) {
    return addr == mock_stream_addr ? mock_stream_len : 0;
}
#include "memory.h"
static struct {
    tg_popup_hdr *map;
    int fd, lock_fd;
    size_t len;
    const char *path;
} g_ov = { .fd = -1, .lock_fd = -1, .path = "overlay" };
static uint64_t g_frame_prev_bits[TG_PITCH_LADDER_OVERLAY_H];
#include "hud.inc"
#include "overlay.h"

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
    uint8_t buf[] = {3,0,0,0,OSD_THR_LABEL,' ','7','3'};
    assert(!osd_filter_write(buf, sizeof buf));
    g_presented = HUD_THR;
    assert(!osd_filter_write(buf, sizeof buf)); /* no recent frame */
    g_last_present_us = tick;
    assert(!osd_filter_write(buf, sizeof buf)); /* no visibility confirmation */
    g_visible_us = tick - 150001;
    assert(!osd_filter_write(buf, sizeof buf)); /* UI stopped answering */
    g_visible_us = tick;
    assert(osd_filter_write(buf, sizeof buf) && buf[4] == ' ' && buf[7] == ' ');
    uint8_t hb[] = {3,0,0,0,OSD_HEADING_ARROW_MIN,'3','5','9',
                    OSD_HEADING_BAR_MIN,OSD_HEADING_BAR_MIN + 1};
    g_presented = HUD_HDG;
    g_visible_us = g_last_present_us = tick;
    assert(osd_filter_write(hb, sizeof hb));
    for (int i = 4; i < (int)sizeof hb; i++) assert(hb[i] == ' ');
    uint8_t tm[] = {3,0,0,0, OSD_SPEED_LABEL,'4','2',OSD_UNIT_KPH,
                    OSD_ALTITUDE_LABEL,'1','2',OSD_UNIT_M,
                    OSD_HEADING_ARROW_MIN,'3','5','9'};
    g_presented = 0; g_visible_us = g_last_present_us = 0;
    assert(osd_filter_write(tm, sizeof tm));
    for (int i = 4; i < (int)sizeof tm; i++) assert(tm[i] == ' ');
    uint8_t tm2[] = {3,0,0,0, OSD_SPEED_LABEL,'4','2',OSD_UNIT_KPH,
                     OSD_ALTITUDE_LABEL,'1','2',OSD_UNIT_M,
                     OSD_HEADING_ARROW_MIN,'3','5','9'};
    g_heading_tape = 0;
    assert(osd_filter_write(tm2, sizeof tm2));
    for (int i = 4; i < 12; i++) assert(tm2[i] == ' ');
    assert(tm2[12] == OSD_HEADING_ARROW_MIN && tm2[13] == '3' && tm2[14] == '5' && tm2[15] == '9');
    g_heading_tape = 1;
    uint8_t tm3[] = {3,0,0,0, OSD_SPEED_LABEL,'4','2',OSD_UNIT_KPH};
    g_enabled = 0;
    assert(!osd_filter_write(tm3, sizeof tm3));
    assert(tm3[4] == OSD_SPEED_LABEL && tm3[5] == '4');
    g_enabled = 1;
    g_presented = 0; g_visible_us = g_last_present_us = tick;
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
    g_visible_us = g_last_present_us = tick;
    e->data[0] = OSD_CMD_WRITE;
    e->len = OSD_FWD_MAX;
    e->data[4] = OSD_SPEED_LABEL;
    e->data[5] = '7';
    assert(!osd_filter_event(e, storage, size - 1));
    assert(storage[0] == 0xa5);
    duss_ev *filtered = osd_filter_event(e, storage, size);
    assert(filtered && filtered->data[4] == ' ' && filtered->data[5] == ' ');
    assert(e->data[4] == OSD_SPEED_LABEL && e->data[5] == '7' && storage[size] == 0xa5);
    e->len++;
    assert(!osd_filter_event(e, storage, sizeof storage));
    free(e);
    g_presented = 0;
}

static void test_hud_fields(void) {
    assert(hud_fields(1, HUD_SPEED | HUD_ALT | HUD_HDG, 1, 1, 0) ==
           (HUD_ATT | HUD_SPEED | HUD_ALT | HUD_HDG | HUD_THR));
    assert(hud_fields(0, HUD_SPEED | HUD_HDG, 0, 0, 0) == (HUD_SPEED | HUD_HDG));
    assert(hud_fields(1, 0, 1, 0, 0) == HUD_ATT);
    assert(hud_fields(0, HUD_ALT, 1, 0, HUD_SPEED | HUD_HDG | HUD_THR) ==
           (HUD_ALT | HUD_THR));
    assert(hud_fields(0, 0, 0, 0, HUD_THR) == 0);
}

static void test_osd_partial(void) {
    g_enabled = 1;
    g_speed_tape = g_altitude_tape = g_heading_tape = 1;
    g_presented = 0;
    g_visible_us = g_last_present_us = 0;
    send_row(18, 0, "\160 42\236");
    uint8_t sp[] = {3,18,2,0,'5','0',OSD_UNIT_MPH};
    assert(osd_filter_write(sp, sizeof sp));
    for (int i = 4; i < (int)sizeof sp; i++) assert(sp[i] == ' ');

    send_row(19, 0, "\177-1.5\014");
    uint8_t alt[] = {3,19,1,0,'2','0','.','5'};
    assert(osd_filter_write(alt, sizeof alt));
    for (int i = 4; i < (int)sizeof alt; i++) assert(alt[i] == ' ');

    send_row(20, 0, "\140359");
    uint8_t hdg[] = {3,20,1,0,'0','8','5'};
    assert(osd_filter_write(hdg, sizeof hdg));
    for (int i = 4; i < (int)sizeof hdg; i++) assert(hdg[i] == ' ');

    send_row(21, 0, "\030\031\032\033");
    uint8_t bar[] = {3,21,1,0,OSD_HEADING_BAR_MIN,OSD_HEADING_BAR_MIN + 1};
    assert(osd_filter_write(bar, sizeof bar));
    for (int i = 4; i < (int)sizeof bar; i++) assert(bar[i] == ' ');

    /* A freshly disabled tape must not stay masked from the last presented frame. */
    g_presented = HUD_SPEED | HUD_ATT;
    g_visible_us = g_last_present_us = tick;
    g_speed_tape = 0;
    uint8_t off[] = {3,18,2,0,'5','0',OSD_UNIT_MPH};
    assert(!osd_filter_write(off, sizeof off));
    assert(off[4] == '5' && off[5] == '0' && off[6] == OSD_UNIT_MPH);
    g_speed_tape = 1;
    g_presented = 0;
    g_visible_us = g_last_present_us = 0;
}

static void test_tape_animation(void) {
    const uint64_t armed = 10000000u;
    assert(arm_transition_start(-1, 1, 0.f) == 1.f);
    assert(arm_transition_start(0, 1, 0.f) == 0.f);
    assert(arm_transition_start(0, 1, 0.4f) == 0.4f);
    assert(arm_transition_start(1, 0, 1.f) == 1.f);
    assert(arm_transition_start(-1, 0, 0.f) == 0.f);
    tape_anim a = tape_anim_for(1, 1, armed, 1.f, armed);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    a = tape_anim_for(0, 0, armed, 1.f, armed + 2000000u);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    a = tape_anim_for(1, -1, 0, 0.f, armed);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    a = tape_anim_for(1, 0, armed, 0.f, armed + 2000000u);
    assert(a.hidden && a.fade == 0.f);
    /* Arming: hidden for the 1 s delay, then slide and fade in over 0.5 s. */
    a = tape_anim_for(1, 1, armed, 0.f, armed + 999999u);
    assert(a.hidden && a.fade == 0.f);
    a = tape_anim_for(1, 1, armed, 0.f, armed + 1000000u);
    assert(a.hidden && a.fade == 0.f);
    a = tape_anim_for(1, 1, armed, 0.f, armed + 1000000u + 250000u);
    assert(!a.hidden && fabsf(a.fade - 0.5f) < 1e-6f);
    assert(fabsf(a.speed_dx + 140.f) < 1e-4f && fabsf(a.alt_dx - 140.f) < 1e-4f &&
           fabsf(a.hdg_dy + 120.f) < 1e-4f);
    tape_anim early = tape_anim_for(1, 1, armed, 0.f, armed + 1000000u + 125000u);
    assert(!early.hidden && early.fade > 0.f && early.fade < a.fade);
    assert(early.speed_dx < a.speed_dx && early.alt_dx > a.alt_dx && early.hdg_dy < a.hdg_dy);
    a = tape_anim_for(1, 1, armed, 0.f, armed + 1500000u);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    a = tape_anim_for(1, 1, armed, 0.f, armed + 2000000u);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    /* Disarming: the same half-second motion runs in reverse, then stays hidden. */
    a = tape_anim_for(1, 0, armed, 1.f, armed);
    assert(!a.hidden && a.fade == 1.f && a.speed_dx == 0.f && a.alt_dx == 0.f && a.hdg_dy == 0.f);
    a = tape_anim_for(1, 0, armed, 1.f, armed + 250000u);
    assert(!a.hidden && fabsf(a.fade - 0.5f) < 1e-6f);
    assert(fabsf(a.speed_dx + 140.f) < 1e-4f && fabsf(a.alt_dx - 140.f) < 1e-4f &&
           fabsf(a.hdg_dy + 120.f) < 1e-4f);
    tape_anim out_early = tape_anim_for(1, 0, armed, 1.f, armed + 125000u);
    tape_anim out_late = tape_anim_for(1, 0, armed, 1.f, armed + 375000u);
    assert(!out_early.hidden && out_early.fade > 0.5f && out_late.fade > 0.f && out_late.fade < 0.5f);
    assert(out_early.speed_dx > -140.f && out_early.speed_dx < 0.f &&
           out_late.speed_dx < -140.f && out_late.speed_dx > -280.f);
    assert(out_early.alt_dx > 0.f && out_early.alt_dx < 140.f &&
           out_late.alt_dx > 140.f && out_late.alt_dx < 280.f);
    assert(out_early.hdg_dy < 0.f && out_early.hdg_dy > -120.f &&
           out_late.hdg_dy < -120.f && out_late.hdg_dy > -240.f);
    a = tape_anim_for(1, 0, armed, 1.f, armed + 500000u);
    assert(a.hidden && a.fade == 0.f);
    a = tape_anim_for(1, 0, armed, 1.f, armed + 2000000u);
    assert(a.hidden && a.fade == 0.f);
    /* Interrupted motion resumes from the current visibility. */
    a = tape_anim_for(1, 0, armed, 0.5f, armed + 250000u);
    assert(!a.hidden && fabsf(a.fade - 0.25f) < 1e-6f);
    assert(fabsf(a.speed_dx + 210.f) < 1e-4f && fabsf(a.alt_dx - 210.f) < 1e-4f &&
           fabsf(a.hdg_dy + 180.f) < 1e-4f);
    a = tape_anim_for(1, 1, armed, 0.5f, armed + 250000u);
    assert(!a.hidden && fabsf(a.fade - 0.75f) < 1e-6f);
    assert(fabsf(a.speed_dx + 70.f) < 1e-4f && fabsf(a.alt_dx - 70.f) < 1e-4f &&
           fabsf(a.hdg_dy + 60.f) < 1e-4f);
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
        unsigned area = overlay_write(px);
        assert(area <= CARD_W * CARD_H);
        if (!n) assert(area == CARD_W * CARD_H);
        if (n % 4 == 1) assert(!area);
        assert(!memcmp(h, sdk, bytes));
    }
    g_ov.map = NULL;
    free(h); free(sdk); free(px);
}

static void clear_tint_generations(void) {
    for (int c = 0; c < TINT_COUNT; c++) {
        tinted_atlas *gen = g_tat_cache[c];
        if (!gen) continue;
        for (int i = 0; i < TINT_ATLASES; i++) free(gen[i].stream);
        free(gen);
        g_tat_cache[c] = NULL;
    }
    g_tat = NULL;
    g_tat_color = -1;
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
        clear_tint_generations();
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
        assert(g_tat && (ok ? g_tat[0].stream != NULL : g_tat[0].stream == NULL));
        free(offset_stream);
    }
    /* Same colour reuses the generation; a new colour gets one cached generation and
     * switching back reuses the first one (bounded memory, stable old resource pointers). */
    frame.pixel1 = 0;
    bmp.pixel1 = stream;
    mock_stream_addr = stream;
    mock_stream_len = slen;
    tinted_atlas *green_generation = g_tat_cache[TINT_GREEN];
    const void *green_variant = &g_tat_cache[TINT_GREEN][0].variant;
    assert(tint_build_atlas(0, TINT_GREEN));
    assert(g_tat == green_generation && &g_tat[0].variant == green_variant);
    assert(tint_build_atlas(0, TINT_ORANGE));
    tinted_atlas *orange_generation = g_tat_cache[TINT_ORANGE];
    assert(orange_generation && orange_generation != green_generation);
    assert(&g_tat[0].variant != green_variant);
    assert(g_tat[0].stream && g_tat[0].color == TINT_ORANGE);
    for (int k = 0; k < 10; k++) {
        assert(tint_build_atlas(0, TINT_GREEN));
        assert(g_tat == green_generation);
        assert(tint_build_atlas(0, TINT_ORANGE));
        assert(g_tat == orange_generation);
    }
    clear_tint_generations();
    free(back);
    free(stream);
}

int main(void) {
    test_codec();
    test_tint();
    test_overlay_lifecycle();
    test_hud_fields();
    test_tape_animation();
    test_osd();
    test_osd_bounds();
    test_osd_partial();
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
    return 0;
}
