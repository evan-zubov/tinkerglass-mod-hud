// SPDX-License-Identifier: AGPL-3.0-or-later
/* Exercise the production panel loop with a deterministic display and clock. */
static uint64_t g_panel_us;
static int g_feed_ok, g_render_count;
static unsigned irq, step_index, sent[32], nsent;
static int readable;
static const unsigned sequence[] = { 1, 2, 3, 4, 7, 8, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
static int fake_read(char *buf, size_t size) {
    if (!readable) return -1;
    return snprintf(buf, size, "  VSYNC CFG BLANK ERROR\nVOP 0:  %u  99 0 0\nVOP 1:  11", irq);
}
static int fake_render(void) { tick += 5000; return 1; }
#define open(...) 7
#define close(fd) ((void)0)
#define pread(fd, buf, size, offset) fake_read(buf, size)
#define usleep(...) ((void)0)
static int test_mode, changes;
#define hud_priority_mode() test_mode
#define hud_thread_priority(role,panel,mode) do { assert((panel) && (mode) == (changes % 2)); ++changes; } while (0)
#define direct_set_enabled(...) ((void)0)
#define att_at_shared(...) 1
#define hud_render_current(...) fake_render()
#define direct_copy_frame(slot) ((void)0)
#include "panel.inc"
#undef open
#undef close
#undef pread
#undef usleep
#undef hud_thread_priority
#undef hud_priority_mode
#undef direct_set_enabled
#undef att_at_shared
#undef hud_render_current
#undef direct_copy_frame

static int fake_wait(void *ctx) {
    if (step_index == sizeof sequence / sizeof *sequence) {
        g_direct_stop = 1;
        return 0;
    }
    irq = sequence[step_index++];
    test_mode = irq >= 4 && irq < 11;
    tick = 1000000 + irq * 10000;
    g_panel_us = irq == 11 || irq == 12 ? 16667 : 10000;
    memset(g_dir.busy, 0, sizeof g_dir.busy);
    return 0;
}
static int fake_push(void *ctx, int8_t plane, void *frame) {
    assert(nsent < 32);
    sent[nsent++] = irq;
    return 0;
}
static void test_panel(void) {
    unsigned seq;
    assert(!hud_irq_parse("VOP 1: 12", &seq));
    assert(!hud_irq_parse("VOP 0: missing", &seq));
    assert(hud_even_sync(0) && !hud_even_sync(UINT32_MAX));
    g_dir.wait_sync = fake_wait;
    g_dir.push_frame = fake_push;
    g_hud_visible = g_feed_ok = readable = 1;
    panel_thread(NULL);
    assert(changes == 3);
    changes = 0;
    const unsigned expected[] = { 4, 8, 10, 11, 12, 16 };
    assert(nsent == sizeof expected / sizeof *expected);
    assert(!memcmp(sent, expected, sizeof expected));
    assert(g_times.phased == 4 && g_times.gaps[1] == 1 && g_times.gaps[3] == 1);
    assert(g_times.age_us == 100000 && g_times.max_age_us == 40000);
    assert(!g_times.late && !g_output_failed);
    step_index = nsent = g_direct_stop = readable = 0;
    memset(&g_times, 0, sizeof g_times);
    panel_thread(NULL);
    assert(nsent && !g_times.phased && !g_output_failed);
}
