// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hud_surface.h"

#define CARD_W 32
#define CARD_H 4
#define CARD_X 0
#define CARD_Y 0
#define STALE_US 700000
#define TG_LOG(...) ((void)0)
static uint64_t g_panel_us, g_visible_us, g_last_present_us, tick;
static int g_stop, g_presented;
static uint32_t g_frame[CARD_W * CARD_H];
static uint64_t g_frame_prev_bits[CARD_H];
static uint64_t now_us(void) { return tick; }
static int blocked, gates, spawn_error, joins;
static int overlay_begin(void) { if (blocked) return -1; ++gates; return 0; }
static void overlay_end(void) { assert(gates == 1); --gates; }
static void overlay_write(uint32_t *p) { assert(gates && p == g_frame && !*p); }
static void sleep_ms(int ms) { tick += ms * 1000; }
#define pthread_create(...) spawn_error
#define pthread_join(...) (++joins)
#define hud_priority_mode() 1
#define hud_thread_priority(...) ((void)0)
#define att_at_shared(...) 1
#define hud_render_current(...) 7
#define RTLD_NEXT 1
#define RTLD_DEFAULT 0
static void *mock_lookup(int scope, const char *name);
#define dlsym mock_lookup
static int g_arhome_owned, g_arhome_stopped_by_us, restore_calls, restore_result;
static int mock_property_set(const char *key, const char *value) {
    assert(!strcmp(key, "dji.arhome_service") && !strcmp(value, "1"));
    ++restore_calls;
    return restore_result;
}
#define __system_property_set mock_property_set
#include "surface.inc"
#undef __system_property_set
#undef dlsym

static int attach, detach, missing, result, calls, count, add_ion;
static hud_hal_dev_t *original;
static int mock_init(hud_hal_dev_t *table) {
    ++calls;
    if (!original) { assert(!table); return result; }
    for (int i = 0; i < count; ++i)
        assert(!memcmp(table + i, original + i, sizeof *table));
    if (add_ion) {
        assert(table != original);
        assert(!strcmp(table[count].name, "/dev/ion0"));
        assert(table[count].attach == &attach && table[count].detach == &detach);
    }
    assert(!table[count + add_ion].name);
    return result;
}

static void *mock_lookup(int scope, const char *name) {
    if (!strcmp(name, "duss_hal_initialize")) return mock_init;
    if (!strcmp(name, "duss_hal_attach_ion_mem")) return missing == 1 ? NULL : &attach;
    assert(!strcmp(name, "duss_hal_detach_ion_mem"));
    return missing == 2 ? NULL : &detach;
}

static void test_hal(void) {
    const int sizes[] = {0, 1, 30, 31, 32, 48};
    for (int error = 1; error >= 0; --error) {
        result = error ? -17 : 0;
        original = NULL;
        assert(duss_hal_initialize(NULL) == result);
        for (size_t s = 0; s < sizeof sizes / sizeof *sizes; ++s)
        for (missing = 0; missing <= 2; ++missing)
        for (int existing = 0; existing <= 1; ++existing) {
            count = sizes[s];
            if (!count && existing) continue;
            hud_hal_dev_t storage[51], before[51];
            memset(storage, 0xa5, sizeof storage);
            original = storage + 1;
            for (int i = 0; i < count; ++i)
                original[i] = (hud_hal_dev_t){.name = "/dev/dji_display"};
            if (existing) original[count - 1].name = "/dev/ion0";
            original[count] = (hud_hal_dev_t){0};
            memcpy(before, storage, sizeof storage);
            add_ion = direct_requested() && !missing && !existing && count <= 30;
            calls = 0;
            g_hal_init_augmented = 0;
            assert(duss_hal_initialize(original) == result);
            assert(calls == 1 && !memcmp(before, storage, sizeof storage));
            assert(g_hal_init_augmented == (add_ion && !error));
        }
    }
}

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


static int fail_submit;
static int mock_blend(void *dev, int8_t plane, void *blend) {
    assert(plane == DIRECT_PLANE);
    return 0;
}
static int mock_push(void *dev, int8_t plane, void *desc) {
    assert(plane == DIRECT_PLANE && desc && g_dir.blend.enable);
    return fail_submit;
}
static void test_present(const hud_surface_frame *f) {
    assert(local_present(&local_surface, f) == -EINVAL);
    g_dir.acquired = 1;
    g_dir.push_frame = mock_push;
    g_dir.blending_set = mock_blend;
    fail_submit = 1;
    assert(local_present(&local_surface, f) == -EIO && !g_dir.busy[0]);
    fail_submit = 0;
    for (int i = 0; i < DIRECT_BUFS; ++i) assert(!local_present(&local_surface, f));
    assert(local_present(&local_surface, f) == -EAGAIN);
    direct_pop(NULL, DIRECT_PLANE, g_dir.desc[0], NULL);
    assert(!g_dir.busy[0] && g_dir.busy[1] && g_dir.busy[2]);
    assert(!local_present(&local_surface, f));
    assert(!local_present(&local_surface, NULL) && !g_dir.blend.enable);
    g_dir.acquired = 0;
}

static hud_surface lease;
static unsigned waits, submissions, releases, acquisitions, hides;
static int reject, fail_sync, fail_push;
static hud_surface *acquire(hud_surface_rect r) {
    assert(gates && r.width == CARD_W && r.height == CARD_H);
    acquisitions++;
    return reject ? NULL : &lease;
}
static void release(hud_surface *s) { assert(s == &lease && gates); ++releases; }
static int wait_sync(hud_surface *s, hud_vsync *v) {
    assert(s == &lease && waits < 100);
    ++waits;
    tick += g_panel_us;
    g_visible_us = tick;
    *v = (hud_vsync){waits, 1};
    if (!fail_sync && !fail_push && waits == 10) g_stop = 1;
    return fail_sync ? -EIO : 0;
}
static int present(hud_surface *s, const hud_surface_frame *f) {
    assert(s == &lease);
    if (!f) { ++hides; return 0; }
    assert(f->pixels == g_frame && f->rows == g_frame_prev_bits);
    if (g_panel_us == 10000) assert(!(waits % 2) && f->timestamp_us < tick);
    ++submissions;
    return fail_push ? -EIO : 0;
}
static const hud_surface_api api = {acquire, present, wait_sync, release};

static void render_test(int period, int expected) {
    surface_session session = {0};
    g_visible_us = tick = 1000000;
    g_panel_us = period;
    waits = submissions = hides = g_stop = 0;
    unsigned before = releases;
    assert(!surface_open(&session, &api));
    session.sample_us = tick;
    assert(surface_visible(&session, tick));
    assert(!surface_visible(&session, tick + 150001));
    surface_render(&session);
    assert(session.failed && !g_presented && submissions == expected);
    assert(hides == !!expected);
    surface_close(&session);
    surface_close(&session);
    assert(!gates && releases == before + 1);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    fail = atoi(argv[1]);
    static int ion;
    g_hal_ion_dev = &ion;
    g_dir.mem_alloc = allocate;
    g_dir.mem_map = map;
    assert(direct_alloc() == (fail ? -1 : 0));
    assert(direct_alloc() == (fail ? -1 : 0));
    assert(step == (fail ? fail : 6));
    if (fail) return 0;
    assert(!choose_direct(1, NULL, NULL) && !choose_direct(1, "Platform", "1"));
    assert(!choose_direct(1, "Direct", "0") && !choose_direct(1, "Direct", "true"));
    assert(!choose_direct(1, "direct", "1") && choose_direct(1, "Direct", "1"));
    assert(!choose_direct(0, "Direct", "1"));
    hud_fini();
    assert(!restore_calls);
    g_arhome_owned = g_arhome_stopped_by_us = 1;
    hud_fini();
    hud_fini();
    assert(restore_calls == 1);
    g_arhome_stopped_by_us = 1;
    restore_result = -1;
    hud_fini();
    assert(restore_calls == 2);
    test_hal();
    g_direct_requested = 1;
    test_hal();

    uint32_t *dst = (uint32_t *)g_dir.va[0];
    hud_surface_frame frame = {g_frame, g_frame_prev_bits, 1};
    g_frame[1] = 123;
    g_frame_prev_bits[0] = 1;
    direct_copy_frame(0, &frame);
    assert(dst[1] == 123);
    g_frame[1] = 0;
    g_frame_prev_bits[0] = 0;
    direct_copy_frame(0, &frame);
    assert(!dst[1]);

    test_present(&frame);
    unsigned seq;
    assert(hud_irq_parse("VOP 0: 42", &seq) && seq == 42);
    surface_clock c = {0};
    assert(surface_due(&c, (hud_vsync){2,1}, 10000, 20000));
    assert(!surface_due(&c, (hud_vsync){2,1}, 10000, 21000));
    assert(!surface_due(&c, (hud_vsync){3,1}, 10000, 30000));
    assert(surface_due(&c, (hud_vsync){6,1}, 10000, 60000));
    assert(!surface_due(&c, (hud_vsync){0}, 10000, 70000));
    assert(surface_due(&c, (hud_vsync){0}, 10000, 80000));
    assert(surface_due(&c, (hud_vsync){0}, 16667, 90000) && !c.fallback);

    surface_session session = {0};
    blocked = 1;
    assert(surface_open(&session, &api) && !acquisitions && !gates);
    blocked = 0;
    reject = 1;
    assert(surface_open(&session, &api) && !releases && !gates);
    reject = 0;
    spawn_error = 1;
    assert(surface_open(&session, &api) && releases == 1 && !gates);
    spawn_error = 0;
    render_test(10000, 3);
    render_test(16667, 9);
    fail_sync = 1;
    render_test(10000, 0);
    fail_sync = 0;
    fail_push = 1;
    render_test(16667, 8);
    assert(joins == 4);
    return 0;
}
