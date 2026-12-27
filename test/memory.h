// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../tint_ew.h"

#define RTLD_NEXT 1
#define RTLD_DEFAULT 0
static void *mock_lookup(int scope, const char *name);
#define dlsym mock_lookup
#include "hal.inc"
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
            add_ion = !missing && !existing && count <= 30;
            calls = 0;
            g_hal_init_augmented = 0;
            assert(duss_hal_initialize(original) == result);
            assert(calls == 1 && !memcmp(before, storage, sizeof storage));
            assert(g_hal_init_augmented == (add_ion && !error));
        }
    }
}

static void test_codec(void) {
    static unsigned char src[65536], dst[sizeof src + 2];
    unsigned state = 42;
    for (int random = 0; random <= 1; ++random) {
        for (size_t i = 0; i < sizeof src; ++i) {
            state = state * 1664525u + 1013904223u;
            src[i] = random ? state >> 24 : 42;
        }
        size_t len;
        unsigned char *packed = tint_ew_pack(src, sizeof src, &len);
        assert(packed && len >= 4);
        memset(dst, 0xa5, sizeof dst);
        assert(!tint_ew_unpack(packed, len, dst + 1, sizeof src));
        assert(!memcmp(src, dst + 1, sizeof src));
        assert(tint_ew_unpack(packed, len / 2, dst + 1, sizeof src) == -1);
        assert(tint_ew_unpack(packed, len, dst + 1, sizeof src + 1) == -1);
        assert(dst[0] == 0xa5 && dst[sizeof dst - 1] == 0xa5);
        free(packed);
    }
}
