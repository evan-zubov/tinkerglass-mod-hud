// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../tint_ew.h"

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
