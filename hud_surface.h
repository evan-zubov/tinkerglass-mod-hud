// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>

/* Private prototype. Do not extend or cast the SDK's tg_display table.
 * One owner per lease. Calls are serialized, including release after the
 * render thread has stopped. The provider owns all scanout buffers. */
typedef struct hud_surface hud_surface;
typedef struct { int x, y, width, height; } hud_surface_rect;
typedef struct {
    const uint32_t *pixels; /* tightly packed straight-alpha ARGB8888 */
    const uint64_t *rows;   /* occupied 16-pixel blocks, one mask per row */
    uint64_t timestamp_us;
} hud_surface_frame;
typedef struct {
    unsigned sequence;
    int has_sequence;
} hud_vsync;
typedef struct {
    /* NULL on contention or failure. No caller cleanup on failure. */
    hud_surface *(*surface_acquire)(hud_surface_rect rect);
    /* Input is borrowed until return. NULL hides. 0 submitted, -EAGAIN
     * for backpressure, other negative values for provider errors. */
    int (*surface_present)(hud_surface *, const hud_surface_frame *);
    /* 0 on sync. A hardware counter is optional. */
    int (*surface_wait_vsync)(hud_surface *, hud_vsync *);
    void (*surface_release)(hud_surface *);
} hud_surface_api;
