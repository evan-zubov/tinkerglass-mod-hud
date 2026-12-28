// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "hud_surface.h"
#include <sys/system_properties.h>

/* Local Goggles 3 provider. It is intentionally limited to one HUD-sized
 * surface. All DJI HAL, ION, service ownership and IRQ details stay here. */
typedef struct { const char *name; void *attach, *detach, *rsv; } hud_hal_dev_t;
static void *g_hal_display_dev, *g_hal_ion_dev;
static volatile int g_hal_init_augmented;

/* dji_glasses initialises the HAL with a device table that has the display but not the ion
 * allocator; add the ion entry to a copy of its table before the real initialise runs, so we
 * can allocate GFX1 frames later without re-initialising the HAL (which would reset the
 * display device table and reconfigure the panel). */
__attribute__((visibility("default")))
int duss_hal_initialize(hud_hal_dev_t *devs) {
    static int (*real)(hud_hal_dev_t *);
    if (!real) real = (int (*)(hud_hal_dev_t *))dlsym(RTLD_NEXT, "duss_hal_initialize");
    if (!real) return -1;
    __atomic_store_n(&g_hal_init_augmented, 0, __ATOMIC_RELAXED);
    if (!devs || !direct_requested()) return real(devs);

    /* Reserve both the ION slot and a terminator. Forward larger tables in
     * full. The caller only owns its original slots, even on HAL failure. */
    hud_hal_dev_t copy[32];
    size_t n = 0;
    for (; devs[n].name; ++n) {
        if (n == sizeof copy / sizeof copy[0] - 2 || strstr(devs[n].name, "ion"))
            return real(devs);
    }
    void *ai = dlsym(RTLD_NEXT, "duss_hal_attach_ion_mem");
    void *di = dlsym(RTLD_NEXT, "duss_hal_detach_ion_mem");
    if (!ai) ai = dlsym(RTLD_DEFAULT, "duss_hal_attach_ion_mem");
    if (!di) di = dlsym(RTLD_DEFAULT, "duss_hal_detach_ion_mem");
    if (!ai || !di) return real(devs);

    memcpy(copy, devs, n * sizeof copy[0]);
    copy[n] = (hud_hal_dev_t){ "/dev/ion0", ai, di, NULL };
    copy[n + 1] = (hud_hal_dev_t){0};
    int r = real(copy);
    if (r == 0) __atomic_store_n(&g_hal_init_augmented, 1, __ATOMIC_RELAXED);
    return r;
}

__attribute__((visibility("default")))
int duss_hal_device_open(const char *name, void *cfg, void **out) {
    static int (*real)(const char *, void *, void **);
    if (!real) real = (int (*)(const char *, void *, void **))dlsym(RTLD_NEXT, "duss_hal_device_open");
    int r = real ? real(name, cfg, out) : -1;
    if (direct_requested() && r == 0 && out && *out && name) {
        if (!strcmp(name, "/dev/dji_display")) __atomic_store_n(&g_hal_display_dev, *out, __ATOMIC_RELEASE);
        else if (strstr(name, "ion")) __atomic_store_n(&g_hal_ion_dev, *out, __ATOMIC_RELEASE);
    }
    return r;
}

typedef struct __attribute__((packed)) {
    uint8_t enable, glb_alpha_en, pre_blend, pad0;
    uint32_t glb_alpha_val;
    uint8_t alg, order, pad1[2];
    uint32_t pos;
    int32_t hoffset, voffset;
} hud_blend_t;

#define DIRECT_PLANE 6
#define DIRECT_BUFS 3
#define DIRECT_FRM_SIZE 0x330
#define DIRECT_FRM_MEM 0x20
#define DIRECT_FRM_PTS 0x30
#define DIRECT_FRM_FMT 0x28
#define DIRECT_FRM_W 0x38
#define DIRECT_FRM_H 0x3c
#define DIRECT_FRM_STRIDE 0x40
#define DIRECT_FRM_LUMA_H 0x4c
#define DIRECT_FRM_VALID_A 0x50
#define DIRECT_FRM_PLANES 0xb0
#define DIRECT_PIXFMT_ARGB8 20015

typedef int (*direct_pop_fn)(void *inst, int8_t plane, void *fb, void *user);

static struct {
    void *lib;
    int (*device_open)(const char *, void *, void **);
    int (*device_start)(void *, void *);
    int (*mem_alloc)(void *, void **, uint32_t, uint32_t, uint32_t, uint32_t);
    int (*mem_map)(void *, void **);
    int (*mem_sync)(void *, uint32_t);
    int (*display_open)(void *, void **, uint8_t);
    int (*aquire)(void *, uint8_t, int8_t *);
    int (*release)(void *, int8_t);
    int (*register_cb)(void *, int8_t, direct_pop_fn, void *);
    int (*push_frame)(void *, int8_t, void *);
    int (*blending_set)(void *, int8_t, void *);
    int (*wait_sync)(void *);
    void *ion, *disp;
    int acquired;
    void *desc[DIRECT_BUFS];
    uint8_t *va[DIRECT_BUFS];
    uint32_t stride, size;
    uint64_t prev_bits[DIRECT_BUFS][CARD_H];
    int busy[DIRECT_BUFS];
    uint32_t seq[DIRECT_BUFS], next_seq;
    hud_blend_t blend;
} g_dir;
static pthread_mutex_t g_dir_mu = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_arhome_owned;
static char g_arhome_marker[400];
static int prop_is(const char *name, const char *want) {
    char v[PROP_VALUE_MAX];
    return __system_property_get(name, v) > 0 && !strcmp(v, want);
}

static void arhome_marker_path(void) {
    if (g_arhome_marker[0] || !H) return;
    char run[300];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0)
        snprintf(g_arhome_marker, sizeof g_arhome_marker, "%s/gfx1.owned", run);
}

static int wait_prop(const char *name, const char *want, int tries) {
    for (int i = 0; i < tries; i++) {
        if (prop_is(name, want)) return 0;
        usleep(100000);
    }
    return prop_is(name, want) ? 0 : -1;
}

/* The marker says "this session stopped dji_arhome for GFX1 and must restore it". Write it
 * atomically before touching the service, so a crash at any point leaves that intent on disk. */
static int arhome_marker_write(void) {
    arhome_marker_path();
    if (!g_arhome_marker[0]) return -1;
    char tmp[420];
    snprintf(tmp, sizeof tmp, "%s.tmp", g_arhome_marker);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (H) TG_LOG(H, TG_WARN, "direct plane: cannot write %s: %s", tmp, strerror(errno));
        return -1;
    }
    static const char note[] = "owned\n";
    ssize_t wr = write(fd, note, sizeof note - 1);
    int ok = wr == (ssize_t)(sizeof note - 1) && fsync(fd) == 0;
    if (close(fd) != 0) ok = 0;
    if (!ok || rename(tmp, g_arhome_marker) != 0) {
        if (H) TG_LOG(H, TG_WARN, "direct plane: cannot write %s: %s", g_arhome_marker, strerror(errno));
        unlink(tmp);
        return -1;
    }
    char parent[420];
    snprintf(parent, sizeof parent, "%s", g_arhome_marker);
    char *slash = strrchr(parent, '/');
    if (slash) {
        *slash = 0;
        int dfd = open(parent, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (dfd >= 0) { fsync(dfd); close(dfd); }
    }
    return 0;
}

/* Stop dji_arhome so GFX1 is free. Mirrors PC Display's rules: leave it untouched if it was
 * already stopped; when we stop it, record the intent first so a later session can restore it. */
static volatile int g_arhome_stopped_by_us;
static int arhome_take(void) {
    arhome_marker_path();
    if (prop_is("init.svc.dji_arhome", "stopped") && prop_is("dji.arhome_service", "0")) return 0;
    if (!prop_is("dji.arhome_service", "1") || !prop_is("init.svc.dji_arhome", "running")) return -1;
    if (arhome_marker_write() != 0) return -1;
    if (__system_property_set("dji.arhome_service", "0") != 0) {
        unlink(g_arhome_marker);
        return -1;
    }
    if (wait_prop("init.svc.dji_arhome", "stopped", 50) != 0) {
        if (!__system_property_set("dji.arhome_service", "1") &&
            !wait_prop("init.svc.dji_arhome", "running", 50)) unlink(g_arhome_marker);
        return -1;
    }
    __atomic_store_n(&g_arhome_stopped_by_us, 1, __ATOMIC_RELAXED);
    return 0;
}

static void arhome_claim(void) {
    int stopped = __atomic_load_n(&g_arhome_stopped_by_us, __ATOMIC_RELAXED);
    int owned = __atomic_load_n(&g_arhome_owned, __ATOMIC_RELAXED);
    if (stopped) __atomic_store_n(&g_arhome_owned, 1, __ATOMIC_RELAXED);
    if (stopped || owned) TG_LOG(H, TG_INFO, "direct plane: dji_arhome released GFX1");
    else TG_LOG(H, TG_INFO, "direct plane: GFX1 free (dji_arhome was already stopped)");
}

/* Shared ownership check. Only the worker may poll init for confirmation. */
static int arhome_request_restore(void) {
    int owned = __atomic_exchange_n(&g_arhome_owned, 0, __ATOMIC_ACQ_REL);
    int stopped = __atomic_exchange_n(&g_arhome_stopped_by_us, 0, __ATOMIC_ACQ_REL);
    if (!owned && !stopped) return 0;
    return __system_property_set("dji.arhome_service", "1") == 0 ? 1 : -1;
}

static void arhome_give(void) {
    int requested = arhome_request_restore();
    if (!requested) return;
    int ok = requested > 0 &&
             wait_prop("init.svc.dji_arhome", "running", 50) == 0;
    if (ok) {
        if (g_arhome_marker[0]) unlink(g_arhome_marker);
        TG_LOG(H, TG_INFO, "direct plane: dji_arhome restored");
    } else {
        TG_LOG(H, TG_WARN, "direct plane: could not restore dji_arhome");
    }
}

/* Only adopt a previous session on an explicit Direct acquisition.
 * Platform never changes Android properties, even with a legacy marker. */
static void arhome_recover(void) {
    arhome_marker_path();
    if (!g_arhome_marker[0] || access(g_arhome_marker, F_OK)) return;
    if (prop_is("init.svc.dji_arhome", "stopped") && prop_is("dji.arhome_service", "0"))
        __atomic_store_n(&g_arhome_owned, 1, __ATOMIC_RELAXED);
    else if (prop_is("init.svc.dji_arhome", "running") && prop_is("dji.arhome_service", "1"))
        unlink(g_arhome_marker);
}

__attribute__((destructor)) static void hud_fini(void) {
    /* Best effort only. No sleep, polling, file I/O or logging at teardown.
     * Keep the marker until a later Direct session confirms the service state. */
    (void)arhome_request_restore();
}

static int direct_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane; (void)user;
    pthread_mutex_lock(&g_dir_mu);
    int found = -1;
    for (int i = 0; i < DIRECT_BUFS; i++) if (g_dir.desc[i] == fb && g_dir.busy[i]) { found = i; break; }
    if (found >= 0) {
        uint32_t seq = g_dir.seq[found];
        g_dir.busy[found] = 0;
        for (int i = 0; i < DIRECT_BUFS; i++)
            if (g_dir.busy[i] && (int32_t)(g_dir.seq[i] - seq) < 0) g_dir.busy[i] = 0;
    }
    pthread_mutex_unlock(&g_dir_mu);
    return 0;
}

static int direct_load(void) {
    if (g_dir.lib) return 0;
    void *lib = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) { TG_LOG(H, TG_WARN, "direct plane: dlopen libduml_hal.so: %s", dlerror()); return -1; }
#define DL(f, n) do { *(void **)&g_dir.f = dlsym(lib, n); \
        if (!g_dir.f) { TG_LOG(H, TG_WARN, "direct plane: missing %s", n); return -1; } } while (0)
    DL(device_open, "duss_hal_device_open");
    *(void **)&g_dir.device_start = dlsym(lib, "duss_hal_device_start");
    DL(mem_alloc, "duss_hal_mem_alloc");
    DL(mem_map, "duss_hal_mem_map");
    *(void **)&g_dir.mem_sync = dlsym(lib, "duss_hal_mem_sync");
    DL(display_open, "duss_hal_display_open");
    DL(aquire, "duss_hal_display_aquire_plane");
    DL(release, "duss_hal_display_release_plane");
    DL(register_cb, "duss_hal_display_register_frame_cycle_callback");
    DL(push_frame, "duss_hal_display_push_frame");
    DL(blending_set, "duss_hal_display_plane_blending_set");
    *(void **)&g_dir.wait_sync = dlsym(lib, "duss_hal_display_wait_sync_signal");
#undef DL
    memset(&g_dir.blend, 0, sizeof g_dir.blend);
    g_dir.blend.enable = 0;
    g_dir.blend.glb_alpha_en = 0;        /* per-pixel alpha (straight; VOP multiplies) */
    g_dir.blend.glb_alpha_val = 255;
    g_dir.blend.alg = 0;
    g_dir.blend.order = 1;               /* below GFX0 (order 2) */
    g_dir.blend.hoffset = CARD_X;
    g_dir.blend.voffset = CARD_Y;
    g_dir.lib = lib;
    return 0;
}

static int direct_alloc(void) {
    /* HAL memory is process-owned. Never retry a partial pool without a
     * matching unmap/free API, or expose those slots to the panel thread. */
    static int pool_state; /* 0 untried, -1 incomplete, 1 ready */
    if (pool_state) return pool_state > 0 ? 0 : -1;
    void *ion = __atomic_load_n(&g_hal_ion_dev, __ATOMIC_ACQUIRE);
    if (!ion) {
        uint32_t zero = 0;
        int r = g_dir.device_open("/dev/ion0", &zero, &ion);
        if (r != 0 || !ion) {
            TG_LOG(H, TG_WARN, "direct plane: ion device unavailable (%d, augmented=%d)", r,
                   __atomic_load_n(&g_hal_init_augmented, __ATOMIC_RELAXED));
            return -1;
        }
        if (g_dir.device_start) g_dir.device_start(ion, &zero);
        __atomic_store_n(&g_hal_ion_dev, ion, __ATOMIC_RELEASE);
    }
    g_dir.ion = ion;
    g_dir.stride = (uint32_t)((CARD_W * 4 + 255) & ~255);
    g_dir.size = g_dir.stride * (uint32_t)CARD_H;
    pool_state = -1;
    for (int i = 0; i < DIRECT_BUFS; i++) {
        void *f = calloc(1, DIRECT_FRM_SIZE);
        if (!f) return -1;
        void *mem = NULL, *va = NULL;
        if (g_dir.mem_alloc(ion, &mem, g_dir.size, 0x80, 0, 0) != 0) {
            TG_LOG(H, TG_WARN, "direct plane: frame %d allocation failed", i);
            free(f);
            return -1;
        }
        *(void **)((uint8_t *)f + DIRECT_FRM_MEM) = mem;
        if ((g_dir.mem_map && g_dir.mem_map(mem, &va) != 0) || !va) {
            TG_LOG(H, TG_WARN, "direct plane: frame %d map failed", i);
            free(f);
            return -1;
        }
        memset(va, 0, g_dir.size);          /* start fully transparent */
        memset(g_dir.prev_bits[i], 0, sizeof g_dir.prev_bits[i]);
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_FMT) = DIRECT_PIXFMT_ARGB8;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_W) = CARD_W;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_H) = CARD_H;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_STRIDE) = g_dir.stride;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_LUMA_H) = CARD_H;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_VALID_A) = g_dir.size;
        *(uint32_t *)((uint8_t *)f + DIRECT_FRM_PLANES) = 1;
        g_dir.desc[i] = f;
        g_dir.va[i] = va;
    }
    pool_state = 1;
    return 0;
}

/* dji_arhome's live restart (after restoring it on disable) leaves GFX0 at order 1 instead of
 * the stock order 2. Read the current order so our GFX1 card stays below the stock UI:
 * order 1 below GFX0 order 2 normally, order 0 below GFX0 order 1 in that case. */
static int current_gfx0_order(void) {
    FILE *f = fopen("/proc/display/status", "r");
    if (!f) return -1;
    char line[256];
    int order = -1;
    while (fgets(line, sizeof line, f)) {
        if (!strstr(line, "plane 5") || !strstr(line, "gfx0")) continue;
        char *p = strstr(line, "order");
        if (p && sscanf(p, "order %d", &order) != 1) order = -1;
        break;
    }
    fclose(f);
    return order;
}

static int direct_acquire(void) {
    int8_t pl = DIRECT_PLANE;
    int r = g_dir.aquire(g_dir.disp, DIRECT_PLANE, &pl);
    if (r || pl != DIRECT_PLANE) {
        TG_LOG(H, TG_WARN, "direct plane: acquire GFX1 failed (%d, plane %d)", r, (int)pl);
        if (r == 0) g_dir.release(g_dir.disp, pl);
        return -1;
    }
    g_dir.acquired = 1;
    int gfx0_order = current_gfx0_order();
    g_dir.blend.order = gfx0_order == 1 ? 0 : 1;
    g_dir.blend.enable = 0;
    r = g_dir.blending_set(g_dir.disp, DIRECT_PLANE, &g_dir.blend);
    TG_LOG(H, TG_INFO, "direct plane: GFX1 order %d (GFX0 order %d)", (int)g_dir.blend.order, gfx0_order);
    if (r) {
        TG_LOG(H, TG_WARN, "direct plane: blending_set failed (%d)", r);
        if (!g_dir.release(g_dir.disp, DIRECT_PLANE)) g_dir.acquired = 0;
        return -1;
    }
    r = g_dir.register_cb(g_dir.disp, DIRECT_PLANE, direct_pop, NULL);
    if (r) {
        TG_LOG(H, TG_WARN, "direct plane: frame-cycle callback failed (%d)", r);
        if (!g_dir.release(g_dir.disp, DIRECT_PLANE)) g_dir.acquired = 0;
        return -1;
    }
    pthread_mutex_lock(&g_dir_mu);
    for (int i = 0; i < DIRECT_BUFS; i++) { g_dir.busy[i] = 0; g_dir.seq[i] = 0; }
    g_dir.next_seq = 1;
    pthread_mutex_unlock(&g_dir_mu);
    return 0;
}

static void direct_release(void) {
    if (!g_dir.acquired) return;
    for (int i = 0; i < 50; i++) {
        pthread_mutex_lock(&g_dir_mu);
        int busy = 0;
        for (int k = 0; k < DIRECT_BUFS; k++) busy += g_dir.busy[k];
        pthread_mutex_unlock(&g_dir_mu);
        if (!busy) break;
        usleep(1000);
    }
    if (g_dir.release(g_dir.disp, DIRECT_PLANE)) {
        TG_LOG(H, TG_WARN, "GFX1 release failed, blocking reacquisition until reboot");
        return;
    }
    g_dir.acquired = 0;
}

static int direct_set_enabled(int on) {
    if (g_dir.blend.enable == on) return 0;
    hud_blend_t next = g_dir.blend;
    next.enable = on;
    if (g_dir.blending_set(g_dir.disp, DIRECT_PLANE, &next)) return -EIO;
    g_dir.blend = next;
    return 0;
}

static void direct_copy_frame(int slot, const hud_surface_frame *frame) {
    const uint8_t *src = (const uint8_t *)frame->pixels;
    uint8_t *dst = g_dir.va[slot];
    for (int y = 0; y < CARD_H; y++) {
        uint64_t nb = frame->rows[y];
        uint64_t bits = nb | g_dir.prev_bits[slot][y];
        while (bits) {
            int b = __builtin_ctzll(bits);
            uint64_t run = bits >> b;
            int len = (run == ~0ULL) ? 64 : __builtin_ctzll(~run);
            uint64_t mask = (len == 64) ? ~0ULL : ((1ULL << len) - 1ULL);
            int x0 = b * 16, x1 = (b + len) * 16;
            if (x1 > CARD_W) x1 = CARD_W;
            if (x1 > x0) {
                memcpy(dst + (size_t)y * g_dir.stride + (size_t)x0 * 4u,
                       src + (size_t)y * CARD_W * 4u + (size_t)x0 * 4u,
                       (size_t)(x1 - x0) * 4u);
            }
            bits &= ~(mask << b);
        }
        g_dir.prev_bits[slot][y] = nb;
    }
}
/* VOP 0's first IRQ column is the hardware VSYNC counter. A missed wake
 * never changes which parity we select. */
static int hud_irq_parse(const char *text, unsigned *seq) {
    const char *row = strstr(text, "VOP 0:");
    return row && sscanf(row, "VOP 0: %u", seq) == 1;
}

static int hud_irq_read(int fd, unsigned *seq) {
    char text[256];
    ssize_t n = pread(fd, text, sizeof text - 1, 0);
    if (n <= 0) return 0;
    text[n] = 0;
    return hud_irq_parse(text, seq);
}

struct hud_surface { int irq; };
static hud_surface local_surface = { .irq = -1 };

static hud_surface *local_acquire(hud_surface_rect r) {
    if (!direct_requested() || g_dir.acquired || r.x != CARD_X || r.y != CARD_Y ||
        r.width != CARD_W || r.height != CARD_H) return NULL;
    void *dev = __atomic_load_n(&g_hal_display_dev, __ATOMIC_ACQUIRE);
    if (!dev || direct_load() || !g_dir.wait_sync) return NULL;
    if (!g_dir.disp) {
        void *disp = NULL;
        if (g_dir.display_open(dev, &disp, 0) || !disp) return NULL;
        g_dir.disp = disp;
    }
    /* Allocate before interrupting the stock service. */
    if (direct_alloc()) return NULL;
    arhome_recover();
    if (arhome_take()) return NULL;
    if (direct_acquire()) {
        arhome_give();
        return NULL;
    }
    arhome_claim();
    local_surface.irq = open("/proc/display/irq", O_RDONLY | O_CLOEXEC);
    return &local_surface;
}

static int local_wait(hud_surface *s, hud_vsync *tick) {
    if (s != &local_surface || !g_dir.acquired || !tick) return -EINVAL;
    if (g_dir.wait_sync(g_dir.disp)) return -EIO;
    tick->sequence = 0;
    tick->has_sequence = s->irq >= 0 && hud_irq_read(s->irq, &tick->sequence);
    return 0;
}

static int local_present(hud_surface *s, const hud_surface_frame *frame) {
    if (s != &local_surface || !g_dir.acquired) return -EINVAL;
    if (!frame) return direct_set_enabled(0);
    if (!frame->pixels || !frame->rows) return -EINVAL;
    int slot = -1;
    pthread_mutex_lock(&g_dir_mu);
    for (int i = 0; i < DIRECT_BUFS; i++) {
        if (!g_dir.busy[i]) { slot = i; break; }
    }
    pthread_mutex_unlock(&g_dir_mu);
    if (slot < 0) return -EAGAIN;
    direct_copy_frame(slot, frame);
    uint8_t *desc = g_dir.desc[slot];
    *(uint64_t *)(desc + DIRECT_FRM_PTS) = frame->timestamp_us;
    if (g_dir.mem_sync && g_dir.mem_sync(*(void **)(desc + DIRECT_FRM_MEM), 1)) return -EIO;
    if (direct_set_enabled(1)) return -EIO;
    pthread_mutex_lock(&g_dir_mu);
    g_dir.busy[slot] = 1;
    g_dir.seq[slot] = g_dir.next_seq++;
    pthread_mutex_unlock(&g_dir_mu);
    if (!g_dir.push_frame(g_dir.disp, DIRECT_PLANE, desc)) return 0;
    pthread_mutex_lock(&g_dir_mu);
    g_dir.busy[slot] = 0;
    pthread_mutex_unlock(&g_dir_mu);
    return -EIO;
}

static void local_release(hud_surface *s) {
    if (s != &local_surface || !g_dir.acquired) return;
    direct_set_enabled(0);
    direct_release();
    if (s->irq >= 0) close(s->irq);
    s->irq = -1;
    /* Restarting arhome can reorder GFX0 in this process. Restore on
     * process exit, as in v1.16.12. The ownership marker survives a crash. */
}

static const hud_surface_api local_gfx1 = {
    .surface_acquire = local_acquire,
    .surface_present = local_present,
    .surface_wait_vsync = local_wait,
    .surface_release = local_release
};
