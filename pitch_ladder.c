/*
 * evan_zubov_hud — flight attitude and telemetry over the goggles' FPV view.
 *
 * The attitude comes from the aircraft, not from the head. On an O4 Air Unit flown by a
 * Betaflight/INAV controller the goggles receive no aircraft attitude from DJI (no gimbal push, no
 * flight-controller messages: verified on the bus), but the flight controller prints its exact
 * pitch and roll into the OSD it sends to the goggles, next to its horizon rulers. This mod is
 * preloaded into dji_glasses (the process that receives those OSD messages), interposes
 * DisplayPortProcess, keeps a copy of the canvas and reads the two numbers out of it; DJI's own
 * handler then draws the OSD as before. Nothing is sent on the bus and the head IMU is not touched,
 * so DJI's head tracking keeps working.
 *
 * Head mode keeps the original source, the goggles' own IMU from the hub (TG_HUB_TOPIC_IMU,
 * 100 Hz), for aircraft whose OSD has no such readout. The renderer is the same either way: pitch
 * moves the horizon up or down, roll turns it the other way, so it is level with the world. Yaw is
 * ignored.
 *
 * Render straight-alpha BGRA into a reusable buffer. The core.display overlay premultiplies changed pixels on publication.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include "tg.h"
#include "tg_hub.h"
#include "tg_popup.h"
#include "tg_status.h"
#include "tg_evan_zubov_hud_contract.h"
#include "tint_ew.h"
#include "tint_elf.h"

TG_MOD("evan_zubov_hud");

#define CARD_W TG_PITCH_LADDER_OVERLAY_W
#define CARD_H TG_PITCH_LADDER_OVERLAY_H
#define CARD_X ((TG_SCREEN_W - CARD_W) / 2)
#define CARD_Y ((TG_SCREEN_H - CARD_H) / 2)
#define STALL_MS TG_PITCH_LADDER_STALL_MS                     /* UI idle this long: publish one card anyway */
#define OE_MIN_CUTOFF ((float)TG_PITCH_LADDER_MIN_CUTOFF)   /* Hz: cutoff at rest */
#define OE_BETA ((float)TG_PITCH_LADDER_BETA)               /* cutoff gain per deg/s */
#define OE_D_CUTOFF ((float)TG_PITCH_LADDER_D_CUTOFF)       /* Hz: cutoff of the speed estimate */
#define STALE_US ((uint64_t)TG_PITCH_LADDER_STALE_MS * 1000u)
#define OSD_STALE_US 3000000u                /* no OSD message for this long: no attitude */
#define RETRY_MS TG_PITCH_LADDER_HUB_RETRY_MS

static const tg_host *H;
static const tg_display_api *D;

static char g_status_path[512];

/* Where the attitude comes from. AIRCRAFT: the flight controller's OSD readout, the only aircraft
 * attitude that reaches the goggles on an air unit driven by a Betaflight/INAV controller. HEAD:
 * the goggles' own IMU (no aircraft data at all). */
enum { SRC_AIRCRAFT, SRC_HEAD };

/* The settings, written by tg_mod_changed (the loader's watcher thread), read by the worker. */
static int g_enabled = 1, g_span = 30, g_width = 50, g_opacity = 100, g_gauges = 1, g_labels = 1, g_source = SRC_AIRCRAFT;
static int g_flip_pitch = 0, g_flip_roll = 0, g_angle = 0;
static int g_hide_sources = 1;          /* hide duplicated FC OSD sources from DJI's draw */
static int g_animation = 1;             /* hide the tapes while disarmed, animate in after arming */
static int g_speed_tape = 1, g_altitude_tape = 1, g_heading_tape = 1;

/* OSD tape readouts, written by the OSD interposer (under g_osd_mu) and read by the renderer. */
enum { SPEED_UNIT_KMH = 0, SPEED_UNIT_MPH, SPEED_UNIT_MS, SPEED_UNIT_FTS, SPEED_UNIT_UNKNOWN };
enum { ALT_UNIT_M = 0, ALT_UNIT_FT, ALT_UNIT_UNKNOWN };
static volatile int g_mod_ready;        /* tg_mod_init ran in this process */
static uint64_t g_visible_us;   /* Last positive observation on the UI thread. */
enum { HUD_ATT = 1, HUD_SPEED = 2, HUD_ALT = 4, HUD_HDG = 8, HUD_THR = 16, HUD_BATT = 32 };
static uint64_t g_last_present_us;
static int g_presented;  /* fields in the last successfully submitted picture */
typedef struct {
    int fields, speed, speed_unit, alt_d100, alt_dec, alt_unit, hdg, batt, thr;
    float pitch, roll;
    uint64_t at, pitch_at, roll_at;
    uint32_t count;
} telemetry;

/* ---- Tape animation -------------------------------------------------------- */
/* With Animation on, the tapes are hidden while the aircraft is known disarmed. One second
 * after arming is observed they slide in together from their screen edges (speed from the
 * left, heading from the top, altitude from the right) while fading from 0 to the HUD's
 * selected opacity. Disarming plays the same motion in reverse: they slide back out to the
 * edges and fade to 0 over half a second. Unknown arm state keeps them visible rather than
 * losing the readouts. */
#define TAPE_ANIM_DELAY_US 1000000u
#define TAPE_ANIM_SLIDE_US 500000u
#define TAPE_SLIDE_X 280.f
#define TAPE_SLIDE_Y 240.f
typedef struct {
    int hidden;
    float speed_dx, alt_dx, hdg_dy;
    float fade;
} tape_anim;

/* 0 hidden, 1 fully in place. `start_p` is the visibility at the current state transition
 * (stored in millionths, so the worker can pass it through atomics). */
static float tape_visibility(int armed, uint64_t state_since_us, float start_p, uint64_t t_us) {
    if (start_p < 0.f) start_p = 0.f;
    if (start_p > 1.f) start_p = 1.f;
    if (armed < 0) return 1.f;
    if (armed == 0) {
        if (start_p <= 0.f) return 0.f;
        if (t_us <= state_since_us) return start_p;
        const uint64_t elapsed = t_us - state_since_us;
        if (elapsed >= TAPE_ANIM_SLIDE_US) return 0.f;
        const float e = (float)elapsed / (float)TAPE_ANIM_SLIDE_US;
        const float s = e * e * (3.f - 2.f * e);
        return start_p * (1.f - s);
    }
    if (start_p > 0.f) {                 /* re-armed during the disarm animation */
        if (t_us <= state_since_us) return start_p;
        const uint64_t elapsed = t_us - state_since_us;
        if (elapsed >= TAPE_ANIM_SLIDE_US) return 1.f;
        const float e = (float)elapsed / (float)TAPE_ANIM_SLIDE_US;
        const float s = e * e * (3.f - 2.f * e);
        return start_p + (1.f - start_p) * s;
    }
    const uint64_t start = state_since_us + TAPE_ANIM_DELAY_US;
    if (t_us <= start) return 0.f;
    const uint64_t elapsed = t_us - start;
    if (elapsed >= TAPE_ANIM_SLIDE_US) return 1.f;
    const float e = (float)elapsed / (float)TAPE_ANIM_SLIDE_US;
    return e * e * (3.f - 2.f * e);
}

static tape_anim tape_anim_from_p(float p) {
    tape_anim a = { .hidden = 0, .speed_dx = 0.f, .alt_dx = 0.f, .hdg_dy = 0.f, .fade = 1.f };
    if (p <= 0.f) {
        a.hidden = 1;
        a.fade = 0.f;
        return a;
    }
    if (p >= 1.f) return a;
    a.fade = p;
    const float out = 1.f - p;
    a.speed_dx = -TAPE_SLIDE_X * out;
    a.alt_dx = TAPE_SLIDE_X * out;
    a.hdg_dy = -TAPE_SLIDE_Y * out;
    return a;
}

static tape_anim tape_anim_for(int animation, int armed, uint64_t state_since_us, float start_p,
                               uint64_t t_us) {
    if (!animation || armed < 0) return tape_anim_from_p(1.f);
    return tape_anim_from_p(tape_visibility(armed, state_since_us, start_p, t_us));
}

/* Visibility at the start of a new arm state. A recovered/initial armed aircraft was already
 * showing its tapes in the unknown state, so it stays visible instead of disappearing for the
 * arming delay; only an observed disarmed-to-armed transition starts from hidden. */
static float arm_transition_start(int old_arm, int new_arm, float old_p) {
    if (new_arm == 0 && old_arm == 1) return old_p;
    if (new_arm == 1) {
        if (old_arm < 0) return 1.f;
        if (old_arm == 0 && old_p > 0.f) return old_p;
    }
    return 0.f;
}

/* Fields the HUD claims in the FC's OSD. A selected tape owns its FC element for as long as
 * the HUD runs, even while Animation keeps the tape hidden or moving. Throttle stays claimed
 * once read while the gauges are on. */
static int hud_fields(int attitude, int tapes, int gauges, int thr_ok, int seen) {
    int fields = (attitude ? HUD_ATT : 0) |
                 (tapes & (HUD_SPEED | HUD_ALT | HUD_HDG));
    if (gauges && (thr_ok || (seen & HUD_THR))) fields |= HUD_THR;
    return fields;
}

/* Smoothed tape values at one render instant, filled from the shared filter state. */
typedef struct {
    int speed_ok, speed_unit;
    float speed;
    int alt_ok, alt_dec, alt_unit;
    float alt;
    int alt_d100, batt, thr;
    int hdg_ok;
    float hdg;
} tape_view;

/* Projection presets: camera model x live-view aspect ratio.
 *
 * The O4 and O4 Pro live-view 16:9 values are the 117.6-degree diagonal camera FOV
 * (110.4 x 78.0 degrees); the O4 Pro's 155-degree diagonal is only its Ultra Wide
 * recording mode, not the live view the goggles draw. A 4:3 view uses the full sensor
 * height at the same horizontal FOV: in a rectilinear camera the vertical tangent
 * grows by 4/3, so tan(v43/2) = 4/3 * tan(v169/2). The horizontal FOV is unchanged. */
enum { CAM_O4 = 0, CAM_O4_PRO = 1, CAM_COUNT = 2 };
enum { ASPECT_16_9 = 0, ASPECT_4_3 = 1, ASPECT_COUNT = 2 };
enum { PROJ_O4_169 = 0, PROJ_O4_43, PROJ_O4P_169, PROJ_O4P_43, PROJ_FALLBACK, PROJ_COUNT };

typedef struct {
    const char *camera;
    const char *aspect;
    float hfov, vfov;               /* degrees */
} projection;

static const projection PROJECTIONS[PROJ_COUNT] = {
    [PROJ_O4_169]  = { "O4", "16:9",      110.4f,  78.0f },
    [PROJ_O4_43]   = { "O4", "4:3",       110.4f,  94.4f },
    [PROJ_O4P_169] = { "O4 Pro", "16:9",  110.4f,  78.0f },
    [PROJ_O4P_43]  = { "O4 Pro", "4:3",   110.4f,  94.4f },
    [PROJ_FALLBACK] = { "O4", "16:9",     110.4f,  78.0f },   /* unknown camera/aspect */
};
static const int PROJ_TABLE[CAM_COUNT][ASPECT_COUNT] = {
    [CAM_O4]     = { [ASPECT_16_9] = PROJ_O4_169,  [ASPECT_4_3] = PROJ_O4_43 },
    [CAM_O4_PRO] = { [ASPECT_16_9] = PROJ_O4P_169, [ASPECT_4_3] = PROJ_O4P_43 },
};
static volatile int g_proj = PROJ_FALLBACK;   /* index into PROJECTIONS, detected at run time */

/* Raw camera/aspect values detected on the UI thread, for the log and the selection. */
static volatile int g_det_product = -1, g_det_aircraft = -1, g_det_connected = -1;
static volatile int g_det_vt_aspect = -1, g_det_video_ratio = -1, g_det_hdvt_aspect = -1, g_det_cam_ratio = -1;
static volatile int g_det_cam = -1, g_det_aspect = -1;
static volatile int g_det_queued;
static void ui_detect(void *arg);
static int g_worker_source = SRC_AIRCRAFT;
static int g_armed = -1;                /* aircraft status: -1 unknown, 0 disarmed, 1 armed */
static uint64_t g_arm_since_us;         /* when the current arm state was first observed */
static int g_arm_from_pm;               /* tape visibility in millionths at that transition */
static pthread_mutex_t g_arm_mu = PTHREAD_MUTEX_INITIALIZER;

/* Serialize config requests and the worker handoff between sessions. */
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_running;
static volatile int g_stop;
static uint64_t g_stop_us;

/* ---- status file (Home and the mod's page) --------------------------------- */

enum {
    LADDER_OFF, LADDER_NO_HUB, LADDER_WAITING, LADDER_BUSY,
    LADDER_ACTIVE_AIRCRAFT, LADDER_ACTIVE_HEAD, LADDER_NO_DISPLAY, LADDER_NO_CARD, LADDER_DIRECT, LADDER_FALLBACK
};
static const struct {
    const char *tone, *value, *detail;
} STATUS_LINES[] = {
    [LADDER_OFF] = { "grey", "Off", "Switch it on in Mods" },
    [LADDER_NO_HUB] = { "amber", "No hub", "Waiting for the hub" },
    [LADDER_WAITING] = { "amber", "Waiting", "Waiting for the OSD" },
    [LADDER_BUSY] = { "amber", "Head busy", "DJI is using the head tracker" },
    [LADDER_ACTIVE_AIRCRAFT] = { "green", "On", "Aircraft attitude" },
    [LADDER_ACTIVE_HEAD] = { "green", "On", "Head-referenced horizon" },
    [LADDER_FALLBACK] = { "amber", "Platform", "Direct unavailable. Using core.display." },
    [LADDER_DIRECT] = { "amber", "Direct", "May be less stable. Changes HAL and can stop dji_arhome." },
    [LADDER_NO_CARD] = { "amber", "No overlay", "Overlay busy or unavailable" },
    [LADDER_NO_DISPLAY] = { "amber", "No overlay", "core.display is not loaded" },
};
static pthread_mutex_t g_status_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_status_now = -1;

static void status_set(int st) {
    if (!g_status_path[0] || st < 0 || st >= (int)(sizeof STATUS_LINES / sizeof STATUS_LINES[0])) return;
    pthread_mutex_lock(&g_status_mu);
    if (st != g_status_now) {
        g_status_now = st;
        char text[512];
        int n = tg_status_self(text, sizeof text);
        if (n > 0 && (size_t)n < sizeof text - 128) {
            snprintf(text + n, sizeof text - (size_t)n, "tone=%s\nvalue=%s\ndetail=%s\n", STATUS_LINES[st].tone,
                     STATUS_LINES[st].value, STATUS_LINES[st].detail);
            if (tg_status_store(g_status_path, text) < 0) TG_LOG(H, TG_WARN, "cannot write %s", g_status_path);
        }
    }
    pthread_mutex_unlock(&g_status_mu);
}

/* ---- the picture ----------------------------------------------------------- */
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define HUD_NEON 1

/* Alpha occupies the high byte. Only replace pixels if all four are transparent. */
static inline int clear_four(const uint32_t *p) {
    return (vmaxvq_u32(vld1q_u32(p)) >> 24) == 0;
}
#else
#define HUD_NEON 0
#endif

typedef struct {
    uint32_t *px;
    int w, h;
    int dx, dy;                     /* current layer translation (tapes slide in) */
    float fade;                     /* current layer opacity multiplier, 0..1 */
} canvas;

/* Per-row 16-pixel-block occupancy of the current frame (sparse clear and overlay updates). */
#define ROW_BLOCKS ((CARD_W + 15) / 16)
_Static_assert(ROW_BLOCKS <= 64, "HUD row mask overflow");
static uint64_t g_row_bits[CARD_H];
static uint8_t g_hud_cov[256];              /* coverage byte -> final alpha under g_alpha */

typedef struct {
    float r, g, b, a;             /* 0..1 */
    uint8_t r8, g8, b8;           /* cached colour bytes for plot() */
} ink;

static ink HUD = { 1.f, 1.f, 1.f, 1.f, 255, 255, 255 };   /* selected OSD colour */

static inline void ink_sync(ink *in) {
    in->r8 = (uint8_t)(in->r * 255.f + 0.5f);
    in->g8 = (uint8_t)(in->g * 255.f + 0.5f);
    in->b8 = (uint8_t)(in->b * 255.f + 0.5f);
}

/* The menu selects one tint for both the original flight-controller OSD and our HUD. */
enum { TINT_GREEN = 0, TINT_ORANGE = 1, TINT_WHITE = 2, TINT_COUNT = 3 };
static const struct {
    unsigned char r, g, b;
    const char *name;
} TINTS[TINT_COUNT] = {
    { 56, 255, 122, "green" },     /* #38FF7A */
    { 255, 154, 40, "orange" },    /* #FF9A28 */
    { 255, 255, 255, "white" },    /* DJI's white */
};
static volatile int g_tint = TINT_WHITE;

static float g_alpha = 1.f;                            /* the Opacity setting, 0..1 */

/* straight-alpha BGRA, source-over (the VOP multiplies RGB by alpha itself) */
static uint32_t g_recip_a[256];                 /* 2^24 / a */
/* Straight-alpha source-over of one already resolved pixel colour (bytes and final alpha). */
static inline void blend_pixel(uint32_t *p, unsigned sr, unsigned sg, unsigned sb, unsigned as) {
    if (as == 255) {
        *p = (255u << 24) | (sr << 16) | (sg << 8) | sb;
        return;
    }
    uint32_t v = *p;
    unsigned ad = v >> 24;
    if (ad == 0) {
        *p = (as << 24) | (sr << 16) | (sg << 8) | sb;
    } else if (ad == 255) {
        unsigned dr = (v >> 16) & 255u, dg = (v >> 8) & 255u, db = v & 255u;
        unsigned r = (sr * as + dr * (255u - as) + 127u) / 255u;
        unsigned g = (sg * as + dg * (255u - as) + 127u) / 255u;
        unsigned b = (sb * as + db * (255u - as) + 127u) / 255u;
        *p = (255u << 24) | (r << 16) | (g << 8) | b;
    } else {
        unsigned wd = (ad * (255u - as) + 127u) / 255u;
        unsigned oa = as + wd;
        if (oa == 0) return;
        unsigned dr = (v >> 16) & 255u, dg = (v >> 8) & 255u, db = v & 255u;
        uint64_t inv = g_recip_a[oa];
        unsigned r = (unsigned)((((uint64_t)sr * as + (uint64_t)dr * wd) * inv + (1u << 23)) >> 24);
        unsigned g = (unsigned)((((uint64_t)sg * as + (uint64_t)dg * wd) * inv + (1u << 23)) >> 24);
        unsigned b = (unsigned)((((uint64_t)sb * as + (uint64_t)db * wd) * inv + (1u << 23)) >> 24);
        if (r > 255u) r = 255u; if (g > 255u) g = 255u; if (b > 255u) b = 255u;
        *p = (oa << 24) | (r << 16) | (g << 8) | b;
    }
}

static inline unsigned layer_alpha(const canvas *c, unsigned as) {
    if (c->fade < 1.f) {
        if (c->fade <= 0.f) return 0;
        as = (unsigned)((float)as * c->fade + 0.5f);
    }
    return as;
}

static inline void plot_pixel(canvas *c, int x, int y, unsigned sr, unsigned sg, unsigned sb, unsigned as) {
    as = layer_alpha(c, as);
    x += c->dx;
    y += c->dy;
    if ((unsigned)x >= (unsigned)c->w || (unsigned)y >= (unsigned)c->h || as == 0) return;
    blend_pixel(&c->px[(size_t)y * (size_t)c->w + (size_t)x], sr, sg, sb, as);
    g_row_bits[y] |= 1ULL << (x >> 4);
}

/* One horizontal run of the same colour: touches the row occupancy once and skips overhead
 * for the dense spans inside the arrow fills and gauge fills. */
static inline void fill_run(canvas *c, int y, int x0, int x1, unsigned sr, unsigned sg, unsigned sb, unsigned as) {
    as = layer_alpha(c, as);
    y += c->dy;
    x0 += c->dx;
    x1 += c->dx;
    if (x0 < 0) x0 = 0;
    if (x1 > c->w) x1 = c->w;
    if (x1 <= x0 || y < 0 || y >= c->h || as == 0) return;
    int b0 = x0 >> 4, b1 = (x1 - 1) >> 4;
    int nb = b1 - b0 + 1;
    g_row_bits[y] |= ((nb == 64 ? ~0ULL : ((1ULL << nb) - 1ULL)) << b0);
    uint32_t *p = &c->px[(size_t)y * (size_t)c->w + (size_t)x0];
    if (as == 255) {
        uint32_t col = (255u << 24) | (sr << 16) | (sg << 8) | sb;
        for (int x = x0; x < x1; x++) *p++ = col;
    } else {
#if HUD_NEON
        const uint32x4_t color = vdupq_n_u32((as << 24) | (sr << 16) | (sg << 8) | sb);
        for (; x1 - x0 >= 4; x0 += 4, p += 4) {
            if (clear_four(p)) vst1q_u32(p, color);
            else for (int j = 0; j < 4; j++) blend_pixel(p + j, sr, sg, sb, as);
        }
#endif
        for (; x0 < x1; x0++, p++) blend_pixel(p, sr, sg, sb, as);
    }
}

static inline void plot(canvas *c, int x, int y, const ink *in, float cov) {
    if ((unsigned)x >= (unsigned)c->w || (unsigned)y >= (unsigned)c->h || cov <= 0.f) return;
    if (cov > 1.f) cov = 1.f;
    float a = in->a * cov * g_alpha;
    unsigned as = (unsigned)(a * 255.f + 0.5f);
    if (as == 0) return;
    if (as > 255) as = 255;
    plot_pixel(c, x, y, in->r8, in->g8, in->b8, as);
}


/* A thick line with a one-pixel-wide edge, so it stays readable over bright video. Walked along
 * its longer axis: a few rows per column instead of the whole bounding box. */
static inline unsigned ink_alpha(const ink *in, float cov) {
    if (cov <= 0.f) return 0;
    if (cov > 1.f) cov = 1.f;
    float a = in->a * cov * g_alpha;
    unsigned as = (unsigned)(a * 255.f + 0.5f);
    return as > 255u ? 255u : as;
}

#if HUD_NEON
/* Four adjacent samples across an oblique stroke, using the scalar FMA rounding. */
static inline void stroke_alpha4(unsigned as[4], int first, float line, float r, float cf, float opacity) {
    const float32x4_t offsets = { 0.5f, 1.5f, 2.5f, 3.5f };
    float32x4_t centers = vaddq_f32(vdupq_n_f32((float)first), offsets);
    float32x4_t dist = vabdq_f32(centers, vdupq_n_f32(line));
    float32x4_t cov = vfmsq_n_f32(vdupq_n_f32(r + 0.5f), dist, cf);
    cov = vminq_f32(vdupq_n_f32(1.f), vmaxq_f32(cov, vdupq_n_f32(0.f)));
    float32x4_t alpha = vmulq_n_f32(vmulq_n_f32(cov, opacity), g_alpha);
    vst1q_u32(as, vcvtq_u32_f32(vfmaq_n_f32(vdupq_n_f32(0.5f), alpha, 255.f)));
}
#endif

static void segment(canvas *c, float x0, float y0, float x1, float y1, float th, const ink *in) {
    if (c->fade <= 0.f) return;
    float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    float r = th * 0.5f;
    if (len2 < 1e-6f) {                      /* a dot */
        int xa = (int)floorf(x0 - r - 1.f), xb = (int)ceilf(x0 + r + 1.f);
        int ya = (int)floorf(y0 - r - 1.f), yb = (int)ceilf(y0 + r + 1.f);
        if (xa < 0) xa = 0;
        if (ya < 0) ya = 0;
        if (xb >= c->w) xb = c->w - 1;
        if (yb >= c->h) yb = c->h - 1;
        for (int y = ya; y <= yb; y++)
            for (int x = xa; x <= xb; x++) {
                float qx = (float)x + 0.5f - x0, qy = (float)y + 0.5f - y0;
                float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                if (cov > 0.f) plot(c, x, y, in, cov);
            }
        return;
    }
    if (dy == 0.f) {                         /* horizontal: alpha constant along each row */
        const float xmin = fminf(x0, x1), xmax = fmaxf(x0, x1);
        int a = (int)floorf(xmin - r - 1.f), b = (int)ceilf(xmax + r + 1.f);
        if (a < 0) a = 0;
        if (b >= c->w) b = c->w - 1;
        int bi0 = (int)ceilf(xmin - 0.5f), bi1 = (int)floorf(xmax - 0.5f);
        if (bi0 < a) bi0 = a;
        if (bi1 > b) bi1 = b;
        int ka = (int)floorf(y0 - r - 1.f), kb = (int)ceilf(y0 + r + 1.f);
        if (ka < 0) ka = 0;
        if (kb >= c->h) kb = c->h - 1;
        for (int k = ka; k <= kb; k++) {
            float cov = r + 0.5f - fabsf((float)k + 0.5f - y0);
            unsigned as = ink_alpha(in, cov);
            if (as) fill_run(c, k, bi0, bi1 + 1, in->r8, in->g8, in->b8, as);
        }
        for (int i = a; i <= b; i++) {
            if (i >= bi0 && i <= bi1) continue;
            const float x = (float)i + 0.5f;
            const float ex = x < xmin ? x0 : x1, ey = y0;
            int ya = (int)floorf(ey - r - 1.f), yb = (int)ceilf(ey + r + 1.f);
            if (ya < 0) ya = 0;
            if (yb >= c->h) yb = c->h - 1;
            for (int k = ya; k <= yb; k++) {
                float qx = x - ex, qy = (float)k + 0.5f - ey;
                float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                if (cov > 0.f) plot(c, i, k, in, cov);
            }
        }
        return;
    }
    if (dx == 0.f) {                         /* vertical: alpha constant along each column */
        const float ymin = fminf(y0, y1), ymax = fmaxf(y0, y1);
        int a = (int)floorf(ymin - r - 1.f), b = (int)ceilf(ymax + r + 1.f);
        if (a < 0) a = 0;
        if (b >= c->h) b = c->h - 1;
        int bj0 = (int)ceilf(ymin - 0.5f), bj1 = (int)floorf(ymax - 0.5f);
        if (bj0 < a) bj0 = a;
        if (bj1 > b) bj1 = b;
        int ka = (int)floorf(x0 - r - 1.f), kb = (int)ceilf(x0 + r + 1.f);
        if (ka < 0) ka = 0;
        if (kb >= c->w) kb = c->w - 1;
        int xs[16], nx = 0;
        unsigned asv[16];
        uint64_t bmask = 0;
        for (int k = ka; k <= kb && nx < 16; k++) {
            float cov = r + 0.5f - fabsf((float)k + 0.5f - x0);
            unsigned as = layer_alpha(c, ink_alpha(in, cov));
            if (!as) continue;
            int sx = k + c->dx;
            if ((unsigned)sx >= (unsigned)c->w) continue;
            xs[nx] = sx;
            asv[nx++] = as;
            bmask |= 1ULL << (sx >> 4);
        }
        int sy0 = bj0 + c->dy, sy1 = bj1 + c->dy;
        if (sy0 < 0) sy0 = 0;
        if (sy1 >= c->h) sy1 = c->h - 1;
        if (nx > 0 && sy1 >= sy0) {
            const unsigned sr = in->r8, sg = in->g8, sb = in->b8;
#if HUD_NEON
            uint32_t colors[16];
            for (int q = 0; q < nx; q++)
                colors[q] = (asv[q] << 24) | (sr << 16) | (sg << 8) | sb;
#endif
            for (int i = sy0; i <= sy1; i++) {
                g_row_bits[i] |= bmask;
                uint32_t *row = &c->px[(size_t)i * (size_t)c->w];
                int q = 0;
#if HUD_NEON
                for (; q + 4 <= nx; q += 4) {
                    uint32_t *p = row + xs[q];
                    if (xs[q + 3] == xs[q] + 3 && clear_four(p))
                        vst1q_u32(p, vld1q_u32(colors + q));
                    else for (int j = q; j < q + 4; j++)
                        blend_pixel(&row[xs[j]], sr, sg, sb, asv[j]);
                }
#endif
                for (; q < nx; q++) blend_pixel(&row[xs[q]], sr, sg, sb, asv[q]);
            }
        }
        for (int i = a; i <= b; i++) {
            if (i >= bj0 && i <= bj1) continue;
            const float y = (float)i + 0.5f;
            const float ex = y < ymin ? x0 : x1, ey = y < ymin ? y0 : y1;
            int xa = (int)floorf(ex - r - 1.f), xb = (int)ceilf(ex + r + 1.f);
            if (xa < 0) xa = 0;
            if (xb >= c->w) xb = c->w - 1;
            for (int k = xa; k <= xb; k++) {
                float qx = (float)k + 0.5f - ex, qy = y - ey;
                float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                if (cov > 0.f) plot(c, k, i, in, cov);
            }
        }
        return;
    }
    const float len = sqrtf(len2);
    if (fabsf(dx) >= fabsf(dy)) {
        const float xmin = fminf(x0, x1), xmax = fmaxf(x0, x1);
        const float cf = fabsf(dx) / len;
        int a = (int)floorf(xmin - r - 1.f), b = (int)ceilf(xmax + r + 1.f);
        if (a < 0) a = 0;
        if (b >= c->w) b = c->w - 1;
        for (int i = a; i <= b; i++) {
            const float x = (float)i + 0.5f;
            if (x < xmin || x > xmax) {      /* round cap */
                const float ex = x < xmin ? x0 : x1, ey = x < xmin ? y0 : y1;
                int ya = (int)floorf(ey - r - 1.f), yb = (int)ceilf(ey + r + 1.f);
                if (ya < 0) ya = 0;
                if (yb >= c->h) yb = c->h - 1;
                for (int k = ya; k <= yb; k++) {
                    float qx = x - ex, qy = (float)k + 0.5f - ey;
                    float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                    if (cov > 0.f) plot(c, i, k, in, cov);
                }
            } else {
                const float yline = y0 + (x - x0) * dy / dx;
                int ya = (int)floorf(yline - r - 1.f), yb = (int)ceilf(yline + r + 1.f);
                if (ya < 0) ya = 0;
                if (yb >= c->h) yb = c->h - 1;
#if HUD_NEON
                for (; yb - ya >= 3; ya += 4) {
                    unsigned as[4];
                    stroke_alpha4(as, ya, yline, r, cf, in->a);
                    for (int j = 0; j < 4; j++)
                        if (as[j]) plot_pixel(c, i, ya + j, in->r8, in->g8, in->b8, as[j] > 255 ? 255 : as[j]);
                }
#endif
                for (int k = ya; k <= yb; k++) {
                    float cov = r + 0.5f - fabsf((float)k + 0.5f - yline) * cf;
                    if (cov > 0.f) plot(c, i, k, in, cov);
                }
            }
        }
    } else {
        const float ymin = fminf(y0, y1), ymax = fmaxf(y0, y1);
        const float cf = fabsf(dy) / len;
        int a = (int)floorf(ymin - r - 1.f), b = (int)ceilf(ymax + r + 1.f);
        if (a < 0) a = 0;
        if (b >= c->h) b = c->h - 1;
        for (int i = a; i <= b; i++) {
            const float y = (float)i + 0.5f;
            if (y < ymin || y > ymax) {
                const float ex = y < ymin ? x0 : x1, ey = y < ymin ? y0 : y1;
                int xa = (int)floorf(ex - r - 1.f), xb = (int)ceilf(ex + r + 1.f);
                if (xa < 0) xa = 0;
                if (xb >= c->w) xb = c->w - 1;
                for (int k = xa; k <= xb; k++) {
                    float qx = (float)k + 0.5f - ex, qy = y - ey;
                    float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                    if (cov > 0.f) plot(c, k, i, in, cov);
                }
            } else {
                const float xline = x0 + (y - y0) * dx / dy;
                int xa = (int)floorf(xline - r - 1.f), xb = (int)ceilf(xline + r + 1.f);
                if (xa < 0) xa = 0;
                if (xb >= c->w) xb = c->w - 1;
#if HUD_NEON
                for (; xb - xa >= 3; xa += 4) {
                    unsigned as[4];
                    stroke_alpha4(as, xa, xline, r, cf, in->a);
                    for (int j = 0; j < 4; j++)
                        if (as[j]) plot_pixel(c, xa + j, i, in->r8, in->g8, in->b8, as[j] > 255 ? 255 : as[j]);
                }
#endif
                for (int k = xa; k <= xb; k++) {
                    float cov = r + 0.5f - fabsf((float)k + 0.5f - xline) * cf;
                    if (cov > 0.f) plot(c, k, i, in, cov);
                }
            }
        }
    }
}

static void stroke(canvas *c, float x0, float y0, float x1, float y1, float th) {
    segment(c, x0, y0, x1, y1, th, &HUD);
}

/* The ladder's own coordinates: x along a rung, y down it, rotated by the roll. */
typedef struct {
    float cx, cy, sin, cos;
} frame;

static void project(const frame *f, float lx, float ly, float *x, float *y) {
    *x = f->cx + lx * f->cos - ly * f->sin;
    *y = f->cy + lx * f->sin + ly * f->cos;
}

static void rung(canvas *c, const frame *f, float lx0, float lx1, float ly, float th) {
    float x0, y0, x1, y1;
    project(f, lx0, ly, &x0, &y0);
    project(f, lx1, ly, &x1, &y1);
    stroke(c, x0, y0, x1, y1, th);
}

/* Below the horizon a HUD dashes its rungs. The pattern is anchored at the inner end (the
 * centre line) and runs outwards, so the two halves of a rung mirror each other. */
static void rung_dashed(canvas *c, const frame *f, float inner, float outer, float ly, float th) {
    const float dash = 40.f, step = 62.f;
    float dir = outer > inner ? 1.f : -1.f;
    float span = fabsf(outer - inner);
    for (float s = 0.f; s < span; s += step) {
        float a = inner + dir * s;
        float b = a + dir * dash;
        if (dir > 0.f ? b > outer : b < outer) b = outer;
        rung(c, f, a, b, ly, th);
    }
}

/* Seven-segment digits, turned with the ladder: a picture, not a font asset. */
#define SEG_A (1u << 0)
#define SEG_B (1u << 1)
#define SEG_C (1u << 2)
#define SEG_D (1u << 3)
#define SEG_E (1u << 4)
#define SEG_F (1u << 5)
#define SEG_G (1u << 6)
static const unsigned char DIGIT[10] = {
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,             /* 0 */
    SEG_B | SEG_C,                                             /* 1 */
    SEG_A | SEG_B | SEG_G | SEG_E | SEG_D,                     /* 2 */
    SEG_A | SEG_B | SEG_G | SEG_C | SEG_D,                     /* 3 */
    SEG_F | SEG_G | SEG_B | SEG_C,                             /* 4 */
    SEG_A | SEG_F | SEG_G | SEG_C | SEG_D,                     /* 5 */
    SEG_A | SEG_F | SEG_G | SEG_E | SEG_C | SEG_D,             /* 6 */
    SEG_A | SEG_B | SEG_C,                                     /* 7 */
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G,     /* 8 */
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G,             /* 9 */
};
static const float SEG[7][4] = {
    { 0.18f, 0.00f, 0.82f, 0.00f },     /* a */
    { 1.00f, 0.08f, 1.00f, 0.44f },     /* b */
    { 1.00f, 0.56f, 1.00f, 0.92f },     /* c */
    { 0.18f, 1.00f, 0.82f, 1.00f },     /* d */
    { 0.00f, 0.56f, 0.00f, 0.92f },     /* e */
    { 0.00f, 0.08f, 0.00f, 0.44f },     /* f */
    { 0.18f, 0.50f, 0.82f, 0.50f },     /* g */
};

static void glyph(canvas *c, const frame *f, char ch, float x, float y, float gw, float gh) {
    if (ch == '-') {
        float a, b, u, v;
        project(f, x + 0.12f * gw, y + 0.50f * gh, &a, &b);
        project(f, x + 0.88f * gw, y + 0.50f * gh, &u, &v);
        stroke(c, a, b, u, v, 2.5f);
        return;
    }
    if (ch == '%') {                       /* a slash and two dots, in the same stroke */
        float a, b, u, v;
        project(f, x + 0.78f * gw, y + 0.10f * gh, &a, &b);
        project(f, x + 0.22f * gw, y + 0.90f * gh, &u, &v);
        stroke(c, a, b, u, v, 2.2f);
        project(f, x + 0.28f * gw, y + 0.24f * gh, &a, &b);
        segment(c, a, b, a, b, 4.4f, &HUD);
        project(f, x + 0.72f * gw, y + 0.76f * gh, &a, &b);
        segment(c, a, b, a, b, 4.4f, &HUD);
        return;
    }
    if (ch < '0' || ch > '9') return;
    unsigned char m = DIGIT[ch - '0'];
    for (int s = 0; s < 7; s++) {
        if (!(m & (1u << s))) continue;
        float a, b, u, v;
        project(f, x + SEG[s][0] * gw, y + SEG[s][1] * gh, &a, &b);
        project(f, x + SEG[s][2] * gw, y + SEG[s][3] * gh, &u, &v);
        stroke(c, a, b, u, v, 2.5f);
    }
}

/* ---- the labels' typeface --------------------------------------------------- */

static uint64_t now_us(void);            /* defined with the overlay card, below */

/* The labels use the goggles' own OSD face (DuFontOSDFontSize32) read through Embedded Wizard
 * once on the UI thread; if that face is unavailable, they fall back to the built-in
 * seven-segment vector digits. */
typedef struct {
    int w, h, ox, oy, adv;
    unsigned char *cov;
} fglyph;
typedef struct {
    fglyph g[128];
    int dig_h;                          /* the '0' ink height, for scaling the labels */
} fface;
typedef struct {                        /* the EW font's glyph destination */
    void *pixel1;
    int pitch1x, pitch1y;
    void *pixel2;
    int pitch2x, pitch2y;
    const unsigned *clut;
} fsurf;

static fface *g_face;                   /* the published set, NULL -> seven-segment */

static const fglyph *fglyph_get(const fface *f, char ch) {
    unsigned u = (unsigned char)ch;
    if (u >= 'a' && u <= 'z' && !f->g[u].cov) u -= 32;   /* the OSD atlases are uppercase only */
    return f->g[u].cov ? &f->g[u] : NULL;
}

/* The goggles' own OSD face (DuFontOSDFontSize32), through EW; UI thread only. */
static int face_load_ew(fface *f) {
    void *res = dlsym(RTLD_DEFAULT, "DuFontOSDFontSize32");
    unsigned long (*fo)(const void *) = (unsigned long (*)(const void *))dlsym(RTLD_DEFAULT, "EwFntOpen");
    int (*fm)(void *, unsigned short, int *, int *, int *, int *, int *) =
        (int (*)(void *, unsigned short, int *, int *, int *, int *, int *))dlsym(RTLD_DEFAULT, "EwFntGetGlyphMetrics");
    int (*fl)(void *, unsigned short, void *) = (int (*)(void *, unsigned short, void *))dlsym(RTLD_DEFAULT, "EwFntLoadGlyph");
    if (!res || !fo || !fm || !fl) return 0;
    /* DuFontOSDFontSize32 is the XVariant; the engine wants the font resource behind its entry */
    const void *entries = *(const void *const *)res;
    const void *block = entries ? *(const void *const *)((const char *)entries + 8) : NULL;
    if (!block || *(const unsigned *)block != 0x666e7464u) return 0;
    void *h = (void *)fo(block);
    if (!h) return 0;
    int have = 0;
    for (int c = 32; c < 127; c++) {
        int ox = 0, oy = 0, w = 0, hh = 0, adv = 0;
        if (!fm(h, (unsigned short)c, &ox, &oy, &w, &hh, &adv)) continue;
        if (w <= 0 || hh <= 0) continue;
        unsigned char *cov = calloc((size_t)w * (size_t)hh, 1);
        if (!cov) continue;
        fsurf m = { 0 };
        m.pixel1 = cov;
        m.pitch1x = 1;
        m.pitch1y = w;
        if (!fl(h, (unsigned short)c, &m)) { free(cov); continue; }
        f->g[c].w = w;
        f->g[c].h = hh;
        f->g[c].ox = ox;
        f->g[c].oy = oy;
        f->g[c].adv = adv;
        f->g[c].cov = cov;
        have++;
        if (c == '0') f->dig_h = hh;
    }
    if (f->dig_h <= 0) f->dig_h = 22;
    return have;
}

/* UI thread: load the goggles' own OSD font (DuFontOSDFontSize32) through EW. */
static void font_load(void *arg) {
    (void)arg;
    fface *f = calloc(1, sizeof *f);
    if (!f) return;
    int have = face_load_ew(f);
    if (have > 0) {
        if (H) TG_LOG(H, TG_INFO, "labels: %d glyphs from DJI's own OSD font", have);
        __atomic_store_n(&g_face, f, __ATOMIC_RELEASE);
    } else {
        free(f);
        __atomic_store_n(&g_face, NULL, __ATOMIC_RELEASE);
        if (H) TG_LOG(H, TG_WARN, "labels: no OSD font; seven-segment digits");
    }
}

/* Text centred at (lx, ly) in ladder coordinates, from the font bitmaps. */
static void text_draw(canvas *c, const frame *f, const char *text, float lx, float ly, float gh) {
    const fface *face = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    if (!face) return;
    const float scale = gh / (float)(face->dig_h > 0 ? face->dig_h : 22);
    float w = 0.f, top = 0.f, bottom = 0.f;
    int first = 1;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(face, *p);
        if (!g) { w += 10.f * scale; continue; }
        w += (float)g->adv * scale;
        float t = (float)g->oy * scale, b = (float)(g->oy + g->h) * scale;
        if (first) { top = t; bottom = b; first = 0; }
        else { if (t < top) top = t; if (b > bottom) bottom = b; }
    }
    float baseline = ly - (top + bottom) * 0.5f;
    float pen = lx - w * 0.5f;
    const int aligned = (f->sin == 0.f && f->cos == 1.f);
    const int unit_scale = aligned && (scale == 1.f);
    const unsigned hr = HUD.r8, hg = HUD.g8, hb = HUD.b8;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(face, *p);
        if (!g) { pen += 10.f * scale; continue; }
        if (unit_scale) {
            const int gx = (int)floorf(pen) + g->ox;
            const int gy = (int)floorf(baseline) + g->oy;
            for (int j = 0; j < g->h; j++) {
                const unsigned char *row = g->cov + (size_t)j * (size_t)g->w;
                const int py = gy + j;
                for (int i = 0; i < g->w; i++) {
                    unsigned a = row[i];
                    if (!a) continue;
                    plot_pixel(c, gx + i, py, hr, hg, hb, g_hud_cov[a]);
                }
            }
        } else if (aligned) {
            const float gx = pen + (float)g->ox * scale;
            const float gy = baseline + (float)g->oy * scale;
            int xs[64];
            const int packed = g->w <= 64;
            if (packed)
                for (int i = 0; i < g->w; i++) xs[i] = (int)floorf(gx + (float)i * scale);
            for (int j = 0; j < g->h; j++) {
                const unsigned char *row = g->cov + (size_t)j * (size_t)g->w;
                const int py = (int)floorf(gy + (float)j * scale);
                for (int i = 0; i < g->w; i++) {
                    unsigned a = row[i];
                    if (!a) continue;
                    const int px = packed ? xs[i] : (int)floorf(gx + (float)i * scale);
                    plot_pixel(c, px, py, hr, hg, hb, g_hud_cov[a]);
                }
            }
        } else {
            for (int j = 0; j < g->h; j++) {
                for (int i = 0; i < g->w; i++) {
                    unsigned a = g->cov[(size_t)j * (size_t)g->w + (size_t)i];
                    if (!a) continue;
                    float px = pen + (float)(g->ox + i) * scale;
                    float py = baseline + (float)(g->oy + j) * scale;
                    float x, y;
                    project(f, px, py, &x, &y);
                    plot_pixel(c, (int)floorf(x), (int)floorf(y), hr, hg, hb, g_hud_cov[a]);
                }
            }
        }
        pen += (float)g->adv * scale;
    }
}

/* One label, centred at (lx, ly) in ladder coordinates. */
static void label(canvas *c, const frame *f, const char *text, float lx, float ly, float gw, float gh) {
    if (__atomic_load_n(&g_face, __ATOMIC_ACQUIRE)) {
        text_draw(c, f, text, lx, ly, gh);
        return;
    }
    int n = (int)strlen(text);
    float adv = gw * 1.30f;
    float w = (float)n * gw + (float)(n - 1) * (adv - gw);
    float x = lx - w * 0.5f, y = ly - gh * 0.5f;
    for (; *text; text++, x += adv) glyph(c, f, *text, x, y, gw, gh);
}

/* The labels are drawn at the face's own digit height - the size the OSD they match has on screen. */
static float label_height(void) {
    const fface *f = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    return f && f->dig_h > 0 ? (float)f->dig_h : 22.f;
}

/* The drawn width of a label, so its outer edge stays clear of the rung it belongs to. */
static float label_width(const char *text, float gh) {
    const fface *f = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    if (!f) {
        int n = (int)strlen(text);
        return (float)n * 13.f + (float)(n - 1) * 13.f * 0.30f;
    }
    float scale = gh / (float)(f->dig_h > 0 ? f->dig_h : 22);
    float w = 0.f;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(f, *p);
        w += g ? (float)g->adv * scale : 10.f * scale;
    }
    return w;
}

/* The gauge fill keeps the OSD white through its safe half, then moves smoothly to red: the
 * battery as it falls towards empty, the throttle as it climbs towards full. */
static ink gauge_ink(int pct, int red_high) {
    ink in = HUD;
    float t = red_high ? ((float)pct - 50.f) / 50.f : (50.f - (float)pct) / 50.f;
    if (t <= 0.f) return in;
    if (t > 1.f) t = 1.f;
    const ink red = { 1.f, 0.19f, 0.14f, 1.f, 255, 48, 36 };
    in.r += (red.r - in.r) * t;
    in.g += (red.g - in.g) * t;
    in.b += (red.b - in.b) * t;
    ink_sync(&in);
    return in;
}

/* A vertical bar gauge, as on the reference HUD: an outline, quarter ticks and a fill from the
 * bottom, with the percentage just above it. `red_high`: the fill reddens towards 100% (throttle)
 * instead of towards 0% (battery). */
static void gauge(canvas *c, float x, float y0, float y1, int pct, int red_high) {
    const float w = 11.f, th = 2.5f;
    frame id = { 0.f, 0.f, 0.f, 1.f };     /* screen-aligned text */
    if (pct > 100) pct = 100;
    if (pct > 0) {
        /* The fill spans the whole frame and is drawn first; the frame goes over its edges, so
         * there is no bright gap between the bar and the outline. Whole pixels, once each:
         * overlapping anti-aliased rows would make the bar's alpha depend on where its top edge
         * falls, i.e. on the value itself. */
        const ink fill = gauge_ink(pct, red_high);
        unsigned as = (unsigned)(fill.a * g_alpha * 255.f + 0.5f);
        if (as > 255) as = 255;
        unsigned sr = fill.r8, sg = fill.g8, sb = fill.b8;
        float top = y1 - (y1 - y0) * (float)pct / 100.f;
        int xa = (int)ceilf(x - w * 0.5f), xb = (int)floorf(x + w * 0.5f);
        int ya = (int)ceilf(top), yb = (int)floorf(y1);
        for (int y = ya; y <= yb; y++) fill_run(c, y, xa, xb + 1, sr, sg, sb, as);
    }
    stroke(c, x - w * 0.5f, y0, x + w * 0.5f, y0, th);
    stroke(c, x - w * 0.5f, y1, x + w * 0.5f, y1, th);
    stroke(c, x - w * 0.5f, y0, x - w * 0.5f, y1, th);
    stroke(c, x + w * 0.5f, y0, x + w * 0.5f, y1, th);
    for (int i = 1; i < 4; i++) {
        float y = y1 - (y1 - y0) * (float)i * 0.25f;
        stroke(c, x - w * 0.5f - 5.f, y, x - w * 0.5f, y, th);
        stroke(c, x + w * 0.5f, y, x + w * 0.5f + 5.f, y, th);
    }
    char text[8];
    if (pct < 0) strcpy(text, "---");
    else snprintf(text, sizeof text, "%d%%", pct);
    const float lh = label_height();
    label(c, &id, text, x, y1 + (lh * 0.5f + 8.f), 13.f, lh);
}

/* ---- F-16 style scrolling tapes: speed, altitude, heading ------------------- */

/* Screen-aligned text at an arbitrary height, falling back to scaled seven-segment digits. */
static void text_center(canvas *c, float cx, float cy, const char *text, float gh) {
    frame id = { 0.f, 0.f, 0.f, 1.f };
    if (__atomic_load_n(&g_face, __ATOMIC_ACQUIRE)) {
        text_draw(c, &id, text, cx, cy, gh);
        return;
    }
    int n = (int)strlen(text);
    if (n <= 0) return;
    float sc = gh / 22.f;
    float gw = 13.f * sc;
    float adv = gw * 1.30f;
    float w = (float)n * gw + (float)(n - 1) * (adv - gw);
    float x = cx - w * 0.5f, y = cy - gh * 0.5f;
    for (; *text; text++, x += adv) glyph(c, &id, *text, x, y, gw, gh);
}

static float text_center_width(const char *text, float gh) {
    if (__atomic_load_n(&g_face, __ATOMIC_ACQUIRE)) return label_width(text, gh);
    int n = (int)strlen(text);
    if (n <= 0) return 0.f;
    float sc = gh / 22.f;
    float gw = 13.f * sc;
    return ((float)n * gw + (float)(n - 1) * gw * 0.30f);
}

static void text_center_fit(canvas *c, float cx, float cy, const char *text, float gh, float maxw) {
    float w = text_center_width(text, gh);
    if (w > maxw && w > 0.f) gh *= maxw / w;
    text_center(c, cx, cy, text, gh);
}

/* Convex polygon fill; the fill is straight-alpha and the outline is drawn over its edge. */
static void fill_poly(canvas *c, const float *px, const float *py, int n, const ink *in) {
    float ymin = py[0], ymax = py[0];
    for (int i = 1; i < n; i++) {
        if (py[i] < ymin) ymin = py[i];
        if (py[i] > ymax) ymax = py[i];
    }
    int ya = (int)floorf(ymin), yb = (int)ceilf(ymax);
    if (ya < 0) ya = 0;
    if (yb >= c->h) yb = c->h - 1;
    for (int y = ya; y <= yb; y++) {
        float sy = (float)y + 0.5f, xs[8];
        int m = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            float yi = py[i], yj = py[j];
            if ((yi <= sy && yj > sy) || (yj <= sy && yi > sy)) {
                float t = (sy - yi) / (yj - yi);
                if (m < 8) xs[m++] = px[i] + t * (px[j] - px[i]);
            }
        }
        for (int i = 0; i < m; i++)
            for (int j = i + 1; j < m; j++)
                if (xs[j] < xs[i]) { float tmp = xs[i]; xs[i] = xs[j]; xs[j] = tmp; }
        unsigned as = (unsigned)(in->a * g_alpha * 255.f + 0.5f);
        if (as > 255) as = 255;
        unsigned sr = in->r8, sg = in->g8, sb = in->b8;
        for (int i = 0; i + 1 < m; i += 2) {
            int x0 = (int)ceilf(xs[i] - 0.5f), x1 = (int)floorf(xs[i + 1] - 0.5f) + 1;
            fill_run(c, y, x0, x1, sr, sg, sb, as);
        }
    }
}

static void poly_outline(canvas *c, const float *px, const float *py, int n, float th) {
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        stroke(c, px[i], py[i], px[j], py[j], th);
    }
}

typedef struct {
    int label_step, major_step, minor_step;   /* unit multiples */
    float px_per_unit;
    int allow_negative;
} tape_scale;

static void speed_scale_for(int unit, tape_scale *s) {
    switch (unit) {
    case SPEED_UNIT_MS:  *s = (tape_scale){ 5, 5, 1, 8.0f, 0 }; break;
    case SPEED_UNIT_FTS: *s = (tape_scale){ 10, 5, 1, 6.0f, 0 }; break;
    case SPEED_UNIT_MPH: *s = (tape_scale){ 20, 10, 5, 4.5f, 0 }; break;
    case SPEED_UNIT_KMH:
    default:             *s = (tape_scale){ 20, 10, 5, 4.0f, 0 }; break;
    }
}

static void alt_scale_for(int unit, tape_scale *s) {
    if (unit == ALT_UNIT_FT) *s = (tape_scale){ 100, 50, 10, 0.9f, 1 };
    else *s = (tape_scale){ 10, 5, 1, 5.0f, 1 };
}

static const char *speed_unit_text(int unit) {
    switch (unit) {
    case SPEED_UNIT_KMH: return "KM/H";
    case SPEED_UNIT_MPH: return "MPH";
    case SPEED_UNIT_MS:  return "M/S";
    case SPEED_UNIT_FTS: return "FT/S";
    default: return "";
    }
}

static const char *alt_unit_text(int unit) {
    if (unit == ALT_UNIT_M) return "M";
    if (unit == ALT_UNIT_FT) return "FT";
    return "";
}

static void format_alt_value(char *buf, size_t n, int32_t d100, int dec) {
    int neg = d100 < 0;
    uint32_t a = neg ? (uint32_t)(-d100) : (uint32_t)d100;
    int ip = (int)(a / 100u), fp = (int)(a % 100u);
    if (dec <= 0) {
        int r = ip + (fp >= 50);
        snprintf(buf, n, "%s%d", (neg && r) ? "-" : "", r);
    } else if (dec == 1) {
        int t = ip * 10 + (fp + 5) / 10;
        snprintf(buf, n, "%s%d.%d", (neg && t) ? "-" : "", t / 10, t % 10);
    } else {
        snprintf(buf, n, "%s%d.%02d", (neg && a) ? "-" : "", ip, fp);
    }
}

/* The fixed pentagonal pointer on the outer edge of a vertical tape:
 * side < 0: on the left, tip pointing right at the scale (airspeed);
 * side > 0: on the right, tip pointing left at the scale (altitude). */
static void vpointer(canvas *c, int side, float line_x, float cy,
                     const char *value, float lh) {
    const float bh = 22.f, tip_len = 14.f, body_w = 88.f;
    float tip_x, shoulder_x, far_x;
    if (side < 0) {
        tip_x = line_x - 2.f;
        shoulder_x = tip_x - tip_len;
        far_x = shoulder_x - body_w;
    } else {
        tip_x = line_x + 2.f;
        shoulder_x = tip_x + tip_len;
        far_x = shoulder_x + body_w;
    }
    float vx[5] = { tip_x, shoulder_x, far_x, far_x, shoulder_x };
    float vy[5] = { cy, cy - bh, cy - bh, cy + bh, cy + bh };
    ink fill = HUD;
    fill.a = HUD.a * 0.30f;
    fill_poly(c, vx, vy, 5, &fill);
    poly_outline(c, vx, vy, 5, 2.7f);
    float bx = (shoulder_x + far_x) * 0.5f, maxw = body_w - 10.f;
    text_center_fit(c, bx, cy, value, lh, maxw);
}

static void vertical_tape(canvas *c, float digits_cx, float line_x, int pointer_side, int flip_y,
                          int valid, float value, const tape_scale *sc,
                          const char *value_text, float lh) {
    const float cy = (float)CARD_H * 0.5f, half = 238.f;
    const float top = cy - half, bottom = cy + half;
    const float tick_dir = pointer_side < 0 ? 1.f : -1.f;   /* ticks and labels point inward */
    const float y_sign = flip_y ? 1.f : -1.f;
    stroke(c, line_x, top, line_x, bottom, 2.5f);
    if (valid) {
        const float ppu = sc->px_per_unit;
        const float gh = lh * 0.76f;
        long i0 = (long)floorf((value - half / ppu) / (float)sc->minor_step);
        long i1 = (long)ceilf((value + half / ppu) / (float)sc->minor_step);
        for (long i = i0; i <= i1; i++) {
            long t = i * (long)sc->minor_step;
            if (!sc->allow_negative && t < 0) continue;
            float y = cy + y_sign * ((float)t - value) * ppu;
            if (y < top - 0.5f || y > bottom + 0.5f) continue;
            int is_label = (t % sc->label_step == 0);
            int is_major = (t % sc->major_step == 0);
            float len = is_label ? 16.f : is_major ? 11.f : 6.f;
            stroke(c, line_x, y, line_x + tick_dir * len, y, is_label ? 2.5f : 2.1f);
            if (!is_label) continue;
            if (y < top + gh * 0.45f || y > bottom - gh * 0.45f) continue;
            char txt[24];
            snprintf(txt, sizeof txt, "%ld", t);
            text_center(c, digits_cx, y, txt, gh);
        }
    } else {
        for (int i = -8; i <= 8; i++) {
            if (!i) continue;
            float y = cy + (float)i * 28.f;
            int major = (i % 4 == 0);
            stroke(c, line_x, y, line_x + tick_dir * (major ? 16.f : 8.f), y, major ? 2.5f : 2.1f);
        }
    }
    vpointer(c, pointer_side, line_x, cy, value_text, lh);
}

/* Fixed pentagon above the heading scale, tip pointing down at the current heading;
 * the ticks and numbers hang below the scale line, towards the middle of the HUD. */
static void hpointer(canvas *c, float cx, float line_y, const char *value, float lh) {
    float tip_y = line_y - 2.f, shoulder_y = line_y - 16.f, body_top = line_y - 56.f;
    const float hw = 44.f;
    float vx[5] = { cx, cx + hw, cx + hw, cx - hw, cx - hw };
    float vy[5] = { tip_y, shoulder_y, body_top, body_top, shoulder_y };
    ink fill = HUD;
    fill.a = HUD.a * 0.30f;
    fill_poly(c, vx, vy, 5, &fill);
    poly_outline(c, vx, vy, 5, 2.7f);
    float maxw = hw * 2.f - 12.f;
    float body_mid = (body_top + shoulder_y) * 0.5f;
    text_center_fit(c, cx, body_mid, value, lh, maxw);
}

static void heading_tape(canvas *c, int valid, float hdg, const char *value, float lh) {
    const float cx = (float)CARD_W * 0.5f, line_y = 106.f, half_w = 260.f;
    const float ppd = 5.0f, gh = lh * 0.80f;
    stroke(c, cx - half_w, line_y, cx + half_w, line_y, 2.5f);
    if (valid) {
        float span = half_w / ppd;
        int base = (int)floorf((hdg - span) / 5.f) * 5;
        int end = (int)ceilf((hdg + span) / 5.f) * 5;
        for (int t = base; t <= end; t += 5) {
            float dx = ((float)t - hdg) * ppd;
            if (dx < -half_w - 0.5f || dx > half_w + 0.5f) continue;
            float x = cx + dx;
            int wrap = ((t % 360) + 360) % 360;
            int major = (wrap % 30 == 0);
            float len = major ? 16.f : 9.f;
            stroke(c, x, line_y, x, line_y + len, major ? 2.5f : 2.1f);
            if (!major) continue;
            if (x < cx - half_w + gh * 0.2f || x > cx + half_w - gh * 0.2f) continue;
            char txt[8];
            const char *label = txt;
            if (wrap == 0) label = "N";
            else if (wrap == 90) label = "E";
            else if (wrap == 180) label = "S";
            else if (wrap == 270) label = "W";
            else snprintf(txt, sizeof txt, "%d", wrap);
            text_center(c, x, line_y + 40.f, label, gh);
        }
    } else {
        for (int i = -5; i <= 5; i++) {
            if (!i) continue;
            float x = cx + (float)i * 42.f;
            int major = (i % 2 == 0);
            stroke(c, x, line_y, x, line_y + (major ? 16.f : 9.f), major ? 2.5f : 2.1f);
        }
    }
    hpointer(c, cx, line_y, value, lh);
}

/* HUD style: thin white lines, rungs that reach towards the edges with a small tick at their
 * inner end pointing at the horizon, small numbers just outside the outer ends, and the fixed
 * waterline symbol (a circle on a line, with a tick above it) in the middle. */
static void render(uint32_t *px, float pitch, float roll, int proj_idx, int angle, int span, int width, int opacity, int labels,
                   int gauges, int batt, int thr, const tape_view *tv, int tapes, const tape_anim *anim,
                   uint64_t *clear_bits) {
    canvas c = { px, CARD_W, CARD_H, 0, 0, 1.f };
    /* Keep the reusable picture transparent without rewriting all 4 MB every frame: clear only
     * the 16-pixel blocks the previous frame actually touched in this buffer. */
    if (clear_bits) {
        for (int y = 0; y < CARD_H; y++) {
            uint64_t bits = clear_bits[y];
            while (bits) {
                int b = __builtin_ctzll(bits);
                uint64_t run = bits >> b;
                int len = (run == ~0ULL) ? 64 : __builtin_ctzll(~run);
                uint64_t mask = (len == 64) ? ~0ULL : ((1ULL << len) - 1ULL);
                int x0 = b * 16, x1 = (b + len) * 16;
                if (x1 > CARD_W) x1 = CARD_W;
                if (x1 > x0)
                    memset(px + (size_t)y * (size_t)CARD_W + (size_t)x0, 0, (size_t)(x1 - x0) * 4u);
                bits &= ~(mask << b);
            }
        }
    }
    memset(g_row_bits, 0, sizeof g_row_bits);
    g_alpha = (float)(opacity < 10 ? 10 : opacity > 100 ? 100 : opacity) / 100.f;
    for (int i = 0; i < 256; i++) {
        unsigned a = (unsigned)((float)i * g_alpha + 0.5f);
        g_hud_cov[i] = (uint8_t)(a > 255u ? 255u : a);
    }
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    if (tint < 0 || tint >= TINT_COUNT) tint = TINT_WHITE;
    HUD.r = (float)TINTS[tint].r / 255.f;
    HUD.g = (float)TINTS[tint].g / 255.f;
    HUD.b = (float)TINTS[tint].b / 255.f;
    HUD.r8 = TINTS[tint].r;
    HUD.g8 = TINTS[tint].g;
    HUD.b8 = TINTS[tint].b;
    if (proj_idx < 0 || proj_idx >= PROJ_COUNT) proj_idx = PROJ_FALLBACK;

    const float k_rad = 0.01745329252f;
    const float vhalf = PROJECTIONS[proj_idx].vfov * 0.5f * k_rad;
    const float tanv = tanf(vhalf);
    const float rad = -roll * k_rad;
    frame f = { (float)CARD_W * 0.5f, (float)CARD_H * 0.5f, sinf(rad), cosf(rad) };
    const float half_w = (float)CARD_W * 0.5f;
    const float half_h = (float)CARD_H * 0.5f;
    const float gw = 13.f;                     /* seven-segment fallback digits */
    const float lh = label_height();           /* the OSD's own text size */
    const float gap = 62.f;                    /* the 0 line's hole around the W symbol */
    const float rung_gap = gap * 2.f;          /* the rungs leave twice that space */
    const float widest = half_w - 56.f;        /* room for the numbers outside */
    float len = widest * (float)(width < 10 ? 10 : width > 100 ? 100 : width) / 100.f;
    if (len < rung_gap + 40.f) len = rung_gap + 40.f;
    const float tick = 15.f;                   /* the claw at each rung's inner end */
    const float th = 5.f;

    /* The aircraft's pitch is positive nose-up; the camera uptilt lifts the optical axis, so
     * both the ladder's horizon and its rungs move by (pitch + uptilt) on screen. */
    const float eff = pitch + (float)angle;
    /* the labelled rungs only: every 10 degrees */
    int p0 = (int)ceilf((eff - (float)span) / 10.f) * 10;
    int p1 = (int)floorf((eff + (float)span) / 10.f) * 10;
    for (int p = p0; p <= p1; p += 10) {
        if (p == 0) continue;
        float ly = tanf((eff - (float)p) * k_rad) / tanv * half_h;
        if (!isfinite(ly) || fabsf(ly) > half_h - (lh * 0.5f + 4.f)) continue;
        if (p < 0) {
            rung_dashed(&c, &f, -rung_gap, -len, ly, th);
            rung_dashed(&c, &f, rung_gap, len, ly, th);
        } else {
            rung(&c, &f, -len, -rung_gap, ly, th);
            rung(&c, &f, rung_gap, len, ly, th);
        }
        /* the claw points at the horizon: down for rungs above it, up for those below */
        float d = p > 0 ? tick : -tick;
        float ax, ay, bx, by;
        project(&f, -rung_gap, ly, &ax, &ay);
        project(&f, -rung_gap, ly + d, &bx, &by);
        stroke(&c, ax, ay, bx, by, th);
        project(&f, rung_gap, ly, &ax, &ay);
        project(&f, rung_gap, ly + d, &bx, &by);
        stroke(&c, ax, ay, bx, by, th);
        if (labels) {
            char text[8];
            snprintf(text, sizeof text, "%d", p);
            float tw = label_width(text, lh);
            float at = len + 10.f + tw * 0.5f;
            float ty = ly;                     /* centred on the rung itself */
            label(&c, &f, text, at, ty, gw, lh);
            label(&c, &f, text, -at, ty, gw, lh);
        }
    }

    /* the 0° line: it is the ladder's own horizon, so it scrolls with the pitch (the flight-path
     * symbol stays at the centre). Its middle gap is half the rungs' (closer in than they are),
     * it reaches another 10% further out, and each outer end carries a downward tick */
    const float hly = tanf(eff * k_rad) / tanv * half_h;
    if (isfinite(hly) && fabsf(hly) <= half_h - 4.f) {
        float hlen = len * 1.10f * 1.10f * 0.95f;   /* the rungs' span +10%, +10%, now -5% */
        if (hlen > half_w - 6.f) hlen = half_w - 6.f;
        const float hgap = rung_gap * 0.5f;
        rung(&c, &f, -hlen, -hgap, hly, th);
        rung(&c, &f, hgap, hlen, hly, th);
        for (int side = -1; side <= 1; side += 2) {
            float ax, ay, bx, by;
            project(&f, (float)side * hlen, hly, &ax, &ay);
            project(&f, (float)side * hlen, hly + tick, &bx, &by);
            stroke(&c, ax, ay, bx, by, th);
        }
    }

    /* the fixed flight-path symbol: a line with a W-shaped wiggle in it, as on the HUD */
    float cx = half_w, cy = half_h;
    const float w = 12.f, dip = 10.f, tail = 23.f;
    float pts[7][2] = {
        { cx - tail, cy }, { cx - w, cy }, { cx - w * 0.5f, cy + dip }, { cx, cy },
        { cx + w * 0.5f, cy + dip }, { cx + w, cy }, { cx + tail, cy }
    };
    for (int i = 1; i < 7; i++)
        stroke(&c, pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1], th);

    /* F-16 style scrolling tapes: airspeed left, altitude right, heading across the top.
     * The values arrive already interpolated and filtered at the panel cadence; a tape
     * without a readout shows its fixed pointer with dashes rather than stale numbers.
     * Animation draws each tape through a translated and faded copy of the canvas. */
    if (!anim || !anim->hidden) {
        char tape_text[32];
        tape_scale sc;
        canvas tc = c;
        if (anim) tc.fade = anim->fade;
        if (tapes & HUD_SPEED) {
            int spd_ok = tv && tv->speed_ok;
            int spd_unit = tv ? tv->speed_unit : SPEED_UNIT_UNKNOWN;
            float spd = tv ? tv->speed : 0.f;
            speed_scale_for(spd_unit, &sc);
            if (spd_ok) snprintf(tape_text, sizeof tape_text, "%d", (int)lrintf(spd));
            tc.dx = anim ? (int)lrintf(anim->speed_dx) : 0;
            tc.dy = 0;
            vertical_tape(&tc, 162.f, 120.f, -1, 0, spd_ok, spd, &sc,
                          spd_ok ? tape_text : "---", lh);
        }
        if (tapes & HUD_ALT) {
            int alt_ok = tv && tv->alt_ok;
            int alt_dec = tv ? tv->alt_dec : 0;
            int alt_unit = tv ? tv->alt_unit : ALT_UNIT_UNKNOWN;
            float alt = tv ? tv->alt : 0.f;
            alt_scale_for(alt_unit, &sc);
            if (alt_ok) format_alt_value(tape_text, sizeof tape_text, tv->alt_d100, alt_dec);
            tc.dx = anim ? (int)lrintf(anim->alt_dx) : 0;
            tc.dy = 0;
            vertical_tape(&tc, 784.f, 838.f, 1, 0, alt_ok, alt, &sc,
                          alt_ok ? tape_text : "---", lh);
        }
        if (tapes & HUD_HDG) {
            int hdg_ok = tv && tv->hdg_ok;
            float hdg = tv ? tv->hdg : 0.f;
            if (hdg_ok) {
                int hdg_show = (int)lrintf(hdg) % 360;
                if (hdg_show < 0) hdg_show += 360;
                snprintf(tape_text, sizeof tape_text, "%03d", hdg_show);
            }
            tc.dx = 0;
            tc.dy = anim ? (int)lrintf(anim->hdg_dy) : 0;
            heading_tape(&tc, hdg_ok, hdg, hdg_ok ? tape_text : "---", lh);
        }
    }

    /* Battery (voltage) and throttle bars: their percentage label sits on the same level as
     * the lower end of the vertical speed/altitude tapes. */
    if (gauges) {
        const float tape_bottom = (float)CARD_H * 0.5f + 238.f;
        const float gy1 = tape_bottom - (lh * 0.5f + 8.f), gy0 = gy1 - 132.f;
        gauge(&c, 60.f, gy0, gy1, batt, 0);
        gauge(&c, 898.f, gy0, gy1, thr, 1);
    }
    if (clear_bits) memcpy(clear_bits, g_row_bits, sizeof g_row_bits);
}

/* ---- the overlay card (core.display's overlay file) ------------------------ */

/* core.display watches run/display/overlay (a tg_popup_hdr followed by CARD_W*CARD_H
 * premultiplied BGRA pixels) and shows it while this process holds flock(LOCK_EX) on
 * run/display/overlay.lock. A new placement is a new file renamed over the old one. */
static struct {
    int lock_fd;
    int fd;
    tg_popup_hdr *map;
    size_t len;
    char path[256];
    char lock_path[256];
    char tmp_path[256];
} g_ov = { .lock_fd = -1, .fd = -1 };

static uint32_t *g_frame;
static uint64_t g_frame_prev_bits[CARD_H];

static void overlay_init_paths(void) {
    if (g_ov.path[0]) return;
    snprintf(g_ov.path, sizeof g_ov.path, "%s/%s", TG_PATH_RUN, TG_FILE_OVERLAY);
    snprintf(g_ov.lock_path, sizeof g_ov.lock_path, "%s/%s", TG_PATH_RUN, TG_FILE_OVERLAY_LOCK);
    snprintf(g_ov.tmp_path, sizeof g_ov.tmp_path, "%s.%d.tmp", g_ov.path, (int)getpid());
}

static int overlay_begin(void) {
    overlay_init_paths();
    if (g_ov.map) return 0;
    int lock_fd = open(g_ov.lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock_fd < 0) return -1;
    if (flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
        close(lock_fd);
        return -1;
    }
    unlink(g_ov.tmp_path);
    int fd = open(g_ov.tmp_path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    size_t len = sizeof(tg_popup_hdr) + (size_t)CARD_W * (size_t)CARD_H * 4u;
    if (fd < 0 || ftruncate(fd, (off_t)len) < 0) {
        if (fd >= 0) close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    tg_popup_hdr *map = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    memset(map, 0, sizeof *map);
    map->magic = TG_POPUP_MAGIC;
    map->x = CARD_X;
    map->y = CARD_Y;
    map->w = CARD_W;
    map->h = CARD_H;
    if (rename(g_ov.tmp_path, g_ov.path) < 0) {
        munmap(map, len);
        close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    __atomic_store_n(&g_visible_us, 0, __ATOMIC_RELEASE);
    g_ov.lock_fd = lock_fd;
    g_ov.fd = fd;
    g_ov.map = map;
    g_ov.len = len;
    return 0;
}

/* Same one-writer seqlock and premultiplied pixels as tg_popup_write_card.
 * Include the last published footprint to erase pixels that moved away. */
static unsigned overlay_write(const uint32_t *px) {
    static uint64_t previous[CARD_H];
    tg_popup_hdr *h = g_ov.map;
    if (!h) return 0;
    uint32_t seq = __atomic_load_n(&h->seq, __ATOMIC_RELAXED);
    if (!seq) {
        tg_popup_write_card(h, px, CARD_W, 0);
        memcpy(previous, g_frame_prev_bits, sizeof previous);
        return CARD_W * CARD_H;
    }
    __atomic_store_n(&h->seq, seq + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    uint32_t *dst = tg_popup_pixels(h);
    int x0 = CARD_W, y0 = CARD_H, x1 = 0, y1 = 0;
    for (int y = 0; y < CARD_H; ++y) {
        uint64_t bits = previous[y] | g_frame_prev_bits[y];
        previous[y] = g_frame_prev_bits[y];
        for (; bits; bits &= bits - 1) {
            int start = __builtin_ctzll(bits) * 16;
            for (int x = start; x < start + 16 && x < CARD_W; ++x) {
                size_t i = (size_t)y * CARD_W + x;
                uint32_t p = px[i], alpha = p >> 24;
                if (!alpha) p = 0;
                else if (alpha != 255) {
                    uint32_t r = (((p >> 16) & 255) * alpha + 127) / 255;
                    uint32_t g = (((p >> 8) & 255) * alpha + 127) / 255;
                    uint32_t b = ((p & 255) * alpha + 127) / 255;
                    p = (alpha << 24) | (r << 16) | (g << 8) | b;
                }
                if (dst[i] == p) continue;
                dst[i] = p;
                if (x < x0) x0 = x;
                if (x >= x1) x1 = x + 1;
                if (y < y0) y0 = y;
                y1 = y + 1;
            }
        }
    }
    if (x1 > x0) {
        h->dx0 = x0; h->dx1 = x1; h->dy0 = y0; h->dy1 = y1;
        seq += 2;
        if (!seq) seq = 2;
    }
    __atomic_store_n(&h->seq, seq, __ATOMIC_RELEASE);
    return x1 > x0 ? (unsigned)((x1 - x0) * (y1 - y0)) : 0;
}

static void overlay_end(void) {
    __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_visible_us, 0, __ATOMIC_RELEASE);
    if (g_ov.map) {
        munmap(g_ov.map, g_ov.len);
        g_ov.map = NULL;
    }
    if (g_ov.fd >= 0) {
        close(g_ov.fd);
        g_ov.fd = -1;
    }
    if (g_ov.lock_fd >= 0) {
        unlink(g_ov.path);
        close(g_ov.lock_fd);
        g_ov.lock_fd = -1;
    }
}

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static long long now_ms(void) { return (long long)(now_us() / 1000u); }

static void sleep_ms(int ms) {
    struct timespec ts = { ms / 1000, (long)(ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {}
}

/* ---- the aircraft: the flight controller's OSD readout ---------------------- */

/* The message as dji_glasses' client receives it: 0x14 bytes of header, then the payload. */
typedef struct __attribute__((packed)) {
    uint32_t msg_id;
    uint16_t dst_machine, dst_host;
    uint16_t attrib, pad0;
    uint16_t seq, pad1;
    uint32_t len;
    uint8_t data[];
} duss_ev;

/* dji_glasses hands every display-port message (the FC's OSD canvas, command set 0x4e id 0x12) to
 * DisplayPortProcess. This library is preloaded before libapp_util.so, so this definition wins in
 * its PLT: we keep a copy of the canvas on the side and let DJI's function draw it. The FC prints
 * its attitude into that canvas - a signed decimal for pitch and one for roll, each after a label
 * glyph - which is the only aircraft attitude that reaches the goggles on an air unit driven by a
 * Betaflight/INAV flight controller. */
#define OSD_ROWS 24
#define OSD_COLS 64
#define OSD_CMD_WRITE 3                /* [3][row][col][attribute][text...] */
#define OSD_CMD_CLEAR 2
#define OSD_PITCH_LABEL 0x15           /* SYM_PITCH (Betaflight osd_symbols.h) */
#define OSD_ROLL_LABEL 0x14            /* SYM_ROLL */
#define OSD_SPEED_LABEL 0x70           /* SYM_SPEED, before the GPS speed number */
#define OSD_ALTITUDE_LABEL 0x7F        /* SYM_ALTITUDE, before the altitude number */
#define OSD_THR_LABEL 0x04             /* SYM_THR, before the throttle percentage */
#define OSD_HEADING_ARROW_MIN 0x60     /* SYM_ARROW_SOUTH .. SYM_ARROW_16 precede the 3-digit heading */
#define OSD_HEADING_ARROW_MAX 0x6F
#define OSD_HEADING_BAR_MIN 0x18       /* SYM_HEADING_N .. SYM_HEADING_LINE: compass-bar glyphs */
#define OSD_HEADING_BAR_MAX 0x1D
#define OSD_UNIT_M 0x0C                /* SYM_M */
#define OSD_UNIT_FT 0x0F               /* SYM_FT */
#define OSD_UNIT_KM 0x7D               /* SYM_KM (older speed unit glyphs) */
#define OSD_UNIT_MILES 0x7E            /* SYM_MILES */
#define OSD_UNIT_FTPS 0x99             /* SYM_FTPS */
#define OSD_UNIT_MPH 0x9D              /* SYM_MPH */
#define OSD_UNIT_KPH 0x9E              /* SYM_KPH */
#define OSD_UNIT_MPS 0x9F              /* SYM_MPS */
#define DP_SYM "DisplayPortProcess"
typedef int (*dp_fn)(void *, duss_ev *, void *);

static pthread_mutex_t g_osd_mu = PTHREAD_MUTEX_INITIALIZER;
static uint8_t g_osd[OSD_ROWS][OSD_COLS];
/* Cache parsed rows. A delta stream can leave an unchanged field untouched
 * until CLEAR. Age absent fields from their removal, and the entire canvas
 * from the last WRITE. All reader-visible fields travel in one snapshot. */
enum { ROW_PITCH = 64, ROW_ROLL = 128 };
static telemetry g_rows[OSD_ROWS], g_latest;
static uint64_t g_missing[6];
static pthread_cond_t g_input_cv = PTHREAD_COND_INITIALIZER;
static void *g_rc;                     /* DeviceRCgChannelValue (the sticks) */
#define BATT_EMPTY 2.5f
#define BATT_FULL 4.2f

/* The throttle stick, in percent, from the same RC channel object DJI's own stick gauge uses. */
static int rc_throttle(void) {
    if (!g_rc) return -1;
    int v = *(const int *)((const char *)g_rc + 0x30);   /* CH2 */
    return v < 0 ? 0 : v > 100 ? 100 : v;
}
static dp_fn g_real_dp;

/* " 02.2" or "-10.1": the FC prints a signed decimal in five cells. */
static int osd_number(int row, int col, float *out) {
    char b[12];
    int n = 0;
    for (int i = 0; i < (int)sizeof b - 1 && col + i < OSD_COLS; i++) {
        uint8_t ch = g_osd[row][col + i];
        if (ch < 0x20 || ch > 0x7e) break;
        b[n++] = (char)ch;
    }
    b[n] = 0;
    char *end;
    float v = strtof(b, &end);
    if (end == b) return 0;
    *out = v;
    return 1;
}

/* g_osd_mu held: read a signed decimal starting at or after column start. Returns 1 when at
 * least one digit was read, advances *end_col past the digits and reports decimal places. */
static int osd_scan_number(int row, int start, int *end_col, float *out, int *decimals) {
    int col = start, n = 0, digits = 0, frac = 0;
    char b[24];
    while (col < OSD_COLS && g_osd[row][col] == ' ') col++;
    if (col < OSD_COLS && (g_osd[row][col] == '-' || g_osd[row][col] == '+')) {
        b[n++] = (char)g_osd[row][col++];
    }
    while (col < OSD_COLS && g_osd[row][col] >= '0' && g_osd[row][col] <= '9') {
        if (n < (int)sizeof b - 1) b[n++] = (char)g_osd[row][col];
        digits++;
        col++;
    }
    if (digits && col + 1 < OSD_COLS && g_osd[row][col] == '.' &&
        g_osd[row][col + 1] >= '0' && g_osd[row][col + 1] <= '9') {
        if (n < (int)sizeof b - 1) b[n++] = '.';
        col++;
        while (col < OSD_COLS && g_osd[row][col] >= '0' && g_osd[row][col] <= '9') {
            if (n < (int)sizeof b - 1) b[n++] = (char)g_osd[row][col];
            frac++;
            col++;
        }
    }
    if (!digits) return 0;
    b[n] = 0;
    *out = strtof(b, NULL);
    *decimals = frac;
    *end_col = col;
    return 1;
}

static int speed_unit_from_symbol(uint8_t sym) {
    switch (sym) {
    case OSD_UNIT_KPH: case OSD_UNIT_KM: return SPEED_UNIT_KMH;
    case OSD_UNIT_MPH: case OSD_UNIT_MILES: return SPEED_UNIT_MPH;
    case OSD_UNIT_MPS: return SPEED_UNIT_MS;
    case OSD_UNIT_FTPS: return SPEED_UNIT_FTS;
    default: return SPEED_UNIT_UNKNOWN;
    }
}

static int alt_unit_from_symbol(uint8_t sym) {
    if (sym == OSD_UNIT_M) return ALT_UNIT_M;
    if (sym == OSD_UNIT_FT) return ALT_UNIT_FT;
    return ALT_UNIT_UNKNOWN;
}

/* g_osd_mu held: pull the values out of the canvas we just updated. */
static void parse_row(int row) {
    telemetry result = {0};
    int have_pitch = 0, have_roll = 0;
    float p = 0.f, r = 0.f;
    int have_speed = 0, speed = 0, speed_unit = SPEED_UNIT_UNKNOWN;
    int have_alt = 0, alt_unit = ALT_UNIT_UNKNOWN, alt_dec = 0;
    float alt_val = 0.f;
    int have_hdg = 0, hdg = 0;
    for (int col = 0; col + 1 < OSD_COLS; col++) {
        uint8_t ch = g_osd[row][col];
        if (ch == OSD_PITCH_LABEL && !have_pitch) {
            if (osd_number(row, col + 1, &p) && p >= -90.f && p <= 90.f) have_pitch = 1;
        } else if (ch == OSD_ROLL_LABEL && !have_roll) {
            if (osd_number(row, col + 1, &r) && r >= -180.f && r <= 180.f) have_roll = 1;
        } else if (ch == OSD_SPEED_LABEL && !have_speed) {
            /* Betaflight: "%c%3d%c" -> SYM_SPEED, optional leading spaces, digits, unit glyph. */
            int end = 0, dec = 0;
            float v = 0.f;
            if (osd_scan_number(row, col + 1, &end, &v, &dec) && v >= 0.f && v <= 999.f) {
                int uc = end;
                while (uc < OSD_COLS && g_osd[row][uc] == ' ') uc++;
                uint8_t unit = uc < OSD_COLS ? g_osd[row][uc] : 0;
                speed = (int)lrintf(v);
                speed_unit = speed_unit_from_symbol(unit);
                have_speed = 1;
            }
        } else if (ch == OSD_ALTITUDE_LABEL && !have_alt) {
            /* Betaflight osdPrintFloat: SYM_ALTITUDE, optional '-', digits[.dec], unit glyph. */
            int end = 0, dec = 0;
            float v = 0.f;
            if (osd_scan_number(row, col + 1, &end, &v, &dec) && v >= -10000.f && v <= 100000.f) {
                if (dec > 2) dec = 2;
                int uc = end;
                while (uc < OSD_COLS && g_osd[row][uc] == ' ') uc++;
                uint8_t unit = uc < OSD_COLS ? g_osd[row][uc] : 0;
                alt_val = v;
                alt_dec = dec;
                alt_unit = alt_unit_from_symbol(unit);
                have_alt = 1;
            }
        } else if (ch >= OSD_HEADING_ARROW_MIN && ch <= OSD_HEADING_ARROW_MAX && !have_hdg) {
            /* Betaflight numeric heading: direction arrow (0x60..0x6F) + "%03d". */
            if (col + 3 < OSD_COLS &&
                g_osd[row][col + 1] >= '0' && g_osd[row][col + 1] <= '9' &&
                g_osd[row][col + 2] >= '0' && g_osd[row][col + 2] <= '9' &&
                g_osd[row][col + 3] >= '0' && g_osd[row][col + 3] <= '9') {
                int v = (g_osd[row][col + 1] - '0') * 100 + (g_osd[row][col + 2] - '0') * 10 +
                        (g_osd[row][col + 3] - '0');
                if (v >= 0 && v <= 359) { hdg = v; have_hdg = 1; }
            }
        }
    }
    /* the pack voltage: the number just before the 'V' unit glyph */
    for (int col = 1; col < OSD_COLS; col++) {
        if (g_osd[row][col] != 0x06) continue;
        int e = col, b = col;
        while (b > 0) {
            uint8_t ch = g_osd[row][b - 1];
            if ((ch >= '0' && ch <= '9') || ch == '.') b--;
            else break;
        }
        char t[12];
        int n = e - b;
        if (n > 0 && n < (int)sizeof t) {
            memcpy(t, &g_osd[row][b], (size_t)n);
            t[n] = 0;
            float v = strtof(t, NULL);
            if (v >= 1.f && v <= 6.f) {
                int pct = (int)((v - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY) * 100.f + 0.5f);
                result.fields |= HUD_BATT;
                result.batt = pct < 0 ? 0 : pct > 100 ? 100 : pct;
            }
        }
    }
    /* the throttle: its icon glyph followed by a right-aligned number */
    for (int col = 0; col + 1 < OSD_COLS; col++) {
        if (g_osd[row][col] != OSD_THR_LABEL) continue;
        char t[8];
        int n = 0;
        for (int i = 1; i < 6 && col + i < OSD_COLS && n < (int)sizeof t - 1; i++) {
            uint8_t ch = g_osd[row][col + i];
            if (ch != ' ' && (ch < '0' || ch > '9')) break;
            t[n++] = (char)ch;
        }
        t[n] = 0;
        char *end = t;
        long v = strtol(t, &end, 10);
        if (end != t && v >= 0 && v <= 100) {
            result.fields |= HUD_THR;
            result.thr = (int)v;
        }
    }
    if (have_pitch) { result.fields |= ROW_PITCH; result.pitch = -p; }
    if (have_roll) { result.fields |= ROW_ROLL; result.roll = r; }
    if (have_speed) {
        result.fields |= HUD_SPEED;
        result.speed = speed;
        result.speed_unit = speed_unit;
    }
    if (have_alt) {
        result.fields |= HUD_ALT;
        result.alt_d100 = (int)lrintf(alt_val * 100.f);
        result.alt_unit = alt_unit;
        result.alt_dec = alt_dec;
    }
    if (have_hdg) { result.fields |= HUD_HDG; result.hdg = hdg; }
    g_rows[row] = result;
}

static void merge_rows(int written, uint64_t now) {
    telemetry t = g_latest;
    int seen = 0;
    float p = 0, r = 0;
    for (int i = 0; i < OSD_ROWS; ++i) {
        const telemetry *v = &g_rows[i];
        int add = v->fields & ~seen;
        if (add & ROW_PITCH) {
            p = v->pitch;
            if (i == written) t.pitch_at = now;
        }
        if (add & ROW_ROLL) {
            r = v->roll;
            if (i == written) t.roll_at = now;
        }
        if (add & HUD_SPEED) { t.speed = v->speed; t.speed_unit = v->speed_unit; }
        if (add & HUD_ALT) {
            t.alt_d100 = v->alt_d100;
            t.alt_dec = v->alt_dec;
            t.alt_unit = v->alt_unit;
        }
        if (add & HUD_HDG) t.hdg = v->hdg;
        if (v->fields & HUD_THR) t.thr = v->thr;
        if (v->fields & HUD_BATT) t.batt = v->batt;
        seen |= v->fields;
    }
    if ((seen & ROW_PITCH) && (seen & ROW_ROLL)) {
        t.pitch = p;
        t.roll = r;
        /* Unrelated canvas writes must not revive stale attitude. */
        t.at = t.pitch_at > t.roll_at ? t.pitch_at : t.roll_at;
        seen |= HUD_ATT;
    }
    for (unsigned i = 0; i < 6; ++i) {
        int bit = 1 << i;
        if (seen & bit) { t.fields |= bit; g_missing[i] = 0; }
        else if (!g_missing[i]) g_missing[i] = now;
    }
    g_latest = t;
}

static uint64_t g_last_write;
static void reset_canvas(void) {
    memset(g_osd, ' ', sizeof g_osd);
    memset(g_rows, 0, sizeof g_rows);
}

static void osd_feed(duss_ev *ev) {
    if (!ev || !ev->len) return;
    const uint8_t *d = ev->data;
    if (d[0] != OSD_CMD_CLEAR && (d[0] != OSD_CMD_WRITE || ev->len <= 4 ||
        d[1] >= OSD_ROWS || d[2] >= OSD_COLS)) return;
    pthread_mutex_lock(&g_osd_mu);
    uint64_t now = now_us();
    if (!g_last_write || now - g_last_write > OSD_STALE_US) {
        reset_canvas();
        memset(&g_latest, 0, sizeof g_latest);
        memset(g_missing, 0, sizeof g_missing);
    }
    if (d[0] == OSD_CMD_CLEAR) {
        reset_canvas();
    } else {
        int row = d[1], col = d[2];
        size_t n = ev->len - 4;
        if (n > (size_t)(OSD_COLS - col)) n = OSD_COLS - col;
        if (memcmp(&g_osd[row][col], d + 4, n)) {
            memcpy(&g_osd[row][col], d + 4, n);
            parse_row(row);
        }
        g_last_write = now;
    }
    merge_rows(d[0] == OSD_CMD_WRITE ? d[1] : -1, now);
    ++g_latest.count;
    pthread_cond_signal(&g_input_cv);
    pthread_mutex_unlock(&g_osd_mu);
}

static telemetry osd_snapshot(void) {
    pthread_mutex_lock(&g_osd_mu);
    telemetry t = g_latest;
    uint64_t now = now_us();
    if (!g_last_write || now - g_last_write > OSD_STALE_US) t.fields = 0;
    for (unsigned i = 0; i < 6; ++i)
        if (g_missing[i] && now - g_missing[i] > STALE_US) t.fields &= ~(1 << i);
    if (now - t.pitch_at > STALE_US || now - t.roll_at > STALE_US) t.fields &= ~HUD_ATT;
    pthread_mutex_unlock(&g_osd_mu);
    return t;
}

/* Wake on new samples. Bound the wait for visibility, config and timeout checks. */
static void wait_input(uint32_t count) {
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_nsec += 16000000L;
    if (until.tv_nsec >= 1000000000L) { ++until.tv_sec; until.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&g_osd_mu);
    if (count == g_latest.count && !__atomic_load_n(&g_stop, __ATOMIC_RELAXED))
        pthread_cond_timedwait(&g_input_cv, &g_osd_mu, &until);
    pthread_mutex_unlock(&g_osd_mu);
}

#define OSD_FWD_MAX 128

static int osd_digit(uint8_t c) { return c >= '0' && c <= '9'; }

static int osd_speed_unit_sym(uint8_t c) {
    switch (c) {
    case OSD_UNIT_KPH: case OSD_UNIT_KM:
    case OSD_UNIT_MPH: case OSD_UNIT_MILES:
    case OSD_UNIT_MPS: case OSD_UNIT_FTPS: return 1;
    default: return 0;
    }
}

static int osd_alt_unit_sym(uint8_t c) { return c == OSD_UNIT_M || c == OSD_UNIT_FT; }

/* A tape selected in the HUD settings owns its FC OSD element for as long as the mod is on:
 * the source element never shows through, not even while the HUD card is momentarily absent
 * (for example during Betaflight's arming screen) or Animation has the tape offscreen. */
static int configured_tape_mask(void) {
    if (!__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) return 0;
    int mask = 0;
    if (__atomic_load_n(&g_speed_tape, __ATOMIC_RELAXED)) mask |= HUD_SPEED;
    if (__atomic_load_n(&g_altitude_tape, __ATOMIC_RELAXED)) mask |= HUD_ALT;
    if (__atomic_load_n(&g_heading_tape, __ATOMIC_RELAXED)) mask |= HUD_HDG;
    return mask;
}

/* Mark the cells of a reconstructed row that belong to masked FC OSD elements. */
static void osd_mark_cells(uint8_t *hidden, int a, int b) {
    if (a < 0) a = 0;
    if (b > OSD_COLS) b = OSD_COLS;
    for (; a < b; a++) hidden[a] = 1;
}

static void osd_hidden_row(const uint8_t *row, int mask, uint8_t *hidden) {
    memset(hidden, 0, OSD_COLS);
    for (int col = 0; col < OSD_COLS; ) {
        uint8_t c = row[col];
        if ((mask & HUD_ATT) && (c == OSD_PITCH_LABEL || c == OSD_ROLL_LABEL)) {
            int end = col + 1, digits = 0;
            while (end < OSD_COLS) {
                uint8_t v = row[end];
                if (osd_digit(v)) { digits++; end++; }
                else if (v == ' ' || v == '+' || v == '-' || v == '.') end++;
                else break;
            }
            if (digits) { osd_mark_cells(hidden, col, end); col = end; continue; }
        } else if ((mask & HUD_THR) && c == OSD_THR_LABEL) {
            int end = col + 1, digits = 0;
            while (end < OSD_COLS && end <= col + 3 && (osd_digit(row[end]) || row[end] == ' ')) {
                if (osd_digit(row[end])) digits++;
                end++;
            }
            if (digits) { osd_mark_cells(hidden, col, end); col = end; continue; }
        } else if ((mask & HUD_SPEED) && c == OSD_SPEED_LABEL) {
            int end = col + 1;
            while (end < OSD_COLS && (row[end] == ' ' || row[end] == '+' || row[end] == '-' ||
                                      osd_digit(row[end]) || row[end] == '.')) end++;
            if (end < OSD_COLS && osd_speed_unit_sym(row[end])) end++;
            osd_mark_cells(hidden, col, end);
            col = end;
            continue;
        } else if ((mask & HUD_ALT) && c == OSD_ALTITUDE_LABEL) {
            int end = col + 1;
            while (end < OSD_COLS && row[end] == ' ') end++;
            if (end < OSD_COLS && (row[end] == '-' || row[end] == '+')) end++;
            while (end < OSD_COLS && (osd_digit(row[end]) || row[end] == '.')) end++;
            if (end < OSD_COLS && osd_alt_unit_sym(row[end])) end++;
            osd_mark_cells(hidden, col, end);
            col = end;
            continue;
        } else if ((mask & HUD_HDG) && c >= OSD_HEADING_ARROW_MIN && c <= OSD_HEADING_ARROW_MAX) {
            if (col + 3 < OSD_COLS && osd_digit(row[col + 1]) && osd_digit(row[col + 2]) &&
                osd_digit(row[col + 3])) {
                osd_mark_cells(hidden, col, col + 4);
                col += 4;
                continue;
            }
        } else if ((mask & HUD_HDG) && c >= OSD_HEADING_BAR_MIN && c <= OSD_HEADING_BAR_MAX) {
            int end = col + 1;
            while (end < OSD_COLS && row[end] >= OSD_HEADING_BAR_MIN && row[end] <= OSD_HEADING_BAR_MAX) end++;
            osd_mark_cells(hidden, col, end);
            col = end;
            continue;
        }
        col++;
    }
}

/* Blank the source OSD elements we replace with the HUD (pitch, roll, throttle, heading,
 * altitude, speed) in a write-string payload. A partial numeric update carries no label of its
 * own, so determine the hidden cells from the reconstructed row and blank any overlapping part
 * of this payload. Battery voltage and all other elements stay. */
static int osd_filter_write(uint8_t *d, uint32_t len) {
    int shown = __atomic_load_n(&g_presented, __ATOMIC_ACQUIRE);
    uint64_t visible = __atomic_load_n(&g_visible_us, __ATOMIC_ACQUIRE);
    uint64_t now = now_us();
    int mask = configured_tape_mask();
    if (shown && visible && now - visible <= 150000u &&
        now - __atomic_load_n(&g_last_present_us, __ATOMIC_ACQUIRE) <= STALE_US)
        mask |= shown & ~(HUD_SPEED | HUD_ALT | HUD_HDG);
    if (!mask || len <= 4 || d[1] >= OSD_ROWS || d[2] >= OSD_COLS) return 0;
    int row = d[1], col = d[2];
    size_t n = len - 4;
    if (n > (size_t)(OSD_COLS - col)) n = (size_t)(OSD_COLS - col);
    uint8_t raw[OSD_COLS], hidden[OSD_COLS];
    pthread_mutex_lock(&g_osd_mu);
    memcpy(raw, g_osd[row], OSD_COLS);
    pthread_mutex_unlock(&g_osd_mu);
    for (size_t j = 0; j < n; j++) raw[col + (int)j] = d[4 + j];
    osd_hidden_row(raw, mask, hidden);
    int changed = 0;
    for (size_t j = 0; j < n; j++) {
        if (hidden[col + (int)j] && d[4 + j] != ' ') {
            d[4 + j] = ' ';
            changed = 1;
        }
    }
    return changed;
}

/* Prepare the event DJI draws: the original event has already gone through osd_feed(); return a
 * sanitized copy (blanked source elements) when Hide OSD Sources is on, else NULL to forward
 * the original untouched. */
static duss_ev *osd_filter_event(duss_ev *ev, uint8_t *storage, size_t cap) {
    if (!ev || ev->len < 4 || ev->len > OSD_FWD_MAX) return NULL;
    if (!__atomic_load_n(&g_hide_sources, __ATOMIC_RELAXED) ||
        !__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) return NULL;
    if (ev->data[0] != OSD_CMD_WRITE) return NULL;
    if ((size_t)sizeof(duss_ev) + ev->len > cap) return NULL;
    memcpy(storage, ev, sizeof(duss_ev));
    duss_ev *fwd = (duss_ev *)storage;
    memcpy(fwd->data, ev->data, ev->len);
    if (!osd_filter_write(fwd->data, ev->len)) return NULL;
    return fwd;
}

/* Exported, and named after DJI's function: preloaded before libapp_util.so, this definition wins
 * in its PLT, so every display-port message lands here first. */
__attribute__((visibility("default")))
int tg_dp_process(void *client, duss_ev *ev, void *user) __asm__(DP_SYM);

__attribute__((visibility("default")))
int tg_dp_process(void *client, duss_ev *ev, void *user) {
    const int ready = __atomic_load_n(&g_mod_ready, __ATOMIC_ACQUIRE);
    int active = ready && __atomic_load_n(&g_enabled, __ATOMIC_RELAXED);
    if (active) osd_feed(ev);
    dp_fn real = __atomic_load_n(&g_real_dp, __ATOMIC_RELAXED);
    if (!real) {
        real = (dp_fn)dlsym(RTLD_NEXT, DP_SYM);
        __atomic_store_n(&g_real_dp, real, __ATOMIC_RELAXED);
    }
    if (!real) return 0;
    if (!active) return real(client, ev, user);
    uint8_t fwd_buf[sizeof(duss_ev) + OSD_FWD_MAX] __attribute__((aligned(8)));
    duss_ev *fwd = osd_filter_event(ev, fwd_buf, sizeof fwd_buf);
    return real(client, fwd ? fwd : ev, user);
}


/* ---- attitude interpolation ------------------------------------------------- */

/* Attitude updates arrive at the source's rate (the FC OSD readout or the 100 Hz head IMU),
 * while the overlay is rendered every FRAME_MS. Keep the last two samples and linearly
 * interpolate between them (with a roll wrap across +/-180 deg), delayed by one sample interval
 * so the ladder position changes on every rendered frame without overshooting. */
typedef struct {
    int valid;
    uint64_t t0, t1;
    float p0, r0, p1, r1;
} attitude_interp;

static void attitude_push(attitude_interp *s, float pitch, float roll, uint64_t t_us) {
    if (!s->valid) {
        s->valid = 1;
        s->t0 = s->t1 = t_us;
        s->p0 = s->p1 = pitch;
        s->r0 = s->r1 = roll;
        return;
    }
    if (t_us <= s->t1) {
        s->p1 = pitch;
        s->r1 = roll;
        return;
    }
    s->t0 = s->t1;
    s->p0 = s->p1;
    s->r0 = s->r1;
    s->t1 = t_us;
    s->p1 = pitch;
    s->r1 = roll;
    if (s->t1 - s->t0 > 500000u) {      /* a long gap: snap instead of sweeping */
        s->t0 = s->t1;
        s->p0 = s->p1;
        s->r0 = s->r1;
    }
}

static void attitude_sample(const attitude_interp *s, uint64_t t_us, float *pitch, float *roll) {
    if (!s->valid) {
        *pitch = 0.f;
        *roll = 0.f;
        return;
    }
    const uint64_t span = s->t1 - s->t0;
    if (!span) {
        *pitch = s->p1;
        *roll = s->r1;
        return;
    }
    float alpha = (float)((double)((int64_t)(t_us - s->t1)) / (double)span);
    if (alpha < 0.f) alpha = 0.f;
    if (alpha > 1.f) alpha = 1.f;
    *pitch = s->p0 + (s->p1 - s->p0) * alpha;
    float dr = s->r1 - s->r0;
    while (dr > 180.f) dr -= 360.f;
    while (dr < -180.f) dr += 360.f;
    float r = s->r0 + dr * alpha;
    while (r > 180.f) r -= 360.f;
    while (r < -180.f) r += 360.f;
    *roll = r;
}

/* One Euro filter on the interpolated attitude: at rest the cutoff is OE_MIN_CUTOFF
 * (strong noise suppression); as the angular rate grows the cutoff rises by OE_BETA * |rate|,
 * so fast maneuvers pass with little lag. Roll uses shortest-arc differences so a wrap across
 * +/-180 deg does not swing the ladder around. */
typedef struct {
    int valid;
    uint64_t t_us;
    float pitch, roll;              /* filtered angle, degrees */
    float prev_pitch, prev_roll;    /* last input, for the derivative */
    float d_pitch, d_roll;          /* filtered derivative, deg/s */
} attitude_smooth;

static float oe_alpha(float cutoff_hz, float dt) {
    if (cutoff_hz <= 0.f) return 1.f;
    const float tau = 1.f / (2.f * 3.14159265f * cutoff_hz);
    return dt / (dt + tau);
}

static float oe_wrap(float d) {
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}

static void attitude_smooth_reset(attitude_smooth *s) { s->valid = 0; }

static void attitude_smooth_step(attitude_smooth *s, float pitch, float roll, uint64_t t_us) {
    if (!s->valid) {
        s->valid = 1;
        s->t_us = t_us;
        s->pitch = s->prev_pitch = pitch;
        s->roll = s->prev_roll = roll;
        s->d_pitch = s->d_roll = 0.f;
        return;
    }
    if (t_us <= s->t_us) return;
    float dt = (float)(t_us - s->t_us) / 1000000.f;
    s->t_us = t_us;
    if (dt > 0.5f) {                    /* a long gap: snap instead of sweeping */
        s->pitch = s->prev_pitch = pitch;
        s->roll = s->prev_roll = roll;
        s->d_pitch = s->d_roll = 0.f;
        return;
    }
    const float ad = oe_alpha(OE_D_CUTOFF, dt);
    s->d_pitch += ((pitch - s->prev_pitch) / dt - s->d_pitch) * ad;
    s->d_roll += (oe_wrap(roll - s->prev_roll) / dt - s->d_roll) * ad;
    const float ap = oe_alpha(OE_MIN_CUTOFF + OE_BETA * fabsf(s->d_pitch), dt);
    const float ar = oe_alpha(OE_MIN_CUTOFF + OE_BETA * fabsf(s->d_roll), dt);
    s->pitch += (pitch - s->pitch) * ap;
    s->roll += oe_wrap(roll - s->roll) * ar;
    while (s->roll > 180.f) s->roll -= 360.f;
    while (s->roll < -180.f) s->roll += 360.f;
    s->prev_pitch = pitch;
    s->prev_roll = roll;
}

/* The goggles' panel refresh from /proc/display/timing (VOP 0, the active line). Returns 0
 * when the file or the active mode is not available; the caller then keeps 60 Hz. */
static double panel_refresh_hz(void) {
    FILE *fp = fopen("/proc/display/timing", "r");
    if (!fp) return 0.0;
    char line[512];
    double hz = 0.0;
    while (fgets(line, sizeof line, fp)) {
        if (strncmp(line, "VOP 0:", 6) != 0 || !strstr(line, "active")) continue;
        const char *p = strchr(line, ':');
        unsigned long long clk = 0;
        double fps = 0.0;
        if (p && sscanf(p + 1, "%llu %lf", &clk, &fps) == 2 && fps > 20.0 && fps < 240.0) hz = fps;
        break;
    }
    fclose(fp);
    return hz;
}

/* Advance the One Euro filter on the panel's fixed tick grid, sampling the interpolated source
 * at every tick. This makes the filter and its velocity estimate run at the panel rate (60 or
 * 100 Hz) instead of only when the UI publishes a card (~15-20 Hz). `t_us` is the latest time
 * the caller has data for; ticks are generated at exact multiples of `period_us` from the last
 * filter time, so the cadence does not drift with loop wakeups. */
static void attitude_clock(attitude_interp *att, attitude_smooth *sm, uint64_t period_us, uint64_t t_us) {
    if (!att->valid || period_us < 1000u) return;
    float p, r;
    if (!sm->valid) {
        attitude_sample(att, t_us, &p, &r);
        attitude_smooth_step(sm, p, r, t_us);
        return;
    }
    if (t_us <= sm->t_us) return;
    if (t_us - sm->t_us > 500000u) {       /* a long gap: snap instead of sweeping */
        attitude_sample(att, t_us, &p, &r);
        attitude_smooth_step(sm, p, r, t_us);
        return;
    }
    while (t_us >= sm->t_us + period_us) {
        const uint64_t tick = sm->t_us + period_us;
        attitude_sample(att, tick, &p, &r);
        attitude_smooth_step(sm, p, r, tick);
    }
}

/* The filtered attitude at an arbitrary render time: bring the canonical filter up to the
 * panel grid, then advance a copy over the remainder of the current tick. */
static void attitude_at(attitude_interp *att, attitude_smooth *sm, uint64_t period_us, uint64_t t_us,
                        float *pitch, float *roll) {
    attitude_clock(att, sm, period_us, t_us);
    float p, r;
    attitude_sample(att, t_us, &p, &r);
    attitude_smooth view = *sm;
    attitude_smooth_step(&view, p, r, t_us);
    *pitch = view.pitch;
    *roll = view.roll;
}


/* ---- scalar tape interpolation and smoothing: speed, altitude, heading ---- */

/* Same two-stage treatment as the pitch ladder: linear interpolation between source updates
 * on a one-sample delay, then a One Euro filter clocked on the panel's fixed tick grid. A
 * non-zero wrap (360 for heading) uses shortest-arc differences so 359<->0 does not spin the
 * tape or the filter the long way round. */
typedef struct {
    int valid;
    uint64_t t0, t1;
    float v0, v1;
} scalar_interp;

typedef struct {
    int valid;
    uint64_t t_us;
    float v, prev, d;
} scalar_smooth;

typedef struct {
    scalar_interp in;
    scalar_smooth sm;
    float wrap;
} scalar_track;

static float scalar_diff(float d, float wrap) {
    if (wrap <= 0.f) return d;
    const float half = wrap * 0.5f;
    while (d > half) d -= wrap;
    while (d < -half) d += wrap;
    return d;
}

static float scalar_norm(float v, float wrap) {
    if (wrap <= 0.f) return v;
    while (v >= wrap) v -= wrap;
    while (v < 0.f) v += wrap;
    return v;
}

static void scalar_reset(scalar_track *tr) {
    tr->in.valid = 0;
    tr->sm.valid = 0;
}

static void scalar_push(scalar_track *tr, float v, uint64_t t_us) {
    scalar_interp *s = &tr->in;
    v = scalar_norm(v, tr->wrap);
    if (!s->valid) {
        s->valid = 1;
        s->t0 = s->t1 = t_us;
        s->v0 = s->v1 = v;
        return;
    }
    if (t_us <= s->t1) {
        s->v1 = v;
        return;
    }
    s->t0 = s->t1;
    s->v0 = s->v1;
    s->t1 = t_us;
    s->v1 = v;
    if (s->t1 - s->t0 > 1500000u) {      /* a long gap: snap instead of sweeping */
        s->t0 = s->t1;
        s->v0 = s->v1;
    }
}

static float scalar_sample(const scalar_interp *s, float wrap, uint64_t t_us) {
    if (!s->valid) return 0.f;
    const uint64_t span = s->t1 - s->t0;
    if (!span) return s->v1;
    float alpha = (float)((double)((int64_t)(t_us - s->t1)) / (double)span);
    if (alpha < 0.f) alpha = 0.f;
    if (alpha > 1.f) alpha = 1.f;
    return scalar_norm(s->v0 + scalar_diff(s->v1 - s->v0, wrap) * alpha, wrap);
}

static void scalar_smooth_step(float wrap, scalar_smooth *s, float v, uint64_t t_us) {
    v = scalar_norm(v, wrap);
    if (!s->valid) {
        s->valid = 1;
        s->t_us = t_us;
        s->v = s->prev = v;
        s->d = 0.f;
        return;
    }
    if (t_us <= s->t_us) return;
    const float dt = (float)(t_us - s->t_us) / 1000000.f;
    s->t_us = t_us;
    if (dt > 0.5f) {                     /* a long gap: snap instead of sweeping */
        s->v = s->prev = v;
        s->d = 0.f;
        return;
    }
    const float ad = oe_alpha(OE_D_CUTOFF, dt);
    s->d += (scalar_diff(v - s->prev, wrap) / dt - s->d) * ad;
    const float a = oe_alpha(OE_MIN_CUTOFF + OE_BETA * fabsf(s->d), dt);
    s->v = scalar_norm(s->v + scalar_diff(v - s->v, wrap) * a, wrap);
    s->prev = v;
}

static void scalar_clock(scalar_track *tr, uint64_t period_us, uint64_t t_us) {
    if (!tr->in.valid || period_us < 1000u) return;
    scalar_smooth *sm = &tr->sm;
    if (!sm->valid) {
        scalar_smooth_step(tr->wrap, sm, scalar_sample(&tr->in, tr->wrap, t_us), t_us);
        return;
    }
    if (t_us <= sm->t_us) return;
    if (t_us - sm->t_us > 500000u) {     /* a long gap: snap instead of sweeping */
        scalar_smooth_step(tr->wrap, sm, scalar_sample(&tr->in, tr->wrap, t_us), t_us);
        return;
    }
    while (t_us >= sm->t_us + period_us) {
        const uint64_t tick = sm->t_us + period_us;
        scalar_smooth_step(tr->wrap, sm, scalar_sample(&tr->in, tr->wrap, tick), tick);
    }
}

static float scalar_at(scalar_track *tr, uint64_t period_us, uint64_t t_us) {
    scalar_clock(tr, period_us, t_us);
    float v = scalar_sample(&tr->in, tr->wrap, t_us);
    scalar_smooth view = tr->sm;
    scalar_smooth_step(tr->wrap, &view, v, t_us);
    return view.v;
}

/* Altitude comes from an OSD element that Betaflight redraws only about twice a second
 * (each OSD frame draws one element), so a 10 m/s climb arrives as 5 m steps every 0.5 s.
 * Delayed linear interpolation cannot bridge that without snapping or jumping whenever the
 * OSD element's redraw interval jitters. Keep a filtered vertical speed instead: predict
 * altitude from the last sample by integrating that speed, and blend the prediction error
 * out smoothly over the next couple of tenths of a second when a new altitude arrives. */
#define ALT_VEL_TAU_S     0.25f   /* vertical-speed estimate time constant */
#define ALT_CORR_TAU_S    0.20f   /* prediction-error correction time constant */
#define ALT_MAX_EXTRAP_S  0.5f    /* expected interval between altitude samples */
#define ALT_MAX_SPEED     100.f   /* m/s: reject a corrupt jump in the readout */

typedef struct {
    int valid;
    int samples;
    uint64_t t_us;
    float v;                      /* altitude at the last sample, metres */
    float vz;                     /* filtered vertical speed, m/s */
    float err;                    /* prediction error at the last sample, metres */
} alt_track;

static void alt_reset(alt_track *a) {
    memset(a, 0, sizeof *a);
}

/* Let an unconfirmed trend decay back to the observation when the FC
 * stops sending changes. Use the same curve to join consecutive samples. */
static float alt_predict(const alt_track *a, float age) {
    float dt = fminf(age, ALT_MAX_EXTRAP_S);
    float travel = a->vz * dt;
    if (age > dt) travel *= expf(-(age - dt) / ALT_CORR_TAU_S);
    return a->v + travel + a->err * expf(-age / ALT_CORR_TAU_S);
}

static void alt_push(alt_track *a, float v, uint64_t t_us) {
    if (!a->valid) {
        a->valid = 1;
        a->samples = 1;
        a->t_us = t_us;
        a->v = v;
        a->vz = 0.f;
        a->err = 0.f;
        return;
    }
    if (t_us <= a->t_us) return;
    const float dt = (float)(t_us - a->t_us) / 1000000.f;
    if (dt > 2.0f) {               /* a long gap: restart at the new sample */
        a->samples = 1;
        a->t_us = t_us;
        a->v = v;
        a->vz = 0.f;
        a->err = 0.f;
        return;
    }
    const float pred = alt_predict(a, dt);
    float vmeas = (v - a->v) / dt;
    if (vmeas > ALT_MAX_SPEED) vmeas = ALT_MAX_SPEED;
    if (vmeas < -ALT_MAX_SPEED) vmeas = -ALT_MAX_SPEED;
    if (a->samples == 1) {
        a->vz = vmeas;
    } else {
        const float av = dt / (dt + ALT_VEL_TAU_S);
        a->vz += (vmeas - a->vz) * av;
    }
    if (a->vz > ALT_MAX_SPEED) a->vz = ALT_MAX_SPEED;
    if (a->vz < -ALT_MAX_SPEED) a->vz = -ALT_MAX_SPEED;
    a->samples++;
    a->t_us = t_us;
    a->v = v;
    /* Keep the rendered value continuous at the update instant: the old prediction was
     * `pred`; start from v + err and let err decay to zero while v integrates a->vz. */
    a->err = pred - v;
}

static float alt_at(const alt_track *a, uint64_t t_us) {
    if (!a->valid) return 0.f;
    float age = t_us >= a->t_us ? (float)(t_us - a->t_us) / 1000000.f : 0.f;
    return alt_predict(a, age);
}


/* ---- Filter state shared with the optional surface renderer ---- */
static int g_vis_queued;
/* Shared attitude state: worker pushes samples, panel thread samples the filter at vsync. */
static pthread_mutex_t g_ai_mu = PTHREAD_MUTEX_INITIALIZER;
static attitude_interp g_ai;
static attitude_smooth g_as;
enum { TAPE_SPEED = 0, TAPE_ALT = 1, TAPE_HDG = 2, TAPE_COUNT = 3 };
static scalar_track g_tt[TAPE_COUNT];
static alt_track g_at;

static uint64_t g_panel_us = 16667u;
static telemetry g_view;
static int g_seen_fields;                /* HUD-owned fields once read from telemetry */
static void tape_state_init(void) {
    pthread_mutex_lock(&g_ai_mu);
    memset(&g_view, 0, sizeof g_view);
    memset(&g_ai, 0, sizeof g_ai);
    memset(&g_as, 0, sizeof g_as);
    memset(g_tt, 0, sizeof g_tt);
    alt_reset(&g_at);
    g_tt[TAPE_HDG].wrap = 360.f;
    __atomic_store_n(&g_seen_fields, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&g_ai_mu);
}

/* Publish units and validity with the corresponding filter state. */
static void update_tapes(telemetry t, uint64_t now) {
    pthread_mutex_lock(&g_ai_mu);
    int added = t.fields & ~g_view.fields;
    if (t.fields & HUD_SPEED) {
        int reset = (added & HUD_SPEED) || t.speed_unit != g_view.speed_unit;
        if (reset) scalar_reset(&g_tt[TAPE_SPEED]);
        if (reset || t.speed != g_view.speed) scalar_push(&g_tt[TAPE_SPEED], t.speed, now);
    }
    if (t.fields & HUD_ALT) {
        int reset = (added & HUD_ALT) || t.alt_unit != g_view.alt_unit;
        if (reset) alt_reset(&g_at);
        if (reset || t.alt_d100 != g_view.alt_d100) alt_push(&g_at, t.alt_d100 / 100.f, now);
    }
    if (t.fields & HUD_HDG) {
        if (added & HUD_HDG) scalar_reset(&g_tt[TAPE_HDG]);
        if ((added & HUD_HDG) || t.hdg != g_view.hdg) scalar_push(&g_tt[TAPE_HDG], t.hdg, now);
    }
    g_view = t;
    int seen = t.fields & (HUD_SPEED | HUD_ALT | HUD_HDG | HUD_THR);
    if (seen) __atomic_fetch_or(&g_seen_fields, seen, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&g_ai_mu);
}

static void tape_clock_shared(uint64_t period_us, uint64_t t_us) {
    pthread_mutex_lock(&g_ai_mu);
    for (int i = 0; i < TAPE_COUNT; i++)
        if (i != TAPE_ALT && g_tt[i].in.valid) scalar_clock(&g_tt[i], period_us, t_us);
    pthread_mutex_unlock(&g_ai_mu);
}

/* Fill the smoothed readouts for one render instant. Raw validity/units come from the OSD
 * parser; the values themselves come from the interpolated + filtered tracks. */
static void tape_at_shared(uint64_t period_us, uint64_t t_us, tape_view *tv) {
    memset(tv, 0, sizeof *tv);
    pthread_mutex_lock(&g_ai_mu);
    telemetry t = g_view;
    int sv = t.fields & HUD_SPEED, av = t.fields & HUD_ALT, hv = t.fields & HUD_HDG;
    int sval = t.speed, su = t.speed_unit, hval = t.hdg;
    int ad100 = t.alt_d100, adec = t.alt_dec, au = t.alt_unit;
    tv->alt_d100 = ad100;
    tv->batt = (t.fields & HUD_BATT) ? t.batt : -1;
    tv->thr = (t.fields & HUD_THR) ? t.thr : -1;
    if (sv) {
        tv->speed_ok = 1;
        tv->speed_unit = su;
        tv->speed = g_tt[TAPE_SPEED].in.valid ? scalar_at(&g_tt[TAPE_SPEED], period_us, t_us) : (float)sval;
    }
    if (av) {
        tv->alt_ok = 1;
        tv->alt_dec = adec;
        tv->alt_unit = au;
        tv->alt = g_at.valid ? alt_at(&g_at, t_us) : (float)ad100 / 100.f;
    }
    if (hv) {
        tv->hdg_ok = 1;
        tv->hdg = g_tt[TAPE_HDG].in.valid ? scalar_at(&g_tt[TAPE_HDG], period_us, t_us) : (float)hval;
    }
    pthread_mutex_unlock(&g_ai_mu);
}

static void att_push_shared(float pitch, float roll, uint64_t t_us) {
    pthread_mutex_lock(&g_ai_mu);
    attitude_push(&g_ai, pitch, roll, t_us);
    pthread_mutex_unlock(&g_ai_mu);
}
static void att_reset_shared(void) {
    pthread_mutex_lock(&g_ai_mu);
    g_ai.valid = 0;
    attitude_smooth_reset(&g_as);
    pthread_mutex_unlock(&g_ai_mu);
}
static void att_clock_shared(uint64_t period_us, uint64_t t_us) {
    pthread_mutex_lock(&g_ai_mu);
    if (g_ai.valid) attitude_clock(&g_ai, &g_as, period_us, t_us);
    pthread_mutex_unlock(&g_ai_mu);
}
static int att_at_shared(uint64_t period_us, uint64_t t_us, float *pitch, float *roll) {
    int ok = 0;
    pthread_mutex_lock(&g_ai_mu);
    if (g_ai.valid) {
        attitude_at(&g_ai, &g_as, period_us, t_us, pitch, roll);
        ok = 1;
    }
    pthread_mutex_unlock(&g_ai_mu);
    return ok;
}
static void att_debug_shared(uint64_t period_us, uint64_t t_us, float *pitch, float *roll,
                             float *dp, float *dr) {
    pthread_mutex_lock(&g_ai_mu);
    attitude_at(&g_ai, &g_as, period_us, t_us, pitch, roll);
    *dp = g_as.d_pitch;
    *dr = g_as.d_roll;
    pthread_mutex_unlock(&g_ai_mu);
}

static int hud_render_current(uint32_t *px, float pitch, float roll, uint64_t period_us, uint64_t t_us,
                               uint64_t *clear_bits) {
    tape_view tv;
    tape_at_shared(period_us, t_us, &tv);
    int src = g_worker_source;
    int angle = src == SRC_AIRCRAFT ? __atomic_load_n(&g_angle, __ATOMIC_RELAXED) : 0;
    int gauges = __atomic_load_n(&g_gauges, __ATOMIC_RELAXED);
    int tapes = 0;
    if (__atomic_load_n(&g_speed_tape, __ATOMIC_RELAXED)) tapes |= HUD_SPEED;
    if (__atomic_load_n(&g_altitude_tape, __ATOMIC_RELAXED)) tapes |= HUD_ALT;
    if (__atomic_load_n(&g_heading_tape, __ATOMIC_RELAXED)) tapes |= HUD_HDG;
    pthread_mutex_lock(&g_arm_mu);
    int armed = g_armed;
    uint64_t arm_since = armed >= 0 ? g_arm_since_us : 0;
    int arm_from_pm = armed >= 0 ? g_arm_from_pm : 0;
    pthread_mutex_unlock(&g_arm_mu);
    tape_anim anim = tape_anim_for(__atomic_load_n(&g_animation, __ATOMIC_RELAXED),
                                   armed, arm_since, (float)arm_from_pm / 1000000.f, t_us);
    render(px, pitch, roll, __atomic_load_n(&g_proj, __ATOMIC_RELAXED), angle,
           __atomic_load_n(&g_span, __ATOMIC_RELAXED),
           __atomic_load_n(&g_width, __ATOMIC_RELAXED), __atomic_load_n(&g_opacity, __ATOMIC_RELAXED),
           __atomic_load_n(&g_labels, __ATOMIC_RELAXED),
           gauges, tv.batt, tv.thr >= 0 ? tv.thr : rc_throttle(), &tv, tapes, &anim, clear_bits);
    return hud_fields(src == SRC_AIRCRAFT, tapes, gauges, tv.thr >= 0,
                      __atomic_load_n(&g_seen_fields, __ATOMIC_RELAXED));
}

static void ui_vis_poll(void *arg) {
    (void)arg;
    int shown = D && D->overlay_shown() && !D->gui_hidden();
    __atomic_store_n(&g_visible_us, shown ? now_us() : 0, __ATOMIC_RELEASE);
    if (!shown) __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_vis_queued, 0, __ATOMIC_RELEASE);
}

static int g_priority_hud = 1;

static int hud_priority_value(const char *value) {
    return strcmp(value, "DVR") != 0 && strcmp(value, "VIDEO") != 0;
}

static int hud_priority_mode(void) {
    return __atomic_load_n(&g_priority_hud, __ATOMIC_ACQUIRE);
}

static void hud_thread_priority(const char *role, int hud) {
    const pid_t tid = (pid_t)syscall(__NR_gettid);
    const int target_nice = hud ? 0 : 2;
    const int target_policy = SCHED_OTHER;
    const struct sched_param target = { .sched_priority = 0 };
    int err = pthread_setschedparam(pthread_self(), target_policy, &target);
    if (err) TG_LOG(H, TG_WARN, "%s: scheduler change failed (%d)", role, err);
    if (setpriority(PRIO_PROCESS, (id_t)tid, target_nice) != 0) {
        int e = errno;
        TG_LOG(H, TG_WARN, "%s: nice %+d failed (%d)", role, target_nice, e);
    }
    int policy = sched_getscheduler(tid);
    struct sched_param actual = {0};
    int got_rt = sched_getparam(tid, &actual) == 0;
    errno = 0;
    int nice_value = getpriority(PRIO_PROCESS, (id_t)tid);
    int ok = !errno && nice_value == target_nice && policy == target_policy &&
             got_rt && actual.sched_priority == target.sched_priority;
    TG_LOG(H, ok ? TG_INFO : TG_WARN, "%s: tid=%d policy=%d nice=%d rt=%d mode=%s target=%s/%d nice=%+d",
           role, (int)tid, policy, nice_value, actual.sched_priority, hud ? "HUD" : "DVR",
           "OTHER", target.sched_priority, target_nice);
}

/* Rendering is a startup setting. HAL interposition must stay pass-through
 * until both explicit choices have been read from the platform config. */
static int g_direct_requested;
static int direct_requested(void) {
    return __atomic_load_n(&g_direct_requested, __ATOMIC_ACQUIRE);
}

#include "render_config.h"

static char g_render_path[400];

static void *repair_render_choice(void *unused) {
    (void)unused;
    if (reset_render_pair(g_render_path))
        TG_LOG(H, TG_WARN, "Could not reset the saved rendering selection");
    return NULL;
}

static enum render_choice saved_render_choice(int startup) {
    char text[8193];
    enum render_choice choice = read_render_pair(g_render_path, text);
    if (choice == RENDER_RESET) {
        /* Do not wait for config locks or flush storage on the UI init path. */
        if (startup) {
            pthread_t thread;
            if (!pthread_create(&thread, NULL, repair_render_choice, NULL)) pthread_detach(thread);
            else TG_LOG(H, TG_WARN, "Cannot start rendering settings repair");
        } else repair_render_choice(NULL);
    } else if (choice == RENDER_ERROR) TG_LOG(H, TG_WARN, "Cannot read rendering settings");
    return choice;
}

#include "gfx1_surface.h"

static unsigned hud_divisor(uint64_t period_us) {
    return period_us >= 9500 && period_us <= 10500 ? 2u : 1u;
}

/* Called after vsync. Round elapsed time to the nearest panel tick so a draw
 * that already missed one sync does not incur an extra wait. */
static int hud_due(uint64_t period_us, uint64_t last_start, uint64_t now) {
    return hud_divisor(period_us) == 1 || !last_start ||
           now - last_start >= period_us + period_us / 2;
}
static int hud_even_sync(unsigned seq) { return (seq & 1u) == 0; }

/* Only this binding changes when a compatible platform service exists. */
static const hud_surface_api *surface_provider(void) { return &local_gfx1; }

typedef struct {
    const hud_surface_api *display;
    hud_surface *surface;
    pthread_t thread;
    uint64_t sample_us;
    int stop, failed;
} surface_session;

static int surface_visible(surface_session *session, uint64_t now) {
    uint64_t sample = __atomic_load_n(&session->sample_us, __ATOMIC_ACQUIRE);
    uint64_t visible = __atomic_load_n(&g_visible_us, __ATOMIC_ACQUIRE);
    return sample && visible && now - sample <= STALE_US && now - visible <= 150000u &&
           !__atomic_load_n(&session->stop, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE);
}

/* At 100 Hz prepare the next image between even interrupts. With no IRQ
 * counter, use elapsed time to avoid halving the rate again after a miss. */
typedef struct { unsigned previous, repeats; int seen, fallback; uint64_t last; } surface_clock;
static int surface_due(surface_clock *clock, hud_vsync tick, uint64_t period, uint64_t now) {
    if (hud_divisor(period) == 1) {
        *clock = (surface_clock){0};
        return 1;
    }
    if (!tick.has_sequence) clock->fallback = 1;
    if (!clock->fallback) {
        if (clock->seen && tick.sequence == clock->previous) {
            if (++clock->repeats < 3) return 0;
            clock->fallback = 1;
        } else {
            clock->seen = 1;
            clock->previous = tick.sequence;
            clock->repeats = 0;
            if (!hud_even_sync(tick.sequence)) return 0;
        }
    }
    if (clock->fallback && !hud_due(period, clock->last, now)) return 0;
    clock->last = now;
    return 1;
}

static uint64_t surface_draw(uint64_t period, int *shown, uint64_t *draw) {
    uint64_t start = now_us();
    float pitch, roll;
    if (!att_at_shared(period, start, &pitch, &roll)) return 0;
    *shown = hud_render_current(g_frame, pitch, roll, period, start, g_frame_prev_bits);
    *draw += now_us() - start;
    return start;
}

static void *surface_render(void *arg) {
    surface_session *session = arg;
    const hud_surface_api *display = session->display;
    hud_surface *surface = session->surface;
    surface_clock clock = {0};
    int priority = -1, active = 0, shown = 0, sync_errors = 0, errors = 0;
    uint64_t prepared = 0, busy = 0, report = now_us(), draw = 0, submit = 0;
    unsigned frames = 0;
    while (!__atomic_load_n(&session->stop, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE)) {
        int mode = hud_priority_mode();
        if (priority != mode) {
            hud_thread_priority("HUD surface", mode);
            priority = mode;
        }
        if (!surface_visible(session, now_us())) {
            __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
            if (active && display->surface_present(surface, NULL)) break;
            active = 0;
            prepared = busy = 0;
            report = now_us();
            draw = submit = frames = 0;
            clock = (surface_clock){0};
            sleep_ms(10);
            continue;
        }
        hud_vsync tick;
        if (display->surface_wait_vsync(surface, &tick)) {
            if (++sync_errors >= 8) break;
            sleep_ms(10);
            continue;
        }
        sync_errors = 0;
        uint64_t now = now_us();
        uint64_t period = __atomic_load_n(&g_panel_us, __ATOMIC_RELAXED);
        if (!surface_visible(session, now)) continue;
        if (!surface_due(&clock, tick, period, now)) continue;
        int phased = hud_divisor(period) == 2 && !clock.fallback;
        if (!phased || now - prepared > 5 * period) prepared = 0;
        if (prepared || !phased) {
            if (!prepared) prepared = surface_draw(period, &shown, &draw);
            if (!prepared) continue;
            hud_surface_frame f = { g_frame, g_frame_prev_bits, prepared };
            prepared = 0;
            uint64_t start = now_us();
            if (!surface_visible(session, start)) continue;
            active = 1;
            int rc = display->surface_present(surface, &f);
            uint64_t end = now_us();
            if (rc) {
                __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
                if (!busy) busy = end;
                if (end - busy > STALE_US || (rc != -EAGAIN && ++errors >= 8)) break;
            } else {
                busy = errors = 0;
                submit += end - start;
                frames++;
                __atomic_store_n(&g_last_present_us, end, __ATOMIC_RELEASE);
                __atomic_store_n(&g_presented, surface_visible(session, end) ? shown : 0, __ATOMIC_RELEASE);
            }
            if (end - report >= 1000000 && frames) {
                TG_LOG(H, TG_DEBUG, "Direct %.1f Hz, draw %llu us, present %llu us",
                       frames * 1e6 / (end - report), (unsigned long long)(draw / frames),
                       (unsigned long long)(submit / frames));
                frames = 0;
                draw = submit = 0;
                report = end;
            }
        }
        if (phased) prepared = surface_draw(period, &shown, &draw);
    }
    __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
    if (active) display->surface_present(surface, NULL);
    __atomic_store_n(&session->failed, 1, __ATOMIC_RELEASE);
    return NULL;
}

static void surface_close(surface_session *session) {
    if (!session->surface) return;
    __atomic_store_n(&session->stop, 1, __ATOMIC_RELEASE);
    pthread_join(session->thread, NULL);
    session->display->surface_release(session->surface);
    session->surface = NULL;
    overlay_end();
}

static int surface_open(surface_session *session, const hud_surface_api *display) {
    /* Keep a transparent card so menu, lease and overlay ownership rules apply. */
    if (overlay_begin()) return -1;
    memset(g_frame, 0, (size_t)CARD_W * CARD_H * sizeof *g_frame);
    memset(g_frame_prev_bits, 0, sizeof g_frame_prev_bits);
    overlay_write(g_frame);
    *session = (surface_session){ .display = display };
    session->surface = display->surface_acquire((hud_surface_rect){CARD_X, CARD_Y, CARD_W, CARD_H});
    if (session->surface) {
        if (!pthread_create(&session->thread, NULL, surface_render, session)) return 0;
        display->surface_release(session->surface);
        session->surface = NULL;
    }
    overlay_end();
    return -1;
}

/* ---- the worker: attitude source and renderer ------------------------------ */

/* Worker-local counters. Publication measures the shared file, not panel scanout. */
typedef struct {
    uint64_t start, cpu, draw, copy, area, age, oldest;
    unsigned long ui, skipped, samples, rendered, published, idle, busy;
} overlay_stats;

static uint64_t worker_cpu_us(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts)) return 0;
    return (uint64_t)ts.tv_sec * 1000000u + ts.tv_nsec / 1000u;
}

static void report_overlay(overlay_stats *s, uint64_t now) {
    uint64_t elapsed = now - s->start;
    if (elapsed < 1000000) return;
    uint64_t cpu = worker_cpu_us();
    double hz = 1000000.0 / elapsed;
    unsigned long n = s->rendered ? s->rendered : 1;
    TG_LOG(H, TG_DEBUG, "overlay Hz: samples %.1f UI %.1f render %.1f publish %.1f; UI skipped %lu idle %lu busy %lu",
           s->samples * hz, s->ui * hz, s->rendered * hz, s->published * hz, s->skipped, s->idle, s->busy);
    TG_LOG(H, TG_DEBUG, "overlay us: draw %.0f copy %.0f age avg/max %.0f/%llu; dirty %.1f%% worker CPU %.1f%%",
           (double)s->draw / n, (double)s->copy / n, (double)s->age / n, (unsigned long long)s->oldest,
           100.0 * s->area / ((double)n * CARD_W * CARD_H), cpu >= s->cpu ? 100.0 * (cpu - s->cpu) / elapsed : 0.0);
    *s = (overlay_stats){ .start = now, .cpu = cpu };
}

/* Render the first fresh sample immediately, then follow UI submissions.
 * Multiple submissions since the last observation require only one render. */
static int overlay_due(int first, unsigned long delta, long long elapsed_ms) {
    return first || delta || elapsed_ms >= STALL_MS;
}

static void run_session(int src) {
    int priority = hud_priority_mode();
    hud_thread_priority("HUD worker/overlay", priority);
    int fd = -1, last_open = TG_HUB_OK, last_event = TG_HUB_OK, logged_overlay = 0;
    long long next_try = 0;
    uint64_t last_sample = 0;
    tape_state_init();
    pthread_mutex_lock(&g_arm_mu);
    g_armed = -1;
    g_arm_since_us = 0;
    g_arm_from_pm = 0;
    pthread_mutex_unlock(&g_arm_mu);
    float raw_pitch = 0.f, raw_roll = 0.f;
    int raw_valid = 0, have = 0, seen_push = 0;
    uint64_t last_debug = 0;
    overlay_stats stats = { .start = now_us(), .cpu = worker_cpu_us() };
    uint64_t counted_sample = 0;
    unsigned long last_ui_frames = D->frames();
    long long last_due_ms = 0, last_detect_ms = 0, last_panel_ms = 0, last_vis_ms = 0;
    double panel_hz = 60.0, panel_logged = -1.0;
    uint64_t panel_us = 16667u;
    __atomic_store_n(&g_panel_us, panel_us, __ATOMIC_RELEASE);
    int first = 1, try_direct = direct_requested();
    surface_session session = {0};
    status_set(LADDER_WAITING);
    while (!__atomic_load_n(&g_stop, __ATOMIC_RELAXED)) {
        int mode = hud_priority_mode();
        if (mode != priority) {
            hud_thread_priority("HUD worker/overlay", mode);
            priority = mode;
        }
        uint64_t now = now_us();
        telemetry sample = osd_snapshot();

        if (src != SRC_HEAD) {
            /* The aircraft is here: its OSD arrives in this very process (the interposer above),
             * so the hub is not used and DJI keeps its head tracking. */
            if (fd >= 0) {
                tg_hub_close(fd);
                fd = -1;
                have = 0;
                att_reset_shared();
                next_try = 0;
                last_open = TG_HUB_OK;
            }
            float p = sample.pitch, r = sample.roll;
            uint32_t osd_n = sample.count;
            if (sample.fields & HUD_ATT) {
                if (__atomic_load_n(&g_flip_pitch, __ATOMIC_RELAXED)) p = -p;
                if (__atomic_load_n(&g_flip_roll, __ATOMIC_RELAXED)) r = -r;
                if (!seen_push) {
                    seen_push = 1;
                    TG_LOG(H, TG_INFO, "aircraft attitude: reading the flight controller's OSD");
                }
                uint64_t t_sample = sample.at;
                if (!raw_valid || p != raw_pitch || r != raw_roll) {
                    raw_pitch = p;
                    raw_roll = r;
                    raw_valid = 1;
                    att_push_shared(p, r, t_sample);
                }
                last_sample = t_sample;
                have = 1;
                if (now - last_debug >= 1000000) {
                    last_debug = now;
                    float dp, dr, fp, fr;
                    att_debug_shared(panel_us, t_sample, &fp, &fr, &dp, &dr);
                    char spd_txt[24] = "-", alt_txt[24] = "-", hdg_txt[24] = "-";
                    if (sample.fields & HUD_SPEED) {
                        int spd_unit = sample.speed_unit;
                        const char *su = speed_unit_text(spd_unit);
                        snprintf(spd_txt, sizeof spd_txt, "%d%s%s", sample.speed,
                                 su[0] ? " " : "", su);
                    }
                    if (sample.fields & HUD_ALT) {
                        format_alt_value(alt_txt, sizeof alt_txt, sample.alt_d100,
                                         sample.alt_dec);
                        const char *au = alt_unit_text(sample.alt_unit);
                        size_t an = strlen(alt_txt);
                        if (au[0] && an + 1 + strlen(au) < sizeof alt_txt) snprintf(alt_txt + an, sizeof alt_txt - an, " %s", au);
                    }
                    if (sample.fields & HUD_HDG)
                        snprintf(hdg_txt, sizeof hdg_txt, "%03d", sample.hdg);
                    TG_LOG(H, TG_DEBUG, "aircraft attitude: pitch %+.1f roll %+.1f (OSD %+.1f/%+.1f, rate %+.0f/%+.0f deg/s, %u messages, batt %d%% thr %d%%, OSD spd %s alt %s hdg %s)",
                           (double)fp, (double)fr, (double)p, (double)r, (double)dp, (double)dr, osd_n,
                           (sample.fields & HUD_BATT) ? sample.batt : -1,
                           (sample.fields & HUD_THR) ? sample.thr : rc_throttle(),
                           spd_txt, alt_txt, hdg_txt);
                }
            } else {
                have = 0;
                raw_valid = 0;
                att_reset_shared();
                status_set(LADDER_WAITING);
            }
        } else {
            if (fd < 0) {
                long long t = now_ms();
                if (t >= next_try) {
                    int st = TG_HUB_OK;
                    fd = tg_hub_open("evan_zubov_hud", NULL, &st);
                    if (fd < 0) {
                        next_try = t + RETRY_MS;
                        if (st != last_open) {
                            TG_LOG(H, st == TG_HUB_E_NOHUB ? TG_DEBUG : TG_WARN, "hub: %s", tg_hub_strerror(st));
                            last_open = st;
                        }
                        status_set(LADDER_NO_HUB);
                    } else {
                        if (__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE)) break;
                        int r = tg_hub_subscribe(fd, TG_HUB_TOPIC_IMU);
                        if (r != TG_HUB_OK) {
                            TG_LOG(H, TG_WARN, "cannot subscribe to the head IMU: %s", tg_hub_strerror(r));
                            tg_hub_close(fd);
                            fd = -1;
                            next_try = t + RETRY_MS;
                            status_set(LADDER_NO_HUB);
                        } else {
                            TG_LOG(H, TG_INFO, "subscribed to the head IMU");
                            last_open = TG_HUB_OK;
                            last_event = TG_HUB_OK;
                            status_set(LADDER_WAITING);
                        }
                    }
                } else {
                    sleep_ms(20);
                }
            }

            tg_hub_msg m;
            int got = 0;
            if (fd >= 0) {
                got = tg_hub_recv(fd, &m, 10);
                if (got < 0) {
                    TG_LOG(H, TG_WARN, "hub connection lost");
                    tg_hub_close(fd);
                    fd = -1;
                    have = 0;
                    raw_valid = 0;
                    att_reset_shared();
                    next_try = now_ms() + RETRY_MS;
                    status_set(LADDER_WAITING);
                }
            }

            if (got > 0 && m.hdr.type == TG_HUB_SAMPLE && m.hdr.topic == TG_HUB_TOPIC_IMU) {
                float yaw, p, r;
                tg_hub_imu_ypr(&m.u.imu, &yaw, &p, &r);
                if (!isfinite(p) || !isfinite(r)) {
                    have = 0;
                    att_reset_shared();
                    if (session.surface) __atomic_store_n(&session.sample_us, 0, __ATOMIC_RELEASE);
                    else overlay_end();
                    status_set(LADDER_WAITING);
                    continue;
                }
                if (__atomic_load_n(&g_flip_roll, __ATOMIC_RELAXED)) r = -r;
                uint64_t t = now_us();
                att_push_shared(p, r, t);
                last_sample = t;
                have = 1;
            } else if (got > 0 && m.hdr.type == TG_HUB_EVENT && m.hdr.topic == TG_HUB_TOPIC_IMU) {
                if (m.hdr.status != last_event) {
                    TG_LOG(H, m.hdr.status == TG_HUB_E_UNAVAILABLE ? TG_INFO : TG_WARN, "head IMU: %s",
                           tg_hub_strerror(m.hdr.status));
                    last_event = m.hdr.status;
                }
                if (m.hdr.status == TG_HUB_E_UNAVAILABLE) status_set(LADDER_BUSY);
                else if (m.hdr.status == TG_HUB_E_FAILED) status_set(LADDER_WAITING);
                have = 0;
                raw_valid = 0;
                att_reset_shared();
            }
        }

        if (__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE)) break;
        uint64_t feed_now = now_us();
        update_tapes(sample, feed_now);
        int fresh = have && feed_now >= last_sample && feed_now - last_sample <= STALE_US;
        if (fresh && last_sample != counted_sample) {
            counted_sample = last_sample;
            ++stats.samples;
        }
        if (!fresh) {
            if (g_ov.map && !session.surface) overlay_end();
            if (have) status_set(LADDER_WAITING);
        }
        if (try_direct && fresh) {
            try_direct = 0;
            if (surface_open(&session, surface_provider()))
                TG_LOG(H, TG_WARN, "Direct unavailable, using Platform");
            else TG_LOG(H, TG_INFO, "Direct surface acquired");
        }
        if (session.surface && __atomic_load_n(&session.failed, __ATOMIC_ACQUIRE)) {
            surface_close(&session);
            TG_LOG(H, TG_WARN, "Direct failed, switching to Platform");
            stats = (overlay_stats){ .start = now_us(), .cpu = worker_cpu_us() };
            last_ui_frames = D->frames();
        }
        if (session.surface) {
            __atomic_store_n(&session.sample_us, fresh ? last_sample : 0, __ATOMIC_RELEASE);
            if (fresh) status_set(LADDER_DIRECT);
        } else {
            report_overlay(&stats, feed_now);
            att_clock_shared(panel_us, feed_now);
            tape_clock_shared(panel_us, feed_now);
        }

        long long t = now_ms();
        if (t - last_panel_ms >= 2000) {
            last_panel_ms = t;
            double hz = panel_refresh_hz();
            if (hz <= 0.0) hz = 60.0;       /* no timing file: keep the 60 Hz default */
            if (fabs(hz - panel_logged) > 0.01) {
                panel_logged = hz;
                panel_hz = hz;
                panel_us = (uint64_t)(1000000.0 / panel_hz + 0.5);
                __atomic_store_n(&g_panel_us, panel_us, __ATOMIC_RELEASE);
                TG_LOG(H, TG_INFO, "panel clock: %.2f Hz, filter tick %llu us",
                       panel_hz, (unsigned long long)panel_us);
            }
        }
        if (D && t - last_detect_ms >= 100) {
            last_detect_ms = t;
            if (!__atomic_exchange_n(&g_det_queued, 1, __ATOMIC_ACQ_REL)) {
                if (D->ui_post(ui_detect, NULL) < 0) __atomic_store_n(&g_det_queued, 0, __ATOMIC_RELEASE);
            }
        }
        if (D && g_ov.map && t - last_vis_ms >= 50) {
            last_vis_ms = t;
            if (!__atomic_exchange_n(&g_vis_queued, 1, __ATOMIC_ACQ_REL)) {
                if (D->ui_post(ui_vis_poll, NULL) < 0)
                    __atomic_store_n(&g_vis_queued, 0, __ATOMIC_RELEASE);
            }
        }
        if (session.surface) {
            if (src != SRC_HEAD) wait_input(sample.count);
            continue;
        }
        unsigned long ui = D->frames();
        unsigned long delta = ui - last_ui_frames;
        last_ui_frames = ui;
        stats.ui += delta;
        if (!fresh) {
            first = 1;
            if (src != SRC_HEAD) wait_input(sample.count);
            continue;
        }
        if (!overlay_due(first, delta, t - last_due_ms)) {
            if (src != SRC_HEAD) sleep_ms(1);
            continue;
        }
        if (delta > 1) stats.skipped += delta - 1;
        if (!first && !delta) ++stats.idle;
        first = 0;
        last_due_ms = t;
        uint64_t render_us = now_us();
        if (render_us - last_sample <= STALE_US) {
            float pitch, roll;
            if (!att_at_shared(panel_us, render_us, &pitch, &roll)) continue;
            if (!g_ov.map) {
                if (overlay_begin() == 0) {
                    status_set(direct_requested() ? LADDER_FALLBACK :
                               src == SRC_HEAD ? LADDER_ACTIVE_HEAD : LADDER_ACTIVE_AIRCRAFT);
                    logged_overlay = 0;
                    TG_LOG(H, TG_INFO, "overlay card %dx%d at %d,%d", CARD_W, CARD_H, CARD_X, CARD_Y);
                } else {
                    status_set(LADDER_NO_CARD);
                    ++stats.busy;
                    if (!logged_overlay) TG_LOG(H, TG_WARN, "overlay is busy or unavailable; retrying");
                    logged_overlay = 1;
                }
            }
            if (g_ov.map) {
                uint64_t begin = now_us();
                int shown = hud_render_current(g_frame, pitch, roll, panel_us, render_us,
                                               g_frame_prev_bits);
                uint64_t drawn = now_us();
                unsigned area = overlay_write(g_frame);
                uint64_t end = now_us();
                ++stats.rendered;
                stats.published += area != 0;
                stats.area += area;
                stats.draw += drawn - begin;
                stats.copy += end - drawn;
                uint64_t age = end - last_sample;
                stats.age += age;
                if (age > stats.oldest) stats.oldest = age;
                __atomic_store_n(&g_last_present_us, end, __ATOMIC_RELEASE);
                __atomic_store_n(&g_presented, age <= STALE_US ? shown : 0, __ATOMIC_RELEASE);
            }
        }
    }

    if (session.surface) surface_close(&session);
    else overlay_end();
    uint64_t stopped = __atomic_load_n(&g_stop_us, __ATOMIC_ACQUIRE);
    if (stopped) TG_LOG(H, TG_DEBUG, "overlay release after stop request: %llu us",
                        (unsigned long long)(now_us() - stopped));
    if (fd >= 0) tg_hub_close(fd);
    status_set(LADDER_OFF);
}

/* Never join a worker in the config callback. Hub handshakes can take seconds.
 * Only this thread can release the card or begin the next session. */
static void *worker(void *arg) {
    (void)arg;
    pthread_mutex_lock(&g_mu);
    while (__atomic_load_n(&g_enabled, __ATOMIC_ACQUIRE)) {
        g_worker_source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
        __atomic_store_n(&g_stop, 0, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&g_mu);
        run_session(g_worker_source);
        pthread_mutex_lock(&g_mu);
    }
    g_running = 0;
    pthread_mutex_unlock(&g_mu);
    return NULL;
}

/* ---- OSD colour: tint the original FC OSD atlases on the plugin level ------- */

/* Embedded Wizard fetches the four flight-controller OSD atlases through
 * EwLoadResource(descriptor, vmt_ResourcesBitmap). For a non-white colour we decode DJI's
 * stock XBmpRes stream, scale its RGBA channels to the selected tint, re-encode it and hand
 * the engine our variant; white passes DJI's own resource through untouched. When the colour
 * changes, the live DisplayPort view is asked to reload its atlas. */

typedef struct {                        /* ewextbmp.h XBmpFrameRes, 24 B */
    int opq_x, opq_y, opq_w, opq_h;
    unsigned int pixel1, pixel2;
} tint_frame;

typedef struct {                        /* ewextbmp.h XBmpRes, 80 B */
    unsigned int magic;
    int format;                         /* 1 = RGBA8888, straight alpha */
    int frame_w, frame_h;
    int delay, frames;
    const unsigned short *mapping;
    const tint_frame *frame_res;
    const void *pixel1, *pixel2;
    const unsigned int *clut;
    int compressed;
    const char *name;
} tint_bmp;

typedef struct {                        /* the 24-byte XVariant the UI passes to EwLoadResource */
    const void *entries;
    long count;
    long reserved;
} tint_variant;

typedef struct {                        /* one entry of that variant, 16 B */
    int lang, style;
    const void *block;
    int reserved;
} tint_entry;

#define TINT_ATLASES 4
static const char *const TINT_ATLAS_NAMES[TINT_ATLASES] = {
    "MxDisplayPortBFHDFont", "MxDisplayPortBFAutoFont",
    "MxDisplayPortINAVHDFont", "MxDisplayPortINAVAutoFont",
};

typedef struct {
    tint_entry entry;
    tint_variant variant;
    tint_bmp bmp;
    tint_frame frame;
    unsigned short mapping[2];
    unsigned int clut[1];
    unsigned char *stream;
    int built;
    int color;
} tinted_atlas;

static tinted_atlas *g_tat;             /* current colour's generation (cached per colour) */
static int g_tat_color = -1;            /* colour g_tat serves, -1 when none is current */
static tinted_atlas *g_tat_cache[TINT_COUNT];
static const void *g_tint_stock[TINT_ATLASES];
static int g_tint_stock_ready;
static void *g_tint_view;               /* the live DisplayPort view, NULL once destroyed */
static unsigned g_tint_served;

static void tint_stock_resolve(void) {
    if (g_tint_stock_ready) return;
    g_tint_stock_ready = 1;
    for (int k = 0; k < TINT_ATLASES; k++) {
        g_tint_stock[k] = dlsym(RTLD_NEXT, TINT_ATLAS_NAMES[k]);
        if (!g_tint_stock[k] && H) TG_LOG(H, TG_WARN, "%s not found; that OSD atlas stays untinted", TINT_ATLAS_NAMES[k]);
    }
}

/* Each tinted colour gets one immutable generation with its own XBmpRes pointer, so Embedded
 * Wizard decodes the new tint instead of reusing surfaces from another colour, and switching
 * back to a colour reuses its valid generation instead of allocating without bound. */
static int tint_new_generation(int color) {
    if (color < 0 || color >= TINT_COUNT) return 0;
    if (g_tat_cache[color]) {
        g_tat = g_tat_cache[color];
        g_tat_color = color;
        return 1;
    }
    tinted_atlas *fresh = calloc(TINT_ATLASES, sizeof *fresh);
    if (!fresh) return 0;
    g_tat_cache[color] = fresh;
    g_tat = fresh;
    g_tat_color = color;
    return 1;
}

static int tint_build_atlas(int i, int color) {
    if (!g_tat || g_tat_color != color) {
        if (!tint_new_generation(color)) return 0;
    }
    tinted_atlas *a = &g_tat[i];
    if (a->built && a->color == color) return a->stream != NULL;
    memset(a, 0, sizeof *a);
    a->built = 1;
    a->color = color;
    const void *desc = g_tint_stock[i];
    if (!desc) return 0;
    const tint_variant *v = desc;
    const tint_entry *e = v->entries;
    const tint_bmp *b = e ? e->block : NULL;
    if (!b || !b->pixel1 || b->frames < 1 || !b->frame_res || b->frame_w <= 0 || b->frame_h <= 0) return 0;
    const int fw = b->frame_w, fh = b->frame_h;
    if ((size_t)fw > SIZE_MAX / 4u / (size_t)fh) return 0;
    const size_t bytes = (size_t)fw * (size_t)fh * 4u;
    unsigned char *px = malloc(bytes);
    if (!px) return 0;
    /* The descriptor gives pixel dimensions only. Verify the readable compressed extent from
     * the ELF symbol behind pixel1 before the decoder reads the stream. */
    const size_t comp_len = tint_elf_addr_size(b->pixel1);
    if (!comp_len && H)
        TG_LOG(H, TG_WARN, "%s: compressed atlas extent unavailable; atlas stays untinted", TINT_ATLAS_NAMES[i]);
    if (tint_ew_unpack_at(b->pixel1, comp_len, b->frame_res[0].pixel1, px, bytes) != 0) {
        free(px);
        return 0;
    }
    const unsigned tr = TINTS[color].r, tg = TINTS[color].g, tb = TINTS[color].b;
    for (size_t p = 0; p + 3 < bytes; p += 4) {
        px[p + 0] = (unsigned char)((unsigned)px[p + 0] * tr / 255u);
        px[p + 1] = (unsigned char)((unsigned)px[p + 1] * tg / 255u);
        px[p + 2] = (unsigned char)((unsigned)px[p + 2] * tb / 255u);
    }
    size_t stream_len = 0;
    unsigned char *stream = tint_ew_pack(px, bytes, &stream_len);
    free(px);
    if (!stream) return 0;
    a->stream = stream;
    a->mapping[0] = a->mapping[1] = 0xFFFF;
    a->clut[0] = 0;
    memset(&a->frame, 0, sizeof a->frame);
    a->bmp.magic = 0x626D7064u;
    a->bmp.format = 1;
    a->bmp.frame_w = fw;
    a->bmp.frame_h = fh;
    a->bmp.frames = 1;
    a->bmp.mapping = a->mapping;
    a->bmp.frame_res = &a->frame;
    a->bmp.pixel1 = stream;
    a->bmp.pixel2 = stream;
    a->bmp.clut = a->clut;
    a->bmp.compressed = 1;
    a->bmp.name = TINT_ATLAS_NAMES[i];
    a->entry.lang = 0;
    a->entry.style = 0;
    a->entry.block = &a->bmp;
    a->entry.reserved = 0;
    a->variant.entries = &a->entry;
    a->variant.count = 1;
    a->variant.reserved = 0;
    if (H) TG_LOG(H, TG_INFO, "%s tinted %s (%u B stream)", TINT_ATLAS_NAMES[i], TINTS[color].name, (unsigned)stream_len);
    return 1;
}

__attribute__((visibility("default"))) void *EwLoadResource(const void *res, const void *vmt) {
    static void *(*real)(const void *, const void *);
    if (!real) real = (void *(*)(const void *, const void *))dlsym(RTLD_NEXT, "EwLoadResource");
    if (!real) return 0;
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    if (tint != TINT_WHITE && res) {
        tint_stock_resolve();
        for (int i = 0; i < TINT_ATLASES; i++) {
            if (g_tint_stock[i] != res) continue;
            if (tint_build_atlas(i, tint)) {
                g_tint_served++;
                return real(&g_tat[i].variant, vmt);
            }
            break;
        }
    }
    return real(res, vmt);
}

__attribute__((visibility("default"))) void DuDisplayPortView_onConfigChanged(void *view) {
    static void (*real)(void *);
    if (!real) real = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView_onConfigChanged");
    __atomic_store_n(&g_tint_view, view, __ATOMIC_RELEASE);
    if (real) real(view);
}

__attribute__((visibility("default"))) void DuDisplayPortView__Done(void *view) {
    static void (*real)(void *);
    if (!real) real = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView__Done");
    void *expected = view;
    __atomic_compare_exchange_n(&g_tint_view, &expected, NULL, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    if (real) real(view);
}

static void tint_reload_view_ui(void *arg) {
    (void)arg;
    /* UI thread: ask the view to reload. Its EwLoadResource call now sees the new g_tint and
     * selects that colour's cached generation (new XBmpRes pointer on first use). */
    void *view = __atomic_load_n(&g_tint_view, __ATOMIC_ACQUIRE);
    void (*real)(void *) = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView_onConfigChanged");
    if (view && real) real(view);
}



/* ---- camera and aspect ratio: detected from DJI's own UI objects ------------- */

/* DJI's stock UI holds the linked aircraft's product type and the live view's aspect ratio as
 * Embedded Wizard value bindings. They are read on the UI thread (EW objects are not
 * thread-safe) and turned into a projection index. Product types 140 and 141 are the O4 Air
 * Unit and the O4 Air Unit Pro (the same table the goggles' Select Aircraft list uses); any
 * other aircraft, or an aspect value we do not recognise, selects the fallback projection. */

typedef struct {
    void *(*auto_object)(void *, void *);
    int (*product_get)(void *);
    int (*aircraft_get)(void *);
    int (*vt_aspect_get)(void *);
    int (*video_ratio_get)(void *);
    int (*connected_get)(void *);
    int (*motors_get)(void *);
    int (*hdvt_aspect)(void);
    int (*cam_ratio)(void);
    void *product_ref, *product_vmt;
    void *aircraft_ref, *aircraft_vmt;
    void *vt_aspect_ref, *vt_aspect_vmt;
    void *video_ref, *video_vmt;
    void *status_ref, *status_vmt;
    int resolved;
} detector;
static detector g_det;
static int g_det_logged_prod = -2, g_det_logged_aircraft = -2, g_det_logged_conn = -2;
static int g_det_logged_vt = -2, g_det_logged_video = -2, g_det_logged_hdvt = -2, g_det_logged_cr = -2;
static int g_proj_logged = -1;

static void *det_sym(const char *name, void *fallback_lib) {
    void *p = dlsym(RTLD_DEFAULT, name);
    if (!p && fallback_lib) p = dlsym(fallback_lib, name);
    return p;
}

static void detect_resolve(void) {
    if (g_det.resolved) return;
    void *ew = NULL, *au = NULL;
    if (!(g_det.auto_object = dlsym(RTLD_DEFAULT, "EwGetAutoObject"))) {
        ew = dlopen("libew_gls.so", RTLD_NOW | RTLD_LOCAL);
        if (ew) g_det.auto_object = dlsym(ew, "EwGetAutoObject");
    }
    if (!g_det.auto_object) return;                 /* EW not loaded yet: try again later */
    if (!ew) ew = dlopen("libew_gls.so", RTLD_NOW | RTLD_LOCAL);
    au = dlopen("libapp_util.so", RTLD_NOW | RTLD_LOCAL);

    g_det.product_ref = det_sym("DeviceMiscgProductType", ew);
    g_det.product_vmt = det_sym("__vmt_DeviceMiscProductType", ew);
    g_det.product_get = (int (*)(void *))det_sym("DeviceMiscProductType_OnGetValue", ew);
    if (!g_det.product_get)
        g_det.product_get = (int (*)(void *))det_sym("DeviceMiscProductType__OnGetValue", ew);

    g_det.aircraft_ref = det_sym("DeviceSYSModegAircraftType", ew);
    g_det.aircraft_vmt = det_sym("__vmt_DeviceSYSModeAircraftType", ew);
    g_det.aircraft_get = (int (*)(void *))det_sym("DeviceSYSModeAircraftType_OnGetValue", ew);
    if (!g_det.aircraft_get)
        g_det.aircraft_get = (int (*)(void *))det_sym("DeviceSYSModeAircraftType__OnGetValue", ew);

    g_det.vt_aspect_ref = det_sym("DeviceVTgAspectRatio", ew);
    g_det.vt_aspect_vmt = det_sym("__vmt_DeviceVTAspectRatio", ew);
    g_det.vt_aspect_get = (int (*)(void *))det_sym("DeviceVTAspectRatio_OnGetValue", ew);
    if (!g_det.vt_aspect_get)
        g_det.vt_aspect_get = (int (*)(void *))det_sym("DeviceVTAspectRatio__OnGetValue", ew);

    g_det.video_ref = det_sym("DeviceCameragCameraVideo", ew);
    g_det.video_vmt = det_sym("__vmt_DeviceCameraCameraVideo", ew);
    g_det.video_ratio_get = (int (*)(void *))det_sym("DeviceCameraCameraVideo_OnGetVideoRatioIndex", ew);
    if (!g_det.video_ratio_get)
        g_det.video_ratio_get = (int (*)(void *))det_sym("DeviceCameraCameraVideo__OnGetVideoRatioIndex", ew);

    g_det.status_ref = det_sym("DuOSDgCommonStatus", ew);
    g_det.status_vmt = det_sym("__vmt_DuOSDCommonStatus", ew);
    g_det.connected_get = (int (*)(void *))det_sym("DuOSDCommonStatus_OnGetIsUavConnectedProp", ew);
    if (!g_det.connected_get)
        g_det.connected_get = (int (*)(void *))det_sym("DuOSDCommonStatus__OnGetIsUavConnectedProp", ew);
    g_det.motors_get = (int (*)(void *))det_sym("DuOSDCommonStatus_OnGetIsMotorUpProp", ew);
    if (!g_det.motors_get)
        g_det.motors_get = (int (*)(void *))det_sym("DuOSDCommonStatus__OnGetIsMotorUpProp", ew);
    if (!g_det.motors_get)
        TG_LOG(H, TG_WARN, "this UI does not tell whether an aircraft is armed");

    g_det.hdvt_aspect = (int (*)(void))det_sym("hdvt_get_aspect_ratio", au);
    g_det.cam_ratio = (int (*)(void))det_sym("camctrl_get_video_ratio_wrap", au);
    g_det.resolved = 1;
}

static int det_obj_int(void *(*ao)(void *, void *), void *ref, void *vmt, int (*get)(void *)) {
    if (!ao || !ref || !vmt || !get) return -1;
    void *o = ao(ref, vmt);
    return o ? get(o) : -1;
}

/* DJI's own OSD status follows the aircraft's arm state within half a second. An absent link
 * or an older UI without the motor property is unknown, so the animation keeps the tapes. */
static int det_arm_state(int connected) {
    if (connected <= 0 || !g_det.auto_object || !g_det.motors_get ||
        !g_det.status_ref || !g_det.status_vmt)
        return -1;
    void *o = g_det.auto_object(g_det.status_ref, g_det.status_vmt);
    return o ? (g_det.motors_get(o) ? 1 : 0) : -1;
}

/* Map the raw aspect values seen in the UI to ASPECT_*. On fw 01.00.1600 the camera's Video
 * Ratio index (DeviceCameraCameraVideo, mirrored by camctrl_get_video_ratio_wrap) is 2 for
 * 16:9 and 1 for 4:3; DeviceVTAspectRatio / hdvt_get_aspect_ratio stayed 0 in both modes. */
static int aspect_decode(int vt_aspect, int video_ratio, int hdvt_aspect, int cam_ratio) {
    (void)vt_aspect; (void)hdvt_aspect;
    int v = video_ratio >= 0 ? video_ratio : cam_ratio;
    if (v == 1) return ASPECT_4_3;
    if (v == 2) return ASPECT_16_9;
    return -1;
}

static int projection_pick(int cam, int aspect) {
    if (cam >= 0 && cam < CAM_COUNT && aspect >= 0 && aspect < ASPECT_COUNT)
        return PROJ_TABLE[cam][aspect];
    if (cam >= 0 && cam < CAM_COUNT) return PROJ_TABLE[cam][ASPECT_16_9];
    if (aspect >= 0 && aspect < ASPECT_COUNT) return PROJ_TABLE[CAM_O4][aspect];
    return PROJ_FALLBACK;
}

static const char *aspect_name(int aspect) {
    return aspect == ASPECT_4_3 ? "4:3" : aspect == ASPECT_16_9 ? "16:9" : "unknown";
}

static void ui_detect(void *arg) {
    (void)arg;
    detect_resolve();
    int prod = -1, aircraft = -1, conn = -1, vt = -1, video = -1, hdvt = -1, cr = -1;
    if (g_det.auto_object) {
        prod = det_obj_int(g_det.auto_object, g_det.product_ref, g_det.product_vmt, g_det.product_get);
        aircraft = det_obj_int(g_det.auto_object, g_det.aircraft_ref, g_det.aircraft_vmt, g_det.aircraft_get);
        conn = det_obj_int(g_det.auto_object, g_det.status_ref, g_det.status_vmt, g_det.connected_get);
        vt = det_obj_int(g_det.auto_object, g_det.vt_aspect_ref, g_det.vt_aspect_vmt, g_det.vt_aspect_get);
        video = det_obj_int(g_det.auto_object, g_det.video_ref, g_det.video_vmt, g_det.video_ratio_get);
    }
    if (g_det.hdvt_aspect) hdvt = g_det.hdvt_aspect();
    if (g_det.cam_ratio) cr = g_det.cam_ratio();
    int arm = det_arm_state(conn);
    int changed_arm = 0;
    pthread_mutex_lock(&g_arm_mu);
    int old_arm = g_armed;
    if (arm != old_arm) {
        const uint64_t now = now_us();
        float old_p = 0.f;
        if (old_arm >= 0)
            old_p = tape_visibility(old_arm, g_arm_since_us,
                                    (float)g_arm_from_pm / 1000000.f, now);
        float start = arm_transition_start(old_arm, arm, old_p);
        int start_pm = (int)lrintf(start * 1000000.f);
        if (start_pm < 0) start_pm = 0;
        if (start_pm > 1000000) start_pm = 1000000;
        g_arm_from_pm = start_pm;
        g_arm_since_us = now;
        g_armed = arm;
        changed_arm = 1;
    }
    pthread_mutex_unlock(&g_arm_mu);
    if (changed_arm)
        TG_LOG(H, TG_INFO, "aircraft arm state: %s",
               arm == 1 ? "armed" : arm == 0 ? "disarmed" : "unknown");

    int cam = -1;
    if (prod == 140) cam = CAM_O4;
    else if (prod == 141) cam = CAM_O4_PRO;
    int aspect = aspect_decode(vt, video, hdvt, cr);
    int proj = projection_pick(cam, aspect);

    __atomic_store_n(&g_det_product, prod, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_aircraft, aircraft, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_connected, conn, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_vt_aspect, vt, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_video_ratio, video, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_hdvt_aspect, hdvt, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_cam_ratio, cr, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_cam, cam, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_aspect, aspect, __ATOMIC_RELAXED);

    if (prod != g_det_logged_prod || aircraft != g_det_logged_aircraft || conn != g_det_logged_conn ||
        vt != g_det_logged_vt || video != g_det_logged_video || hdvt != g_det_logged_hdvt ||
        cr != g_det_logged_cr) {
        g_det_logged_prod = prod;
        g_det_logged_aircraft = aircraft;
        g_det_logged_conn = conn;
        g_det_logged_vt = vt;
        g_det_logged_video = video;
        g_det_logged_hdvt = hdvt;
        g_det_logged_cr = cr;
        TG_LOG(H, TG_INFO,
               "camera detect: product=%d aircraft=%d connected=%d vt_aspect=%d video_ratio=%d hdvt_aspect=%d cam_ratio=%d -> camera=%s aspect=%s",
               prod, aircraft, conn, vt, video, hdvt, cr,
               cam == CAM_O4 ? "O4" : cam == CAM_O4_PRO ? "O4 Pro" : "unknown", aspect_name(aspect));
    }
    if (proj != __atomic_load_n(&g_proj, __ATOMIC_RELAXED) || proj != g_proj_logged) {
        const int exact = cam >= 0 && cam < CAM_COUNT && aspect >= 0 && aspect < ASPECT_COUNT;
        g_proj_logged = proj;
        __atomic_store_n(&g_proj, proj, __ATOMIC_RELAXED);
        TG_LOG(H, TG_INFO, "projection: %s %s, vertical FOV %.1f deg%s", PROJECTIONS[proj].camera,
               PROJECTIONS[proj].aspect, (double)PROJECTIONS[proj].vfov, exact ? "" : " (fallback)");
    }
    __atomic_store_n(&g_det_queued, 0, __ATOMIC_RELEASE);
}

/* ---- settings and start/stop ----------------------------------------------- */

static void read_config(void) {
    char v[48];
    int on = H->cfg_get(NULL, "enabled", v, sizeof v) > 0 && v[0] == '1';
    int span = 30;
    if (H->cfg_get(NULL, "span", v, sizeof v) > 0) {
        span = atoi(v);
        if (span < 10) span = 10;
        if (span > 40) span = 40;
    }
    int width = 50;
    if (H->cfg_get(NULL, "width", v, sizeof v) > 0) {
        width = atoi(v);
        if (width < 10) width = 10;
        if (width > 100) width = 100;
    }
    int opacity = 100;
    if (H->cfg_get(NULL, "opacity", v, sizeof v) > 0) {
        opacity = atoi(v);
        if (opacity < 10) opacity = 10;
        if (opacity > 100) opacity = 100;
    }
    int gauges = H->cfg_get(NULL, "gauges", v, sizeof v) <= 0 || v[0] == '1';
    int labels = H->cfg_get(NULL, "labels", v, sizeof v) <= 0 || v[0] == '1';
    int animation = H->cfg_get(NULL, "animation", v, sizeof v) <= 0 || v[0] == '1';
    int speed_tape = H->cfg_get(NULL, "speed_tape", v, sizeof v) <= 0 || v[0] == '1';
    int altitude_tape = H->cfg_get(NULL, "altitude_tape", v, sizeof v) <= 0 || v[0] == '1';
    int heading_tape = H->cfg_get(NULL, "heading_tape", v, sizeof v) <= 0 || v[0] == '1';
    int source = SRC_AIRCRAFT;
    if (H->cfg_get(NULL, "source", v, sizeof v) > 0 && !strcmp(v, "Head")) source = SRC_HEAD;
    int angle = 0;
    if (H->cfg_get(NULL, "angle", v, sizeof v) > 0) angle = atoi(v);
    if (angle < -30) angle = -30;
    if (angle > 60) angle = 60;
    int flip_pitch = H->cfg_get(NULL, "flip_pitch", v, sizeof v) > 0 && v[0] == '1';
    int flip_roll = H->cfg_get(NULL, "flip_roll", v, sizeof v) > 0 && v[0] == '1';
    int hide_sources = H->cfg_get(NULL, "hide_sources", v, sizeof v) <= 0 || v[0] == '1';
    char color[16] = "white";
    if (H->cfg_get(NULL, "color", color, sizeof color) <= 0) snprintf(color, sizeof color, "white");
    int tint = TINT_WHITE;
    for (int i = 0; i < TINT_COUNT; i++)
        if (!strcmp(color, TINTS[i].name)) tint = i;
    __atomic_store_n(&g_enabled, on, __ATOMIC_RELAXED);
    __atomic_store_n(&g_tint, tint, __ATOMIC_RELAXED);
    __atomic_store_n(&g_span, span, __ATOMIC_RELAXED);
    __atomic_store_n(&g_width, width, __ATOMIC_RELAXED);
    __atomic_store_n(&g_opacity, opacity, __ATOMIC_RELAXED);
    __atomic_store_n(&g_gauges, gauges, __ATOMIC_RELAXED);
    __atomic_store_n(&g_labels, labels, __ATOMIC_RELAXED);
    __atomic_store_n(&g_animation, animation, __ATOMIC_RELAXED);
    __atomic_store_n(&g_speed_tape, speed_tape, __ATOMIC_RELAXED);
    __atomic_store_n(&g_altitude_tape, altitude_tape, __ATOMIC_RELAXED);
    __atomic_store_n(&g_heading_tape, heading_tape, __ATOMIC_RELAXED);
    __atomic_store_n(&g_source, source, __ATOMIC_RELAXED);
    __atomic_store_n(&g_angle, angle, __ATOMIC_RELAXED);
    __atomic_store_n(&g_flip_pitch, flip_pitch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_flip_roll, flip_roll, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide_sources, hide_sources, __ATOMIC_RELAXED);
    int hud = H->cfg_get(NULL, "priority", v, sizeof v) <= 0 || hud_priority_value(v);
    __atomic_store_n(&g_priority_hud, hud, __ATOMIC_RELEASE);
}

static const char *source_name(int source) {
    return source == SRC_HEAD ? "head" : "aircraft";
}

/* g_mu held */
static int start_worker(void) {
    if (!D) return -1;
    if (!g_frame) {
        const size_t bytes = (size_t)CARD_W * (size_t)CARD_H * 4u;
        g_frame = calloc(1, bytes);
        if (!g_frame) {
            TG_LOG(H, TG_ERROR, "no memory for a %dx%d picture", CARD_W, CARD_H);
            return -1;
        }
    }
    pthread_t thread;
    if (pthread_create(&thread, NULL, worker, NULL) != 0) {
        TG_LOG(H, TG_ERROR, "cannot start the attitude thread");
        return -1;
    }
    pthread_detach(thread);
    g_running = 1;
    return 0;
}

/* g_mu held */
static void stop_worker(void) {
    if (!g_running) return;
    __atomic_store_n(&g_stop_us, now_us(), __ATOMIC_RELEASE);
    __atomic_store_n(&g_stop, 1, __ATOMIC_RELEASE);
    pthread_mutex_lock(&g_osd_mu);
    pthread_cond_signal(&g_input_cv);
    pthread_mutex_unlock(&g_osd_mu);
    __atomic_store_n(&g_presented, 0, __ATOMIC_RELEASE);
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (!(what & TG_CHANGED_CONFIG)) return;
    if (*g_render_path) saved_render_choice(0);
    int old_tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    read_config();
    int new_tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    int source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_mu);
    if (__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) {
        if (g_running && source != g_worker_source) stop_worker();
        if (!g_running && D) start_worker();
    } else {
        stop_worker();
        pthread_mutex_lock(&g_osd_mu);
        g_last_write = 0;
        pthread_mutex_unlock(&g_osd_mu);
    }
    pthread_mutex_unlock(&g_mu);
    if (!__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) status_set(D ? LADDER_OFF : LADDER_NO_DISPLAY);
    if (new_tint != old_tint) {
        if (H) TG_LOG(H, TG_INFO, "OSD colour: %s", TINTS[new_tint].name);
        if (D && D->ui_post(tint_reload_view_ui, NULL) < 0)
            TG_LOG(H, TG_INFO, "OSD colour applies when the OSD view next reloads");
    }
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    uint64_t init_us = now_us();
    H = host;
    __atomic_store_n(&g_mod_ready, 1, __ATOMIC_RELEASE);
    char run[400];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0)
        snprintf(g_status_path, sizeof g_status_path, "%s/" TG_HOME_STATUS, run);
    for (int a = 1; a < 256; a++) g_recip_a[a] = (1u << 24) / (uint32_t)a;
    read_config();
    enum render_choice choice = RENDER_PLATFORM;
    if (H->path(TG_PATH_KIND_CONFIG, NULL, g_render_path, sizeof g_render_path) > 0)
        choice = saved_render_choice(1);
    else g_render_path[0] = 0;
    int direct = choose_direct(__atomic_load_n(&g_enabled, __ATOMIC_ACQUIRE), choice);
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    TG_LOG(H, TG_INFO, "OSD colour: %s", TINTS[tint].name);
    D = H->service_get(TG_SERVICE_DISPLAY, TG_DISPLAY_VERSION);
    if (D) D->ui_post(font_load, NULL);
    if (!D) {
        TG_LOG(H, TG_WARN, "no display service version %d (core.display 1.1.0); nothing can be drawn", TG_DISPLAY_VERSION);
        status_set(LADDER_NO_DISPLAY);
        return 0;
    }
    __atomic_store_n(&g_direct_requested, direct, __ATOMIC_RELEASE);
    if (direct) TG_LOG(H, TG_WARN, "Direct GFX1 may be less stable and can stop dji_arhome");
    else if (choice == RENDER_DIRECT || choice == RENDER_RESET) TG_LOG(H, TG_WARN, "Direct requires HUD enabled and risk accepted at startup, using Platform");
    else TG_LOG(H, TG_INFO, "Rendering: Platform");
    /* the sticks, as DJI's own OSD stick gauge reads them */
    {
        typedef void *(*auto_fn)(const void *, const void *);
        auto_fn ga = (auto_fn)dlsym(RTLD_DEFAULT, "EwGetAutoObject");
        void *obj = dlsym(RTLD_DEFAULT, "DeviceRCgChannelValue");
        void *vmt = dlsym(RTLD_DEFAULT, "__vmt_DeviceRCChannelValue");
        if (ga && obj && vmt) g_rc = ga(obj, vmt);
        if (!g_rc) TG_LOG(H, TG_WARN, "no RC channel object; the throttle gauge stays empty");
    }
    if (!__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) {
        status_set(LADDER_OFF);
        return 0;
    }
    /* g_real_dp is resolved lazily, on the first display-port message: by then every preloaded mod
     * is in place, so the chain reaches the next interposer (the flight-path vector, if loaded
     * after this one) and only then DJI's handler. Resolving here, in tg_mod_init, would cache
     * DJI's function before a later mod is loaded and bypass its hook. */
    int source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_mu);
    int rc = g_running ? 0 : start_worker();
    pthread_mutex_unlock(&g_mu);
    if (rc < 0) return -1;
    TG_LOG(H, TG_DEBUG, "HUD initialization: %llu us", (unsigned long long)(now_us() - init_us));
    TG_LOG(H, TG_INFO, "ready: %s-referenced HUD, %dx%d card at %d,%d", source_name(source),
           CARD_W, CARD_H, CARD_X, CARD_Y);
    return 0;
}
