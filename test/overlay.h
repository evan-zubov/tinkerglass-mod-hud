// SPDX-License-Identifier: AGPL-3.0-or-later
static int visible, hidden, unlinks, closes, sessions, g_vis_queued;
static int is_visible(void) { return visible; }
static int is_hidden(void) { return hidden; }
static struct { int (*overlay_shown)(void), (*gui_hidden)(void); } display = {is_visible, is_hidden}, *D = &display;
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_worker_source, g_source, g_running, g_stop;

static void mock_unlink(const char *path) {
    assert(!strcmp(path, "overlay") && g_ov.lock_fd >= 0);
    ++unlinks;
}
static void mock_close(int fd) {
    assert(fd >= 0);
    if (fd == g_ov.lock_fd) assert(unlinks == 1);
    ++closes;
}
static void run_session(int src) {
    assert(!g_stop && g_running && src == sessions);
    assert(pthread_mutex_trylock(&g_mu) == 0);
    if (++sessions == 1) g_source = 1;
    else g_enabled = 0;
    g_stop = 1;
    pthread_mutex_unlock(&g_mu);
}

#define unlink mock_unlink
#define close mock_close
#define munmap(ptr, len) assert((ptr) && (len))
#include "overlay.inc"
#undef munmap
#undef close
#undef unlink

static void test_overlay_lifecycle(void) {
    assert(overlay_due(1, 0, 0));
    assert(!overlay_due(0, 0, STALL_MS - 1));
    assert(overlay_due(0, 0, STALL_MS));
    assert(overlay_due(0, 1, 0) && overlay_due(0, 4, 1));
    overlay_end(); /* Another mod owns the path. */
    assert(!closes && !unlinks);
    visible = 1;
    ui_vis_poll(NULL);
    assert(g_visible_us == tick);
    g_presented = HUD_ATT;
    hidden = 1;
    ui_vis_poll(NULL);
    assert(!g_visible_us && !g_presented);
    hidden = visible = 0;
    g_presented = HUD_ATT;
    ui_vis_poll(NULL);
    assert(!g_visible_us && !g_presented);
    tg_popup_hdr header = {0};
    g_ov.map = &header;
    g_ov.len = sizeof header;
    g_ov.fd = 3;
    g_ov.lock_fd = 4;
    g_presented = HUD_ATT;
    overlay_end();
    overlay_end();
    assert(closes == 2 && unlinks == 1 && !g_ov.map && !g_presented);
    g_running = 1;
    worker(NULL);
    assert(!g_running && sessions == 2);
    g_enabled = 1;
}
