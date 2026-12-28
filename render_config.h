// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once

/* TinkerGlass stores bools as 1/0. Read both keys from the same revision.
 * A mismatched pair is never permission to use Direct. Remove both keys
 * to restore their manifest defaults, preserving every other line. */
enum render_choice { RENDER_ERROR = -1, RENDER_PLATFORM, RENDER_DIRECT, RENDER_RESET };

static int choose_direct(int enabled, enum render_choice choice) {
    return enabled && choice == RENDER_DIRECT;
}

static enum render_choice render_pair(char *text) {
    char *out = text;
    int seen_mode = 0, seen_risk = 0, direct = 0, accepted = 0, invalid = 0;
    for (char *line = text; *line;) {
        char *end = strchr(line, '\n');
        size_t bytes = end ? (size_t)(end - line) + 1 : strlen(line);
        if (end) *end = 0;
        if (!strncmp(line, "rendering=", sizeof("rendering=") - 1)) {
            direct = !strcmp(line, "rendering=Direct");
            if (seen_mode || (!direct && strcmp(line, "rendering=Platform"))) invalid = 1;
            seen_mode = 1;
        } else if (!strncmp(line, "direct_risk=", sizeof("direct_risk=") - 1)) {
            accepted = !strcmp(line, "direct_risk=1");
            if (seen_risk || (!accepted && strcmp(line, "direct_risk=0"))) invalid = 1;
            seen_risk = 1;
        } else {
            if (end) *end = '\n';
            if (out != line) memmove(out, line, bytes);
            out += bytes;
        }
        line += bytes;
    }
    *out = 0;
    if (invalid || direct != accepted) return RENDER_RESET;
    return direct ? RENDER_DIRECT : RENDER_PLATFORM;
}

/* Same upper bound as tgc_cfg_set. Reject truncated or binary input. */
static enum render_choice read_render_pair(const char *path, char text[8193]) {
    FILE *f = fopen(path, "rb");
    if (!f) return errno == ENOENT ? RENDER_PLATFORM : RENDER_ERROR;
    size_t n = fread(text, 1, 8192, f);
    int ok = !ferror(f) && n < 8192 && !memchr(text, 0, n);
    fclose(f);
    if (!ok) return RENDER_ERROR;
    text[n] = 0;
    return render_pair(text);
}

/* No config setter in tg_host. Serialize with the platform writer and
 * re-read after locking so a newer valid choice always wins. */
static int reset_render_pair(const char *path) {
    const char *slash = strrchr(path, '/');
    if (!slash) return -1;
    char lock[512], tmp[512], text[8193];
    if (snprintf(lock, sizeof lock, "%.*s/.lock", (int)(slash-path), path) >= (int)sizeof lock ||
        snprintf(tmp, sizeof tmp, "%s.XXXXXX", path) >= (int)sizeof tmp) return -1;
    int fd = open(lock, O_RDONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    int rc = -1;
    for (int i = 0; flock(fd, LOCK_EX | LOCK_NB); ++i) {
        if (errno != EWOULDBLOCK || i >= 20) goto done;
        usleep(10000);
    }
    enum render_choice state = read_render_pair(path, text);
    if (state != RENDER_RESET) {
        rc = state == RENDER_ERROR ? -1 : 0;
        goto done;
    }
    int out = mkstemp(tmp);
    if (out < 0) goto done;
    size_t bytes = strlen(text);
    int ok = !fchmod(out, 0644) && write(out, text, bytes) == (ssize_t)bytes && !fsync(out);
    if (close(out)) ok = 0;
    if (ok && !rename(tmp, path)) rc = 0;
    else unlink(tmp);
done:
    close(fd);
    return rc;
}
