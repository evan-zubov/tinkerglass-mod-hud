// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef _WIN32
#include <windows.h>
#include <io.h>
#define O_CLOEXEC 0
#define LOCK_EX 2
#define LOCK_NB 4
#define flock(fd, flags) 0
#define fchmod(fd, mode) 0
#define fsync _commit
static int make_temp(char *path) {
    if (!_mktemp(path)) return -1;
    return open(path, O_BINARY | O_CREAT | O_EXCL | O_RDWR, 0600);
}
#define mkstemp make_temp
#define rename(a,b) (MoveFileExA(a,b,MOVEFILE_REPLACE_EXISTING) ? 0 : -1)
#else
#include <sys/file.h>
#endif
#include "render_config.h"

static const char path[] = "./hud.conf";
static void save(const char *text) {
    FILE *f = fopen(path, "wb");
    assert(f && fputs(text, f) >= 0 && !fclose(f));
}
static void check(const char *text, enum render_choice state, const char *expected) {
    char buf[8193];
    save(text);
    assert(read_render_pair(path, buf) == state);
    assert(choose_direct(1, state) == (state == RENDER_DIRECT));
    assert(!choose_direct(0, state));
    assert(!reset_render_pair(path));
    assert(!reset_render_pair(path));
    FILE *f = fopen(path, "rb");
    assert(f);
    size_t n = fread(buf, 1, sizeof buf, f);
    assert(n == strlen(expected) && !memcmp(buf, expected, n));
    fclose(f);
    assert(read_render_pair(path, buf) == (state == RENDER_RESET ? RENDER_PLATFORM : state));
}
int main(void) {
    char buf[8193];
    assert(read_render_pair(path, buf) == RENDER_PLATFORM);
    check("", RENDER_PLATFORM, "");
    check("rendering=Direct\n", RENDER_RESET, "");
    check("rendering=Direct\ndirect_risk=0\n", RENDER_RESET, "");
    const char *confirmed = "direct_risk=1\nrendering=Direct\n";
    check(confirmed, RENDER_DIRECT, confirmed);
    check("enabled=1\nrendering=Platform\ncolor=green\ndirect_risk=1\npriority=HUD",
          RENDER_RESET, "enabled=1\ncolor=green\npriority=HUD");
    check("direct_risk=1\n", RENDER_RESET, "");
    check("rendering=Direct\ndirect_risk=1\ndirect_risk=0", RENDER_RESET, "");
    check("rendering=Direct\ndirect_risk=true\n", RENDER_RESET, "");
    check("rendering=Platform\ndirect_risk=0", RENDER_PLATFORM, "rendering=Platform\ndirect_risk=0");
    check("other=Direct\r\nrendering=Direct\r\n", RENDER_RESET, "other=Direct\r\n");
    save("rendering=Direct\n");
    assert(read_render_pair(path, buf) == RENDER_RESET);
    save(confirmed);
    assert(!reset_render_pair(path) && read_render_pair(path, buf) == RENDER_DIRECT);
    memset(buf, 'x', sizeof buf - 1);
    buf[8192] = 0;
    save(buf);
    assert(reset_render_pair(path) < 0 && read_render_pair(path, buf) == RENDER_ERROR);
    return 0;
}
