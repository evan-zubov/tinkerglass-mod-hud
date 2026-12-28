// SPDX-License-Identifier: AGPL-3.0-or-later
// Build the production routines without Android headers or DJI libraries.
import { readFileSync, writeFileSync, mkdtempSync, rmSync } from "node:fs";
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const sanitize = process.env.HUD_SANITIZE === "1"
    ? ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"] : [];
const root = fileURLToPath(new URL("..", import.meta.url));
const src = readFileSync(join(root, "pitch_ladder.c"), "utf8").replaceAll("\r\n", "\n");
const provider = readFileSync(join(root, "gfx1_surface.h"), "utf8").replaceAll("\r\n", "\n");
function section(begin, end, srcText = src) {
    const src = srcText;
    const i = src.indexOf(begin), j = src.indexOf(end, i);
    if (i < 0 || j < 0) throw Error("Missing section " + begin);
    return src.slice(i, j);
}
// Guard the user-visible opt-in and scheduling decisions from review #13.
const manifest = JSON.parse(readFileSync(join(root, "mod.json"), "utf8"));
const { rendering, direct_risk, animation, speed_tape, altitude_tape, heading_tape } = manifest.config;
assert.equal(rendering.default, "Platform");
assert.equal(direct_risk.default, false);
assert.deepEqual(direct_risk.when.rendering, ["Direct"]);
assert.equal(animation.type, "bool");
assert.equal(animation.label, "Animation");
assert.equal(animation.default, true);
assert.equal(animation.live, true);
assert.match(src, /cfg_get\(NULL, "animation"/);
for (const [key, label, option] of [
    ["speed_tape", "Speed Tape", speed_tape],
    ["altitude_tape", "Altitude Tape", altitude_tape],
    ["heading_tape", "Heading Tape", heading_tape],
]) {
    assert.equal(option.type, "bool");
    assert.equal(option.label, label);
    assert.equal(option.default, true);
    assert.equal(option.live, true);
    assert.match(src, new RegExp(`cfg_get\\(NULL, "${key}"`));
}
for (const text of [manifest.summary, direct_risk.label, rendering.help]) {
    assert.match(text, /HAL/);
    assert.match(text, /dji_arhome/);
}
assert.doesNotMatch(src + provider, /SCHED_FIFO|SCHED_RR/);
assert.match(src, /target_policy = SCHED_OTHER/);
assert.doesNotMatch(src.slice(src.indexOf("int tg_mod_init(")),
                    /wait_prop|arhome_|__system_property_set/);
const code = [
    section("#define CARD_W", "#define CARD_X"),
    section("#define STALL_MS", "#define OE_MIN_CUTOFF"),
    section("static int overlay_due(", "static void run_session("),
    section("#define STALE_US", "#define RETRY_MS"),
    section("enum { SPEED_UNIT_KMH", "/* Smoothed tape"),
    section("/* The message as dji_glasses", "/* Wake on new samples"),
    section("#define OSD_FWD_MAX", "/* Exported, and named after DJI"),
    section("#define ALT_VEL_TAU_S", "/* ---- Filter state"),
    section("enum { TINT_GREEN", "static volatile int g_tint"),
    section("typedef struct {                        /* ewextbmp.h XBmpFrameRes", "static void tint_stock_resolve(void)"),
    section("static int tint_new_generation(", '__attribute__((visibility("default"))) void *EwLoadResource'),
    section("static int hud_priority_value(", "static int hud_priority_mode("),
    section("static unsigned overlay_write(", "static void overlay_end(")
].join("\n");
const dir = mkdtempSync(join(tmpdir(), "tg-hud-"));
try {
    writeFileSync(join(dir, "hud.inc"), code);
    writeFileSync(join(dir, "overlay.inc"), [
        section("static void overlay_end(", "static uint64_t now_us("),
        section("static void ui_vis_poll(", "static int g_priority_hud"),
        section("static void *worker(", "/* ---- OSD colour:")
    ].join("\n"));
    writeFileSync(join(dir, "surface.inc"), [
        section("static int g_direct_requested;", '#include "render_config.h"'),
        section("typedef struct { const char *name; void *attach", '__attribute__((visibility("default")))\nint duss_hal_device_open', provider),
        section("typedef struct __attribute__((packed))", "static volatile int g_arhome_owned", provider),
        section("static int arhome_request_restore(", "static void arhome_give(", provider),
        section("static void hud_fini(", "static int direct_pop(", provider),
        section("static int direct_alloc(", "/* dji_arhome's live", provider),
        section("static int direct_set_enabled(", "static int hud_irq_read(", provider),
        section("struct hud_surface {", "static hud_surface *local_acquire", provider),
        section("static int local_present(", "static void local_release(", provider),
        section("static int direct_pop(", "static int direct_load(", provider),
        section("static unsigned hud_divisor(", "/* Only this binding"),
        section("typedef struct {\n    const hud_surface_api *display;", "/* ---- the worker: attitude")
    ].join("\n"));
    const configExe = join(dir, "render_config.exe");
    execFileSync(process.env.CC || "gcc", [...sanitize, "-O2", "-std=gnu11", "-I", root,
        join(root, "test", "render_config.c"), "-o", configExe], { stdio: "inherit" });
    execFileSync(configExe, [], { cwd: dir, stdio: "inherit" });
    console.log("PASS: saved rendering, confirmation reset, stale repair and config preservation");
    const surfaceExe = join(dir, "surface.exe");
    execFileSync(process.env.CC || "gcc", [...sanitize, "-O2", "-std=gnu11", "-pthread", "-I", dir,
        "-I", root, join(root, "test", "surface.c"), "-o", surfaceExe], { stdio: "inherit" });
    for (let failure = 0; failure <= 6; failure++)
        execFileSync(surfaceExe, [String(failure)], { stdio: "inherit" });
    console.log("PASS: rendering opt-in, HAL bounds, GFX1 buffer failures, sparse copy, VSync and surface lifecycle");
    const exe = join(dir, "test.exe");
    execFileSync(process.env.CC || "gcc", [...sanitize, "-O2", "-std=gnu11", "-pthread", "-I", dir,
        "-I", join(root, "gen"), "-I", resolve(process.argv[2] || "../tinkerglass", "device/sdk"),
        join(root, "test", "hud.c"), "-lm", "-o", exe], { stdio: "inherit" });
    execFileSync(exe, [], { stdio: "inherit" });
    const elfExe = join(dir, "tint_elf_test.exe");
    execFileSync(process.env.CC || "gcc", [...sanitize, "-O2", "-std=gnu11",
        "-I", join(root, "test", "elf_stub"), "-I", root,
        join(root, "test", "tint_elf_test.c"), "-o", elfExe], { stdio: "inherit" });
    execFileSync(elfExe, [], { stdio: "inherit" });
    console.log("PASS: LZW, font atlas extents, ELF bounds, OSD masking, overlay cadence, parity, ownership, visibility and worker restart");
} finally {
    rmSync(dir, { recursive: true, force: true });
}
