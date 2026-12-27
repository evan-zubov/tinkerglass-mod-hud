// SPDX-License-Identifier: AGPL-3.0-or-later
// Build the production routines without Android headers or DJI libraries.
import { readFileSync, writeFileSync, mkdtempSync, rmSync } from "node:fs";
import { execFileSync } from "node:child_process";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const sanitize = process.env.HUD_SANITIZE === "1"
    ? ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"] : [];
const root = fileURLToPath(new URL("..", import.meta.url));
const src = readFileSync(join(root, "pitch_ladder.c"), "utf8").replaceAll("\r\n", "\n");
function section(begin, end) {
    const i = src.indexOf(begin), j = src.indexOf(end, i);
    if (i < 0 || j < 0) throw Error("Missing section " + begin);
    return src.slice(i, j);
}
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
    section("static int tint_build_atlas(", '__attribute__((visibility("default"))) void *EwLoadResource'),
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
