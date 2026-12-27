# HUD review follow-up

See [review of v1.16.9](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8121915823) and [maintainer feedback](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8122216841). Version numbers below are proposed milestones. Keep experimental builds local.

## Font resource validation — device verification

- [ ] Confirm on Goggles 3 firmware 01.00.1600 that all four DJI OSD atlas streams expose readable dynamic symbols with valid byte extents, so OSD tinting remains active.

## 1.16.13 — Verify core.display on Goggles 3

- [ ] Verify on-device startup with HUD enabled and disabled, including migration from a previous direct-plane build with a stale gfx1.owned marker. Reboot and check both eyepieces, DJI service state and the stock UI.
- [ ] Test overlay contention, menu hide/restore, IMU disconnect, stale attitude, rapid source changes and disabling HUD. Confirm the original FC OSD returns and other overlay owners remain unaffected.
- [ ] Measure initialization and release latency against 50 ms and 100 ms targets, including unresponsive core.hub and idle UI cases. Check actual SCHED_OTHER and nice values after switching HUD (0) ↔ DVR (+2).
- [ ] Compare UI, render and publication rates, sample age, dirty area and CPU against recordings before deciding whether to merge core-display or discuss a platform API extension.

## 1.16.14 — Measure and optimize overlay rendering (P1)

- [ ] Profile rendering, buffer copies and core.display composition separately. Check whether dirty regions reduce downstream copying.
- [ ] Check for per-frame allocations and stale pixels after moving or hiding elements on hardware.
- [ ] Measure idle wakeups and redundant rendering when the UI stalls. Evaluate a lower wakeup rate without breaking freshness or visibility checks.

## 1.16.15 — Compare scheduling and recording quality (P1)

- [ ] Compare SCHED_OTHER at nice 0 and -3 for HUD against nice +2 for DVR. Test switching both ways. Select the least aggressive setting that meets measured performance needs.
- [ ] Compare HUD off, archived v1.16.9 GFX1 results and the new overlay at 1080p60 and 1080p100, each with DVR on and off. Record firmware, TinkerGlass build, HUD tag and commit for each run. Flag missing baseline data.
- [ ] Measure HUD worker and dji_glasses CPU use, render and copy times including P95/P99, actual HUD cadence and telemetry latency. Check DVR timestamps, dropped and duplicate frames, and HUD motion at the recording's actual frame rate.

## 1.17.0 — Validate and prepare for review (P1–P2)

- [ ] Test on Goggles 3 with firmware 01.00.1600 and the target TinkerGlass build. Complete 10 cold starts, 20 HUD on/off cycles and 10 TinkerGlass stop/start cycles. Check startup health and dji_arhome state throughout.
- [ ] Test upgrade, uninstall and reinstall. Verify Album, menus, proximity sensor, both physical displays, overlay contention and stock OSD recovery. Check the eyepieces directly even when screenshots look correct.
- [ ] Update mod.json, menu help and README with actual output timing, CPU Priority behavior, hooks, compatibility limits and DVR trade-offs. Remove obsolete GFX1 and guaranteed refresh-rate claims.
- [ ] Run host and layer tests, the target build and strict source and archive checks. Review the release diff and map each of the seven findings to a fix or documented rationale.
- [ ] Decide whether stability and performance justify Beta. Follow AGENTS.md for versioning and rollback. Once authorized, publish the release and submit its exact archive for fresh maintainer review.

## Longer term — Platform support

- [ ] Discuss a shared accelerated display API with TinkerGlass maintainers. Cover surface acquisition and release, VSync, presentation, buffer ownership, arbitration and recovery after crashes. Keep hardware control in the platform.
