# HUD review follow-up

See [review of v1.16.9](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8121915823) and [maintainer feedback](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8122216841). Version numbers below are proposed milestones. Keep experimental builds local.

## 1.16.10 — Fix memory corruption (P0)

- [ ] Remove the oversized copy back into the caller's device table when HAL initialization fails. Leave the caller's table intact and preserve the original error.
- [ ] Test empty, minimal, full and already populated ION tables with a mock HAL. Check bounds and guard bytes on success and failure.
- [ ] Audit buffer sizes, array indexing, memcpy and memmove in the OSD parser, renderer and font codec. Run host tests under AddressSanitizer and UndefinedBehaviorSanitizer.

## 1.16.11 — Use core.display exclusively (P0–P1)

- [ ] Remove the HAL initialization and device-open hooks, ION table injection, direct GFX1 allocation, plane management and panel thread. Inspect the built library for residual hooks and HAL calls, including when HUD starts disabled.
- [ ] Remove all changes to DJI system properties and service state. Test an upgrade from v1.16.9 with a stale gfx1.owned marker. Document how to restore stock service state after a reboot without the mod controlling dji_arhome.
- [ ] Use the core.display overlay for all HUD output. Release it on disable or signal loss. Verify that a busy, hidden or unavailable overlay leaves the original flight-controller OSD visible.
- [ ] Remove property polling from initialization and shutdown. Audit worker waits and joins with no frames or telemetry. Measure initialization and disable latency against targets of 50 ms and 100 ms respectively.
- [ ] Remove SCHED_FIFO. Start with SCHED_OTHER and nice 0 for HUD, nice +2 for DVR. Keep HUD as the default. Verify the actual policy and nice value after live changes and handle denied priority changes.
- [ ] Inspect ELF imports and exports against the target SDK's libc interposition rules. Add -U_FORTIFY_SOURCE only if applicable and document the decision.

## 1.16.12 — Measure and optimize overlay rendering (P1)

- [ ] Profile rendering, buffer copies and core.display composition separately. Check whether dirty regions reduce downstream copying.
- [ ] Preserve NEON, dirty-block clearing, partial copies and cached glyphs. Check for per-frame allocations and stale pixels after moving or hiding elements.
- [ ] Pace updates from UI frames with a bounded fallback. Avoid busy waiting, skip missed deadlines and suppress redundant copies without breaking freshness or visibility checks.

## 1.16.13 — Compare scheduling and recording quality (P1)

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
