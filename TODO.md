# HUD review follow-up

See [review of v1.16.9](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8121915823) and [maintainer feedback](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8122216841). Version numbers below are proposed milestones. Keep experimental builds local.

## Font resource validation — device verification

- [ ] Confirm on Goggles 3 firmware 01.00.1600 that all four DJI OSD atlas streams expose readable dynamic symbols with valid byte extents, so OSD tinting remains active.

## 1.16.13 — Verify core.display on Goggles 3

- [ ] Verify startup with HUD disabled. Check both eyepieces and the stock UI after migration on hardware.
- [ ] Test overlay contention, menu hide/restore, IMU disconnect, stale attitude, rapid source changes and disabling HUD. Confirm the original FC OSD returns and other overlay owners remain unaffected.
- [ ] Measure release latency against 100 ms and verify the 50 ms initialization target with unresponsive core.hub and idle UI. Check actual SCHED_OTHER and nice values after switching HUD (0) ↔ DVR (+2).
- [ ] Measure overlay consumption and UI presentation against the recorded ladder cadence. Compare with a matched direct-plane run before deciding on a platform API extension.

## Verify rendering selection on Goggles 3

- [ ] Verify the shortened Direct risk label with and without focus on Goggles 3. See [settings test](docs/settings-1.16.16.md).
- [ ] Check the web app save flow and immediate reopening before the watcher runs. Confirm that Platform, unconfirmed Direct and startup with HUD off leave the HAL table and DJI service untouched.
- [ ] Exercise the local surface provider on hardware. Check visibility under menus, service ownership, failure recovery, return to Platform and 60/100 Hz pacing against actual panel and DVR output.

## Measure and optimize overlay rendering (P1)

- [ ] Profile rendering, buffer copies and core.display composition separately. Check whether dirty regions reduce downstream copying.
- [ ] Check for per-frame allocations and stale pixels after moving or hiding elements on hardware.
- [ ] Measure idle wakeups and redundant rendering when the UI stalls. Evaluate a lower wakeup rate without breaking freshness or visibility checks.

## Compare scheduling and recording quality (P1)

- [ ] Compare SCHED_OTHER at nice 0 and -3 for HUD against nice +2 for DVR. Test switching both ways. Select the least aggressive setting that meets measured performance needs.
- [ ] Compare HUD off, archived v1.16.9 GFX1 results and the new overlay at 1080p60 and 1080p100, each with DVR on and off. Record firmware, TinkerGlass build, HUD tag and commit for each run. Flag missing baseline data.
- [ ] Measure HUD worker and dji_glasses CPU use, render and copy times including P95/P99, actual HUD cadence and telemetry latency. Check DVR timestamps, dropped and duplicate frames, and HUD motion at the recording's actual frame rate.

## Verify tape animation on Goggles 3

- [ ] With Animation on, confirm the speed, altitude and heading tapes are hidden while disarmed, enter together from the left, top and right edges about 1 s after arming while fading to the selected Opacity, and slide back out while fading over half a second on disarm. Confirm Hide OSD Sources keeps the FC's heading, speed and altitude elements hidden while the HUD tapes are offscreen or moving, and that they do not flash through during the arming screen. Check the Speed Tape, Altitude Tape and Heading Tape switches with Hide OSD Sources, Platform and Direct, Aircraft and Head modes, and Animation off.
- [ ] Confirm the arm state follows DJI's motor status on the target firmware and keeps the tapes visible when the aircraft is disconnected or the status property is unavailable.

## Verify live OSD colour switching on Goggles 3

- [ ] Change the OSD colour between green, orange and white while an aircraft OSD is active and confirm both the HUD and the remaining flight-controller OSD recolour without a reboot.

## Further hardware validation (P1–P2)

- [ ] Test on Goggles 3 with firmware 01.00.1600 and the target TinkerGlass build. Complete 10 cold starts, 20 HUD on/off cycles and 10 TinkerGlass stop/start cycles. Check startup health and dji_arhome state throughout.
- [ ] Test upgrade, uninstall and reinstall. Verify Album, menus, proximity sensor, both physical displays, overlay contention and stock OSD recovery. Check the eyepieces directly even when screenshots look correct.
- [ ] Document measured output timing and DVR trade-offs for both modes after hardware validation.

## Longer term — Platform support

- [ ] Discuss a shared accelerated display API with TinkerGlass maintainers. Cover surface acquisition and release, VSync, presentation, buffer ownership, arbitration and recovery after crashes. Keep hardware control in the platform.
