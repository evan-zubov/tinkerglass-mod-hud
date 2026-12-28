# Issue 13 follow-up for v1.16.15

[Review of v1.16.9](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8121915823) · [Maintainer request](https://github.com/tinkerglass-org/tinkerglass-mods/issues/13#issuecomment-8122216841)

The upstream attestation covers v1.16.9 only. The following assessment is local to the core-display branch. Finding numbers follow the order of the review.

| Finding | Disposition | Evidence and limits |
|---|---|---|
| 1. Stopping a DJI service | Open for Direct | `arhome_take` can still stop dji_arhome. Platform leaves the service untouched. Opt-in does not remove the platform policy concern. |
| 2. Private HAL and ION access | Open for Direct | The hooks remain exported. `choose_direct` requires HUD enabled at startup, Direct selected and acknowledgement set. The hooks pass calls through otherwise. Moving this backend to TinkerGlass requires platform support. |
| 3. HAL table overwrite | Fixed | `duss_hal_initialize` reserves an ION slot and a terminator. It never writes the copy back into the caller's table. `test_hal` checks original bytes and canaries on success and failure for six sizes, existing ION, missing symbols and both modes. |
| 4. Init and exit polling | Polling removed from both paths | `tg_mod_init` starts the worker without service recovery. Only worker acquisition and rollback may call `wait_prop`. `hud_fini` issues at most one restore request per ownership claim without polling. A synchronous property write can still block. Restoration after process termination is not guaranteed. |
| 5. Real-time scheduling | Fixed | `hud_thread_priority` requests SCHED_OTHER and priority 0 for both threads. Nice is 0 for HUD and +2 for DVR. It logs the actual scheduler and nice value. Check both profiles on hardware. |
| 6. FORTIFY | Retained with rationale | [Platform instructions](https://github.com/tinkerglass-org/tinkerglass/blob/965db8e0f1bdfcf77db052e134f747b8fa7cbd3c/docs/mods.md#L769) specify -U_FORTIFY_SOURCE for libc interposition. The G3 library defines DJI, EW and TinkerGlass symbols only. NDK llvm-nm -D confirmed imports of fortified memcpy, strlen, strchr, strrchr, vsnprintf and write. Revisit if libc hooks are added. |
| 7. Transparency | Implemented, device layout pending | The manifest summary, capabilities, rendering help, conditional acknowledgement label and active status disclose HAL changes and the possible service stop. Platform is the default. The README explains reboot, service lifetime, fallbacks and scheduling. Check label truncation on the actual displays. |

## Local verification

Host tests and layer comparisons passed. G3 source and archive checks with --strict passed for firmware 01.00.1600 using the TinkerGlass 965db8e0 source snapshot and NDK 27.1.12297006. The snapshot lacks platform Git metadata. The packer reported that while producing a valid archive.

Archive SHA-256 for the local test build is `06efd5078a8c0105c82e4cfd7a9fc08f2b29067b16398d8c8a7c77268bada433`. No v1.16.15 device or flight test has been performed. See [remaining tests](../TODO.md).
