# Goggles 3 flight test of the core.display overlay

Tested v1.16.13 (a5fdff3f27112fb0e353be9e8ec248cbb10572af) on firmware 01.00.1600 with TinkerGlass 0.5.0-dev-965db8e0, core.display 1.2.0 and CPU Priority HUD. The installed library matched the local release. After reboot all seven modules loaded, dji_arhome was running, initialization took 2.414 ms and the worker reported SCHED_OTHER, nice 0. A legacy gfx1.owned marker was present before installation. Physical panel output was not measured.

## Goggles DVR

DJI_0057.MOV contains 3,671 decodable 1920 × 1080 H.264 frames over 73.84 seconds (49.72 fps). No corrupt frames were reported. Relative to 50 fps, 21 frame slots were absent. Ten were in the first second, including a 100 ms hold at 0.24 s. The remaining 11 holds lasted 40 ms each. The earlier DJI_0054.MOV had four missing slots after the first second over about 67 seconds. Different flights cannot establish a CPU or version effect. A warning about aircraft camera recording appears at the start of the new goggles recording.

For a motion proxy, threshold the decoded 4:2:0 chroma planes at U < 112 and V < 103 in x=[330,610), y=[100,420). Count adjacent frames with more than 150 mask changes. From 2.5 to 73 seconds there were 443 such transitions (6.28/s). Thresholds of 100 to 500 gave 6.48 to 5.73/s. From 10 to 11 seconds, 50 video frames showed seven distinct steps. This can miss small movements and include background changes. It measures visible ladder motion in the DVR, not panel refresh or every overlay submission.

## Worker diagnostics

Across 72 approximately one-second reports ending in 07:46:37 through 07:47:48 UTC, mean observed samples were 19.43/s, UI submissions 16.44/s, renders and publications 16.28/s. Mean worker CPU was 16.74% of one core. Median reported draw and overlay write times were 10.47 and 12.37 ms. Mean dirty bounding area was 53.93%. Median of mean sample ages at publication was 58.70 ms. This excludes subsequent display latency.

At 07:47:02 UTC the worker skipped nine UI submissions, averaged 113.4 ms per overlay write across six renders and reported a maximum sample age of 679.6 ms. These are elapsed times including scheduling. There was no corresponding long DVR timestamp gap.

## Decision

Keep the branch experimental. The worker follows D->frames() and writes to a shared card. The platform polls the latest sequence and posts overlay_apply to the UI thread. Publications can be superseded. Measure sequence consumption, copy retries and UI presentation before attributing the difference to one stage. Compare against a matched direct-plane recording and discuss a synchronized surface API if the UI path remains limiting.
