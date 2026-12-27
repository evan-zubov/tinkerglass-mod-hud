# TinkerGlass HUD (`evan_zubov_hud`)

A standalone [TinkerGlass](https://github.com/tinkerglass-org/tinkerglass) mod for DJI
Goggles 3. It displays flight attitude, speed, altitude, heading, battery and throttle
over the FPV view.

**Upgrading from 1.16.8** — CPU Priority now defaults to HUD. The former VIDEO
option is called DVR. TinkerGlass can reset an obsolete enum value to the new
default, so select DVR after upgrading if you prefer the recording profile.

The mod is ported from the built-in `pitch_ladder` mod in
[tinkerglass](https://github.com/tinkerglass-org/tinkerglass) into a standalone repository
following [tinkerglass-mod-template](https://github.com/tinkerglass-org/tinkerglass-mod-template).
Its mod ID is `evan_zubov_hud` (the `<owner>_<name>` convention for third-party
mods avoids colliding with the built-in `pitch_ladder` mod).

## What it does

- Draws a HUD-style pitch ladder in the selected OSD colour (default white): horizon line,
  10° pitch rungs above and below it (dashed below the horizon), claws at the inner ends,
  degree labels outside, and the fixed flight-path/waterline symbol in the middle.
- Adds F-16 style scrolling tapes: airspeed on the left, altitude on the right and heading
  across the top. Each tape has a sliding scale of ticks and numbers and a fixed pentagonal
  pointer with a semi-transparent fill, the current number and a sharp tip pointing at the
  value on the scale. The pointers sit on the outer edge of the display (left for speed,
  right for altitude, above the scale for heading) while the ticks and numbers face inward;
  positive altitudes sit above the pointer. Heading is labelled every 30 degrees, with
  N/E/S/W at 0/90/180/270 degrees. The source values are read from the flight controller's OSD canvas
  using the Betaflight symbols (`src/main/drivers/osd_symbols.h`): speed after `SYM_SPEED`
  (`0x70`, unit `SYM_KPH` `0x9E` / `SYM_MPH` `0x9D`, plus the older `0x7D/0x7E/0x9F/0x99`
  unit glyphs), altitude after `SYM_ALTITUDE` (`0x7F`, unit `SYM_M` `0x0C` / `SYM_FT`
  `0x0F`), and the numeric heading element's direction arrow (`0x60–0x6F`) followed by three
  digits. The source elements stay enabled in Betaflight's OSD layout; with **Hide OSD
  Sources** on, the mod blanks the forwarded copies of pitch, roll, throttle, heading (both
  numeric and compass bar), altitude and speed before DJI draws them, while still parsing
  the original values for the HUD. Battery voltage and the rest of the FC OSD stay visible
  and tinted. The filter runs live; turning the setting off restores the original elements
  on the next FC repaint. Only hide a field after a visible HUD has submitted its replacement.
  The original throttle stays visible with the gauges disabled. In Head mode the original
  aircraft pitch and roll remain available.
- Adds vertical bars below the speed and altitude pointers for battery/voltage (left, from
  pack voltage 2.5–4.2 V) and throttle stick (right) as percentages, with their labels level
  with the lower end of the tapes; they shift from the selected colour to red as the battery
  empties or the throttle nears full.
- **Flight-OSD tint at plugin level:** the `color` setting selects `green` (`#38FF7A`),
  `orange` (`#FF9A28`) or `white` (DJI's white). The plugin applies it to its own HUD and
  interposes `EwLoadResource` to recolour DJI's original flight-controller OSD atlases
  (`MxDisplayPort{BF,INAV}{HD,Auto}Font`) on the fly; changing the setting live reloads the
  DisplayPort view. White passes DJI's atlases through untouched. Don't combine with another
  mod that interposes `EwLoadResource`/`DuDisplayPortView_onConfigChanged` for the same OSD
  atlases (e.g. a modified OSD Fonts build) — only one plugin should own that hook.
  The goggles' own corner readouts (`DuFontOSDFontSize*`, e.g. battery/timer) use 8-bit
  alpha-coverage glyphs without a palette and stay DJI's white; tinting those needs a
  separate text-draw hook.
- Default `Aircraft` attitude reads the flight controller's exact pitch and roll from the
  OSD inside DJI's process (turn on the pitch and roll readouts in the Betaflight/INAV OSD
  layout); nothing is sent on the bus and DJI's head tracking keeps working. `Head` mode
  uses the goggles' own IMU from `core.hub` for aircraft whose OSD has no such readout.
- Detects the connected camera (O4 Air Unit `140` / O4 Air Unit Pro `141`, from DJI's own UI
  value binding) and the selected live-view aspect ratio (`16:9` / `4:3`, from the camera's
  Video Ratio binding), then scales the ladder with the matching vertical FOV and shifts it
  for camera uptilt. The projection table is:

  | Camera | Aspect | Horizontal FOV | Vertical FOV |
  |---|---|---|---|
  | O4 | 16:9 | 110.4° | 78.0° |
  | O4 | 4:3 | 110.4° | 94.4° |
  | O4 Pro | 16:9 | 110.4° | 78.0° |
  | O4 Pro | 4:3 | 110.4° | 94.4° |
  | fallback (unknown camera/aspect) | 16:9 | 110.4° | 78.0° |

  The 16:9 values are the live-view Standard FOV (117.6° diagonal) shared by the O4 and
  O4 Pro; the O4 Pro's 155° diagonal is only its Ultra Wide recording mode, not the live
  view the goggles draw. A 4:3 frame uses the full sensor height at the same horizontal FOV,
  so `tan(v43/2) = 4/3 · tan(v169/2)`. For an unknown camera the O4 row is used; an unknown
  aspect assumes 16:9; if both are unknown the fallback is O4 16:9. The selection is live:
  switching Aspect Ratio in DJI's camera settings updates the ladder within half a second.
- Degree labels use the goggles' own OSD font through Embedded Wizard, falling back to
  built-in seven-segment vector digits. Colour matching with the flight controller's OSD is
  intentionally not coupled to other mods for now.

The pitch/roll attitude is linearly interpolated between source updates (OSD readout or
head-IMU samples) and then filtered with a One Euro filter (`min_cutoff = 0.6` Hz at rest,
`beta = 0.02` Hz per deg/s of angular rate, `d_cutoff = 1.0` Hz on the speed estimate) so
noise is suppressed at rest while fast maneuvers pass with little lag. The filter runs on a
fixed tick grid at the panel's actual refresh rate, read from `/proc/display/timing` (59.94 Hz
or 100.08 Hz, 60 Hz fallback). The airspeed and heading tapes get the same linear
interpolation between OSD updates and the same One Euro filter on the panel tick grid; heading
uses shortest-arc differences across 360° so the tape and filter do not spin the long way
round through north, and each tape resets/snaps on a unit change, a long gap, or when its OSD
readout disappears and reappears. The altitude OSD element is redrawn only about twice a
second. Its pointer shows the last measured value. The scale predicts motion for up to
0.5 seconds, then the prediction decays back to that measurement. Missing fields survive
brief canvas repaints for 700 ms. Aircraft mode requires both attitude rows to refresh
within that interval. After three seconds without OSD writes the entire canvas expires,
including in Head mode. An unavailable battery or throttle shows dashes unless a local
RC throttle reading is available.

### Overlay and CPU priority

The HUD uses the single shared `core.display` overlay. A worker renders into a reusable
960×1080 BGRA buffer, tracks 16-pixel blocks and premultiplies changed pixels on publication.
ARM64 NEON accelerates spans and stroke coverage. The first frame is published when attitude
arrives. Later updates follow the DJI UI frame counter, with a 250 ms retry if it stalls.
The panel clock drives the filters. Display and recording cadence depend on DJI's compositor.

The worker requests normal scheduling (SCHED_OTHER). HUD defaults to nice 0. DVR requests
nice +2 to yield more CPU time under load. Switching is live and a denied request is logged
with the actual policy and priority. The mod leaves DJI encoder scheduling unchanged.

### Diagnostics

Enable debug logging and compare the following lines over the same flight segment.

- **overlay Hz** reports distinct attitude timestamps observed by the worker, UI frame
  counter increments, renders and changed publications per second. Skipped counts additional
  UI ticks between worker observations during active rendering. Idle counts timer retries.
  Busy counts unsuccessful attempts to acquire the overlay.
- **overlay us** reports mean draw and copy times, mean and maximum sample age when
  processing finishes, mean dirty bounding rectangle as a percentage of the card (zero
  for unchanged renders), and worker CPU as a percentage of one core.
- **HUD initialization** measures startup with the HUD enabled. **overlay release**
  measures time from a stop request until the worker has released its resources.
  A Head mode hub handshake can delay cleanup. Switching sources or disabling the HUD
  requests a stop asynchronously, so the configuration callback can return immediately.

Publication does not confirm that a particular frame reached the panel or DVR. Check
the recording separately for repeats and gaps. Measuring composition time and consumed
frames requires instrumentation in TinkerGlass.

## Safety notes

- The mod writes its runtime status and uses the platform overlay file and lock. When
  another mod owns the overlay, the HUD retries without removing the owner's file.
  On disable or stale attitude the worker releases its card.
- Hide OSD Sources filters outgoing DisplayPort writes only for fields the HUD renders.
  A hidden card or a visibility confirmation older than 150 ms stops suppression.
  Previously blanked fields return when the flight controller sends them again.
- The preload hooks DisplayPortProcess and the DJI font functions EwLoadResource,
  DuDisplayPortView_onConfigChanged and DuDisplayPortView__Done. It does not interpose
  libc functions, so the build keeps FORTIFY enabled.
- Head mode subscribes to the IMU through core.hub. Aircraft mode uses the FC OSD.

### Upgrading from a direct-plane build

With the aircraft grounded and motors off, reboot the goggles after upgrading. Earlier
versions could leave dji_arhome stopped for the current session. This version ignores
a stale gfx1.owned marker and never changes DJI service properties. A normal reboot
lets DJI initialize its own services. Check both eyepieces, menus, Album and FC OSD
before flight. If the stock display remains abnormal, disable the mod and restore
stock operation before further testing.

## Requirements

- DJI Goggles 3 (`zv902`), firmware `01.00.1600`.
- tinkerglass SDK `^1.1.0`, `core.display ^1.1.0`, `core.hub ^1.0.0` — official
  `tinkerglass-org/tinkerglass` platform, no platform fork changes needed.

## Settings

| Key | Type | Default | Meaning |
|---|---|---|---|
| `enabled` | bool | `true` | Show the HUD. |
| `priority` | enum | `HUD` | CPU Priority. Use `HUD` for nice 0 or `DVR` for nice +2 on the overlay worker. |
| `hide_sources` | bool | `true` | Hide the FC's own pitch, roll, throttle, heading, altitude and speed OSD elements so only the HUD shows them; battery voltage stays visible. |
| `color` | enum | `white` | Flight-OSD and HUD tint: `green` (`#38FF7A`), `orange` (`#FF9A28`), `white`. |
| `source` | enum | `Aircraft` | `Aircraft` = FC OSD pitch/roll; `Head` = goggles IMU. |
| `angle` | int | `0` | Camera uptilt in degrees (`-30…60`), Aircraft mode only. |
| `span` | int | `30` | Degrees of pitch above/below the horizon to draw (`10…40`). |
| `width` | int | `50` | Ladder width in % (`10…100`). |
| `opacity` | int | `100` | Opacity in % (`10…100`). |
| `gauges` | bool | `true` | Battery and throttle bars. |
| `labels` | bool | `true` | Degree labels on rungs. |
| `flip_pitch` | bool | `false` | Invert pitch direction. |
| `flip_roll` | bool | `false` | Invert roll direction. |

## Building and testing locally

Run `node test/run.mjs <path-to-tinkerglass>` from this checkout with GCC and pthreads.
Host tests cover overlay ownership, visibility, worker restarts, telemetry, font decoding and
pixel parity with the SDK. Run `node test/layers.mjs` for renderer comparisons. Set
`HUD_SANITIZE=1` with a supported Clang toolchain to enable ASan and UBSan.

Place this checkout under `mods-external/` in a
[tinkerglass platform checkout](https://github.com/tinkerglass-org/tinkerglass) (requires
Node ≥ 24, pnpm, and Android NDK r25+):

```sh
git clone https://github.com/tinkerglass-org/tinkerglass
git clone https://github.com/evan-zubov/tinkerglass-mod-hud tinkerglass/mods-external/tg-hud
cd tinkerglass && pnpm install
./tg dev build
./tg dev push evan_zubov_hud
./tg logs -f --mod evan_zubov_hud
```

The checkout's `mod.json` is picked up automatically from `mods-external/` regardless of
maturity. To build the standalone release archive:

```sh
./tg dev pack --dir=mods-external/tg-hud
# → out/tinkerglass-mod.zip
```

`gen/tg_evan_zubov_hud_contract.h` is generated from `contract.json` by
`./tg dev build` / `./tg dev pack` and committed here.

## Repository layout

```text
mod.json                              # schema 3 standalone manifest
contract.json                         # mod-specific constants
gen/tg_evan_zubov_hud_contract.h      # generated from contract.json
pitch_ladder.c                        # preload library source
tint_ew.h                             # self-contained EW LZW stream codec for OSD tinting
tint_elf.h                            # loaded-ELF symbol byte length for font atlas streams
.github/workflows/ci.yml              # tinkerglass reusable mod-build / mod-release CI
LICENSE, NOTICE, THIRD-PARTY-NOTICES  # AGPL-3.0-or-later and attributions
```

## Publishing

The repository follows the template's publishing setup: `.github/workflows/ci.yml` builds
PRs/pushes with the reusable `mod-build.yaml` workflow and publishes releases from `v*` tags
with `mod-release.yml`. For marketplace discovery, add the `tinkerglass-mod` topic in the
GitHub repository settings and tag a release matching `version` in `mod.json`:

```sh
git tag -a v1.16.9 -m "HUD 1.16.9 with HUD and DVR CPU profiles"
git push origin main v1.16.9
```

## License and credits

AGPL-3.0-or-later. Ported from the Pitch Ladder mod in
[tinkerglass](https://github.com/tinkerglass-org/tinkerglass) (Copyright (c) 2026 Zuim and
contributors). See `LICENSE`, `NOTICE` and `THIRD-PARTY-NOTICES`.
Not affiliated with, authorized, or endorsed by DJI.
