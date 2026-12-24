# C2D feasibility for HUD v1.16.4

## Decision

Keep the existing sparse CPU renderer and direct GFX1 presentation. Splitting
the ladder and instruments is visually feasible in a host model, but sending
two full surfaces to C2D adds traffic to a shared part of the recording path.
The evidence does not establish a frame-time benefit.

## Observations on the tested goggles

- The read-only kernel status in /proc/c2d/status showed three instances
  owned by dji_media_server and dji_glasses. Samples showed a 1920x1080
  rgb888-i32 to yuv420sp-8 conversion. Recording logs also mention OMXC2d
  on Graph5. These observations establish shared use, not saturation.
- The C2D wrapper supports two source frames and a destination. The HAL has
  blocking, queued and software paths. A successful draw alone does not
  establish hardware acceleration. Its format translation table maps the
  HUD format 20015 to 32. This does not confirm that both inputs and the
  output support straight-alpha BGRA with preserved destination alpha.
- The stock EagleCamera2d rotation path selects six discrete values.
  No continuous roll transform was identified. Keep projected geometry and
  text on the CPU. The stock wrapper invokes global HAL initialization and
  teardown. Do not reuse that lifecycle inside dji_glasses.

## Host model

Run `node test/layers.mjs` with GCC. It extracts the production renderer,
draws a single reference and two transparent layers (ladder underneath
instruments), then recombines them using the existing straight-alpha math.
It uses fallback glyphs, O4 16:9, green, three rotating destination masks,
three warm-up frames and 100 measured frames per opacity. Counts are totals
except for copied bytes. The model does not exercise hardware or measure FPS.

| Opacity | Visible pixels | Overlap | Changed | Max channel error / 255 | One layer B/frame | Two layers B/frame |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 100% | 4403959 | 6546 | 55 | 1 | 454555 | 458485 |
| 50% | 4402686 | 6538 | 110 | 1 | 454494 | 458422 |

A 960 by 1080 BGRA surface is 4,147,200 bytes. Two full reads and one
full write at 100 Hz imply 1.244 GB/s of logical traffic before sparse
uploads and scanout. This is a model, not a measured DRAM rate. Sparse
uploads alone remain about 45.5 MB/s at 100 Hz in either design.
Even a cached instrument layer needs refresh when readings change.

## Conditions for reconsidering C2D

1. Establish documented or stock examples of BGRA over BGRA with output
   alpha, crop bounds, stride and completion semantics. Check transparent
   corners, half-alpha edges and layer order against the CPU reference.
2. Prefer small regions with persistent output per free slot. Clear both old
   and new bounds. Do not hand a slot to GFX1 until composition completes,
   or recycle it until display release. On timeout quarantine outstanding
   buffers and fall back only with independent storage.
3. Before any device trial, verify the aircraft is grounded, establish an
   isolated test environment and avoid raw ION synchronization. No C2D
   commands were submitted in this investigation.
4. Compare matched recordings against v1.16.4 at nice +2. Measure thread CPU,
   wall-time percentiles, missed panel deadlines, C2D queue wait, display
   repeats and MOV intervals over 20 ms. Separate startup from steady state.
   Reject a change that improves HUD timing at the expense of recording.
