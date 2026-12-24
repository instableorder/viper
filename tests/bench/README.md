# Benchmark results

The tracked results of the benchmark harness (`viper --bench`, run by
`tools/local/check.sh bench` and `bench-vr`). The table below is generated:
the bench step merges each run's rows into it, so a later branch compares
line by line with the same camera, theatre and resolution. Commit the change,
run the bench, then commit the updated table. Numbers are only comparable on
the same GPU and driver; every row says which.

## What a row means

- **Samples are raw**, not the smoothed times of the F3 overlay: one GPU
  timestamp per pass *boundary* per frame, written before the pass's barriers
  (two frames behind the CPU, which does not matter for a static scene), so a
  pass's time includes the barrier and layout-transition work it prepares. A
  pass that did not run in a frame (terrain uploads, shadow updates) counts
  0 ms there.
- **Frame-count driven.** The run waits until the terrain streamer has nothing
  pending for 30 frames in a row (it fails after 7,200 frames), warms up for
  120 frames, then samples the `--bench N` frames the step asked for (check.sh:
  `VIPER_CHECK_BENCH_FRAMES`, default 600). Nothing reads the wall clock.
- **Fixed conditions:** the run starts with the sim paused and vsync off, the
  sun and date at the run's epoch (`--utc`, default 2026-10-15T18:30), exposure
  fixed at EV100 14 (automatic exposure adapts and so would the costs). The row
  states the sim clock and the window's present mode as they were when the run
  ended, so a run that was unpaused or fell back to FIFO shows. Resolution, MSAA
  and render scale are those of the run. The flat-screen window is the app's
  default size unless the bench step is run under another window size; the row
  states the swapchain size.
- **Skew flags:** `busy_frames` counts sampling frames in which the terrain was
  still loading or refreshing shadow caches, `untimed_frames` counts frames whose GPU timestamps were not
  ready (their pass times are 0). A row with either non-zero is skewed; re-run
  it.
- **GPU to itself:** the bench steps do not start, and stop, while another program
  computes on the GPU with 1 GB or more of its memory (`VIPER_CHECK_SHARED_GPU=1`
  runs anyway). Rows state the memory in use and the least that was left while
  sampling (`memory`); below 512 MB the driver may move images to the PC's memory,
  and the row says it is not a baseline.
- **p50 / p95:** the median and the nearest-rank 95th percentile of the
  per-frame values (one of the samples, never an interpolation). "Total" is the
  sum of the passes of each frame.
- **p99 / max, span, unattributed:** rows also carry the nearest-rank p99 and
  the maximum of every series (a stutter is a one-in-a-hundred frame), the
  frame's first-to-last timestamp span (`span_ms`) and the span minus the sum of
  the passes (`unattributed_ms`). The passes partition the span, so
  `unattributed_ms` is <= 0 by construction: a backwards stamp is clamped to
  0 and its time is double-counted in the next pass. Its `min_ms` (the
  largest double-count) is the anomaly tail to watch, not its max.
- **Validation is a separate run** of the same cameras (120 frames, layers
  on). It skews timings, so it never shares a run with timed rows; those rows
  are not tabled, they only have to be clean.
- **VR rows** state the refresh rate the run was labelled with (set in the
  runtime: 75 Hz, the owner's setting) and the runtime's frame period. Late
  frames are counted from the runtime's predicted display times: a frame is late
  when the display time moved by more than 1.5 periods since the previous one.
- **Camera:** from `nellis.cameras`, in the form of `viper --air`
  (`lat,lon,ft,hdg,kt`). "(unconfirmed)" means the owner has not yet confirmed
  the coordinates; do not treat such rows as the baseline.

- **Terrain density:** `--terrain-lod-pixels F` (1..16, default 3, in the headset 4; console
  `render terrain-lod-pixels F`) is the number of pixels a terrain mesh cell may
  span. Every row states it (`terrain.lod_pixels`), and a table **Mode** says
  `terrain lod F px` when it is not 3. The level ranges have a floor of 320 mesh
  cells (terrain_lod.hpp), so all values from `pixels_per_tangent / 320` up draw
  the same mesh: about 2 at the default 1600x900 window and 70 degrees of view,
  about 3.2 at 2560x1440. Compare triangle counts before reading a difference
  into two rows.

- **Sweep:** `--bench-sweep FROM TO` (two cameras of the file, no
  `--bench-camera`) holds FROM while settling and warming up, then moves lat, lon,
  altitude, heading (the shorter way) and speed linearly to TO over the sampled
  frames, sim paused. It draws with the free camera: level, no cockpit or HUD, so
  its costs do not compare with a static row of the same camera. Terrain loads
  while it moves, so `busy_frames` is expected to be non-zero here. The row
  carries a `sweep` object and the table's Camera cell says `sweep FROM -> TO
  (N frames)`.
  **Frame pacing, not wall time:** the camera moves a fixed distance per
  *frame* while terrain loads in real time, so a faster build also moves the
  camera faster and loads fewer nodes per frame — sweep rows from two commits
  are not like-for-like medians. Choose the frame count from the speed you
  want: `frames = distance / speed * fps` (32 km at 250 m/s and 75 fps is
  about 9,500 frames; a short camera pair around the stutter point is
  cheaper). Sweeps are for finding which pass or counter spikes, not for
  commit-to-commit medians. A sweep row's draw, triangle and terrain counts
  describe its end only (the last sampled frame); use the series for the
  rest of the path.
  Density runs: the knob saturates at `kMinCells` (320 cells), so at
  1600x900 every value from about 2 px up draws the same mesh and at
  2560x1440 the floor is about 3.2 px — compare 1 / 1.5 / 3, not 6 or 12,
  and check `range_cells` in the row. Density 1 at a large resolution can
  exceed the terrain slot count and exit 7; try 1.5 first.
- **Per-frame series:** `--bench-series FILE` writes one JSON line per sampled
  frame (file replaced on each run): `frame` (index within sampling), `span_ms`,
  `passes` (name and raw ms), `uploaded_this_frame`, `shadow_updates` (terrain)
  and, with a stress scene, `unique_visible`. All values of a line are of one
  drawn frame, which is two frames older than `frame` says (the GPU times are
  read that late): line `i` of a sweep shows the camera of frame `i - 2`.
  In VR a frame with no eyes is skipped by the bench, so after a skip the
  next two lines pair with a different camera frame (times and counters
  still match each other).

## Running it

```sh
tools/local/check.sh bench                       # nellis-test, flat screen
tools/local/check.sh --theatre ~/.cache/viper/out/nevada bench
tools/local/check.sh bench-vr                    # headset on, asks per refresh rate
```

The step skips cleanly when the theatre is absent.

The Las Vegas stress scene (`viper --stress`, tools/stress/README.md) has its own cameras,
`vegas.cameras`, and its own step:

```sh
tools/local/check.sh bench-stress    # nevada theatre and ~/.cache/viper/stress/vegas.vscene needed
```

It runs every Vegas camera four times: with the scene off (the baseline the deltas are against),
on, on with nothing left out (`--stress-tree-distance 0 --stress-min-pixels 0`, the worst case), and
a validation run.
A stress row's **Mode** says the scene, the distance knob and, unless it is off, the size limit
(`--stress-min-pixels`; `flat, stress vegas (trees to 5000 m, min 1 px)`),
so it never replaces the baseline row of the same camera, and its **Counts** state the instances
loaded and what the cull kept (a frame or two before the run ended; the cameras are static, so
two runs on one machine give the same numbers). The scene file's hash is in the row. Pictures of
the OSM-derived buildings that are published with these numbers carry "© OpenStreetMap
contributors". The stress passes are `stress clear`, `stress cull` and `stress readback`, and its
draws are in the `scene` pass: a stress cost is the difference of the `scene` and total times
against the baseline row, plus the three passes. The city number is recorded, not gated.

The sun shadows of the same scene (`viper --stress ID --stress-shadows`) have their own step:

```sh
tools/local/check.sh bench-shadows
```

It runs every camera of `vegas.cameras` and `shadows.cameras` (a pass 500 ft over the Strip and one
on the ground at Nellis) with shadows off, frozen (`--stress-shadow-freeze`: the maps are drawn once)
and live, each at the default time and with the sun about 10 degrees up, then a validation run.
Frozen minus off is the cost of the lookup in the terrain and surface shaders, live minus frozen
that of drawing the maps. Each level's cull and draw are passes of their own (`shadow cull 0`,
`shadow draw 0`, with `shadow clear` and `shadow readback`). A shadowed row's **Mode** says the map
size, levels, strength, `trees` and `frozen`, a row at another time than the default says it, and the
**Counts** state the sun's elevation, the map format and the casters drawn per level.

The cloud layer (`viper --clouds`) is measured with the same cameras by hand, one run per
setting of the grid (`--clouds-scale` x `--clouds-steps`, with `--clouds-quality crude` and `target`),
for example:

```sh
build/linux-clang/apps/viper --theatre ~/.cache/viper/out/nevada --clouds --clouds-scale 0.5 \
  --clouds-steps 24 --bench 600 --bench-cameras tests/bench/vegas.cameras --bench-camera NAME \
  --bench-out rows.jsonl --bench-commit "$(git rev-parse --short HEAD)" --bench-theatre nevada
```

A clouds row's **Mode** says the quality, march scale, steps and coverage
(`flat, clouds crude (scale 0.5, 24 steps, coverage 0.5)`), so each setting is its own line and none
replaces the baseline. The cost is the `clouds march` and `clouds upsample` passes. The bar is
0.67 ms on the 5090 at one-eye-equivalent resolution; it is recorded, not gated.

In the headset, add `--vr --bench-hz 75` to the same command; `check.sh bench-vr`
does not switch the clouds on. There the march scale is a resolution by angle, not a fraction of
the eye image: a march pixel covers what it covers at that scale on a 1080p, 60 degree screen. The
passes' times cover both eyes.

## Results

<!-- BENCH-TABLE-BEGIN (generated by tools/bench/update_results.py) -->
| Commit | GPU | Driver | Theatre | Mode | Camera | Resolution | MSAA | Scale | Frames | Total ms p50 / p95 / p99 / max | Passes ms p50 / p95 | Frame span ms p50 / max, unattributed min / max | Counts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat | strip-low | 1228x976 | 4x | 1 | 600 | 0.456 / 0.619 / 0.786 / 0.865 | display (mfd_l) 0.031 / 0.033<br>display (mfd_r) 0.028 / 0.028<br>display (ded) 0.028 / 0.028<br>sky view 0.001 / 0.001<br>sky irradiance 0.008 / 0.012<br>aerial perspective 0.001 / 0.001<br>scene 0.299 / 0.466<br>resolve 0.013 / 0.014<br>tonemap 0.007 / 0.008<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.011 / 0.012<br>present 0.000 / 0.000 | 0.456 / 0.865, -0.000 / 0.000 | 14 draws, 2752k tris, terrain 313 drawn / 608 resident |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat | strip-oblique | 1228x976 | 4x | 1 | 600 | 0.421 / 0.582 / 0.746 / 0.845 | display (mfd_l) 0.031 / 0.033<br>display (mfd_r) 0.027 / 0.028<br>display (ded) 0.028 / 0.028<br>sky view 0.001 / 0.001<br>sky irradiance 0.008 / 0.012<br>aerial perspective 0.001 / 0.001<br>scene 0.265 / 0.433<br>resolve 0.013 / 0.013<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.011 / 0.012<br>present 0.000 / 0.000 | 0.421 / 0.845, -0.000 / 0.000 | 14 draws, 2290k tris, terrain 260 drawn / 524 resident |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat | valley-west | 1228x976 | 4x | 1 | 600 | 0.419 / 0.582 / 0.764 / 0.788 | display (mfd_l) 0.031 / 0.033<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.028<br>sky view 0.001 / 0.001<br>sky irradiance 0.008 / 0.012<br>aerial perspective 0.001 / 0.001<br>scene 0.262 / 0.431<br>resolve 0.013 / 0.013<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.011 / 0.013<br>present 0.000 / 0.000 | 0.419 / 0.788, -0.000 / 0.000 | 14 draws, 2316k tris, terrain 263 drawn / 528 resident |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat | spring-forest | 1228x976 | 4x | 1 | 600 | 0.390 / 0.552 / 0.743 / 0.765 | display (mfd_l) 0.031 / 0.033<br>display (mfd_r) 0.027 / 0.029<br>display (ded) 0.027 / 0.028<br>sky view 0.001 / 0.001<br>sky irradiance 0.008 / 0.012<br>aerial perspective 0.001 / 0.001<br>scene 0.233 / 0.401<br>resolve 0.013 / 0.014<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.011 / 0.013<br>present 0.000 / 0.000 | 0.390 / 0.765, -0.000 / 0.000 | 14 draws, 2517k tris, terrain 286 drawn / 588 resident |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees to 5000 m) | strip-low | 1228x976 | 4x | 1 | 600 | 1.960 / 2.260 / 2.295 / 2.645 | display (mfd_l) 0.031 / 0.041<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.028<br>stress clear 0.001 / 0.001<br>stress cull 0.058 / 0.063<br>stress readback 0.005 / 0.006<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.002<br>sky irradiance 0.008 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 1.735 / 2.027<br>resolve 0.013 / 0.014<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.013 / 0.015<br>present 0.000 / 0.000 | 1.960 / 2.645, -0.000 / 0.000 | 16 draws, 2752k tris, terrain 313 drawn / 608 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 205485 unique and 1332 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees to 5000 m) | strip-oblique | 1228x976 | 4x | 1 | 600 | 2.062 / 2.353 / 2.392 / 2.689 | display (mfd_l) 0.031 / 0.040<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.029<br>stress clear 0.001 / 0.001<br>stress cull 0.057 / 0.063<br>stress readback 0.005 / 0.007<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.003<br>sky irradiance 0.008 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 1.837 / 2.089<br>resolve 0.015 / 0.015<br>tonemap 0.007 / 0.008<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.012 / 0.014<br>present 0.000 / 0.000 | 2.062 / 2.689, -0.000 / 0.000 | 16 draws, 2290k tris, terrain 260 drawn / 524 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 222032 unique and 972 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees to 5000 m) | valley-west | 1228x976 | 4x | 1 | 600 | 2.206 / 2.508 / 2.550 / 2.917 | display (mfd_l) 0.031 / 0.041<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.030<br>stress clear 0.001 / 0.001<br>stress cull 0.060 / 0.064<br>stress readback 0.005 / 0.008<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.003<br>sky irradiance 0.008 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 1.977 / 2.268<br>resolve 0.015 / 0.015<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.012 / 0.014<br>present 0.000 / 0.000 | 2.206 / 2.917, -0.000 / 0.000 | 16 draws, 2316k tris, terrain 263 drawn / 528 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 243527 unique and 1388 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees to 5000 m) | spring-forest | 1228x976 | 4x | 1 | 600 | 0.660 / 0.843 / 0.985 / 1.018 | display (mfd_l) 0.031 / 0.041<br>display (mfd_r) 0.028 / 0.028<br>display (ded) 0.028 / 0.028<br>stress clear 0.001 / 0.001<br>stress cull 0.051 / 0.053<br>stress readback 0.005 / 0.006<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.002<br>sky irradiance 0.008 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 0.433 / 0.638<br>resolve 0.013 / 0.015<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.018 / 0.019<br>debug ui 0.012 / 0.014<br>present 0.000 / 0.000 | 0.660 / 1.018, -0.000 / 0.000 | 16 draws, 2517k tris, terrain 286 drawn / 588 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 473 unique and 23055 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees unlimited) | strip-low | 1228x976 | 4x | 1 | 600 | 2.344 / 2.636 / 2.691 / 2.850 | display (mfd_l) 0.031 / 0.041<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.029<br>stress clear 0.001 / 0.001<br>stress cull 0.058 / 0.060<br>stress readback 0.005 / 0.008<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.002<br>sky irradiance 0.007 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 2.119 / 2.407<br>resolve 0.013 / 0.014<br>tonemap 0.007 / 0.007<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.012 / 0.014<br>present 0.000 / 0.000 | 2.344 / 2.850, -0.000 / 0.000 | 16 draws, 2752k tris, terrain 313 drawn / 608 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 205485 unique and 49669 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees unlimited) | strip-oblique | 1228x976 | 4x | 1 | 600 | 2.471 / 2.782 / 2.886 / 3.194 | display (mfd_l) 0.031 / 0.041<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.029<br>stress clear 0.001 / 0.001<br>stress cull 0.060 / 0.062<br>stress readback 0.005 / 0.006<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.002<br>sky irradiance 0.008 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 2.242 / 2.543<br>resolve 0.015 / 0.015<br>tonemap 0.007 / 0.008<br>hud 0.005 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.019 / 0.019<br>debug ui 0.012 / 0.014<br>present 0.000 / 0.000 | 2.471 / 3.194, -0.000 / 0.000 | 16 draws, 2290k tris, terrain 260 drawn / 524 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 222032 unique and 52474 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees unlimited) | valley-west | 1228x976 | 4x | 1 | 600 | 9.525 / 9.869 / 12.033 / 12.347 | display (mfd_l) 0.031 / 0.032<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.029<br>stress clear 0.001 / 0.001<br>stress cull 0.062 / 0.066<br>stress readback 0.008 / 0.010<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.002<br>sky irradiance 0.007 / 0.007<br>aerial perspective 0.001 / 0.001<br>scene 9.297 / 9.643<br>resolve 0.015 / 0.015<br>tonemap 0.007 / 0.008<br>hud 0.005 / 0.011<br>exposure 0.001 / 0.001<br>exposure out 0.018 / 0.019<br>debug ui 0.013 / 0.014<br>present 0.000 / 0.000 | 9.525 / 12.347, -0.000 / 0.000 | 16 draws, 2316k tris, terrain 263 drawn / 528 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 243527 unique and 899632 instanced kept |
| fe05e4e9e9-dirty | NVIDIA GeForce RTX 5090 | 620.85.2.0 | nevada sha256:89c4bf20676caed0 | flat, stress vegas (trees unlimited) | spring-forest | 1228x976 | 4x | 1 | 600 | 4.463 / 4.636 / 4.709 / 5.026 | display (mfd_l) 0.031 / 0.034<br>display (mfd_r) 0.028 / 0.029<br>display (ded) 0.028 / 0.028<br>stress clear 0.001 / 0.001<br>stress cull 0.056 / 0.058<br>stress readback 0.007 / 0.010<br>stress readback out 0.001 / 0.002<br>sky view 0.002 / 0.003<br>sky irradiance 0.007 / 0.008<br>aerial perspective 0.001 / 0.001<br>scene 4.245 / 4.415<br>resolve 0.011 / 0.011<br>tonemap 0.006 / 0.006<br>hud 0.004 / 0.012<br>exposure 0.001 / 0.001<br>exposure out 0.017 / 0.018<br>debug ui 0.013 / 0.014<br>present 0.000 / 0.000 | 4.463 / 5.026, -0.000 / 0.000 | 16 draws, 2517k tris, terrain 286 drawn / 588 resident; stress scene 31afe46fc34ff0c2: 227953 buildings, 125710 ribbon pieces, 937797 trees loaded, 473 unique and 484568 instanced kept |
<!-- BENCH-TABLE-END -->

The rows above use the cameras in `vegas.cameras`, which the owner confirmed. Rows for
`nellis.cameras` wait for the owner to confirm its coordinates.
