# Viper

An original, open-source, high-fidelity F-16 study simulator for Linux and
Windows: deterministic 400 Hz sim, flight model from public NASA data, Vulkan
renderer, and later a dynamic campaign, radar and VR.

Status: **Phase 1, milestone M1** (repository, build rules and CI). There is
nothing to fly yet. The first playable (take off from Nellis, fly southern
Nevada, land) is the goal of Phase 1.

## Build

Requirements: CMake 3.28+, Python 3.10+, and

* **Linux:** Clang 17+ and Ninja (CachyOS/Arch: `sudo pacman -S clang cmake ninja python`)
* **Windows 11:** Visual Studio 2022 or 2026 with the *Desktop development with C++*
  workload and the *C++ Clang tools for Windows* component (clang-cl)

One command configures, builds and runs every test, including the
determinism check:

```sh
# Linux
cmake --workflow --preset linux-clang

# Windows (PowerShell or cmd, no developer prompt needed)
cmake --workflow --preset windows-clang-cl
```

Other presets: `linux-clang-debug`, `linux-gcc` (secondary compiler, no
goldens), and `ci-*` variants that treat warnings as errors. Build output goes
to `build/<preset>/`.

## Determinism

The sim must be bit-for-bit deterministic for the same build on the same
platform (design record DR-02). The build enforces this:

* `cmake/ViperCompilerFlags.cmake` sets the floating-point flags (no
  fast-math, FP contraction off, x86-64-v3 baseline), requires Clang/clang-cl,
  and refuses forbidden flags passed in by hand.
* `engine/core/include/viper/core/fp_guard.hpp` stops compilation if
  fast-math slipped in anyway; `tests/unit/test_fp_rules.cpp` checks at run
  time that multiply-adds are not fused.
* The `determinism` test replays `tests/determinism/inputs/sixty_seconds.cmd`
  (60 s of sim time) twice, requires identical state hashes at every 1,000th
  tick, compares them with the golden for the platform in
  `tests/determinism/golden/`, and checks that two deliberately drifted builds
  (reassociated sum, FMA contraction allowed) are caught.
* `tools/lint/check_sim_rules.py` bans wall-clock reads outside
  `engine/platform`, unordered containers and unseeded random sources in
  engine code.

After an intended change to sim behaviour, re-record the goldens:
`python3 tools/ci/determinism_check.py --record ...` (the arguments are in
`tests/CMakeLists.txt`). For platforms you cannot run locally, CI uploads the
produced hashes as the `determinism-*` artifact.

## Layout

| Path | Contents |
| --- | --- |
| `engine/` | core, sim, render, input, platform |
| `game/` | F-16 and HUD code |
| `tools/` | Python tools: CI checks, lint, later table and terrain bakes |
| `data/` | tables and theatre data, each with its own licence |
| `tests/` | unit and determinism tests |

## Licence

Code: [MIT](LICENSE). Data and assets under `data/` keep the licences of their
sources and are listed in [data/LICENSES.md](data/LICENSES.md). See
[CONTRIBUTING.md](CONTRIBUTING.md) for the source rules.
