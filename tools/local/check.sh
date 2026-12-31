#!/usr/bin/env bash
# Local checks for the owner's machine (DR-62): the things CI cannot do
# because it has no real GPU, no headset and no big disk.
#
#   tools/local/check.sh [options] [step ...]
#
# Steps (default: build test lint models gpu):
#   build    configure + build the preset (default linux-clang)
#   test     ctest on that build (unit, flight, determinism)
#   lint     the data and tool checks CI's lint job runs, plus clang-format
#   models   tools/art/check_model.py on every committed assets/**/*.glb
#   gpu      the real GPU: viper --self-test with validation layers, then
#            runway and air screenshots to look at (not compared: the
#            reference pictures are lavapipe's)
#   skies    each kind of weather (tests/render/skies.views), pictures and GPU times, with validation layers; with an
#            earlier run also what has changed since: run it before and after a change
#   vr       headset smoke test: SteamVR running and headset on; asks first
#   bake     small Nellis dev bake with a worker and memory cap, then
#            check_theatre.py on the result; asks first
#   bench    benchmark: every camera in tests/bench/nellis.cameras, N frames of raw
#            per-pass GPU times (a timed run, then a separate short run with
#            validation layers); merges the rows into tests/bench/README.md.
#            Skips if the theatre is absent
#   bench-vr as bench, in the headset: SteamVR running, headset on; asks before
#            the run (75 Hz, yours); reports
#            late frames from the runtime's frame times
#   stress   the stress scene smoke run: viper --stress generated (a tiny scene made in code, no
#            OpenStreetMap data) with validation layers and the GPU cull checked against the
#            CPU's, over the test theatre. Skips if the theatre is absent
#   bench-stress  the PR 1 benchmark: every camera in tests/bench/vegas.cameras with the stress
#            scene off (the baseline), on, on with unlimited trees, and a validation run;
#            merges the rows into tests/bench/README.md. Needs the nevada bake (--theatre, default
#            ~/.cache/viper/out/nevada here) and the scene tools/stress/extract_osm.py made
#            (~/.cache/viper/stress/vegas.vscene, or VIPER_CHECK_STRESS_SCENE); skips if absent
#   bench-shadows  the sun shadows of the stress scene: every camera of vegas.cameras and
#            shadows.cameras with shadows off, frozen and live, at the default time and with the
#            sun about 10 degrees up, and a validation run; merges the rows into
#            tests/bench/README.md. Needs what bench-stress needs; more viper flags for the
#            shadowed runs in VIPER_CHECK_SHADOW_ARGS (e.g. --stress-shadow-trees)
#   bench-shadows-vr  the same off, frozen and live in the headset, 500 ft over the Strip; live
#            with casters all around, then near the view with --stress-shadow-far-texels 1, 2, 3
#   bench-clouds-vr  the clouds in the headset, 13 runs of 900 frames: four days from below and
#            at the mountains, another two qualities at the mountains, twice from outside of the city into
#            its centre with a weather of broken cloud, and once without clouds. Needs the nevada bake; merges the rows into tests/bench/README.md
#   bench-scene-vr  what the ground, houses and trees cost in the headset: 500 ft over the Strip
#            and over the Spring Mountains' pines, with --stress-min-pixels 0.5, 1, 2 (Strip),
#            --stress-tree-far-pixels 0, 8, 16 (pines) and --terrain-mesh fixed and
#            --terrain-mesh-pixels 2 (both); no shadows. Needs what bench-stress needs
#   all      build test lint models gpu (not vr, the bench steps, bake: they need you or a quiet machine)
#
# Options:
#   --preset NAME   CMake preset (default linux-clang)
#   --theatre DIR   theatre for bench and bench-vr (default data/terrain/nellis-test)
#   --out DIR       logs and pictures (default build/local-check/<time>)
#   --yes           do not ask before vr or bake (for scripts)
#   --keep-going    run every step even after one fails (default)
#   --fail-fast     stop at the first failing step
#   -h, --help
#
# Environment: VIPER_CHECK_VIDEO_DRIVER (wayland or x11; default SDL's choice),
# VIPER_CHECK_BAKE_JOBS (default 4), VIPER_CHECK_MEM_GB (bake memory cap,
# default 22 of the 30 GB the machine has), VIPER_CHECK_BAKE_OUT (default
# ~/.cache/viper/out/nellis-dev), VIPER_CHECK_BENCH_FRAMES (timed frames per camera,
# default 600), VIPER_CHECK_BENCH_CAMERAS (default tests/bench/nellis.cameras).
#
# Exit status: 0 all steps passed or were skipped, 1 a step failed.

set -u -o pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root" || exit 1

preset=linux-clang
theatre="$root/data/terrain/nellis-test"
out=""
assume_yes=0
fail_fast=0
steps=()

usage() { sed -n '2,/^$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --preset) preset="${2:?--preset needs a name}"; shift 2 ;;
        --theatre) theatre="${2:?--theatre needs a directory}"; shift 2 ;;
        --out) out="${2:?--out needs a directory}"; shift 2 ;;
        --yes) assume_yes=1; shift ;;
        --keep-going) fail_fast=0; shift ;;
        --fail-fast) fail_fast=1; shift ;;
        -h | --help) usage; exit 0 ;;
        -*) echo "unknown option $1 (see --help)" >&2; exit 2 ;;
        *) steps+=("$1"); shift ;;
    esac
done
[ ${#steps[@]} -eq 0 ] && steps=(all)

expanded=()
for s in "${steps[@]}"; do
    case "$s" in
        all) expanded+=(build test lint models gpu) ;;
        build | test | lint | models | gpu | skies | vr | bench | bench-vr | stress | bench-stress | bench-shadows | bench-shadows-vr | bench-clouds-vr | bench-scene-vr | bake) expanded+=("$s") ;;
        *) echo "unknown step $s (see --help)" >&2; exit 2 ;;
    esac
done

[ -z "$out" ] && out="$root/build/local-check/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
build_dir="$root/build/$preset"
app="$build_dir/apps/viper"
driver_args=()
[ -n "${VIPER_CHECK_VIDEO_DRIVER:-}" ] && driver_args=(--video-driver "$VIPER_CHECK_VIDEO_DRIVER")

results=()   # "STATUS|step|seconds|note"
failed=0

# ---- helpers ----------------------------------------------------------------

record() { results+=("$1|$2|$3|$4"); }

# run_step NAME FUNCTION: times a step, logs to $out/NAME.log, records result.
run_step() {
    local name="$1" fn="$2" start rc note=""
    bench_spoiled=0  # set when another program used the GPU during a bench step
    headset_step=0
    [[ "$name" == bench*-vr ]] && headset_step=1
    start=$(date +%s)
    echo "== $name"
    "$fn" > >(tee "$out/$name.log") 2>&1
    rc=$?
    wait
    local secs=$(($(date +%s) - start))
    case $rc in
        0) record PASS "$name" "$secs" "" ;;
        77) note="$(tail -n 1 "$out/$name.log")"; record SKIP "$name" "$secs" "$note" ;;
        *) note="see $out/$name.log"; record FAIL "$name" "$secs" "$note"; failed=1 ;;
    esac
    [ "$failed" -eq 1 ] && [ "$fail_fast" -eq 1 ]
}

skip() { echo "$*"; return 77; }   # 77: skipped, the message is the last line

have() { command -v "$1" > /dev/null 2>&1; }

confirm() {
    [ "$assume_yes" -eq 1 ] && return 0
    if [ ! -t 0 ]; then
        echo "needs a yes and there is no terminal; run with --yes"
        return 1
    fi
    printf '%s [y/N] ' "$1"
    local a
    read -r a
    [ "$a" = y ] || [ "$a" = Y ]
}

need_app() {
    [ -x "$app" ] || { echo "no $app; run the build step first"; return 1; }
}

# ---- steps ------------------------------------------------------------------

step_build() {
    have cmake || { echo "cmake not found"; return 1; }
    cmake --preset "$preset" && cmake --build --preset "$preset"
}

step_test() {
    [ -d "$build_dir" ] || { echo "no $build_dir; run the build step first"; return 1; }
    ctest --preset "$preset" --output-on-failure
}

step_lint() {
    local rc=0 ours ci
    if have clang-format; then
        ours="$(clang-format --version | sed -E 's/.*version ([0-9]+).*/\1/')"
        ci="$(sed -nE 's/^clang-format==([0-9]+).*/\1/p' tools/ci/clang-format.txt)"
        echo "-- clang-format $ours"
        [ "$ours" = "$ci" ] ||
            echo "   CI uses version $ci, which formats some code differently (tools/ci/clang-format.txt)"
        git ls-files '*.cpp' '*.hpp' '*.h' | xargs clang-format --dry-run --Werror || rc=1
    else
        echo "-- clang-format not found, skipped"
    fi
    # Each check is skipped (with a note) if this checkout does not have it yet.
    py() {
        local label="$1" script="$2"
        shift 2
        echo "-- $label"
        if [ -f "$script" ]; then python3 "$script" "$@" || rc=1; else echo "   (not in this checkout)"; fi
    }
    py "DR-02 source rules" tools/lint/check_sim_rules.py .
    py "data licences" tools/ci/check_data_licenses.py data
    py "flight-model provenance" tools/ci/check_fm_provenance.py data/fm
    py "world data provenance" tools/ci/check_fm_provenance.py data/world
    py "engine tables match the cycle model" tools/fm_engine/make_tables.py data/fm --check
    py "Mach tables match the digitized curves" tools/fm_tables/mach_tables.py data/fm --check
    py "store drag tables match the method" tools/fm_stores/store_drag.py data/fm --check
    py "model validator tests" tools/art/test_check_model.py
    py "bench results table tests" tools/bench/test_update_results.py
    py "bench log reader tests" tools/bench/test_viper_log.py
    py "A against B tests" tools/bench/test_ab.py
    py "flight report tests" tools/bench/test_flight_report.py
    py "stress tool tests" tools/stress/test_stress_tools.py
    py "terrain test theatre" tools/terrain/check_theatre.py data/terrain/nellis-test
    return $rc
}

step_models() {
    shopt -s globstar nullglob
    local files=(assets/**/*.glb) rc=0 f
    [ -f tools/art/check_model.py ] || { skip "tools/art/check_model.py is not in this checkout"; return; }
    [ ${#files[@]} -eq 0 ] && { skip "no committed models under assets/ yet"; return; }
    for f in "${files[@]}"; do
        python3 -I tools/art/check_model.py "$f" --quiet || rc=1
    done
    return $rc
}

gpu_name() {
    if have vulkaninfo; then
        vulkaninfo --summary 2> /dev/null | sed -n 's/^[[:space:]]*deviceName[[:space:]]*=[[:space:]]*//p' | head -n 1
    fi
}

step_gpu() {
    need_app || return 1
    local name
    name="$(gpu_name)"
    echo "GPU: ${name:-unknown (vulkaninfo not installed)}"
    case "$name" in *llvmpipe* | *lavapipe*) echo "this is the software driver, not the real GPU" ;; esac
    echo "-- self-test with validation layers (exit 3: validation message, 5: renderer stopped, 6: no audio played, 9: the flight did not begin again)"
    "$app" --self-test --validation "${driver_args[@]}" --log-dir "$out/logs" || return 1
    echo "-- the menus, key by key: every flight, pause, controls, start again, end, exit (exit 9: stuck)"
    "$app" --self-test --menu --validation "${driver_args[@]}" --log-dir "$out/logs" || return 1
    echo "-- screenshots (default theatre; look at them, the goldens are lavapipe's)"
    "$app" --validation --paused "${driver_args[@]}" --log-dir "$out/logs" \
        --screenshot "$out/runway.png" || return 1
    "$app" --validation --paused "${driver_args[@]}" --log-dir "$out/logs" \
        --air 36.20,-115.08,6000,30,350 --screenshot "$out/air.png" || return 1
    ls -l "$out"/runway.png "$out"/air.png
    local diff="$build_dir/tests/viper_image_diff" s
    if [ -x "$diff" ]; then
        for s in runway air; do
            echo "-- informational diff against the committed $s.png (not a failure)"
            "$diff" "$out/$s.png" "tests/render/golden/$s.png" || true
        done
    fi
}

step_skies() {
    need_app || return 1
    local dir="$root/build/local-check/skies"
    if [ -d "$dir/now" ]; then
        rm -rf "$dir/before"
        mv "$dir/now" "$dir/before"
    fi
    "$app" --validation "${driver_args[@]}" --log-dir "$out/logs" --theatre data/terrain/nellis-test \
        --fov 60 --utc 2026-10-15T20:30 --weather 1 --views tests/render/skies.views --views-out "$dir/now" || return 1
    echo "pictures: $dir/now"
    if [ -d "$dir/before" ]; then
        # Changed skies may well be what was wanted: to look at, not a failure.
        python3 -I tests/render/compare_views.py "$dir/before" "$dir/now" --sheet "$dir/changes.jpg" || true
        echo "side by side: $dir/changes.jpg"
    fi
}

step_vr() {
    need_app || return 1
    echo "VR smoke test: SteamVR must be running with the headset on and awake."
    echo "The app opens in the headset for about 20 seconds."
    confirm "Start it now?" || { skip "not confirmed"; return; }
    "$app" --vr --validation --paused --seconds 20 "${driver_args[@]}" \
        --log-dir "$out/logs" --screenshot "$out/vr-mirror.png" | tee "$out/vr.txt"
    local rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || { echo "viper exited with $rc"; return 1; }
    grep -q "session focused" "$out/vr.txt" || { echo "the headset never focused the app"; return 1; }
    if grep -q "flat screen only" "$out/vr.txt"; then
        echo "fell back to the flat screen: no OpenXR runtime or headset"
        return 1
    fi
    echo "Now put the headset on: the screenshot only shows the mirror. Look for judder at"
    echo "your 75 Hz setting and that the cockpit sits where your body is."
}

# gpu_sharers: programs other than viper that compute on the GPU and hold at
# least 1 GB of its memory (a local language model, say), one per line. SteamVR is
# part of a headset step, and in the way of any other.
gpu_sharers() {
    have nvidia-smi || return 0
    nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv,noheader,nounits 2> /dev/null |
        awk -F', *' -v vr="$headset_step" \
            '$NF + 0 >= 1000 && $2 !~ /viper$/ && !(vr && $2 ~ /\/SteamVR\//) {print "  " $2 " (pid " $1 ", " $NF " MB)"}'
}

# gpu_is_ours WHEN: fails when another program shares the GPU, unless
# VIPER_CHECK_SHARED_GPU=1 allows it.
gpu_is_ours() {
    local others
    others="$(gpu_sharers)"
    [ -z "$others" ] && return 0
    echo "another program is on the GPU $1:"
    echo "$others"
    [ "${VIPER_CHECK_SHARED_GPU:-0}" = 1 ] && return 0
    echo "the times would not be a baseline: stop it, or set VIPER_CHECK_SHARED_GPU=1 to run anyway"
    return 1
}

# bench_prepare: sets bench_cameras, bench_names, bench_commit, bench_theatre_id;
# returns 77 (skip) when there is no theatre to run on.
bench_prepare() {
    if [ ! -f "$theatre/manifest.json" ]; then
        skip "no theatre at $theatre (pass --theatre DIR)"
        return 77
    fi
    need_app || return 1
    gpu_is_ours "before the bench" || return 1
    have python3 || { echo "python3 not found"; return 1; }
    bench_cameras="${VIPER_CHECK_BENCH_CAMERAS:-$root/tests/bench/nellis.cameras}"
    [ -f "$bench_cameras" ] || { echo "no camera file $bench_cameras"; return 1; }
    mapfile -t bench_names < <(awk '!/^#/ && NF && $1 != "confirmed:" {print $1}' "$bench_cameras")
    [ ${#bench_names[@]} -gt 0 ] || { echo "no cameras in $bench_cameras"; return 1; }
    bench_commit="$(git rev-parse --short=10 HEAD 2> /dev/null || echo unknown)"
    # The bench step rewrites tests/bench/README.md itself; that rewrite must
    # not make the next run look dirty.
    git diff --quiet HEAD -- . ':!tests/bench/README.md' 2> /dev/null ||
        bench_commit="$bench_commit-dirty"
    # The theatre's identity is its checksum list (or manifest), not its path.
    local sums="$theatre/SHA256SUMS"
    [ -f "$sums" ] || sums="$theatre/manifest.json"
    bench_theatre_id="$(basename "$theatre") sha256:$(sha256sum "$sums" | cut -c1-16)"
    echo "commit: $bench_commit"
    echo "theatre: $bench_theatre_id"
    echo "cameras: ${bench_names[*]}"
    grep -q '^confirmed: yes' "$bench_cameras" ||
        echo "NOTE: the camera coordinates are not confirmed yet (see $bench_cameras); do not record these as the baseline"
}

# bench_cameras_run LABEL FRAMES ROWS-FILE [APP ARGS...]: every camera once. Once another
# program has used the GPU, the step's remaining runs are skipped and nothing is merged.
bench_cameras_run() {
    local label="$1" frames="$2" rows="$3" cam rc=0 app_rc
    shift 3
    [ "$bench_spoiled" -eq 0 ] || return 1
    for cam in "${bench_names[@]}"; do
        echo "-- $label: $cam, $frames frames"
        "$app" --theatre "$theatre" --bench "$frames" --bench-cameras "$bench_cameras" \
            --bench-camera "$cam" --bench-out "$rows" --bench-commit "$bench_commit" \
            --bench-theatre "$bench_theatre_id" "${driver_args[@]}" --log-dir "$out/logs" \
            "$@" 2>&1 | tee -a "$out/$label-$cam.log"
        app_rc=${PIPESTATUS[0]}
        if [ "$app_rc" -ne 0 ]; then
            echo "viper exited with $app_rc for $cam (3: validation message, 7: bench run incomplete)"
            rc=1
        fi
        gpu_is_ours "after $cam" || { bench_spoiled=1; return 1; }
    done
    return $rc
}

bench_merge() {
    [ "$bench_spoiled" -eq 0 ] || { echo "not merged: another program used the GPU; run the step again"; return 1; }
    python3 -I tools/bench/update_results.py "$1" --readme tests/bench/README.md
}

step_bench() {
    local rc=0 rows="$out/bench-rows.jsonl" name
    bench_prepare || return
    : > "$rows"
    name="$(gpu_name)"
    case "$name" in *llvmpipe* | *lavapipe*) echo "this is the software driver: the numbers mean nothing" ;; esac
    # Timed runs never share a run with validation: it skews the timings.
    bench_cameras_run bench "${VIPER_CHECK_BENCH_FRAMES:-600}" "$rows" || rc=1
    bench_cameras_run bench-validation 120 "$rows" --validation || rc=1
    bench_merge "$rows" || rc=1
    echo "rows: $rows; table: tests/bench/README.md (commit the change first, then the table)"
    return $rc
}

step_bench-vr() {
    local rc=0 rows="$out/bench-vr-rows.jsonl" hz confirmed=0
    bench_prepare || return
    : > "$rows"
    echo "VR bench: SteamVR running, headset on and awake. The app opens in the headset."
    echo "Set the refresh rate in SteamVR before each run; the row states the rate you labelled"
    echo "and the runtime's own frame period, so a wrong setting shows."
    for hz in 75; do
        confirm "Run at $hz Hz now (refresh rate set to $hz Hz)?" || { echo "skipped $hz Hz"; continue; }
        confirmed=1
        bench_cameras_run "bench-vr-$hz" "${VIPER_CHECK_BENCH_FRAMES:-600}" "$rows" --vr --bench-hz "$hz" || rc=1
        if grep -q "flat screen only" "$out"/bench-vr-"$hz"-*.log 2> /dev/null; then
            echo "fell back to the flat screen: no OpenXR runtime or headset"
            rc=1
        fi
    done
    # Skip only when nothing was confirmed; confirmed runs that failed are a
    # failure, not a skip.
    if [ "$confirmed" -eq 0 ]; then
        skip "no VR run was confirmed"
        return
    fi
    bench_merge "$rows" || rc=1
    return $rc
}

step_stress() {
    need_app || return 1
    [ -f "$theatre/manifest.json" ] || { skip "no theatre at $theatre (pass --theatre DIR)"; return; }
    local rows="$out/stress-smoke.jsonl"
    : > "$rows"
    echo "-- viper --stress generated: validation on, the GPU cull compared with the CPU's (exit 8: it differed)"
    "$app" --theatre "$theatre" --validation --stress generated --stress-verify \
        --stress-min-pixels 0.5 --render-scale 0.25 --msaa 1 --bench 30 --bench-cameras "$root/tests/bench/nellis.cameras" \
        --bench-camera final-03l --bench-out "$rows" --bench-commit smoke --bench-theatre smoke \
        "${driver_args[@]}" --log-dir "$out/logs" || { echo "viper exited with $?"; return 1; }
    test -s "$rows" || { echo "no row written"; return 1; }
    grep -o '"stress":{[^}]*}' "$rows"
}

# las_vegas_theatre: the nevada bake unless --theatre named another; the default theatre (a few
# km around the runways) has no Las Vegas.
las_vegas_theatre() {
    [ "$theatre" != "$root/data/terrain/nellis-test" ] ||
        theatre="${XDG_CACHE_HOME:-$HOME/.cache}/viper/out/nevada"
}

# stress_prepare: sets scene to the stress scene's id and theatre to the one that holds
# it; returns 77 (skip) without the scene file.
stress_prepare() {
    scene="${VIPER_CHECK_STRESS_SCENE:-vegas}"
    local file="${XDG_CACHE_HOME:-$HOME/.cache}/viper/stress/$scene.vscene"
    las_vegas_theatre
    [ -f "$file" ] || { skip "no stress scene at $file (tools/stress/README.md)"; return; }
    echo "scene: $scene, $(sha256sum "$file" | cut -c1-16) (sha256 of the file; the rows carry its own hash)"
}

step_bench-stress() {
    local scene rc=0 rows="$out/bench-stress-rows.jsonl"
    stress_prepare || return
    VIPER_CHECK_BENCH_CAMERAS="${VIPER_CHECK_BENCH_CAMERAS:-$root/tests/bench/vegas.cameras}"
    bench_prepare || return
    : > "$rows"
    local frames="${VIPER_CHECK_BENCH_FRAMES:-600}"
    # The baseline first: the same cameras with the stress scene off, so the rows compare line by line.
    bench_cameras_run bench-baseline "$frames" "$rows" || rc=1
    bench_cameras_run bench-stress "$frames" "$rows" --stress "$scene" || rc=1
    bench_cameras_run bench-stress-unlimited "$frames" "$rows" --stress "$scene" --stress-tree-distance 0 --stress-min-pixels 0 || rc=1
    bench_cameras_run bench-stress-validation 120 "$rows" --validation --stress "$scene" || rc=1
    bench_merge "$rows" || rc=1
    echo "rows: $rows; table: tests/bench/README.md (commit the change first, then the table)"
    echo "Screenshots of OpenStreetMap-derived buildings go with the line: (c) OpenStreetMap contributors"
    return $rc
}

step_bench-shadows() {
    local scene rc=0 rows="$out/bench-shadow-rows.jsonl" file time utc_args=() extra=()
    stress_prepare || return
    read -r -a extra <<< "${VIPER_CHECK_SHADOW_ARGS:-}"
    local frames="${VIPER_CHECK_BENCH_FRAMES:-600}"
    : > "$rows"
    for file in vegas shadows; do
        VIPER_CHECK_BENCH_CAMERAS="$root/tests/bench/$file.cameras" bench_prepare || return
        # "" is the default date and time; 14:42 UTC has the sun about 10 degrees up.
        for time in "" 2026-10-15T14:42; do
            utc_args=()
            [ -n "$time" ] && utc_args=(--utc "$time")
            local label="shadows-$file${time:+-low}"
            bench_cameras_run "$label-off" "$frames" "$rows" --stress "$scene" "${utc_args[@]}" || rc=1
            bench_cameras_run "$label-frozen" "$frames" "$rows" --stress "$scene" "${utc_args[@]}" \
                --stress-shadows --stress-shadow-freeze "${extra[@]}" || rc=1
            bench_cameras_run "$label-live" "$frames" "$rows" --stress "$scene" "${utc_args[@]}" \
                --stress-shadows "${extra[@]}" || rc=1
        done
        bench_cameras_run "shadows-$file-validation" 120 "$rows" --validation --stress "$scene" \
            --stress-shadows --stress-shadow-trees || rc=1
    done
    bench_merge "$rows" || rc=1
    echo "rows: $rows; table: tests/bench/README.md (commit the change first, then the table)"
    echo "Screenshots of OpenStreetMap-derived buildings go with the line: (c) OpenStreetMap contributors"
    return $rc
}

step_bench-shadows-vr() {
    local scene rc=0 rows="$out/bench-shadow-vr-rows.jsonl" texels frames="${VIPER_CHECK_BENCH_FRAMES:-600}"
    stress_prepare || return
    VIPER_CHECK_BENCH_CAMERAS="$root/tests/bench/shadows.cameras" bench_prepare || return
    bench_names=(strip-500)
    : > "$rows"
    confirm "SteamVR running at 75 Hz, headset on and awake?" || { skip "not confirmed"; return; }
    bench_cameras_run shadows-vr-off "$frames" "$rows" --vr --bench-hz 75 --stress "$scene" || rc=1
    bench_cameras_run shadows-vr-frozen "$frames" "$rows" --vr --bench-hz 75 --stress "$scene" \
        --stress-shadows --stress-shadow-freeze || rc=1
    bench_cameras_run shadows-vr-live-all-around "$frames" "$rows" --vr --bench-hz 75 --stress "$scene" \
        --stress-shadows --no-stress-shadow-view-cull || rc=1
    for texels in 1 2 3; do
        bench_cameras_run "shadows-vr-live-far-$texels" "$frames" "$rows" --vr --bench-hz 75 --stress "$scene" \
            --stress-shadows --stress-shadow-far-texels "$texels" || rc=1
    done
    if grep -q "flat screen only" "$out"/shadows-vr-*.log 2> /dev/null; then
        echo "fell back to the flat screen: no OpenXR runtime or headset"
        return 1
    fi
    bench_merge "$rows" || rc=1
    return $rc
}

step_bench-clouds-vr() {
    local scene rc=0 rows="$out/bench-clouds-vr-rows.jsonl" frames="${VIPER_CHECK_BENCH_FRAMES:-900}"
    local vr=(--vr --bench-hz 75) quality day
    las_vegas_theatre
    VIPER_CHECK_BENCH_CAMERAS="$root/tests/bench/clouds.cameras" bench_prepare || return
    : > "$rows"
    echo "Put the headset down, awake. How it lies does not matter: every run looks level along the"
    echo "camera's heading. A run only counts frames the headset takes, so it stalls if the headset"
    echo "falls asleep: cover its proximity sensor, or turn off SteamVR's pause when idle. A run that"
    echo "takes minutes has stalled: wake the headset and it goes on."
    confirm "SteamVR running at 75 Hz, headset awake?" || { skip "not confirmed"; return; }
    bench_names=(clouds-below clouds-rock)
    for day in 2026-07-14T22:20 2026-12-17T18:30 2026-05-04T21:00 2026-02-09T18:00; do
        bench_cameras_run "clouds-vr-${day%T*}" "$frames" "$rows" "${vr[@]}" --weather 1 --utc "$day" || rc=1
    done
    bench_names=(clouds-rock)
    for quality in high low; do
        bench_cameras_run "clouds-vr-fair-$quality" "$frames" "$rows" "${vr[@]}" --weather 1 --utc 2026-07-14T22:20 \
            --clouds-quality "$quality" || rc=1
    done
    bench_cameras_run clouds-vr-off "$frames" "$rows" "${vr[@]}" || rc=1
    if stress_prepare; then
        bench_names=(city-in city-in-high)
        bench_cameras_run clouds-vr-city "$frames" "$rows" "${vr[@]}" --stress "$scene" \
            --weather 1 --utc 2026-02-09T16:30 || rc=1
    else
        echo "left out: the runs over the city"
    fi
    if grep -q "flat screen only" "$out"/clouds-vr-*.log 2> /dev/null; then
        echo "fell back to the flat screen: no OpenXR runtime or headset"
        return 1
    fi
    bench_merge "$rows" || rc=1
    echo "rows: $rows; table: tests/bench/README.md (commit the change first, then the table)"
    return $rc
}

step_bench-scene-vr() {
    local scene rc=0 rows="$out/bench-scene-vr-rows.jsonl" pixels frames="${VIPER_CHECK_BENCH_FRAMES:-600}"
    local vr=(--vr --bench-hz 75)
    stress_prepare || return
    confirm "SteamVR running at 75 Hz, headset on and awake?" || { skip "not confirmed"; return; }
    : > "$rows"

    VIPER_CHECK_BENCH_CAMERAS="$root/tests/bench/shadows.cameras" bench_prepare || return
    bench_names=(strip-500)
    for pixels in 0.5 1 2; do
        bench_cameras_run "scene-vr-min-$pixels" "$frames" "$rows" "${vr[@]}" --stress "$scene" \
            --stress-min-pixels "$pixels" || rc=1
    done
    bench_cameras_run scene-vr-mesh-fixed "$frames" "$rows" "${vr[@]}" --stress "$scene" --terrain-mesh fixed || rc=1
    bench_cameras_run scene-vr-mesh-2 "$frames" "$rows" "${vr[@]}" --stress "$scene" --terrain-mesh-pixels 2 || rc=1

    VIPER_CHECK_BENCH_CAMERAS="$root/tests/bench/vegas.cameras" bench_prepare || return
    bench_names=(spring-forest)
    for pixels in 0 8 16; do
        bench_cameras_run "scene-vr-far-$pixels" "$frames" "$rows" "${vr[@]}" --stress "$scene" \
            --stress-tree-far-pixels "$pixels" || rc=1
    done
    bench_cameras_run scene-vr-mesh-fixed "$frames" "$rows" "${vr[@]}" --stress "$scene" --terrain-mesh fixed || rc=1
    bench_cameras_run scene-vr-mesh-2 "$frames" "$rows" "${vr[@]}" --stress "$scene" --terrain-mesh-pixels 2 || rc=1

    if grep -q "flat screen only" "$out"/scene-vr-*.log 2> /dev/null; then
        echo "fell back to the flat screen: no OpenXR runtime or headset"
        return 1
    fi
    bench_merge "$rows" || rc=1
    echo "rows: $rows; table: tests/bench/README.md (commit the change first, then the table)"
    return $rc
}

step_bake() {
    have python3 || { echo "python3 not found"; return 1; }
    python3 -c "import rasterio" 2> /dev/null || {
        echo "rasterio missing: python3 -m pip install -r tools/terrain/requirements.txt"
        return 1
    }
    local jobs="${VIPER_CHECK_BAKE_JOBS:-4}" mem="${VIPER_CHECK_MEM_GB:-22}"
    local dest="${VIPER_CHECK_BAKE_OUT:-$HOME/.cache/viper/out/nellis-dev}"
    local free_gb avail_gb
    free_gb=$(df -Pk "$(dirname "$dest")" 2> /dev/null | awk 'NR==2 {printf "%d", $4/1048576}')
    avail_gb=$(awk '/MemAvailable/ {printf "%d", $2/1048576}' /proc/meminfo 2> /dev/null)
    echo "Heads-up: small Nellis dev bake (tools/terrain/theatres/nellis-test.toml)."
    echo "  workers: $jobs, memory cap: ${mem} GB, free memory now: ${avail_gb:-?} GB, free disk: ${free_gb:-?} GB"
    echo "  output: $dest (replaced); downloads are cached in ~/.cache/viper/terrain"
    echo "  close big programs first; the 16-worker level-13 bake froze this PC once."
    confirm "Start the bake?" || { skip "not confirmed"; return; }
    local cmd=(python3 tools/terrain/bake.py tools/terrain/theatres/nellis-test.toml
        --out "$dest" --jobs "$jobs")
    if have systemd-run && systemd-run --user --scope -q true 2> /dev/null; then
        echo "memory cap: systemd scope MemoryMax=${mem}G, no swap"
        systemd-run --user --scope -q -p "MemoryMax=${mem}G" -p MemorySwapMax=0 "${cmd[@]}" || return 1
    else
        echo "no systemd user scope; falling back to ulimit -v ${mem} GB (address space, stricter)"
        (ulimit -v $((mem * 1048576)) && "${cmd[@]}") || return 1
    fi
    python3 tools/terrain/check_theatre.py "$dest"
}

# ---- run --------------------------------------------------------------------

echo "Viper local checks, preset $preset, output $out"
echo "Steps: ${expanded[*]}"
for s in "${expanded[@]}"; do
    run_step "$s" "step_$s" && break
done

echo
echo "== Summary"
for r in "${results[@]}"; do
    IFS='|' read -r status name secs note <<< "$r"
    printf '%-5s %-8s %5ss  %s\n' "$status" "$name" "$secs" "$note"
done
echo "Logs and pictures: $out"
exit "$failed"
