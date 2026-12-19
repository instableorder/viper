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
#   vr       headset smoke test: SteamVR running and headset on; asks first
#   bake     small Nellis dev bake with a worker and memory cap, then
#            check_theatre.py on the result; asks first
#   all      build test lint models gpu (not vr, not bake: they need you)
#
# Options:
#   --preset NAME   CMake preset (default linux-clang)
#   --out DIR       logs and pictures (default build/local-check/<time>)
#   --yes           do not ask before vr or bake (for scripts)
#   --keep-going    run every step even after one fails (default)
#   --fail-fast     stop at the first failing step
#   -h, --help
#
# Environment: VIPER_CHECK_VIDEO_DRIVER (wayland or x11; default SDL's choice),
# VIPER_CHECK_BAKE_JOBS (default 4), VIPER_CHECK_MEM_GB (bake memory cap,
# default 22 of the 30 GB the machine has), VIPER_CHECK_BAKE_OUT (default
# ~/.cache/viper/out/nellis-dev).
#
# Exit status: 0 all steps passed or were skipped, 1 a step failed.

set -u -o pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root" || exit 1

preset=linux-clang
out=""
assume_yes=0
fail_fast=0
steps=()

usage() { sed -n '2,/^$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --preset) preset="${2:?--preset needs a name}"; shift 2 ;;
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
        build | test | lint | models | gpu | vr | bake) expanded+=("$s") ;;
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
    local rc=0
    if have clang-format-18; then cf=clang-format-18; elif have clang-format; then cf=clang-format; else cf=""; fi
    if [ -n "$cf" ]; then
        echo "-- $cf"
        git ls-files '*.cpp' '*.hpp' '*.h' | xargs "$cf" --dry-run --Werror || rc=1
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
    echo "-- self-test with validation layers (exit 3: validation message, 5: renderer stopped, 6: no audio played)"
    "$app" --self-test --validation "${driver_args[@]}" --log-dir "$out/logs" || return 1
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
    printf '%-5s %-7s %5ss  %s\n' "$status" "$name" "$secs" "$note"
done
echo "Logs and pictures: $out"
exit "$failed"
