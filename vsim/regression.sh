#!/usr/bin/env bash
# Run Verilator system integration tests against golden reference PNGs.
#
# Usage:
#   ./regression.sh                     # Run all 11 tests headless in parallel
#   ./regression.sh --quick             # Skip 2430-frame twgs_cda soak test (runs 10 fast tests)
#   ./regression.sh totalreplay gsos    # Run specific named test(s)
#   JOBS=4 ./regression.sh              # Cap parallel worker count (default: nproc)
#   HEADLESS=0 JOBS=1 ./regression.sh   # Windowed serial execution (requires X11 DISPLAY)

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1

QUICK="${QUICK:-0}"
HEADLESS="${HEADLESS:-1}"
DEFAULT_JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)"
JOBS="${JOBS:-$DEFAULT_JOBS}"

FILTERS=()
for arg in "$@"; do
    case "$arg" in
        --quick|-q) QUICK=1 ;;
        --windowed) HEADLESS=0; JOBS=1 ;;
        -j*)        JOBS="${arg#-j}" ;;
        -h|--help)
            sed -n '2,10s/^# \{0,1\}//p' "$0"
            exit 0
            ;;
        *)          FILTERS+=("$arg") ;;
    esac
done

# Required disk images -- SINGLE SOURCE OF TRUTH. Every disk any test below
# mounts must be listed here (keep in sync when adding a test).
REQUIRED_DISKS=(
    totalreplay.hdv
    Pitch-Dark-20210331.hdv
    gsos.hdv
    arkanoid.hdv
    "Total Replay II v1.0-alpha.4.hdv"
    ../customtests/mmu_test.2mg
    "Arkanoid IIgs.woz"
    A2DeskTop-1.2-alpha42-en_800k.hdv
)

MISSING_DISKS=0
for disk in "${REQUIRED_DISKS[@]}"; do
    if [ ! -f "$disk" ]; then
        echo "ERROR: Missing disk image: $disk"
        MISSING_DISKS=1
    fi
done

if [ $MISSING_DISKS -eq 1 ]; then
    echo ""
    echo "Please ensure ALL required disk images are present (run from the vsim directory):"
    for disk in "${REQUIRED_DISKS[@]}"; do
        echo "  - $disk"
    done
    exit 1
fi

if [ ! -f "./obj_dir/Vemu" ]; then
    echo "ERROR: Vemu binary not found. Run 'make' first."
    exit 1
fi

VEMU_BIN="$SCRIPT_DIR/obj_dir/Vemu"
REF_DIR="$SCRIPT_DIR/regression_images"
TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/vsim_reg_XXXXXX")"
trap 'rm -rf "$TMP_ROOT"' EXIT INT TERM

matches_filter() {
    local id="$1"
    if [ ${#FILTERS[@]} -eq 0 ]; then
        return 0
    fi
    for f in "${FILTERS[@]}"; do
        if [[ "$id" == *"$f"* ]]; then
            return 0
        fi
    done
    return 1
}

# Run one test case in an isolated scratch directory so parallel workers never
# collide on screenshot_frame_NNNN.png or scratch disk copies.
#   $1 = short id
#   $2 = human label
#   $3 = log filename
#   $4 = scratch disk to copy into worker dir as tmp_rw.hdv ("" if read-only/direct)
#   $5 = space-separated gen:ref screenshot pairs
#   $6.. = Vemu arguments
run_case() {
    local id="$1" label="$2" logfile="$3" copy_src="$4" pairs="$5"
    shift 5
    local work="$TMP_ROOT/$id"
    local status_file="$TMP_ROOT/${id}.status"
    mkdir -p "$work"

    for entry in "$SCRIPT_DIR"/*; do
        local base
        base="$(basename "$entry")"
        case "$base" in
            screenshot_frame_*.png|failed_*.png|*.txt) continue ;;
        esac
        ln -s "$entry" "$work/$base"
    done

    local cmd=("$VEMU_BIN")
    if [ "$HEADLESS" != "0" ]; then
        cmd+=(--headless --quiet --no-cpu-log)
    fi
    if [ -n "$copy_src" ]; then
        cp "$SCRIPT_DIR/$copy_src" "$work/tmp_rw.hdv"
        cmd+=(--disk "$work/tmp_rw.hdv")
    fi
    cmd+=("$@")

    local t0 t1 elapsed
    t0=$(date +%s)
    ( cd "$work" && exec "${cmd[@]}" ) > "$work/$logfile" 2>&1
    local rc=$?
    t1=$(date +%s)
    elapsed=$((t1 - t0))

    cp "$work/$logfile" "$SCRIPT_DIR/$logfile" 2>/dev/null || true

    if [ $rc -ne 0 ]; then
        echo "FAIL|$label (${elapsed}s) - Vemu exited with status $rc (see $logfile)" > "$status_file"
        echo "  FAIL: $label (${elapsed}s) - Vemu exit $rc"
        return 1
    fi

    local pair gen ref
    for pair in $pairs; do
        gen="${pair%%:*}"
        ref="${pair#*:}"
        if [ ! -f "$REF_DIR/$ref" ]; then
            echo "SKIP|$label - missing reference image $ref" > "$status_file"
            echo "  SKIP: $label - missing reference image $ref"
            return 0
        fi
        if [ ! -f "$work/$gen" ] || ! diff -q "$work/$gen" "$REF_DIR/$ref" > /dev/null 2>&1; then
            [ -f "$work/$gen" ] && cp "$work/$gen" "$SCRIPT_DIR/failed_${ref}"
            echo "FAIL|$label (${elapsed}s) - $ref differs (saved failed_${ref})" > "$status_file"
            echo "  FAIL: $label (${elapsed}s) - screenshot differs ($ref)"
            return 1
        fi
    done

    echo "PASS|$label (${elapsed}s)" > "$status_file"
    echo "  PASS: $label (${elapsed}s)"
    return 0
}

ACTIVE_PIDS=()
TEST_IDS=()

 wait_slot() {
    while [ "${#ACTIVE_PIDS[@]}" -ge "$JOBS" ]; do
        local next_pids=()
        for pid in "${ACTIVE_PIDS[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                next_pids+=("$pid")
            else
                wait "$pid" 2>/dev/null || true
            fi
        done
        ACTIVE_PIDS=("${next_pids[@]}")
        [ "${#ACTIVE_PIDS[@]}" -ge "$JOBS" ] && sleep 0.2
    done
}

enqueue_case() {
    local id="$1"
    if ! matches_filter "$id"; then
        return 0
    fi
    TEST_IDS+=("$id")
    if [ "$JOBS" -le 1 ]; then
        run_case "$@"
    else
        wait_slot
        run_case "$@" &
        ACTIVE_PIDS+=("$!")
    fi
}

START_TS=$(date +%s)
echo "Running Apple IIgs regression suite (headless=$HEADLESS, jobs=$JOBS, quick=$QUICK)..."

# Schedule longest tests first (LPT order) to minimize parallel wall-clock time.
if [ "$QUICK" = "0" ] || [ ${#FILTERS[@]} -gt 0 ]; then
    enqueue_case "twgs_cda" "TransWarp GS CDA" "twgs_cda.txt" "gsos.hdv" \
        "screenshot_frame_2430.png:twgs_cda_screenshot_frame_2430.png" \
        --fixed-time --twgs --send-keys '2400:\b\m\e\M\c' --stop-at-frame 2430 --screenshot 2430
fi

enqueue_case "woz35" "WOZ 3.5\" Arkanoid IIgs" "woz35_arkanoid.txt" "" \
    "screenshot_frame_0525.png:woz35_screenshot_frame_0525.png" \
    --woz "$SCRIPT_DIR/Arkanoid IIgs.woz" --fixed-time --stop-at-frame 525 --screenshot 525

enqueue_case "arkanoid" "Arkanoid" "arkanoid.txt" "" \
    "screenshot_frame_0485.png:arkanoid_screenshot_frame_0485.png" \
    --disk "$SCRIPT_DIR/arkanoid.hdv" --stop-at-frame 485 --screenshot 485

enqueue_case "a2desktop_mouse" "A2Desktop mouse (cursor moves on ADB inject)" "a2desktop_mouse.txt" "" \
    "screenshot_frame_0480.png:a2desktop_mouse_screenshot_frame_0480.png" \
    --disk "$SCRIPT_DIR/A2DeskTop-1.2-alpha42-en_800k.hdv" --fixed-time \
    --send-mouse 455:70,50 --send-mouse 460:70,50 --send-mouse 465:70,50 --send-mouse 470:70,50 \
    --stop-at-frame 480 --screenshot 480

enqueue_case "a2desktop" "A2Desktop (DHR desktop)" "a2desktop.txt" "" \
    "screenshot_frame_0450.png:a2desktop_screenshot_frame_0450.png" \
    --disk "$SCRIPT_DIR/A2DeskTop-1.2-alpha42-en_800k.hdv" --fixed-time --stop-at-frame 450 --screenshot 450

enqueue_case "gsos" "GS/OS" "gsos.txt" "" \
    "screenshot_frame_0320.png:gsos_screenshot_frame_0320.png" \
    --disk "$SCRIPT_DIR/gsos.hdv" --fixed-time --stop-at-frame 320 --screenshot 320

enqueue_case "totalreplay" "Total Replay (menu + PoP DHR preview)" "totalreplay.txt" "" \
    "screenshot_frame_0130.png:totalreplay_screenshot_frame_0130.png screenshot_frame_0300.png:totalreplay_screenshot_frame_0300.png" \
    --disk "$SCRIPT_DIR/totalreplay.hdv" --send-keys 130:P --send-keys 150:R --stop-at-frame 300 --screenshot 130,300

enqueue_case "basic_boot" "BASIC boot" "basic_boot.txt" "" \
    "screenshot_frame_0295.png:basic_boot_screenshot_frame_0295.png" \
    --reset-at-frame 240 --stop-at-frame 295 --screenshot 295

enqueue_case "pitchdark" "Pitch Dark" "pitchdark.txt" "" \
    "screenshot_frame_0159.png:pitchdark_screenshot_frame_0159.png" \
    --disk "$SCRIPT_DIR/Pitch-Dark-20210331.hdv" --stop-at-frame 159 --screenshot 159

enqueue_case "totalreplay2" "Total Replay II" "totalreplay2.txt" "" \
    "screenshot_frame_0156.png:totalreplay2_screenshot_frame_0156.png" \
    --disk "$SCRIPT_DIR/Total Replay II v1.0-alpha.4.hdv" --stop-at-frame 156 --screenshot 156

enqueue_case "mmutest" "MMU test" "mmutest.txt" "" \
    "screenshot_frame_0130.png:mmutest_screenshot_frame_0130.png" \
    --disk "$SCRIPT_DIR/../customtests/mmu_test.2mg" --stop-at-frame 130 --screenshot 130

for pid in "${ACTIVE_PIDS[@]}"; do
    wait "$pid" 2>/dev/null || true
done

END_TS=$(date +%s)
WALL=$((END_TS - START_TS))

FAILED=0
PASSED=0
for id in "${TEST_IDS[@]}"; do
    sf="$TMP_ROOT/${id}.status"
    if [ ! -f "$sf" ]; then
        FAILED=$((FAILED + 1))
        continue
    fi
    line="$(cat "$sf")"
    kind="${line%%|*}"
    if [ "$kind" = "FAIL" ]; then
        FAILED=$((FAILED + 1))
    else
        PASSED=$((PASSED + 1))
    fi
done

echo ""
if [ $FAILED -eq 0 ]; then
    echo "All $PASSED regression tests passed in ${WALL}s!"
    exit 0
else
    echo "Some regression tests failed ($FAILED failed, $PASSED passed in ${WALL}s)."
    exit 1
fi
