#!/usr/bin/env bash
# Isolated replay on a Linux HAND20 host. Input archives are read-only.
set -euo pipefail
: "${HAND20_DATA:?Set HAND20_DATA to the local data archive}"
: "${R120_RUN:?Set R120_RUN to a fresh isolated directory for this replay}"
: "${HAND20_PYTHON:?Set HAND20_PYTHON to the Linux environment Python}"
D=$(realpath -e "$HAND20_DATA")
run=$(realpath -m "$R120_RUN")
C=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
S="$D/snapshots/base258/hand20"
export R120_SOURCE="$run/hand20" R120_OUT="$run/proof"
export R120_PINS="$C/inputs.json"
export R120_BARE="$D/final412-259/out/neutral"
export R120_PLATE="$D/final443-259/out/neutral"
export R120_WORKING="$D/final416-259/out/neutral"
export HAND20_ROOT="$R120_SOURCE" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$R120_SOURCE:$C"
export NUMBA_CACHE_DIR="$run/tmp/cache/numba"
export TMPDIR="$run/tmp" XDG_CACHE_HOME="$run/tmp/cache" MPLCONFIGDIR="$run/tmp/mpl"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MALLOC_ARENA_MAX=1 MALLOC_TRIM_THRESHOLD_=262144
export PYTHONUNBUFFERED=1
cpu=$(awk '/Cpus_allowed_list/ {split($2,groups,","); split(groups[1],span,"-"); print span[2]-span[1]>=7 ? span[1]+7 : span[1]}' /proc/self/status)
mode=${1:?Choose a replay mode from README.md}
shift
budget=2400M
swap=128M
duration=210
queue=()
case "$mode" in
    stage) [[ ! -e "$run" ]] || { echo 'Choose a new scratch directory' >&2; exit 2; } ;;
    screen|tap|place|test|controls|moving|scene|report|terminals|identity|profile_trace) ;;
    settle) mode=place; export R120_SETTLE=1 ;;
    verify)
        export R120_EVICT_WRIST="${R120_EVICT_WRIST:-1}"
        budget=6G
        swap=256M
        duration=610
        queue=(flock -w 1800 "$D/hand20-heavy.lock") ;;
    guarded|thumb_refs|clearance)
            budget=3G
            duration=345
            queue=(flock -w 1800 "$D/hand20-light254.lock")
        ;;
    *) echo 'Unknown operation' >&2; exit 2 ;;
esac
export R120_MOTION_SOURCE="$D/program256/out/hand20/tools/working_hand"
export R120_ALLOWLIST_SHA256=51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099
if [[ "$mode" != stage ]]; then
    [[ -f "$run/.pickup_load" ]] || { echo 'Stage a new run first' >&2; exit 2; }
fi
export D C S run mode budget
cd "$D"
awk '/MemAvailable/ {print; exit ($2<10485760)}' /proc/meminfo
df -h .
"${queue[@]}" systemd-run --user --scope --quiet -p MemoryMax="$budget" -p MemorySwapMax="$swap" -- \
 timeout "$duration" nice -n 15 taskset -c "$cpu" bash -eu -c '
    df -h .
    minimum=10485760
    if [[ "$mode" = guarded || "$budget" = 6G ]]; then
        minimum=13631488
        # Retain 9 GiB even when a heavy replay uses its entire 6 GiB allocation.
        if [[ "$budget" = 6G ]]; then minimum=15728640; fi
        awk "/SwapFree:/ {print;exit (\$2<6291456)}" /proc/meminfo
        before=$(awk "/^oom_kill / {print \$2}" /proc/vmstat)
        vmstat 1 2 | awk "{print} END{exit (\$7 != 0 || \$8 != 0)}"
        [[ "$before" = "$(awk "/^oom_kill / {print \$2}" /proc/vmstat)" ]]
    elif [[ "$budget" = 3G ]]; then
        minimum=20971520
        awk "/^some / {print \$2;exit (0+substr(\$2,7)>=1)}" /proc/pressure/memory
    fi
    awk -v threshold="$minimum" "/MemAvailable/ {print;exit (\$2<threshold)}" /proc/meminfo
    if [[ "$mode" = stage ]]; then
        mkdir -- "$run"
        mkdir "$run/tmp" "$run/proof"
        cp -R "$S" "$run/hand20"
        chmod u+w "$R120_SOURCE"/slim/{architecture,wiring,reach/results}
        chmod u+w "$R120_SOURCE"/slim/{architecture/motion_guard.py,wiring/summary.json,wiring/routes.py,wiring/shapes.npz,reach/results/waypoints.json,reach/results/contacts.json}
        cp "$D"/wire256/out/hand20/slim/wiring/{routes.py,shapes.npz,summary.json} "$R120_SOURCE/slim/wiring/"
        cp "$D/g1-259/out/hand20/slim/architecture/motion_guard.py" "$R120_SOURCE/slim/architecture/"
        cp "$D/program256/out/hand20/slim/reach/results/waypoints.json" "$R120_SOURCE/slim/reach/results/"
        cp "$D/reach256/out/hand20/slim/reach/results/contacts.json" "$R120_SOURCE/slim/reach/results/"
        inv="$D/program256/out/hand20/tools/working_hand/motion_inventory.json"
        expected=71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00
        [[ "$(sha256sum "$inv" | cut -c1-64)" = "$expected" ]]
        chmod u+w "$R120_SOURCE/tools/working_hand" "$R120_SOURCE"/tools/working_hand/motion_{inventory,allowlist}.json
        cp "$inv" "$R120_SOURCE/tools/working_hand/"
        cp "$R120_MOTION_SOURCE/motion_allowlist.json" "$R120_SOURCE/tools/working_hand/"
        (cd "$R120_SOURCE"; sha256sum -c --quiet "$C/native.sha256")
        cp "$C/native.sha256" "$R120_OUT/"
        cd "$run"
        "$HAND20_PYTHON" -B "$S/../ops/cap/one_thread.py" "$C/scene.py" --source-only
        touch .pickup_load
        exit
    fi
    cd "$run"
    (cd "$R120_SOURCE"; sha256sum -c --quiet "$C/native.sha256")
    if [[ "$mode" = test ]]; then
        exec "$HAND20_PYTHON" -B "$C/test_pickup_load.py" "$@"
    fi
    exec "$HAND20_PYTHON" -B "$S/../ops/cap/one_thread.py" "$C/$mode.py" "$@"
 ' bash "$@"
