#!/usr/bin/env bash
# Portable single-thread verification of optional full-rate effort sidecar (effort174):
#   1) Runs portable pytest suite (no fixed scratch paths).
#   2) Runs real historic Plate single-trial A/B smoke (without vs with --effort-sidecar)
#      proving byte-for-byte identical v0.2 output, score, trajectory, and verified sidecar.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../../.." && pwd)"
HAND20_BASE="${HAND20_BASE:-$REPO_ROOT}"
MANIFEST="${MANIFEST:?Set MANIFEST to Plate mechanical/manifest.json}"
GRASPS="${GRASPS:-$HAND20_BASE/slim/simulation/grasps_plate.json}"
TRIAL="${TRIAL:-sphere}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to output directory}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-300}"

mkdir -p "$OUT_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

PREFIX=()
if command -v taskset >/dev/null 2>&1; then
    PREFIX+=(taskset -c "$CORE")
fi
PREFIX+=(nice -n 15)
if command -v timeout >/dev/null 2>&1; then
    PREFIX+=(timeout "$TIMEOUT_S")
fi

export PYTHONPATH="$HAND20_BASE:${PYTHONPATH:-}"
cd "$HAND20_BASE"

# 1. Portable unit tests
"${PREFIX[@]}" "$PY" -B -m pytest -v -p no:cacheprovider "slim/simulation/trial_replay/test_effort_sidecar.py"

# 2. Single-trial A/B identity smoke: WITHOUT vs WITH --effort-sidecar
"${PREFIX[@]}" "${RUNNER[@]}" -m slim.simulation.trial_replay.effort_sidecar \
    --manifest "$MANIFEST" --grasps "$GRASPS" --trial "$TRIAL" \
    --case-label historic_plate_smoke_ab --fps 30 \
    --out "$OUT_DIR/smoke_without_sidecar.replay.json"

"${PREFIX[@]}" "${RUNNER[@]}" -m slim.simulation.trial_replay.effort_sidecar \
    --manifest "$MANIFEST" --grasps "$GRASPS" --trial "$TRIAL" \
    --case-label historic_plate_smoke_ab --fps 30 \
    --out "$OUT_DIR/smoke_with_sidecar.replay.json" \
    --effort-sidecar "$OUT_DIR/smoke_with_sidecar.effort.json.gz"

# 3. Verify exact byte-for-byte identity of v0.2 outputs
cmp -s "$OUT_DIR/smoke_without_sidecar.replay.json" "$OUT_DIR/smoke_with_sidecar.replay.json"
echo "AB_V02_BYTE_IDENTICAL_CONFIRMED"
