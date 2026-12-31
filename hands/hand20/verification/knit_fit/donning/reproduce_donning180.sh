#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded standalone runner for donning180 (v3).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$HERE/../../../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/out}"
LOG_DIR="${LOG_DIR:-$ROOT_DIR/_logs}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
MECH_DIR="${MECH_DIR:?Set MECH_DIR to bare-412 mechanism export dir (e.g. precore177/out/slim/mechanism)}"
HAND20_DIR="${HAND20_DIR:?Set HAND20_DIR to hand20 source dir (e.g. snapshots/base179/hand20)}"
SEAM_SKIN="${SEAM_SKIN:-}"
SEW_DATA="${SEW_DATA:-}"
PRIOR_REPORT="${PRIOR_REPORT:-}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

EXTRA=()
[[ -n "$SEAM_SKIN" ]] && EXTRA+=(--seam-skin "$SEAM_SKIN")
[[ -n "$SEW_DATA" ]] && EXTRA+=(--sew-data "$SEW_DATA")
[[ -n "$PRIOR_REPORT" ]] && EXTRA+=(--prior-report "$PRIOR_REPORT")

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-180}" \
    "${RUNNER[@]}" "$HERE/bare_donning.py" \
    --mechanism "$MECH_DIR" --hand20 "$HAND20_DIR" "${EXTRA[@]}" --out "$OUT_DIR" \
    2>&1 | tee "$LOG_DIR/bare_donning180.log"

PYTHONPATH="$HERE" DONNING180_REPORT="$OUT_DIR/donning180_report.json" \
taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-60}" \
    "$PY" -B -m pytest -v -o cache_dir="$LOG_DIR/pytest_cache" "$HERE/test_bare_donning.py" \
    2>&1 | tee "$LOG_DIR/pytest_donning180.log"
