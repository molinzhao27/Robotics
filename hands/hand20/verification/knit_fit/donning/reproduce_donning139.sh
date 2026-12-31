#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded runner for donning139 wrist pass-over girth audit.
# Writes clean outputs to out/ and bulk logs to _logs/ (outside out/).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$HERE/../../../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/out}"
LOG_DIR="${LOG_DIR:-$ROOT_DIR/_logs}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
BALANCED_DIR="${BALANCED_DIR:?Set BALANCED_DIR to final-seam137/out/slim/balanced}"
SEW114_DIR="${SEW114_DIR:?Set SEW114_DIR to a seam_pattern output directory}"
SEAM136_DIR="${SEAM136_DIR:?Set SEAM136_DIR to a hand20 source root}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-120}" \
    "${RUNNER[@]}" "$HERE/audit_donning_girth.py" \
    --balanced "$BALANCED_DIR" --sew114 "$SEW114_DIR" --seam136 "$SEAM136_DIR" --out "$OUT_DIR" \
    2>&1 | tee "$LOG_DIR/audit_donning_girth.log"

DONNING139_REPORT="$OUT_DIR/donning139_report.json" \
taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-60}" \
    "$PY" -B -m pytest -v -o cache_dir="$LOG_DIR/pytest_cache" "$HERE/test_donning_girth.py" \
    2>&1 | tee "$LOG_DIR/pytest_donning139.log"
