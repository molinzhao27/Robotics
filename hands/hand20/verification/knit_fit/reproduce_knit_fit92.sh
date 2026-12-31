#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded runner for knit-fit92.
# Writes clean sanitized reports to out/ and bulk logs to _logs/ (outside out/).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$HERE/../../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/out}"
LOG_DIR="${LOG_DIR:-$ROOT_DIR/_logs}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
KNIT90_DIR="${KNIT90_DIR:?Set KNIT90_DIR to snapshots/k30/knit90}"
KNIT81_DIR="${KNIT81_DIR:?Set KNIT81_DIR to snapshots/k30/knit81}"
KNIT76_DIR="${KNIT76_DIR:?Set KNIT76_DIR to snapshots/k30/knit76}"
FORM74_DIR="${FORM74_DIR:?Set FORM74_DIR to snapshots/k30/form74/staged}"
TRUE_CUFF_DIR="${TRUE_CUFF_DIR:?Set TRUE_CUFF_DIR to true-cuff80/out}"
BASE91_DIR="${BASE91_DIR:?Set BASE91_DIR to snapshots/base91/hand20}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-180}" \
    "${RUNNER[@]}" "$HERE/audit_knit_fit.py" \
    --knit90 "$KNIT90_DIR" --knit81 "$KNIT81_DIR" --knit76 "$KNIT76_DIR" \
    --form74 "$FORM74_DIR" --true-cuff "$TRUE_CUFF_DIR" --base91 "$BASE91_DIR" --out "$OUT_DIR" \
    2>&1 | tee "$LOG_DIR/audit_knit_fit92.log"

KNIT_FIT92_REPORT="$OUT_DIR/knit_fit92_report.json" \
taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-60}" \
    "$PY" -B -m pytest -v -o cache_dir="$LOG_DIR/pytest_cache" "$HERE/test_knit_fit.py" \
    2>&1 | tee "$LOG_DIR/pytest_knit_fit92.log"
