#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded runner for sew-check148 per-page SVG->PDF audit (sew139 & sew114).
# Writes clean outputs to out/ and bulk logs to _logs/ (outside out/).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$HERE/../../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/out}"
LOG_DIR="${LOG_DIR:-$ROOT_DIR/_logs}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
SEW139_DIR="${SEW139_DIR:?Set SEW139_DIR to snapshots/k30/sew139}"
SEW114_DIR="${SEW114_DIR:?Set SEW114_DIR to snapshots/k30/sew114}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-120}" \
    "${RUNNER[@]}" "$HERE/audit_sew_paper.py" --kit "$SEW139_DIR" --out "$OUT_DIR" --name sew139_paper_report.json --label sew139 \
    2>&1 | tee "$LOG_DIR/audit_sew139.log"

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-120}" \
    "${RUNNER[@]}" "$HERE/audit_sew_paper.py" --kit "$SEW114_DIR" --out "$OUT_DIR" --name sew114_paper_report.json --label sew114 \
    2>&1 | tee "$LOG_DIR/audit_sew114.log"

SEW139_REPORT="$OUT_DIR/sew139_paper_report.json" \
SEW114_REPORT="$OUT_DIR/sew114_paper_report.json" \
taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-60}" \
    "$PY" -B -m pytest -v -o cache_dir="$LOG_DIR/pytest_cache" "$HERE/test_sew_paper.py" \
    2>&1 | tee "$LOG_DIR/pytest_sew_check148.log"
