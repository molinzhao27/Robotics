#!/bin/bash
# Portable single-CPU runner (no hardcoded user/machine paths).
# Optional env vars: CONTOUR_ROOT, PYTHON_BIN, ONE_THREAD_PY, METAL_CACHE, METAL_BULK, CPU, TIMEOUT.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PKG_ROOT="$(cd "$HERE/../../.." && pwd)"
PY="${PYTHON_BIN:-$(command -v python3)}"
CPU="${CPU:-0}"
TIMEOUT="${TIMEOUT:-360}"
export PYTHONPATH="$PKG_ROOT:${PYTHONPATH:-}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

run_py() {
  if [ -n "${ONE_THREAD_PY:-}" ] && [ -f "$ONE_THREAD_PY" ]; then
    exec timeout "$TIMEOUT" taskset -c "$CPU" nice -n 15 "$PY" "$ONE_THREAD_PY" "$@"
  else
    exec timeout "$TIMEOUT" taskset -c "$CPU" nice -n 15 "$PY" "$@"
  fi
}

MODE="${1:-verify}"
case "$MODE" in
  verify) shift || true; run_py -m hand20.contour.metal.verify "$@" ;;
  export) shift || true; run_py -m hand20.contour.metal.export_evidence "$@" ;;
  *) echo "Usage: $0 {verify|export} [args...]" >&2; exit 2 ;;
esac
