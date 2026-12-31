#!/bin/sh
# One CPU, low priority, bounded. Usage: ./run1.sh SECONDS script.py [args]
cd "$(dirname "$0")" || exit 1
if [ -z "${PY:-}" ]; then
  if [ -x "../../../../../.venv/bin/python" ]; then
    PY="../../../../../.venv/bin/python"
  else
    PY="python3"
  fi
fi
T=$1; shift
for v in OMP OPENBLAS MKL BLIS NUMEXPR TBB; do export ${v}_NUM_THREADS=1; done
export VECLIB_MAXIMUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 CONTOUR_SINGLE_THREAD=1
exec nice -n 15 perl -e 'alarm shift; exec @ARGV' "$T" "$PY" -B "$@"
