#!/bin/sh
# Every CPU job in this folder goes through here: one core, niced, time-limited.
# Portable on clean checkout: falls back to repo .venv or python3 on PATH.
# usage: ./run.sh SECONDS src/script.py [args]
cd "$(dirname "$0")" || exit 1
if [ -z "$PY" ]; then
    REPO_VENV="$(cd ../../../.. && pwd)/.venv/bin/python"
    if [ -x "$REPO_VENV" ]; then PY="$REPO_VENV"; else PY=python3; fi
fi
T=$1; shift
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 TBB_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src"
exec nice -n 15 "$PY" -B src/onecore.py "$T" "$@"
