#!/usr/bin/env bash
# Portable single-CPU reproduction script for shortcard177 bounded thumb_cmc study.
# Caller provides PY, ONE_THREAD, HAND20_BASE, MANIFEST, ROBUST93_JSON,
# BASELINE_SUMMARY_JSON, OUT_DIR, and WORK_OVERLAY via environment variables.
set -euo pipefail

: "${PY:?Set PY to Python interpreter}"
: "${ONE_THREAD:?Set ONE_THREAD to one_thread.py}"
: "${HAND20_BASE:?Set HAND20_BASE to read-only base177/hand20}"
: "${MANIFEST:?Set MANIFEST to historic master58 mechanical/manifest.json}"
: "${ROBUST93_JSON:?Set ROBUST93_JSON to robust_select_summary.json}"
: "${BASELINE_SUMMARY_JSON:?Set BASELINE_SUMMARY_JSON to card_balance_summary.json}"
: "${OUT_DIR:?Set OUT_DIR to output directory}"
: "${WORK_OVERLAY:?Set WORK_OVERLAY to ephemeral overlay directory}"

CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-1200}"
LIMITS="${LIMITS:-60}"
MARGIN_DEG="${MARGIN_DEG:-2.0}"
MAX_KEEP="${MAX_KEEP:-12}"
RUN_PYTEST="${RUN_PYTEST:-1}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

rm -rf "${WORK_OVERLAY}"
mkdir -p "${WORK_OVERLAY}/slim/simulation" "${OUT_DIR}"

for item in "${HAND20_BASE}"/*; do
  base="$(basename "${item}")"
  if [[ "${base}" != "slim" ]]; then
    ln -s "${item}" "${WORK_OVERLAY}/${base}"
  fi
done
for item in "${HAND20_BASE}/slim"/*; do
  base="$(basename "${item}")"
  if [[ "${base}" != "simulation" ]]; then
    ln -s "${item}" "${WORK_OVERLAY}/slim/${base}"
  fi
done
for item in "${HAND20_BASE}/slim/simulation"/*; do
  base="$(basename "${item}")"
  if [[ "${base}" != "short_card" ]]; then
    ln -s "${item}" "${WORK_OVERLAY}/slim/simulation/${base}"
  fi
done
ln -s "${SCRIPT_DIR}" "${WORK_OVERLAY}/slim/simulation/short_card"

export PYTHONPATH="${WORK_OVERLAY}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1

RUN_PREFIX=()
if command -v taskset >/dev/null 2>&1; then
  RUN_PREFIX+=(taskset -c "${CORE}")
fi
RUN_PREFIX+=(nice -n 15)

TIMEOUT_BIN=""
if command -v timeout >/dev/null 2>&1; then
  TIMEOUT_BIN="timeout"
elif command -v gtimeout >/dev/null 2>&1; then
  TIMEOUT_BIN="gtimeout"
fi

run_bounded() {
  local sec="$1"
  shift
  if [[ -n "${TIMEOUT_BIN}" ]]; then
    "${RUN_PREFIX[@]}" "${TIMEOUT_BIN}" "${sec}" "$@"
  else
    "${RUN_PREFIX[@]}" "$@"
  fi
}

if [[ "${RUN_PYTEST}" == "1" ]]; then
  run_bounded 120 \
    "${PY}" "${ONE_THREAD}" -m pytest -q "${WORK_OVERLAY}/slim/simulation/short_card/test_short_card.py"
fi

# shellcheck disable=SC2086
run_bounded "${TIMEOUT_S}" \
  "${PY}" "${ONE_THREAD}" -m slim.simulation.short_card.search \
    --plate-manifest "${MANIFEST}" \
    --robust93-json "${ROBUST93_JSON}" \
    --baseline-summary-json "${BASELINE_SUMMARY_JSON}" \
    --limits ${LIMITS} \
    --margin-deg "${MARGIN_DEG}" \
    --max-keep "${MAX_KEEP}" \
    --out "${OUT_DIR}"
