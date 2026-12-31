#!/usr/bin/env bash
# R120 L8 1440x1440 silent H.264 render, faststart & verification.
#
# Usage:
#   ./render_motion81.sh <RIG_BLEND> <WORK_DIR> <OUT_DIR> [PYTHON] [BLENDER] [FRAME_COUNT]
#   ./render_motion81.sh --ranges [FRAME_COUNT]
#
# Renders up to 64 frames per GPU batch via gq
# to yield priority between batches, encodes silent yuv420p H.264 MP4, relocates
# moov for web faststart, and verifies decoded readback + frame continuity.
set -euo pipefail

# The current working-hand loop covers 380 frames. For other clips supply
# timeline.frame_count from the reopened rig check. --ranges only prints.
frame_count="${6:-380}"
if [[ ${1:-} == --ranges ]]; then
  frame_count="${2:-$frame_count}"
elif (( $# < 3 || $# > 6 )); then
  echo "Usage: $0 <RIG_BLEND> <WORK_DIR> <OUT_DIR> [PYTHON] [BLENDER] [FRAME_COUNT]" >&2
  exit 2
fi
if [[ ! $frame_count =~ ^[1-9][0-9]*$ ]] || (( frame_count < 2 )); then
  echo 'expected a positive timeline frame count of at least two' >&2
  exit 2
fi
ranges=()
for ((a=1; a<=frame_count; a+=64)); do
  b=$((a+63))
  if ((b>frame_count)); then b=$frame_count; fi
  ranges+=("$a $b")
done
if [[ $1 == --ranges ]]; then
  printf '%s\n' "${ranges[@]}"
  exit 0
fi

BLEND=$(realpath "$1")
WORK=$(realpath -m "$2")
OUT=$(realpath -m "$3")
PY="${4:-python3}"
BLENDER="${5:-blender}"
CINEMA="$(cd "$(dirname "$0")" && pwd)"
FRAMES="$WORK/frames"
mkdir -p "$FRAMES" "$OUT"

ids=()
for pair in "${ranges[@]}"; do
  read -r a b <<< "$pair"
  tag="b$((${#ids[@]} + 1))"
  id=$(gq submit --on pc --project hand20 --name "motion81-${tag}" --gpu --pin --priority 1 --est 3m --cwd "$WORK" -- \
    timeout -k 30s 6m nice -n 15 taskset -c 10 \
    "$BLENDER" -b "$BLEND" --factory-startup --python-exit-code 1 \
    -P "$CINEMA/cinema_look.py" -- frames "$FRAMES" --angle palm34_pinch --range "$a" "$b" \
    --size 1440 1440 --samples 128 --device OPTIX \
    | grep -oE "pc:[0-9]+" | head -1)
  echo "Submitted $tag ($a..$b): $id"
  ids+=("$id")
done

gq wait "${ids[@]}"

MP4="$OUT/hand20_slim_motion81_1440.mp4"
timeout 180 nice -n 15 taskset -c 10 \
  "$BLENDER" -b --factory-startup --python-exit-code 1 -t 1 \
  -P "$CINEMA/cinema_look.py" -- join "$FRAMES" "$MP4" --fps 30 --crf HIGH

timeout 120 nice -n 15 taskset -c 10 \
  "$BLENDER" -b --factory-startup --python-exit-code 1 -t 1 \
  -P "$CINEMA/mp4_verify.py" -- "$MP4" --faststart --frame-count "$frame_count" --out "$OUT/verify.json"

# Stock Blender has no Pillow. Check every source PNG in the project Python.
timeout 180 nice -n 15 taskset -c 10 \
  "$PY" "$CINEMA/mp4_verify.py" "$MP4" --frame-count "$frame_count" \
  --frames-dir "$FRAMES" --out "$OUT/verify_frames.json"

echo "DONE: $MP4"
