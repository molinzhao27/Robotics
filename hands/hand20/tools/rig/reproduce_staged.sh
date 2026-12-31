#!/usr/bin/env bash
# Reproduce the 412-part HAND20 Slim staged-path wired rig & clearance study on any
# compatible HAND20 source tree (e.g. after updated fingertips/poses arrive).
#
# Usage:
#   ./reproduce_staged.sh <HAND20_SRC> <ONE_THREAD_PY> <OUT_DIR> [PYTHON] [BLENDER]
#
# Never issues motor commands or implies conductor strain certification.
set -euo pipefail

if [ "$#" -lt 3 ]; then
  echo "Usage: $0 <HAND20_SRC> <ONE_THREAD_PY> <OUT_DIR> [PYTHON] [BLENDER]" >&2
  exit 2
fi

SRC=$(realpath "$1")
CAP=$(realpath "$2")
OUT=$(realpath -m "$3")
PY="${4:-python3}"
BLENDER="${5:-blender}"
RIG="$(cd "$(dirname "$0")" && pwd)"

mkdir -p "$OUT/export" "$OUT/work" "$OUT/art"

echo "=== 1. Strict 412-part neutral CAD export (single-threaded OCCT cap) ==="
(cd "$SRC" && timeout 600 nice -n 15 taskset -c 0 "$PY" "$CAP" -m slim.build \
  --variant mechanism --pose neutral --final --out "$OUT/export/neutral")

echo "=== 2. Generate verified staged motion.json from slim.reach.get_path ==="
nice -n 15 taskset -c 0 "$PY" "$RIG/staged_motion.py" \
  --project "$SRC" --guard plate --poses open pinch_index open fist open \
  --out "$OUT/work/motion_staged.json"

echo "=== 3. Test staged transitions vs straight negative control against real wires ==="
timeout 300 nice -n 15 taskset -c 0 "$PY" "$RIG/check_staged_wires.py" \
  --project "$SRC" --export "$OUT/export/neutral" --steps 25 \
  --out "$OUT/work/staged_vs_straight_wires.json"

echo "=== 4. Build 412-part wired .blend (and 355-part rigid alternate) ==="
timeout 180 nice -n 15 taskset -c 0,1 "$BLENDER" -b --factory-startup --python-exit-code 1 -t 2 \
  -P "$RIG/rig.py" -- \
  --export "$OUT/export/neutral" --out "$OUT/art/hand20_slim_wired_staged_rig.blend" \
  --mode wired --project "$SRC" \
  --poses "$SRC/slim/architecture/profile.json" \
  --motion "$OUT/work/motion_staged.json"

timeout 120 nice -n 15 taskset -c 0,1 "$BLENDER" -b --factory-startup --python-exit-code 1 -t 2 \
  -P "$RIG/rig.py" -- \
  --export "$OUT/export/neutral" --out "$OUT/art/hand20_slim_rigid355_staged_rig.blend" \
  --mode rigid --project "$SRC" \
  --poses "$SRC/slim/architecture/profile.json" \
  --motion "$OUT/work/motion_staged.json"

echo "=== 5. Reopen and validate 412-part staged wired .blend in Blender ==="
timeout 240 nice -n 15 taskset -c 0,1 "$BLENDER" -b "$OUT/art/hand20_slim_wired_staged_rig.blend" \
  --factory-startup --python-exit-code 1 -t 2 -P "$RIG/check_wired.py" -- \
  --project "$SRC" --export "$OUT/export/neutral" \
  --report "$OUT/work/check_staged_wired.json" \
  --samples "$OUT/work/samples_staged.json"

echo "=== 6. Run rigid + wire-wire clearances across played staged samples ==="
timeout 240 nice -n 15 taskset -c 0 "$PY" "$RIG/clearance_wired.py" \
  "$OUT/export/neutral" "$OUT/work/samples_staged.json" \
  --project "$SRC" --shard 0 8 --out "$OUT/work/clearance_staged_wired.json"

echo "DONE: $OUT/art/hand20_slim_wired_staged_rig.blend"
