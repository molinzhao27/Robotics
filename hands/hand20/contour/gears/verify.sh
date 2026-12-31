#!/bin/sh
# Full check, one process at a time on one core. Requires CONTOUR_DIR for check_mount.py.
cd "$(dirname "$0")" || exit 1; set -e; rm -f results/*.json
./run1.sh 120 build.py
./run1.sh 60 drawing.py
./run1.sh 60 loads.py > /dev/null
for r in \
  "index_mcp -5 45" "index_mcp 45 95" \
  "index_pip 0 55" "index_pip 55 110" \
  "little_mcp -5 41" "little_mcp 41 87" \
  "little_pip 0 55" "little_pip 55 110"
do
  ./run1.sh 90 check_mesh.py turn $r
done
for c in summary errors brep flank; do ./run1.sh 90 check_mesh.py $c; done
for j in index_mcp index_pip little_mcp little_pip; do
  for c in static assembly sweep; do ./run1.sh 90 check_mount.py $c $j; done
done
./run1.sh 60 check_mount.py variants
./run1.sh 20 gate.py
