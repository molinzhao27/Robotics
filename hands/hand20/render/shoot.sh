#!/bin/sh
# Full HAND20 shoot, one Blender process at a time.
#   sh shoot.sh EXPORTS OUT [studio.py options]
# EXPORTS holds mechanism/ balanced/ organic/ mechanical/ from build.py --variant all.
# Covers may be built alone: they are worn on EXPORTS/mechanism, so every picture shows
# the same hardware file. Covers that do not exist are skipped and named, the lineup needs
# all three. Every cover is also paired with the bare mechanism.
# CONTOUR=DIR adds DIR/contour_fork_revision_{neutral,graceful}.glb, and its pair with the Slim
# mechanism. BOM=JSON is its parts list and holds every finish against it.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
exports=$1 out=$2
shift 2
case "$(uname)" in
Darwin) default=/Applications/Blender.app/Contents/MacOS/Blender ;;
*) default=/snap/bin/blender ;;
esac
blender=${BLENDER:-$default}
limit=${LIMIT:-5400} # seconds for each variant
shoot() {
    timeout "$limit" "$blender" -b --factory-startup --python-exit-code 1 -P "$here/studio.py" -- "$@"
}
fork=${CONTOUR:-}/contour_fork_revision
for pose in neutral graceful; do
    [ ! -f "${fork}_$pose.glb" ] ||
        shoot --contour "${fork}_$pose.glb" ${BOM:+--bom "$BOM"} --pose "$pose" --out "$out" "$@"
done
missing= worn=
[ ! -f "$exports/mechanism/manifest.json" ] || worn="$exports/mechanism"
if [ -n "$worn" ] && [ -f "${fork}_neutral.glb" ]; then
    shoot --export "$worn" --contour "${fork}_neutral.glb" ${BOM:+--bom "$BOM"} --out "$out" "$@" --views pair
fi
for variant in mechanism balanced organic mechanical; do
    if [ -f "$exports/$variant/manifest.json" ]; then
        shoot --export "$exports/$variant" ${worn:+--hardware "$worn"} --out "$out" "$@"
        [ "$variant" = mechanism ] || [ -z "$worn" ] ||
            shoot --export "$exports/$variant" "$worn" --hardware "$worn" --out "$out" "$@" --views pair
    else
        missing="$missing $variant"
    fi
done
if [ -z "$missing" ]; then
    shoot --export "$exports/balanced" "$exports/organic" "$exports/mechanical" \
        ${worn:+--hardware "$worn"} --out "$out" "$@" --views lineup
else
    echo "HAND20 skipped, no export:$missing (and the lineup)" >&2
    exit 3
fi
