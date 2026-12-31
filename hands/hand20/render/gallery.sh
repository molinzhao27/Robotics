#!/bin/sh
# The studio gallery: the chosen pictures at final quality, one Blender process at a time.
#   sh gallery.sh OUT GROUP...      groups: bare drive hero fork glove pairs seam pearl
# Folders and files come from the environment, only those of the asked groups are needed:
#   SLIM, HERO  exports in neutral and in hero pose, each with mechanism/ and, for a cover, balanced/ or organic/
#   FORK        contour_fork_revision_{neutral,graceful,rest}.glb
#   GLOVE       contour_glove_{neutral,graceful,rest}_combined.glb
#   BOM         Contour parts list
#   DEVICE      optix unless set. THREADS 4, LIMIT 600 s for each call. DRY=1 prints the calls
# shoot.sh is the plain full shoot of every variant. This is the selection with its extra angles.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=$1
shift
case "$(uname)" in
Darwin) default=/Applications/Blender.app/Contents/MacOS/Blender ;;
*) default=/snap/bin/blender ;;
esac
s() {
    dir=$1
    shift
    set -- --device "${DEVICE:-optix}" --threads "${THREADS:-4}" --samples 512 --noise 0.008 --out "$out/$dir" "$@"
    [ -z "${DRY:-}" ] || { echo "$@" && return; }
    timeout "${LIMIT:-600}" "${BLENDER:-$default}" -b --factory-startup --python-exit-code 1 \
        -t "${THREADS:-4}" -P "$here/studio.py" -- "$@"
}
c() { # Contour: folder, pose, options
    dir=$1 pose=$2
    shift 2
    s "$dir" --contour "$FORK/contour_fork_revision_$pose.glb" --bom "$BOM" --pose "$pose" "$@"
}
g() { # its glove, on the hand it was made for
    dir=$1 pose=$2
    shift 2
    c "$dir" "$pose" --glove "$GLOVE/contour_glove_${pose}_combined.glb" "$@"
}
cover() { # a Slim cover: folder, variant. The back of the posed hand is the lead picture, at 3150 x 4200
    s "$1" --export "$HERO/$2" --hardware "$HERO/mechanism" --views whole --scale 150
    s "$1" --export "$HERO/$2" --hardware "$HERO/mechanism" --views poise silhouette tip
    s "$1" --export "$SLIM/$2" --hardware "$SLIM/mechanism" \
        --views portrait whole whole_palm nails tip silhouette arc sweep pads
    for digit in thumb index; do
        s "$1" --export "$SLIM/$2" --hardware "$SLIM/mechanism" --views nail --digit $digit
    done
    s 7_pairs --export "$SLIM/$2" "$SLIM/mechanism" --hardware "$SLIM/mechanism" --views pair
    s 7_pairs --export "$HERO/$2" "$HERO/mechanism" --hardware "$HERO/mechanism" --views pair
}
for group; do
    case $group in
    bare) s 1_bare_neutral_delivery --export "$SLIM/mechanism" --views portrait whole whole_palm ;;
    drive) s 2_slim_drive --export "$SLIM/mechanism" --views macro fan service pivots flex route module side thumb ;;
    hero) s 3_slim_hero --export "$HERO/mechanism" --views poise whole ;;
    fork)
        c 4_contour_fork neutral --views whole whole_palm portrait pivots flex route side
        c 4_contour_fork graceful --views whole poise
        ;;
    glove)
        g 5_contour_glove neutral --views whole whole_palm silhouette arc sweep tip nails
        for digit in thumb index middle ring little; do
            g 5_contour_glove neutral --views nail --digit $digit
        done
        g 5_contour_glove graceful --views whole poise silhouette arc sweep tip
        g 5_contour_glove rest --views whole silhouette arc sweep nails
        for pose in neutral graceful rest; do
            g 5_contour_glove $pose --views silhouette --camera -50 6 0
            g 7_pairs $pose --views pair
        done
        # The webs between the fingers, at twice the size
        g 5_contour_glove/web_detail neutral --views whole --scale 200 --region 0.42 0.40 0.92 0.60
        for pose in graceful rest; do
            g 5_contour_glove/web_detail $pose --views whole --scale 200 --region 0.45 0.45 0.97 0.68
        done
        ;;
    pairs) # Slim beside Contour. The bare hand beside its cover belongs to the cover's group
        s 7_pairs --export "$SLIM/mechanism" --contour "$FORK/contour_fork_revision_neutral.glb" \
            --bom "$BOM" --views pair
        s 7_pairs --export "$HERO/mechanism" --contour "$FORK/contour_fork_revision_graceful.glb" \
            --bom "$BOM" --pose graceful --views pair
        ;;
    seam) cover 6_seam balanced ;;
    pearl) cover 6_pearl organic ;;
    *) echo "unknown group $group" >&2 && exit 2 ;;
    esac
done
