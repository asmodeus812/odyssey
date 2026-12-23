#!/bin/sh
# build.sh [left] [right]: make the controller boards.
#   gen_controller.py  makes the KiCad board
#   ../route.sh        draws the copper tracks (NOROUTE=1 stops before this)
# Then it fills the free area with ground copper, runs KiCad's checks and puts pictures in bin/pcb/renders/
# (or RENDERS). Needs the KiCad 10 flatpak.
# PY: a python with numpy, shapely, scipy and trimesh
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$(dirname "$HERE")")
SIDES=${*:-left right}
KICAD=$HERE/../kicad.sh
RENDERS=${RENDERS:-$REPO/bin/pcb/renders}

mkdir -p "$RENDERS"
"$KICAD" python3 -I "$HERE/gen_controller.py" $SIDES
[ -z "${NOROUTE:-}" ] || exit 0

for side in $SIDES; do
    half=$(echo "$side" | cut -c1 | tr a-z A-Z)
    dir=$HERE/$side
    board=$dir/controller_$half.kicad_pcb
    # an incomplete board shows up in the DRC; export_gerbers.sh refuses it
    "$HERE/../route.sh" controller "$half"
    "$KICAD" python3 -I "$HERE/gen_controller.py" pour "$board"
    "$KICAD" kicad-cli pcb drc --severity-all --refill-zones -o "$dir/drc.rpt" "$board"
    grep -E '^\*\* Found' "$dir/drc.rpt" | sed "s/^/$side: /"
    for face in back front; do
        "$HERE/render.sh" "$board" "$RENDERS/controller_${half}_$face.png" $face
    done
done
