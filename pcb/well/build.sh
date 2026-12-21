#!/bin/sh
# build.sh [L] [R]: make the key-well boards.
#   geom.py          works out the board's shape and where the parts go
#   gen_well.py      makes the KiCad board from that
#   ../lib/check.py  checks that the pads are inside the board
#   ../route.sh      draws the copper tracks and runs KiCad's checks, both sides at once. NOROUTE=1 skips it.
# NOGEOM=1 keeps the last shape.
# Needs the KiCad 10 flatpak. PY: a python with numpy, shapely, scipy and trimesh
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
PCB=$(dirname "$HERE")
PY=${PY:-python3}
SIDES=${*:-L R}

if [ -z "${NOGEOM:-}" ]; then
    timeout 600 $PY "$HERE/geom.py" $SIDES
fi
"$PCB/kicad.sh" python3 -I "$HERE/gen_well.py" $SIDES
for side in $SIDES; do
    "$PCB/kicad.sh" python3 -I "$PCB/lib/check.py" "$HERE/well_$side.kicad_pcb"
done
if [ -z "${NOROUTE:-}" ]; then
    # the sides have files of their own, and each router uses one core: they route at the same time
    pids=
    for side in $SIDES; do
        "$PCB/route.sh" well "$side" &
        pids="$pids $!"
    done
    failed=0
    for pid in $pids; do
        wait "$pid" || failed=1
    done
    [ "$failed" = 0 ]
fi
