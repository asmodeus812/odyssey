#!/bin/sh
# route.sh well|thumbs|controller L|R: draw the copper tracks of a board that build.sh has made, then run KiCad's
# checks. If the router leaves tracks that touch, repair.py reroutes those.
# RESUME=1 goes on from the last tracks. ITERS: the router's most passes. PF_DEADLINE: its time, in seconds.
# PF_GROUP: the nets it routes at the same time (route_pf.py): 8 on the key-well boards, and one at a time
# on the thumb boards, whose 19 nets don't settle in groups (and take a minute anyway), and on the controller
# boards (10 s). PF_RES: its grid step, mm. PF_VIA: the price of a via; a higher one gives fewer of them.
# The key-well boards stop by passes, so that a slow machine makes the same board; their times only end a hang.
# PY: a python with numpy, shapely, scipy and trimesh
set -eu

PCB=$(cd "$(dirname "$0")" && pwd)
PY=${PY:-python3}
name=$1
side=$2
if [ "$name" = well ]; then
    iters=120 deadline=8000 route_timeout=9000 repair_timeout=1700 group=8 res=0.05 margin=0.02 via=12
elif [ "$name" = controller ]; then
    iters=200 deadline=600 route_timeout=800 repair_timeout=600 group=1 res=0.1 margin=0.03 via=30
else
    iters=200 deadline=1500 route_timeout=1800 repair_timeout=1200 group=1 res=0.05 margin=0.02 via=12
fi

dir=$PCB/$name
router=$PCB/lib/router # one router for all boards
board=$dir/${name}_$side.kicad_pcb
if [ "$name" = controller ]; then # each half in a folder of its own
    board=$dir/$([ "$side" = L ] && echo left || echo right)/${name}_$side.kicad_pcb
fi
board_json=$dir/scratch/board_$side.json
routes_json=$dir/scratch/routes_$side.json
raw_routes_json=$dir/scratch/routes_${side}_raw.json
route_log=$dir/logs/route_$side.log
repair_log=$dir/logs/repair_$side.log
report=$dir/drc_$side.rpt

mkdir -p "$dir/scratch" "$dir/logs"
library=$router/libastar.so
if [ ! -f "$library" ] || [ "$router/astar.c" -nt "$library" ]; then
    gcc -O2 -shared -fPIC -o "$library.$$" "$router/astar.c" # two sides may build it at once
    mv -f "$library.$$" "$library"
fi
"$PCB/kicad.sh" python3 -I "$router/kicad_io.py" export "$board" "$board_json"

rm -f "$routes_json" # never import the routes of an earlier board
# the router and its repair need no KiCad, so no lock
export PF_RES=${PF_RES:-$res} PF_MARGIN=${PF_MARGIN:-$margin} PF_VIA=${PF_VIA:-$via} PF_DEADLINE=${PF_DEADLINE:-$deadline}
export PF_GROUP=${PF_GROUP:-$group}
if timeout $route_timeout "$PCB/capped.sh" $PY -u "$router/route_pf.py" "$board_json" "$routes_json" \
    --iters "${ITERS:-$iters}" ${RESUME:+--resume} > "$route_log" 2>&1; then
    echo "$side: routed"
else
    echo "$side: router incomplete"
fi
tail -1 "$route_log"
if [ ! -f "$routes_json" ]; then
    echo "$side: the router failed, log $route_log" >&2
    exit 1
fi
if tail -1 "$route_log" | grep -q INCOMPLETE; then
    cp "$routes_json" "$raw_routes_json"
    timeout $repair_timeout "$PCB/capped.sh" $PY -u "$router/repair.py" \
        "$board_json" "$raw_routes_json" "$routes_json" > "$repair_log" 2>&1 || true
    tail -1 "$repair_log"
fi

"$PCB/kicad.sh" python3 -I "$router/kicad_io.py" import "$board" "$routes_json"
"$PCB/kicad.sh" kicad-cli pcb drc --severity-all -o "$report" "$board"
grep -E '^\*\* Found' "$report" | sed "s/^/$side: /"
