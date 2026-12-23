#!/bin/sh
# layout.sh OUT_DIR: the key layout, 37 key frames of the left half -> OUT_DIR/keyframes.json
# (= case/generator/data/keyframes.json)
#   base_keyframes.json  measured base layout: 4x6 well + 5th row + inner column c6 + thumbs (see the
#                        README)
#   shape.py   column shape: pinky slide, c2r4 / c3r4 one arc step below their column's r3 key (row5.py),
#              the tilts of the rows (curve_ps, curve_we, curve_rt), roll of c4 / c5 into the well, the rows of
#              each column moved to well_row_gap, then the columns to well_column_gap; then c6, its keys to c5's as
#              those are to c4's, and moved to the same gaps; the pinky number row moved back
#   row5.py    stops if well keys are too close (their keycaps: keycaps.py, well_keycap_profile)
#   thumbs.py  thumb cluster: T3 / T2 / N side by side, U2 / U3 behind T2 / N
# PY: python with numpy, scipy, manifold3d (default python3).
# odyssey.toml [layout] sets the environment variables for shape.py and thumbs.py.
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(mkdir -p "$1" && cd "$1" && pwd)
PY=${PY:-python3}
export PYTHONDONTWRITEBYTECODE=1

step() {
    script=$1
    shift
    timeout 1500 $PY -B "$HERE/$script" "$@"
}

step shape.py "$OUT/shaped.json"
step row5.py "$OUT/shaped.json" "$OUT/with_row5.json"
step thumbs.py "$OUT/with_row5.json" "$OUT/keyframes.json"
echo "wrote $OUT/keyframes.json"
