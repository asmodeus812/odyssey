#!/bin/sh
# layout.sh OUT_DIR: the key layout, 37 key frames of the left half -> OUT_DIR/keyframes.json
# (= case/generator/data/keyframes.json)
#   well.py    the key well, every column from its [well] settings, the columns side by side at their gaps; stops if
#              two keys are too close (their keycaps: keycaps.py, well_keycap_profile)
#   thumbs.py  thumb cluster: T3 / T2 / N side by side, U2 / U3 behind T2 / N
# PY: python with numpy, scipy, manifold3d (default python3).
# odyssey.toml [layout] and [well] set the environment variables for well.py and thumbs.py.
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(mkdir -p "$1" && cd "$1" && pwd)
PY=${PY:-python3}
export PYTHONDONTWRITEBYTECODE=1

step() {
    script=$1
    shift
    timeout 3600 $PY -B "$HERE/$script" "$@"
}

step well.py "$OUT/well.json"
step thumbs.py "$OUT/well.json" "$OUT/keyframes.json"
echo "wrote $OUT/keyframes.json"
