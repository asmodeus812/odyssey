"""row5.py IN OUT: stops if two keys of the well are too close. in_line, which shape.py calls, moves the bottom keys of
columns c2 and c3 in line with the rest of their column.

A column is an arc: turning each key by the same angle gives the next one. Here that turn is taken
from two models, with 4 and 5 rows, and applied to the column's r3 key.
"""

import itertools
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'pcb', 'well'))
from geom import LEFT_OUT  # noqa: E402  the columns left out: outer_column, inner_column
from envelopes import (  # noqa: E402
    WELL_COLUMN_GAP,
    WELL_COLUMN_GAP_SET,
    WELL_LEAST_GAP,
    WELL_PROFILE,
    WELL_ROW_GAP,
    WELL_ROW_GAP_SET,
    far_enough,
    well_cap_gap,
    well_key,
)

BASE_NUDGE = [0, 0, 0.5, 2.2, 0]  # mm in x, by column: the 5-row model moved its bottom keys by this much, which is undone
CURVES = {0: 'curve_ps', 1: 'curve_ps', 2: 'curve_we', 3: 'curve_we', 4: 'curve_rt', 5: 'curve_rt', 6: 'curve_rt'}
ROW_NAMES = ('number row', 'Q row', 'home row', 'Z row', 'bottom row')
OPTIONS = {  # by column: the other options of odyssey.toml [layout] that move its keys
    0: ('pinky_stagger', 'pinky_number_row_back'),
    1: ('pinky_stagger', 'pinky_number_row_back'),
    2: (),
    3: (),
    4: ('roll_c4',),
    5: ('roll_c5', 'roll_c4'),
    6: ('roll_c5', 'c6_counter_roll'),
}


def options(key):
    """The options of odyssey.toml [layout] that move a key: the row of its column's curve setting first."""
    column, row = int(key[1]), int(key[3])
    curve = () if row == 2 else ('the %s of %s' % (ROW_NAMES[row], CURVES[column]),)
    return curve + OPTIONS[column]


def arc_step(column, stock_frames, base_frames):
    nudge = np.eye(4)
    nudge[:3, 3] = base_frames[column][:3, 0] * BASE_NUDGE[column]
    return np.linalg.inv(nudge) @ base_frames[column] @ np.linalg.inv(stock_frames[column])


def in_line(frames):
    """Put c2r4 and c3r4 one arc step below their column's r3 key."""
    steps = np.load(os.path.join(HERE, 'arc_steps.npz'))
    for column in (2, 3):
        frames['c%dr4' % column] = arc_step(column, steps['OLD'], steps['NEW']) @ frames['c%dr3' % column]


def check_conflicts(frames):
    """Stop if two keys of the well are too close, of the columns that are built (geom.LEFT_OUT: outer_column,
    inner_column). thumbs.py keeps its own keys clear."""
    solids = {key: well_key(key, frames[key]) for key in frames if key[0] == 'c' and int(key[1]) not in LEFT_OUT}
    pairs = []
    for a, b in itertools.combinations(sorted(solids), 2):
        near = np.linalg.norm(frames[a][:3, 3] - frames[b][:3, 3]) <= 40
        if near and not far_enough(solids[a], solids[b], well_cap_gap(a, b)):
            pairs.append((a, b))
    if pairs:
        moved_by = [option for pair in pairs for key in pair for option in options(key)]
        # at the measured spacing (a gap of 0) the profile's caps may not fit it: the gap moves them apart
        apart = {abs(int(a[1]) - int(b[1])) for a, b in pairs}  # columns between the keys of a pair
        settings = (('well_row_gap', 0, WELL_ROW_GAP_SET), ('well_column_gap', 1, WELL_COLUMN_GAP_SET))
        gaps = [name for name, columns, value in settings if columns in apart and not value]
        sys.exit(
            'layout: %s would touch (%s keycaps, at least %g mm apart, %g in a column, %g between columns): bring %s'
            ' closer to the default%s'
            % (
                ', '.join('%s and %s' % pair for pair in pairs),
                WELL_PROFILE,
                WELL_LEAST_GAP,
                WELL_ROW_GAP,
                WELL_COLUMN_GAP,
                ' or '.join(dict.fromkeys(moved_by)),
                ''.join(', or set %s above 0: the keys then move apart to it' % name for name in gaps),
            )
        )


def main():
    source, target = sys.argv[1], sys.argv[2]
    with open(source) as f:
        layout = json.load(f)
    keys = {key['id']: key for key in layout['keys']}
    check_conflicts({name: np.array(key['matrix']) for name, key in keys.items()})
    with open(target, 'w') as f:
        json.dump(layout, f, indent=1)


if __name__ == '__main__':
    main()
