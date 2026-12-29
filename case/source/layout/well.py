"""well.py OUT.json: place the keys of the key well from the [well] settings of odyssey.toml.

Every column is built on its own, from its home key (the A row):
- The home key turns by splay about the desk's z (above 0: the column's back end toward the pinky), then by roll about
  its own y, front to back (above 0: the column's thumb side higher), then by tilt about its own x, across (above 0:
  its top faces toward you). Then two points of its keytop place it (keytop): its middle is offset back from ORIGIN,
  and the middle of its side toward the E column height up from it, in the case's axes before the tent. Both lie on
  the key's x axis through the keytop, as high as the rims of its sides: tilt turns about that axis and splay leaves
  its slope, so tilt and splay turn the key about the middle of its keytop, roll about that side (the E column's:
  about the middle), and none of them changes offset or height.
- The other keys stand square on one circle about the home key's x axis, its centre on the home key's normal: each key
  turned curve degrees from its neighbour, the seats of neighbours one chord apart. The inner column is flat: its keys
  lie on the straight line along its home key's y, all turned alike.
- The chord is the one that makes the least gap between the caps of two neighbouring keys of the column its row_gap.
Then the columns are placed side by side: the E column where it stands, each other column moved only across the desk
(along x) until its least cap gap to its neighbour on the E column's side is its column_gap.
Last, the whole well turns by tent about the desk's y, front to back, through ORIGIN (above 0: the thumb side higher).
So roll is how a column leans against the others, and offset and height are measured in the well before it tents.

A seat is the top of the plate on the switch's axis. Gaps are between the real caps of well_keycap_profile, along the
whole press (envelopes.well_cap). So a setting moves its own column, and through the gaps the columns beyond it, only
across the desk. The thumb keys are laid out from a place of their own (thumbs.py BASE), and the palm rest from them:
no [well] setting moves them, unless a column comes so close to the thumb keys that they must move away (thumbs.py 3).

Stops, naming the keys, if the caps of two keys would be closer than the profile's least gap or the parts below their
plates closer than envelopes.MIN_SOCKET_GAP, or if the parts under a key would come lower than the bottom cover leaves
them room for (holders.LOWEST_PART). odyssey.py checks the key-well board on the keys placed here.

Environment (odyssey.py layout_env): for each setting a comma list, by column from the outer column to the inner one:
  WELL_TENT         degrees, one value for the whole well
  WELL_CURVE        degrees, all 7 columns (the inner column's is not used: it is flat)
  WELL_TILT, WELL_ROLL, WELL_SPLAY   degrees, all 7 columns
  WELL_OFFSET, WELL_HEIGHT           mm, all 7 columns
  WELL_ROW_GAP      mm, all 7 columns
  WELL_COLUMN_GAP   mm, all 7 columns (the E column's is not used: it stays where it is)
  WELL_KEYCAP_PROFILE, OUTER_SIZE (envelopes.py); OUTER, INNER (geom.LEFT_OUT): a column left out is placed all the
  same, but is not checked
"""

import itertools
import json
import math
import os
import sys

import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'pcb', 'well'))
sys.path.insert(0, os.path.join(HERE, '..', 'holders'))
import envelopes  # noqa: E402  the real caps and the gaps between them
import geom  # noqa: E402  the key-well board: the columns left out, its bridges, how keys are named
import holders  # noqa: E402  the parts under a key, and how low they may be
from frames import shift, turn_x, turn_y  # noqa: E402

COLUMNS = geom.COLUMNS  # outer, Q, W, E, R, T, inner
ROWS = tuple(len(names) for names in geom.KEY_NAMES)  # keys of each column, from the number row down
HOME = 2  # the A row
BOTTOM = len(geom.ROW_NAMES) - 1  # the bottom row
MIDDLE = 3  # the E column: it stands where its offset and height put it
INNER = 6  # the flat column
# mm, in the layout's axes (z = FLOOR_Z of case/source/holders/holders.py is the case's floor): where the middle of
# the E column's home keytop is at offset 0 and height 0, and what the well tents about. With the default [well], it
# puts the R column beside the thumb keys (thumbs.py BASE), and the parts under every key no lower than
# holders.LOWEST_PART
ORIGIN = (-3.053, 31.227, 24.293)
# mm: neighbouring seats of a column, and the middles of neighbouring columns' home keytops, are looked for this far
# apart
SPACING = (12.0, 30.0)
NEAR = 40.0  # mm: keys whose seats are further apart than this can't touch (a cap is less than 20 mm across)
SOLVED_TO = 1e-4  # mm: how closely a chord or a column's place is found, far finer than a print shows


def settings(variable, columns):
    """A [well] setting from the environment: {column: value}."""
    values = [float(value) for value in os.environ[variable].split(',')]
    if len(values) != len(columns):
        sys.exit('well.py: %s has %d values, not %d' % (variable, len(values), len(columns)))
    return dict(zip(columns, values))


TENT = float(os.environ['WELL_TENT'])
CURVE = settings('WELL_CURVE', COLUMNS) | {INNER: 0.0}
TILT, ROLL, SPLAY = (settings(variable, COLUMNS) for variable in ('WELL_TILT', 'WELL_ROLL', 'WELL_SPLAY'))
OFFSET, HEIGHT = (settings(variable, COLUMNS) for variable in ('WELL_OFFSET', 'WELL_HEIGHT'))
ROW_GAP = settings('WELL_ROW_GAP', COLUMNS)
COLUMN_GAP = settings('WELL_COLUMN_GAP', COLUMNS)


def keytop(column):
    """Two points of the column's home key, in its axes: the middle of its keytop (on the switch's axis, as high as the
    rims of the real cap's sides, not pressed) and the middle of the keytop's side toward the E column, as high (the E
    column's: the middle). Both lie on the key's x axis through the keytop.
    """
    height, half = envelopes.well_keytop(geom.key_id(column, HOME))
    return np.array([0.0, 0.0, height]), np.array([np.sign(MIDDLE - column) * half, 0.0, height])


def home_frame(column):
    """The column's home key, its keytop's middle at x = 0: turned by splay, roll and tilt (the module's docstring),
    then moved until its keytop's middle is OFFSET back and its side toward the E column HEIGHT up, from where the E
    column's keytop is at offset 0 and height 0.
    """
    turn = (SPLAY[column], -ROLL[column], TILT[column])  # roll turns about y, the thumb side (+x) up
    rotation = Rotation.from_euler('ZYX', turn, degrees=True).as_matrix()
    middle, side = (rotation @ point for point in keytop(column))
    frame = shift(-middle[0], OFFSET[column] - middle[1], HEIGHT[column] - side[2])
    frame[:3, :3] = rotation
    return frame


def keytop_x(column, frames):
    """How far across the desk the middle of a column's home keytop is."""
    return (frames[HOME][:3, :3] @ keytop(column)[0] + frames[HOME][:3, 3])[0]


def column_frames(column, chord):
    """The frames of a column's keys, from the number row down, with neighbouring seats one chord apart."""
    home, curve = home_frame(column), CURVE[column]
    frames = []
    for row in range(ROWS[column]):
        behind = HOME - row  # keys behind the home row: the number row is 2, the bottom row -2
        if curve:
            radius = chord / (2 * math.sin(math.radians(curve) / 2))
            frames.append(home @ shift(0, 0, radius) @ turn_x(behind * curve) @ shift(0, 0, -radius))
        else:
            frames.append(home @ shift(0, behind * chord, 0))
    return frames


def row_gaps(column, frames):
    """The cap gaps of each two neighbouring keys of a column, from the number row down."""
    return [
        envelopes.well_caps_gap(geom.key_id(column, row), frames[row], geom.key_id(column, row + 1), frames[row + 1])
        for row in range(len(frames) - 1)
    ]


def columns_gap(column_a, frames_a, column_b, frames_b):
    """The least gap between any cap of one column and any cap of another."""
    return min(
        envelopes.well_caps_gap(geom.key_id(column_a, i), frame_a, geom.key_id(column_b, j), frame_b)
        for i, frame_a in enumerate(frames_a)
        for j, frame_b in enumerate(frames_b)
    )


def built_column(column):
    """A column's frames at x = 0, its chord the one that makes its least row gap ROW_GAP (a longer chord makes every
    gap larger, so there is one).
    """
    chord = brentq(lambda chord: min(row_gaps(column, column_frames(column, chord))) - ROW_GAP[column], *SPACING,
                   xtol=SOLVED_TO)
    return column_frames(column, chord)


def moved(frames, offset):
    """Frames moved without turning."""
    return [shift(*offset) @ frame for frame in frames]


def column_x(column, frames, before, frames_before):
    """Where a column built at x = 0 (frames) stands across the desk: its caps COLUMN_GAP from those of its neighbour
    toward the E column (before, placed), the middle of its home keytop SPACING from that neighbour's. Stops, naming
    both columns, if no place there gives that gap.
    """
    side = np.sign(column - before)
    near, far = (keytop_x(before, frames_before) + side * spacing for spacing in SPACING)

    def short(x):
        return columns_gap(column, moved(frames, (x, 0, 0)), before, frames_before) - COLUMN_GAP[column]

    names = geom.COLUMN_NAMES[column], COLUMN_GAP[column], geom.COLUMN_NAMES[before]
    if short(near) > 0:
        problem = 'the keycaps of the %s stay more than its column_gap of %g mm from those of the %s even with their' \
                  ' home keys %g mm apart: set the well.height and well.roll of the two nearer to each other' % (
                      *names, SPACING[0])
    elif short(far) < 0:
        problem = 'the keycaps of the %s come closer than its column_gap of %g mm to those of the %s even with their' \
                  ' home keys %g mm apart: set the well.splay of the two nearer to each other' % (*names, SPACING[1])
    else:
        problem = None
    if problem:
        sys.exit('layout: ' + problem)
    return brentq(short, near, far, xtol=SOLVED_TO)


def placed_columns():
    """Every column's frames in the layout's axes, the columns side by side at their column gaps: outward from the E
    column, then all tented about the E column's place at offset 0 and height 0 and moved there, to ORIGIN.
    """
    columns = {column: built_column(column) for column in COLUMNS}
    for outward in (range(MIDDLE + 1, len(COLUMNS)), range(MIDDLE - 1, -1, -1)):
        for column in outward:
            before = column - 1 if column > MIDDLE else column + 1
            x = column_x(column, columns[column], before, columns[before])
            columns[column] = moved(columns[column], (x, 0, 0))
    tent = shift(*ORIGIN) @ turn_y(-TENT)  # turn_y turns +x down
    return {
        geom.key_id(column, row): tent @ frame
        for column, frames in columns.items()
        for row, frame in enumerate(frames)
    }


def rooms(a, frame_a, b, frame_b):
    """How much further apart two well keys are than they must be: their caps than the profile's least gap, the parts
    below their plates than envelopes.MIN_SOCKET_GAP. Below 0, too close.
    """
    caps = envelopes.well_caps_gap(a, frame_a, b, frame_b) - envelopes.WELL_LEAST_GAP
    parts = envelopes.sockets_gap(envelopes.well_key(a, frame_a), envelopes.well_key(b, frame_b))
    return caps, parts - envelopes.MIN_SOCKET_GAP


def room(a, frame_a, b, frame_b):
    """The smaller of the two rooms: below 0, two well keys are too close."""
    return min(rooms(a, frame_a, b, frame_b))


def least_row_gap(a, b):
    """The least row_gap of the column of two neighbouring keys at which they are far enough apart (room)."""
    column, rows = int(a[1]), sorted((int(a[3]), int(b[3])))

    def pair_room(chord):
        frames = column_frames(column, chord)
        return room(geom.key_id(column, rows[0]), frames[rows[0]], geom.key_id(column, rows[1]), frames[rows[1]])

    chord = brentq(pair_room, *SPACING, xtol=SOLVED_TO)
    return min(row_gaps(column, column_frames(column, chord)))


def least_column_gap(a, b, frames):
    """The least column_gap of the column of the two keys that the gap places (the one further from the E column), at
    which they are far enough apart (room). frames: all the well's.
    """
    outer, inner = sorted((a, b), key=lambda key: abs(int(key[1]) - MIDDLE), reverse=True)
    column, before = int(outer[1]), int(inner[1])
    side = np.sign(column - before)
    keys = [geom.key_id(column, row) for row in range(ROWS[column])]

    def pair_room(x):
        return room(outer, shift(side * x, 0, 0) @ frames[outer], inner, frames[inner])

    x = brentq(pair_room, 0.0, SPACING[1], xtol=SOLVED_TO)
    placed = [shift(side * x, 0, 0) @ frames[key] for key in keys]
    return columns_gap(column, placed, before, [frames[geom.key_id(before, row)] for row in range(ROWS[before])])


def remedy(a, b, frames):
    """What to set so that two keys that are too close move apart, in plain words."""
    columns = sorted({int(a[1]), int(b[1])})
    rows_apart, names = abs(int(a[3]) - int(b[3])), [geom.COLUMN_NAMES[column] for column in columns]
    if len(columns) == 1 and rows_apart == 1:
        found = 'well.row_gap of the %s to at least %.2f, or a smaller well.curve' % (names[0], least_row_gap(a, b))
    elif columns[1] - columns[0] == 1:
        moving = max(columns, key=lambda column: abs(column - MIDDLE))
        found = 'well.column_gap of the %s to at least %.2f, or its roll and height nearer to those of the %s' % (
            geom.COLUMN_NAMES[moving], least_column_gap(a, b, frames), names[columns.index(moving) - 1])
    else:
        found = 'the [well] settings of the %s and the %s further apart' % tuple(names)
    return found


def apart(gap):
    """A gap in words: envelopes.gap is below 0 where two solids overlap."""
    return '%.2f mm apart' % gap if gap >= 0 else 'in each other'


def too_close(a, b, frames):
    """Why two keys are too close, and what to set, in plain words."""
    caps, parts = rooms(a, frames[a], b, frames[b])
    names = geom.key_name(a), geom.key_name(b)
    if caps <= parts:
        found = 'the keycaps of %s and %s would be %s, but the %s caps need %g mm' % (
            *names, apart(caps + envelopes.WELL_LEAST_GAP), envelopes.WELL_PROFILE, envelopes.WELL_LEAST_GAP)
    else:
        found = 'the switch holders under %s and %s would be %s, but need %g mm' % (
            *names, apart(parts + envelopes.MIN_SOCKET_GAP), envelopes.MIN_SOCKET_GAP)
    return '%s: set %s' % (found, remedy(a, b, frames))


def check_touching(frames):
    """Stop if two keys of the columns that are built would be too close (room), and say what parts them."""
    built = sorted(key for key in frames if int(key[1]) not in geom.LEFT_OUT)
    pairs = itertools.combinations(built, 2)
    near = [(a, b) for a, b in pairs if np.linalg.norm(frames[a][:3, 3] - frames[b][:3, 3]) <= NEAR]
    problems = [too_close(a, b, frames) for a, b in near if room(a, frames[a], b, frames[b]) < 0]
    if problems:
        sys.exit('layout: ' + '\n'.join(problems))


def check_cover(frames):
    """Stop if the parts under a key of the columns that are built would come lower than holders.LOWEST_PART: closer to
    the bottom cover than holders.PART_ROOM. Names the lowest key of each such column, and about how much higher its
    well.height must be (a height is measured before the tent). A key-well key is 1u: its holder sits as the key.
    """
    problems = []
    for column in sorted(set(COLUMNS) - set(geom.LEFT_OUT)):
        low, key = min((holders.lowest_part_z([frames[geom.key_id(column, row)]]), geom.key_id(column, row))
                       for row in range(ROWS[column]))
        if low < holders.LOWEST_PART:
            missing = (holders.LOWEST_PART - low) / math.cos(math.radians(TENT))
            problems.append(
                'the parts under %s would come closer to the bottom cover than %g mm: raise the well.height of the %s'
                ' by about %.1f' % (geom.key_name(key), holders.PART_ROOM, geom.COLUMN_NAMES[column],
                                   math.ceil(missing * 10 - 1e-6) / 10)
            )
    if problems:
        sys.exit('layout: ' + '\n'.join(problems))


def bridges(frames):
    """The keys that the board's bridges between columns join: the usual ones, unless the board bends too tightly or
    has no room there (geom.better_pair)."""
    plates = {key: frame for key, frame in frames.items() if int(key[1]) not in geom.LEFT_OUT}
    pairs = list(geom.BRIDGES)
    for i, usual in enumerate(pairs):
        if set(usual) <= set(plates):
            pairs[i] = geom.better_pair(plates, pairs, usual)
    return pairs


def board_order(key):
    """The order of the keys in the layout's file, as the boards and the case number them: the top four rows of the
    outer to the T column, the bottom row, then the inner column.
    """
    column, row = int(key[1]), int(key[3])
    return column == INNER, row == BOTTOM, column, row


def main():
    target = sys.argv[1]
    frames = placed_columns()
    check_touching(frames)
    check_cover(frames)
    keys = []
    for key in sorted(frames, key=board_order):
        entry = {'id': key, 'group': 'well', 'row': int(key[3]), 'size': '1u', 'matrix': frames[key].tolist()}
        if envelopes.key_width(key) != 1:
            entry['width'] = '%gu' % envelopes.key_width(key)
        keys.append(entry)
    layout = {
        'units': 'mm',
        'frame_convention': 'left half, z up from the desk, x toward the thumbs, y back. Each matrix is a key\'s 4x4'
        ' frame, row-major: its columns are the key\'s x (across), y (to the back), z (the switch\'s axis) and its'
        ' seat, the top of the plate at the middle of the switch\'s hole',
        'keys': keys,
    }
    pairs = bridges(frames)
    if pairs != list(geom.BRIDGES):
        layout['bridges'] = pairs
    for pair, usual in zip(pairs, geom.BRIDGES):
        if pair != usual:
            names = geom.strip_name(*pair), geom.strip_name(*usual)
            print('bridges: the key-well board is joined %s, not %s' % names)
    with open(target, 'w') as f:
        json.dump(layout, f, indent=1)


if __name__ == '__main__':
    main()
