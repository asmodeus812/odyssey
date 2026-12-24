"""shape.py OUT.json: shape the columns of the measured base layout (base_keyframes.json).

In order: the pinky columns c0 and c1 slide along their arc to their place beside c2 (slide_pinky); c2r4 and c3r4 move
in line with their column (row5.py); each row of each column turns to the tilt that its finger gives it (hand.py); c4
and c5 roll into the well; keys with caps wider than 1u move out by half of the difference (widen); the pinky columns
move toward the user, without turning (stagger_pinky), and up or down until the board's bridge to c2 lies level
(level_pinky); a column nearer than the profile's least gap to the next one in moves apart to it, as the column gap
moves it; with a well row gap, the rows of each column move together, and with a well column gap, then the columns
sideways. All that as if the inner column c6 were not there: it is placed last, its keys to c5's as those are to c4's
(follow_c5). Then its rows and column move the same way, only c6's keys moving. Then the pinky number-row keys c0r0 and
c1r0 may move straight back. Stops if they would go past c2r0.

Environment: odyssey.toml [hand] sets HAND_INDEX, HAND_MIDDLE, HAND_RING, HAND_PINKY and TIGHTNESS (hand.py);
[layout] sets, in degrees:
  ROLL_C4, ROLL_C5               roll
  C6_COUNTER                     how far c6 rolls back from where it stands to c5 as c5 to c4 (0)
and in mm:
  PINKY_STAGGER                  how far the pinky columns then move toward the user, without turning (stagger_pinky)
  PINKY_NUMBER_ROW_BACK          how far c0r0 and c1r0 move straight back (level, along their column), at most
                                 until one is level with c2r0
  WELL_ROW_GAP                   0: the keys stay as measured; else the least gap between two keycaps of the same
                                 column (WELL_KEYCAP_PROFILE, see keycaps.py), that its rows move to
  WELL_COLUMN_GAP                0: the columns stay as measured; else the least gap between two keycaps of
                                 neighbouring columns, that the columns move to (c3 stays)
  OUTER_SIZE                     how wide the outer column's keycaps are, in units (envelopes.key_width): the keys get
                                 it as their width, and stand further out by half of what it adds (widen)
  OUTER, INNER                   0: the outer column c0 / 1: the inner column c6 is built (geom.LEFT_OUT). A column
                                 left out is placed all the same, but takes no part in the gaps
"""

import functools
import json
import math
import os
import re
import sys

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'pcb', 'well'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'generator'))
import case_steps  # noqa: E402  the case's steps between columns, as stage 03 makes them
import envelopes  # noqa: E402
import geom  # noqa: E402  the key-well board: its islands, how tightly a neck may bend, the slots between islands
import hand  # noqa: E402  the curves of the columns
import keycaps  # noqa: E402
import row5  # noqa: E402


def setting(name, default):
    return float(os.environ.get(name) or default)


CURVE = {}  # by column: {row: degrees}, how far it tilts to the home row, from the hand (hand_curves)
FINGER_HOME = {0: 1, 1: 1, 2: 2, 3: 3, 4: 4, 5: 4}  # by column: the column of its finger's home key
CURVE_PASSES = 6
ROLL = {4: setting('ROLL_C4', 5.0), 5: setting('ROLL_C5', 10.0)}
C6_COUNTER = setting('C6_COUNTER', 0.0)
# The pinky slides until the top rim of c1r1 is this far above the bottom rim of c2r1, mm
PINKY_RIM_OFFSET = 1.5
PINKY_STAGGER = setting('PINKY_STAGGER', 5.0)  # mm c0 and c1 then move toward the user, without turning
NUMBER_ROW_BACK = setting('PINKY_NUMBER_ROW_BACK', 0.0)  # mm c0r0 and c1r0 move straight back
WELL_ROW_GAP = setting('WELL_ROW_GAP', 0.0)
WELL_COLUMN_GAP = setting('WELL_COLUMN_GAP', 0.0)
GAPS = {'well_row_gap': WELL_ROW_GAP, 'well_column_gap': WELL_COLUMN_GAP}
# mm that a gap may move a row or a column: apart, together
CLOSE_RANGE = (-4.0, 6.0)
CLOSE_PASSES, CLOSE_DONE = 4, 0.01  # the rows and columns move again until none moves more than CLOSE_DONE mm
WIDEN, WIDEN_MOST = 0.1, 1.0  # mm: two columns that hold a row short of its gap move apart by this, at most in all
# the columns that move as one piece, and the column they move toward, along its x (its r2's), in order (close_columns)
COLUMN_PIECES = (((2, 1, 0), 3), ((1, 0), 2), ((0,), 1), ((4, 5, 6), 3), ((5, 6), 4), ((6,), 5))
LEVEL_REACH, LEVEL_DONE = 3.0, 0.1  # mm: level_pinky looks for the height this far up and down; and stops below this
NEAR = 40.0  # mm between the middles of two keys, beyond which they are not compared
HALVINGS = 18  # close_up finds where the keys are held as halving the way this many times would (way_point)
# Between neighbouring columns at different heights (c3 | c4 most) the case has a step (case/generator/case_steps.py, as
# stage 03 makes it): its face keeps its gap from the low column's caps, MIN_WALL around what the case removes for the
# high column's switches and BOARD_COVER over its boards, and turns no more than MAX_TURN. The keys stop where a step
# would have less room, with the case's default settings; odyssey.py checks the case's own (check_steps), and stage 03
# refuses the same.
STEP_RULE = case_steps.rule({})

ROWS = range(5)
C6_ROWS = range(3)
CAP_Z, CAP_HALF = envelopes.CAP_REST_Z, envelopes.HALF_1U  # the lower edges of the caps are closest to each other
NEGLIGIBLE = 1e-9


# ---------------------------------------------------------------- geometry: frames are 4 x 4, by key name
def name(column, row):
    return 'c%dr%d' % (column, row)


def point_of(frame, x, y, z):
    return (frame @ [x, y, z, 1])[:3]


def rotation_about(point, direction, degrees):
    """A rotation about a line through a point."""
    unit = np.asarray(direction) / np.linalg.norm(direction)
    R = Rotation.from_rotvec(unit * math.radians(degrees)).as_matrix()
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = point - R @ point
    return M


def arc_axis(frames, column):
    """The line about which turning a column's r2 key gives its r1 key: a point and a direction."""
    upper, lower = frames[name(column, 1)], frames[name(column, 2)]
    # the move from r2 to r1, in r2's axes: a turn about some line. That line's points are the ones
    # the move leaves in place, p = R p + t; lstsq solves that for the one nearest to r2
    step = np.linalg.inv(lower) @ upper
    turn = Rotation.from_matrix(step[:3, :3]).as_rotvec()
    axis = turn / np.linalg.norm(turn)
    point = np.linalg.lstsq(np.eye(3) - step[:3, :3], step[:3, 3], rcond=None)[0]
    point -= axis * (axis @ point)
    return point_of(lower, *point), lower[:3, :3] @ axis


def row_hinge(frames, column, lower, upper):
    """The point midway between the caps of two keys in a column."""
    a = point_of(frames[name(column, lower)], 0, CAP_HALF, CAP_Z)
    b = point_of(frames[name(column, upper)], 0, -CAP_HALF, CAP_Z)
    return (a + b) / 2


def column_hinge(frames, outer, inner):
    """The point midway between the caps of two neighbours in a row."""
    a = point_of(frames[outer], CAP_HALF, 0, CAP_Z)
    b = point_of(frames[inner], -CAP_HALF, 0, CAP_Z)
    return (a + b) / 2


def pinky_rim_offset(frames):
    """How far c1r1's top rim is above c2r1's bottom rim, in the frame of c2r1."""
    rim = frames['c1r1'] @ [0, envelopes.HOLDER_HOLE, 0, 1]
    return (np.linalg.inv(frames['c2r1']) @ rim)[1] + envelopes.HOLDER_HOLE


# ---------------------------------------------------------------- shaping
# Each step changes `frames`.
def slide_pinky(frames, shift):
    """Slide c0 and c1 along c1's arc by a length."""
    point, direction = arc_axis(frames, 1)
    radius = np.linalg.norm(np.cross(frames['c1r1'][:3, 3] - point, direction))
    turn = rotation_about(point, direction, -math.degrees(shift / radius))
    for column in (0, 1):
        for row in ROWS:
            frames[name(column, row)] = turn @ frames[name(column, row)]


def stagger_pinky(frames, distance):
    """Move c0 and c1 this far toward the user, without turning them. Their height follows from the board
    (level_pinky).
    """
    for column in (0, 1):
        for row in ROWS:
            frames[name(column, row)][1, 3] -= distance


def tilt(frames, column, row):
    """How far a key of a column is turned to its r2 key, about r2's x, in degrees: + toward r0, as r0 and r1 are."""
    z = (np.linalg.inv(frames[name(column, 2)]) @ frames[name(column, row)])[:3, 2]
    return math.degrees(math.atan2(-z[1], z[2]))


def curve_rows(frames):
    """Turn the rows of each column from r2 out to the tilts of its curve (CURVE): r1, then r0; r3, then r4.
    Each turns with the rows beyond it about the line along r2's x midway between its cap and the one before
    (row_hinge), so those caps keep their gap; the well row gap moves the rows apart or together after.
    """
    for column, tilts in CURVE.items():
        across = frames[name(column, 2)][:3, 0]
        for row, before, beyond, side in ((1, 2, (1, 0), 1), (0, 1, (0,), 1), (3, 2, (3, 4), -1), (4, 3, (4,), -1)):
            if name(column, row) in frames:
                degrees = side * CURVE[column][row] - tilt(frames, column, row)
                pivot = row_hinge(frames, column, max(row, before), min(row, before))
                turn = rotation_about(pivot, across, degrees)
                for moved in (name(column, r) for r in beyond if name(column, r) in frames):
                    frames[moved] = turn @ frames[moved]


def roll_columns(frames):
    """Roll c4 and c5 into the well, each key about its own edge. One line for the whole column
    would push some keys into c3, as a column is curved.
    """
    rolled = 0.0
    for column in (4, 5):
        degrees = ROLL[column] - rolled
        rolled = ROLL[column]
        for row in ROWS:
            key = name(column, row)
            if abs(degrees) >= NEGLIGIBLE and key in frames:
                pivot = column_hinge(frames, name(column - 1, row), key)
                turn = rotation_about(pivot, frames[key][:3, 1], -degrees)
                for moved in (name(c, row) for c in range(column, 6)):
                    if moved in frames:
                        frames[moved] = turn @ frames[moved]


def follow_c5(frames):
    """Make c6 of c5: each key stands to c5's of its row as that one stands to c4's (its place and its turn, in the axes
    of the key beside it), then rolled back about its edge toward c5 by C6_COUNTER."""
    for row in C6_ROWS:
        c4, c5, key = frames[name(4, row)], frames[name(5, row)], name(6, row)
        frames[key] = c5 @ np.linalg.inv(c4) @ c5
        if abs(C6_COUNTER) > NEGLIGIBLE:
            pivot = column_hinge(frames, name(5, row), key)
            frames[key] = rotation_about(pivot, frames[key][:3, 1], C6_COUNTER) @ frames[key]


def widen(frames):
    """Stand each outer key with a cap wider than 1u (envelopes.key_width) further out along its own x, by half of what
    its cap is wider: the cap's side toward the next column stays where a 1u cap has it. So the width moves the key
    outward only. Left to the column gap (close_columns), which moves a column along the next one's slant, it would lower
    the key too.
    """
    for key, frame in frames.items():
        frame[:3, 3] -= keycaps.half_extra(envelopes.key_width(key)) * frame[:3, 0]


# ---------------------------------------------------------------- the well row and column gaps: rows and columns move
MEASURED = {}  # the frames before the well gaps move them
PAIRS = list(geom.BRIDGES)  # the keys that the board's bridges between the columns join (bridged_well)
COLUMNS = range(7)
# the columns that take no part in the gaps: those not built (geom.LEFT_OUT: outer_column, inner_column), and c6 until
# the others are placed (place_well)
LEFT_OUT = set(geom.LEFT_OUT)


def well_key(key, frame):
    """A key as the case sees it (case_keys): its id, frame, length and width."""
    return {'id': key, 'M': frame, 'u': 1.0, 'width': envelopes.key_width(key)}


boards = geom.key_boards  # a key's boards and their copper, in its axes (case_steps.layout_rooms cuts them back)


def column_keys(frames, column):
    return [name(column, row) for row in ROWS if name(column, row) in frames]


def built(key):
    """Whether a well key is built: its column is not left out (LEFT_OUT). A column that is left out is placed all the
    same, but holds no other key, and its own rows and columns do not move to the gaps."""
    return key[0] == 'c' and int(key[1]) not in LEFT_OUT


def moved_steps(frames, moving):
    """The steps that some moving keys change: of each, its left column. A step whose two columns move whole stays as
    it is."""
    columns = {int(key[1]) for key in moving}
    return [column for column in sorted({c + d for c in columns for d in (-1, 0)} & set(range(6)))
            if not set(column_keys(frames, column) + column_keys(frames, column + 1)) <= set(moving)
            and not {column, column + 1} & LEFT_OUT]


STEP_ROOMS = {}  # step_rooms by the exact frames of its two columns


def step_rooms(frames, column):
    """The rooms of the step between a column and the next (case_steps.layout_rooms), by the two keys of each section:
    {(high key, low key): {what: mm (turn: degrees)}}, none where there is no step.
    """
    keys = column_keys(frames, column) + column_keys(frames, column + 1)
    exact = (column, tuple((key, np.asarray(frames[key], float).tobytes()) for key in keys))
    if exact not in STEP_ROOMS:  # the same frames: the same step, measured once
        sides = [[well_key(key, frames[key]) for key in column_keys(frames, c)] for c in (column, column + 1)]
        step = case_steps.layout_rooms(STEP_RULE, *sides, envelopes.WELL_PROFILE, boards)
        STEP_ROOMS[exact] = {} if step is None else step[0]
    return STEP_ROOMS[exact]


def caps_room(a, b, frame_a, frame_b, cap_gap):
    """How much further apart than cap_gap the caps of two well keys are, at most CAP_REACH: below 0, too near."""
    return envelopes.well_caps_gap(a, b, frame_a, frame_b, cap_gap) - cap_gap


def touch_room(a, b, frame_a, frame_b, cap_gap):
    """envelopes.touch_room of two well keys (row5 stops if it is below 0)."""
    return envelopes.touch_room(envelopes.well_key(a, frame_a), envelopes.well_key(b, frame_b), cap_gap)


def limits(a, b, frame_a, frame_b, cap_gap=None):
    """How much nearer than allowed two well keys could be, by what holds them: below 0, too near. cap_gap: the least
    gap between their caps; None: not their caps.
    """
    solids_a, solids_b = envelopes.well_key(a, frame_a), envelopes.well_key(b, frame_b)
    found = {'parts below the plate': envelopes.sockets_gap(solids_a, solids_b) - envelopes.MIN_SOCKET_GAP}
    if cap_gap is not None:
        found['caps'] = caps_room(a, b, frame_a, frame_b, cap_gap)
    bend = geom.spacing_kappa(a, b, frame_a, frame_b, PAIRS)  # a neck or a bridge, on the left and the right board
    if bend is not None:
        found['board bend'] = geom.KAPPA_MAX - bend  # "safe" whatever board_bend is: keys never move closer for it
    return found


def room(a, b, frame_a, frame_b, aimed):
    """limits but the caps that the move aims at (aimed: caps_room holds those to the setting's gap). Caps not aimed at
    keep the profile's least gap, as the move that aims at them sets theirs.
    """
    return limits(a, b, frame_a, frame_b, None if aimed else envelopes.WELL_LEAST_GAP)


def board_room(frames):
    """geom.board_room for the well keys' frames: how much room the boards have, their joints and islands beside the
    other keys' islands and their connectors on the strip.
    """
    return geom.board_room({key: frame for key, frame in frames.items() if built(key)}, PAIRS)


def close_up(frames, moving, against, direction, gap, aims, reach=CLOSE_RANGE, aim=caps_room, aim_steps=False,
             short_by=0.0):
    """Move some keys along a direction, keeping their tilts: to where the nearest caps that the move aims at (aims(a,
    b)) are their gap apart (gap: the setting's, well_row_gap or well_column_gap; aim: how much further apart they
    are), but on the way no further than every other limit allows; within reach (how far apart, how far together they
    may move). A limit without room where the keys start (c6's necks, as its curve bends them) holds them only where it
    has less room than there (from_start): a move that gives it more is not held by it. short_by: they stop this much
    before that, if the limits allow it. Returns how far they moved,
    what holds them, whether their caps are at least the gap apart, how far apart those caps are, and the keys whose
    places to each other decide where they stop (depends): those of every limit without room just past the target, and
    just past where they stop (as what holds them is found), None if they stop at their reach.
    """

    def moved(distance):
        result = {key: frames[key].copy() for key in moving}
        for frame in result.values():
            frame[:3, 3] += distance * direction
        return result

    def limit_groups(distance, caps):
        """The limits at a distance, in groups, each a function that measures them: [(value, limit, a, b)]. With caps:
        the caps aimed at, and with aim_steps each step that the move changes (moved_steps) too. Else: the other limits
        beside the moving keys and the boards, then each step that the move changes."""
        trial = moved(distance)
        moved_frames = {**frames, **trial}

        def beside():
            found = []
            for b in moving:
                for a in against:
                    if np.linalg.norm(frames[a][:3, 3] - trial[b][:3, 3]) <= NEAR:
                        aimed = aims(a, b)
                        if caps and aimed:
                            found.append((aim(a, b, frames[a], trial[b], gap), 'caps', a, b))
                        elif not caps:
                            limits_now = room(a, b, frames[a], trial[b], aimed)
                            found += [(value, limit, a, b) for limit, value in limits_now.items()]
            if not caps:
                found += [(value, 'board', part, what) for (part, what), value in board_room(moved_frames).items()]
            return found

        def step(column):  # all of the step: its face is placed along it all at once, so a move changes every room
            return [(value, 'step ' + what, high, low)
                    for (high, low), rooms in step_rooms(moved_frames, column).items() for what, value in rooms.items()]

        steps = [functools.partial(step, column) for column in moved_steps(frames, moving)]
        groups = [beside] + (steps if aim_steps or not caps else [])
        return groups if caps or at_start is None else [functools.partial(from_start, group) for group in groups]

    def from_start(group):
        """A limit without room where the keys start (at_start) holds them only where it has less room than there."""
        return [(value - min(0.0, at_start.get((limit, a, b), 0.0)), limit, a, b) for value, limit, a, b in group()]

    def all_limits(distance, caps):
        return [limit for group in limit_groups(distance, caps) for limit in group()]

    def least(distance, caps):
        """The nearest limit at a distance: the least of all its groups (limit_groups)."""
        return min(all_limits(distance, caps), default=(np.inf, 'nothing', '', ''))

    def depends(limit, a, b):
        """The keys whose places to each other a limit depends on: a step's, all of its two columns (its face is placed
        along it all at once); the boards', all the well keys; else its two keys."""
        if limit == 'board':
            return [key for key in frames if key[0] == 'c']
        if limit.startswith('step'):
            return column_keys(frames, int(a[1])) + column_keys(frames, int(b[1]))
        return [a, b]

    def margin(distance, caps):
        """The least room at a distance, its groups (limit_groups) measured in turn up to the first with room below 0:
        whether the limits allow the distance is its sign."""
        found = np.inf
        for group in limit_groups(distance, caps):
            found = min([found] + [value for value, *_ in group()])
            if found < 0:
                break
        return found

    def furthest(start, end, caps):
        """From start toward end, how far the limits allow the keys to move: end if they allow it (margin), else one of
        the 2**HALVINGS points that halving the way comes to (way_point) that they allow, with the next point refused.
        The point next to start first: a move that is held ends there. Then regula falsi on the margins (the Illinois
        way: an end of the bracket kept twice in a row counts half its margin), in halves once halving alone would use
        up the points left: it measures at most HALVINGS + 4 points, end and the one next to start among them
        (halving: HALVINGS + 1). Where the limits allow and refuse by turns at their programs' tolerance, that need
        not be the point that halving itself would stop at, only one with the same spacing to the next."""
        low, high = 0, 2**HALVINGS  # points allowed (start, as halving takes it) and not
        room_low, room_high = None, margin(end, caps) if start != end else 0.0
        left, last, kept = HALVINGS + 3, None, 0  # points it may still measure
        if room_high >= 0:
            return end
        while high - low > 1:
            span = high - low
            if room_low is None:
                point = 1
            elif (span - 1).bit_length() >= left or not np.isfinite(room_low):
                point = (low + high) // 2
            else:
                point = min(max(low + int(span * room_low / (room_low - room_high)), low + 1), high - 1)
            room_now = margin(way_point(start, end, point), caps)
            allowed = room_now >= 0
            last, kept = allowed, kept + 1 if allowed == last else 1
            if allowed:
                low, room_low = point, room_now
                room_high /= 2 if kept >= 2 else 1
            else:
                high, room_high = point, room_now
                room_low = room_low / (2 if kept >= 2 else 1) if room_low is not None else None
            left -= 1
        return way_point(start, end, low)

    at_start = None  # all_limits measures the limits as they are, to find where the keys start:
    at_start = {(limit, a, b): value for value, limit, a, b in all_limits(0.0, False)}  # {(limit, a, b): mm}
    low, high = reach
    target = furthest(low, high, True)
    distance = furthest(0.0, target, False)
    caps = least(distance, True)[0]
    reached = abs(distance - target) < 0.002 and caps >= 0
    past_target = all_limits(target + 0.002, True)
    found = past_target if reached else all_limits(distance + np.sign(target) * 0.002, False)
    _, limit, a, b = min(found, default=(np.inf, 'nothing', '', ''))
    held = 'the gap reached' if reached else '%sheld by the %s' % ('further apart than asked, ' * (target > 0), limit)
    holding = [[found_limit for found_limit in limits if found_limit[0] < 0] for limits in (past_target, found)]
    keys = set().union(*(depends(*found_limit[1:]) for found_limit in holding[0] + holding[1]))
    keys = keys if all(holding) else None  # a move that ends at its reach is not held there
    if short_by and margin(distance - short_by, False) >= 0:
        distance, reached, caps = distance - short_by, True, caps + short_by
        held = 'further apart than asked, to give a row its gap'
    frames.update(moved(distance))
    pair = '%s, %s' % (a, b) if limit == 'board' else '%s-%s' % (a, b)
    return distance, '%s (%s)' % (held, pair), reached or target > 0, gap + caps, keys


def way_point(start, end, point):
    """The point-th of the 2**HALVINGS points that halving the way from start to end comes to, as halving computes it:
    each halving goes on from its middle toward end where point's bit is 1, else toward start."""
    if point == 2**HALVINGS:
        return end
    for bit in reversed(range(HALVINGS)):
        middle = (start + end) / 2
        start, end = (middle, end) if point >> bit & 1 else (start, middle)
    return start


def own_caps(column, a, b):
    """Whether two keys are both of a column (its digit): the caps that its row move aims at."""
    return a[1] == b[1] == column


class Moves(dict):
    """The moves of the rows and columns, {(gap, what): (how far in all, what holds them, whether they are far enough
    apart, how far apart their caps are)} (add_move); and what each move depends on, to tell which cannot move again
    (still)."""

    def __init__(self):
        super().__init__()
        self.done, self.depends = [], {}  # each move's keys and distance, in turn; of each move, its keys (close_up's)

    def still(self, gap, what):
        """Whether the keys of a move cannot move again: they have moved, held by limits (close_up's keys), and since
        then no move has moved some of the keys those depend on and not the others. What held them then holds them as
        it did."""
        keys, since = self.depends.get((gap, what), (None, 0))
        return bool(keys) and not any(distance != 0 and moving & keys and not keys <= moving
                                            for moving, distance in self.done[since:])

    def free(self, gap):
        """Let the moves to a gap be made again (still)."""
        for move in [move for move in self.depends if move[0] == gap]:
            del self.depends[move]



def add_move(moves, gap, what, moving, move):
    """Add a move (close_up's) of some keys (moving) to moves (Moves)."""
    distance, held, apart, caps, keys = move
    moves[gap, what] = (moves.get((gap, what), (0.0,))[0] + distance, held, apart, caps)
    moves.done.append((frozenset(moving), distance))
    moves.depends[gap, what] = (keys and frozenset(keys), len(moves.done))


def close_rows(frames, moves, gap, columns=COLUMNS):
    """In each of some columns (those built), the rows move toward r2 along the line between their middles, to
    well_row_gap (gap): r1 with r0, then r0, and the same for r3 with r4, then r4. The other columns stay, and their
    keys (those built) hold the moving ones too. Rows that cannot move again (Moves.still) are not moved. Rows held by
    the bridge that joins their board to the next column's move once more after that column's rows. Adds how far each
    moved, and what holds it, to moves (add_move); returns the most that any moved.
    """
    most, again = 0.0, []

    def close(column, row, toward):
        """Move a row, with those beyond it, and return how far and whether a bridge holds it."""
        rows = [r for r in ROWS if name(column, r) in frames]
        outer = rows[: rows.index(row) + 1] if row < toward else rows[rows.index(row) :]
        moving = [name(column, r) for r in outer]
        against = [key for key in frames if built(key) and key not in moving]
        step = frames[name(column, toward)][:3, 3] - frames[name(column, row)][:3, 3]
        what = '%s of c%d, to r%d,' % ('+'.join('r%d' % r for r in outer), column, toward)
        distance, bridged = 0.0, False
        if not moves.still('well_row_gap', what):
            own = functools.partial(own_caps, str(column))
            move = close_up(frames, moving, against, step / np.linalg.norm(step), gap, own)
            add_move(moves, 'well_row_gap', what, moving, move)
            joined = re.search(r'board bend \(c(\d)r\d-c(\d)r\d\)', move[1])
            distance, bridged = abs(move[0]), bool(joined) and joined[1] != joined[2]
        return distance, bridged

    for column in set(columns) - LEFT_OUT:
        for row, toward in ((1, 2), (0, 1), (3, 2), (4, 3)):
            if name(column, row) in frames:
                distance, bridged = close(column, row, toward)
                most = max(most, distance)
                again += [(column, row, toward)] * bridged
    for column, row, toward in again:
        most = max(most, close(column, row, toward)[0])
    return most


def close_columns(frames, moves, gap, reach=CLOSE_RANGE, aim=caps_room, aim_steps=False, columns=COLUMNS,
                  wider=None):
    """Some columns (those built) move sideways, each as one piece carrying the ones further out that are placed, toward
    or away from the next column in: c2 with c1 and c0 to c3, c1 with c0 to c2, c0 to c1; c4 with c5 and c6 to c3, c5
    with c6 to c4, c6 to c5; each along the x of the column it moves toward (its r2's: COLUMN_PIECES), to
    well_column_gap (gap), within reach and to aim (close_up, with aim_steps). c3 stays. A column that cannot move again
    (Moves.still) is not moved. wider: {column: how much further apart it stays} (close_well). Adds how far each moved,
    and what holds it, to moves (add_move); returns the most that any moved.
    """
    most, wider = 0.0, wider or {}
    for piece, toward in (piece for piece in COLUMN_PIECES if piece[0][0] in set(columns) - LEFT_OUT):
        across = frames[name(toward, 2)][:3, 0]
        moving = [key for key in frames if key[0] == 'c' and int(key[1]) in piece]
        against = [key for key in frames if built(key) and key not in moving]
        side = np.sign(across @ (frames[name(toward, 2)][:3, 3] - frames[name(piece[0], 2)][:3, 3]))
        pair = {str(piece[0]), str(toward)}
        what = '%s, to c%d,' % ('+'.join('c%d' % c for c in piece), toward)
        if not moves.still('well_column_gap', what):
            move = close_up(frames, moving, against, side * across, gap, lambda a, b: {a[1], b[1]} == pair, reach, aim,
                            aim_steps, wider.get(piece[0], 0.0))
            add_move(moves, 'well_column_gap', what, moving, move)
            most = max(most, abs(move[0]))
    return most


def settle(close, frames, moves, gap):
    """Close the columns again (clear_columns) until none moves more than CLOSE_DONE mm, at most CLOSE_PASSES times: a
    column may wait for the next one (at a step). Returns the most that any moved the first time.
    """
    passes, most, first = 0, np.inf, None
    while most > CLOSE_DONE and passes < CLOSE_PASSES:
        passes, most = passes + 1, close(frames, moves, gap)
        first = most if first is None else first
    return first


def columns_in_the_way(moves):
    """The columns that hold a row of the column beside them short of its gap (shortfalls): of the two columns, the one
    that moves (COLUMN_PIECES)."""
    found = set()
    for gap, _, held, _ in shortfalls(moves):
        beside = sorted({int(column) for column in re.findall(r'\bc(\d)r\d', held)})
        if gap == 'well_row_gap' and len(beside) == 2:
            found.add(beside[0] if beside[1] <= 3 else beside[1])
    return found


def close_well(frames, gaps, columns=COLUMNS):
    """The rows of some columns move first (well_row_gap), then those columns (well_column_gap), each once a round, as
    the rows decide which keys of two columns are nearest; and again, until the columns no longer move (none more than
    CLOSE_DONE mm). Rows that fell short, held by the next column's, move again before the columns do, as those may have
    moved since. If rows still fall short once the columns stand, held by the next column's, those two columns move
    WIDEN further apart, until the rows fit, at most WIDEN_MOST. Stops if they still move after CLOSE_PASSES rounds.
    gaps: the two settings. Returns the moves (add_move).
    """
    moves, rounds, moved, wider = Moves(), 0, True, {}
    while moved:
        if rounds == CLOSE_PASSES:
            sys.exit(
                'layout: well_row_gap %g and well_column_gap %g: the rows and columns still move after %d rounds (more'
                ' than %g mm); set other gaps' % (gaps['well_row_gap'], gaps['well_column_gap'], rounds, CLOSE_DONE)
            )
        rounds += 1
        if gaps['well_row_gap'] > NEGLIGIBLE:
            passes, most = 0, np.inf
            while most > CLOSE_DONE and passes < CLOSE_PASSES:
                passes, most = passes + 1, close_rows(frames, moves, gaps['well_row_gap'], columns)
                if not any(gap == 'well_row_gap' for gap, *_ in shortfalls(moves)):
                    most = 0.0
        moved = gaps['well_column_gap'] > NEGLIGIBLE
        moved = (
            moved and close_columns(frames, moves, gaps['well_column_gap'], columns=columns, wider=wider) > CLOSE_DONE
        )
        if not moved and gaps['well_column_gap'] > NEGLIGIBLE:
            for column in columns_in_the_way(moves) & set(columns):
                if wider.get(column, 0.0) < WIDEN_MOST - NEGLIGIBLE:
                    wider[column] = wider.get(column, 0.0) + WIDEN
                    moves.free('well_column_gap')
                    moved, rounds = True, 0
    return moves


def measure(frames):
    """Take frames as the keys as shaped, which the gaps start from (MEASURED)."""
    MEASURED.clear()
    MEASURED.update({key: frame.copy() for key, frame in frames.items()})


def clear_columns(frames, columns=COLUMNS):
    """A column that touches the next one in (touch_room), or whose step to it has too little room (step_rooms), moves
    apart until it does not, as well_column_gap moves it (close_columns), but only apart: a step can lack room where a
    curve or roll leans a column over the next.
    """
    apart = functools.partial(close_columns, reach=(CLOSE_RANGE[0], 0.0), aim=touch_room, aim_steps=True,
                              columns=columns)
    settle(apart, frames, Moves(), envelopes.WELL_LEAST_GAP)


def level_pinky(frames, gap):
    """Move c0 and c1 up or down to where the board's bridge from c1 to c2 bends least, with the rows of c1 and c2 at
    their gap. Those rows move the bridge's ends, and the bridge holds the rows: so in turns, until the height stays.
    """
    passes, rise = 0, np.inf
    while abs(rise) > LEVEL_DONE and passes < CLOSE_PASSES:
        passes, rise = passes + 1, bridge_rise(frames)
        for key in column_keys(frames, 0) + column_keys(frames, 1):
            frames[key][2, 3] += rise
        if gap > NEGLIGIBLE and abs(rise) > LEVEL_DONE:
            close_rows(frames, Moves(), gap, (1, 2))


def bridge_rise(frames):
    """How far up c1 has to go for the bridge from it to c2 to bend least."""
    pinky, ring = sorted(next(pair for pair in PAIRS if {key[1] for key in pair} == {'1', '2'}))
    plate, other = frames[pinky].copy(), frames[ring]
    # an evenly bent strip between two plates meets both at the same angle
    normals = plate[:3, 2] + other[:3, 2]
    level = (other[:3, 3] - plate[:3, 3]) @ normals / normals[2]

    def bend(rise):
        moved = plate.copy()
        moved[2, 3] += rise
        return geom.spacing_kappa(pinky, ring, moved, other, PAIRS)
    return minimize_scalar(bend, bounds=(level - LEVEL_REACH, level + LEVEL_REACH), options={'xatol': 0.02}).x


def place_c6(frames, gaps):
    """Place c6 beside c5 (follow_c5), once the other keys are placed. Then, if it is built, it clears c5
    (clear_columns), and its rows and column move to the gaps (close_well, gaps), no other key moving. Returns the moves
    to the gaps.
    """
    follow_c5(frames)
    moves = Moves()
    if 6 not in LEFT_OUT:
        clear_columns(frames, (6,))
        moves = close_well(frames, gaps, (6,))
    return moves


def place_well(frames, gaps):
    """The pinky columns find their height (level_pinky); then the keys of the well clear their next columns
    (clear_columns) and move to the gaps (close_well, gaps), all as if c6 were not there; then c6 is placed (place_c6).
    Returns the moves of the rows and columns (add_move).
    """
    for key in column_keys(frames, 6):
        del frames[key]
    placed_last = {6} - LEFT_OUT  # c6, if it is built
    LEFT_OUT.update(placed_last)
    level_pinky(frames, gaps['well_row_gap'])
    clear_columns(frames)
    moves = close_well(frames, gaps) if any(gap > NEGLIGIBLE for gap in gaps.values()) else Moves()
    LEFT_OUT.difference_update(placed_last)
    moves.update(place_c6(frames, gaps))
    return moves


def bridged_well():
    """The keys as measured, moved to the gaps (place_well), with each of the board's bridges between the two keys where
    it bends least (PAIRS): (frames, moves). A bridge holds its columns apart, so its keys are chosen on the moved keys
    (geom.better_pair); if others than the usual ones win, the keys move again from where they were measured, and the
    bridge joins those if it does bend less there.
    """
    frames = {key: frame.copy() for key, frame in MEASURED.items()}
    moves = place_well(frames, GAPS)
    for i, usual in enumerate(PAIRS):
        plates = {key: frame for key, frame in frames.items() if built(key)}
        if not set(usual) <= set(plates):
            continue
        PAIRS[i] = geom.better_pair(plates, PAIRS, usual)
        if PAIRS[i] != usual:
            others = {key: frame.copy() for key, frame in MEASURED.items()}
            other_moves = place_well(others, GAPS)
            was, now = geom.pair_kappa(plates, usual), geom.pair_kappa(others, PAIRS[i])
            if now <= was - geom.BRIDGE_GAIN and len(shortfalls(other_moves)) <= len(shortfalls(moves)):
                frames, moves = others, other_moves
                print(
                    'bridges: the key-well board is joined %s, where it bends to %.1f mm, not %s, where it would bend'
                    ' to %.1f mm' % (geom.strip_name(*PAIRS[i]), 1 / now, geom.strip_name(*usual), 1 / was)
                )
            else:
                PAIRS[i] = usual
    return frames, moves


def shortfalls(moves):
    """The moves that could not go as far apart as asked: (gap, what, what holds it, how far apart its caps are)."""
    return [(gap, what, held, caps) for (gap, what), (_, held, apart, caps) in moves.items() if not apart]



def fits(gap, value):
    """Whether the keys as measured reach a value of a well gap setting (gap), the rows and columns moved again from
    there.
    """
    frames = {key: frame.copy() for key, frame in MEASURED.items()}
    return not shortfalls(place_well(frames, {**GAPS, gap: value}))


def report_well(moves):
    """Say how far each row and column moved, and what holds it; stop if one cannot move as far apart as asked, naming
    the settings that give it room, and the gap that its caps did reach, if all fit at that. Only that one is tried, as
    each try takes minutes.
    """
    for (gap, what), (distance, held, _, _) in moves.items():
        print('%s: %s move %+.2f mm toward it: %s' % (gap, what, distance, held))
    short = shortfalls(moves)
    if short:
        gap, what, held, _ = short[0]
        least = envelopes.WELL_LEAST_GAP
        reached = math.floor(min(caps for name, _, _, caps in short if name == gap) * 100 + 1e-6) / 100
        if reached >= least and fits(gap, reached):
            change = 'set it to %.2f, which fits' % reached
        else:
            change = 'set it lower' if GAPS[gap] > least else 'set it to 0 (the measured spacing)'
        columns = re.findall(r'\bc(\d)r\d', held)
        if gap == 'well_row_gap' and len(set(columns)) > 1:  # a key of the next column holds the rows
            change += ', or set a larger well_column_gap: the next column holds these rows'
        sys.exit(
            'layout: %s %g (with well_keycap_profile %s): %s cannot move far enough apart, %s. With the rest of'
            ' [layout] as it is, %s' % (gap, GAPS[gap], envelopes.WELL_PROFILE, what, held, change)
        )


def shaped(base, pinky_shift):
    """The shaped frames."""
    frames = {key: frame.copy() for key, frame in base.items()}
    slide_pinky(frames, pinky_shift)
    row5.in_line(frames)
    curve_rows(frames)
    roll_columns(frames)
    widen(frames)
    return frames


def solve_pinky_shift(base):
    low, high = -10.0, 25.0
    for _ in range(40):
        middle = (low + high) / 2
        if pinky_rim_offset(shaped(base, middle)) > PINKY_RIM_OFFSET:
            low = middle
        else:
            high = middle
    return (low + high) / 2


def hand_curves(base):
    """Set each column's curve (CURVE) from its finger, and return the shift of the pinky columns that goes with it
    (solve_pinky_shift). The shift tilts their home key, and with it their curve: again until it stays."""
    shift, leans = 0.0, None
    for _ in range(CURVE_PASSES):
        frames = {key: frame.copy() for key, frame in base.items()}
        slide_pinky(frames, shift)
        # both pinky columns as c1, both index columns as c4: a finger's home key
        leans, before = {c: round(home_lean(frames, home), 1) for c, home in FINGER_HOME.items()}, leans
        if leans == before:
            break
        CURVE.update({column: hand.column_curve(column, lean) for column, lean in leans.items()})
        shift = solve_pinky_shift(base)
    for column, home in ((1, 'pinky'), (2, 'ring'), (3, 'middle'), (4, 'index')):
        print('curve of the %s finger: number row %g, Q row %g, Z row %g, bottom row %g' % (
            home, *(CURVE[column][row] for row in hand.ROWS)))
    return shift


def home_lean(frames, column):
    """How far a column's home key leans toward the user, in degrees."""
    return math.degrees(math.asin(frames[name(column, 2)][2, 1]))


def number_row_step_room(frames, distance):
    """The least room that the steps beside the number row leave its boards (step_rooms: board cut), with it moved
    back by this much: (mm, high key, low key)."""
    moved = geom.number_row_moved(frames, distance)
    return min(
        ((rooms['board cut'], high, low) for column in moved_steps(frames, geom.NUMBER_ROW)
         for (high, low), rooms in step_rooms(moved, column).items()
         if 'board cut' in rooms and {high, low} & set(geom.NUMBER_ROW)),
        default=(np.inf, '', ''),
    )


def move_number_row_back(frames, distance):
    """Move c0r0 and c1r0 back (geom.number_row_moved), keeping their tilt and height. Stops if one would go past c2r0
    (geom.number_row_room), or if a step beside them would have no room (number_row_step_room): as close_up holds the
    other moves to it.
    """
    limit, why = geom.number_row_room(frames), 'c0r0 or c1r0 would go past c2r0'
    room, high_key, low_key = number_row_step_room(frames, min(distance, limit))
    if room < 0:
        low, high = 0.0, min(distance, limit)
        for _ in range(20):
            middle = (low + high) / 2
            if number_row_step_room(frames, middle)[0] >= 0:
                low = middle
            else:
                high = middle
        limit, why = low, 'the step between %s and %s would cut the board of %s back onto its copper' % (
            high_key, low_key, high_key)
    if distance > limit:
        sys.exit(
            'layout: pinky_number_row_back is %g, but must be at most %.2f with pinky_stagger %g, tightness %s,'
            ' well_row_gap %g and well_column_gap %g: %s'
            % (
                distance,
                math.floor(limit * 100) / 100,
                PINKY_STAGGER,
                os.environ['TIGHTNESS'],
                WELL_ROW_GAP,
                WELL_COLUMN_GAP,
                why,
            )
        )
    frames.update(geom.number_row_moved(frames, distance))


# ---------------------------------------------------------------- main
def main():
    target = sys.argv[1]
    with open(os.path.join(HERE, 'base_keyframes.json')) as f:
        layout = json.load(f)
    base = {key['id']: np.array(key['matrix']) for key in layout['keys']}
    frames = shaped(base, hand_curves(base))
    stagger_pinky(frames, PINKY_STAGGER)
    measure(frames)
    frames, moves = bridged_well()
    if WELL_ROW_GAP > NEGLIGIBLE or WELL_COLUMN_GAP > NEGLIGIBLE:
        report_well(moves)
    if NUMBER_ROW_BACK > NEGLIGIBLE:
        move_number_row_back(frames, NUMBER_ROW_BACK)
    moved = [key for key in frames if np.abs(frames[key] - base[key]).max() > 1e-7]

    for key in layout['keys']:
        if key['id'] in moved:  # unrounded: the limits that held them were measured on these frames, not rounded ones
            key['matrix'] = frames[key['id']].tolist()
        if envelopes.key_width(key['id']) != 1:
            key['width'] = '%gu' % envelopes.key_width(key['id'])
        # notes on how the base layout was measured: not true of the shaped one
        key.pop('matrix_raw', None)
        key.pop('source', None)
    if PAIRS != list(geom.BRIDGES):
        layout['bridges'] = PAIRS
    with open(target, 'w') as f:
        json.dump(layout, f, indent=1)


if __name__ == '__main__':
    main()
