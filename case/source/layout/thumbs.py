"""thumbs.py IN.json OUT.json: place the thumb keys beside the key well of IN.json (well.py), and add them to it.

T3, T2 and N, 1u keys or THUMB_SIZE (environment), are side by side and parallel; U2 and U3 are 1u keys behind T2 and N.

Their caps are the real caps of the case (envelopes.thumb_key): neighbouring caps are THUMB_SPACING (environment:
thumb_spacing) apart where they come closest, in 3D, at any travel, as the keys end up: curved, levelled and tilted.

The cluster is laid out from the base key, a 1u key at BASE: not one of the key well, so that the [well] settings
never move the thumb keys, nor the palm rest that is built from them. The key well's keys count only in 3.

1. Solve: place them as close as the clearances allow, plus THUMB_DISTANCE (environment) to the base key. T3 is on its
   inner plate edge, the holders of T2 and N each ANCHOR_HOLDER_GAP from the one before: that puts N, the anchor, at any
   THUMB_SPACING. Then T2 and T3 are put THUMB_SPACING apart, back from N, which stays. U2 and U3 are lifted and lean
   behind T2 and N, as close as they may be once levelled (2): THUMB_SPACING from the caps of the row, MIN_WALL of
   case from its openings, and the thumb board's islands and lips a slot apart (pcb/thumbs/geom.py rows_room). Then
   both go back as little as lets the thumb board's upper row into the case past its lower row
   (case/generator/thumb_way_in.py).
2. Level: turn T3, T2 and N about the back edges of their holders until they are level; then put U3
   straight behind N again: turned to its yaw and moved level onto its long axis, keeping its height,
   tilt and distance.
3. Only where the case between the openings of the thumb keys and those of the key well (case_keys.thumb_fin, with
   CLR and CAPZ from the environment: key_clearance and keycap_height) would be thinner than case_keys.FIN_MIN on
   these places, or a key of the cluster too close to the key well (a larger thumb_spacing moves T3 towards it, a
   turn the U keys): move the cluster farther from the base key, the least that leaves room. Then N moves too.

THUMB_TURN (environment: thumb_turn) turns the cluster, seen from above, about the back corner of T3 next to the key
well, before the solve (turned): clockwise on the left half. The solve then keeps it as close to the base key as it
fits.
"""

import functools
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'generator'))
sys.path.insert(0, os.path.join(HERE, '..', 'holders'))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'pcb', 'thumbs'))
import geom as thumb_board  # noqa: E402  the thumb board: its islands and lips, a slot apart
from case_keys import FIN_MIN, THUMB_ROW, key_of, thumb_fin  # noqa: E402  the case between thumb and key-well openings
from case_steps import MIN_WALL  # noqa: E402  the thinnest wall the case may have, also between a U key and the others
from envelopes import (  # noqa: E402
    HALF_1U,
    HOLDER_HOLE,
    MIN_CAP_GAP,
    MIN_SOCKET_GAP,
    UNIT,
    WELL_PROFILE,
    KeySolids,
    clearances,
    gap,
    thumb_key,
)
from holders import switch_frame  # noqa: E402  how a key's switch, and so its piece of the board, is turned
from board_layouts import mirror_layout  # noqa: E402
from thumb_way_in import MAX_ROWS_OVERLAP, ThumbRows  # noqa: E402  the thumb board's upper row on its way into the case


# what odyssey.toml sets
def setting(name, default):
    return float(os.environ.get(name) or default)


ROLL_STEP = setting('THUMB_CURVE', 5.0)  # degrees that each next key of the row rolls down
# Least gap between the real caps of two neighbouring thumb keys, mm
THUMB_SPACING = setting('THUMB_SPACING', 0.3)
# Gap between the holders of T3, T2 and N in the row that puts N, mm: the row of the measured layout. N stays there
ANCHOR_HOLDER_GAP = 1.0
SOLVED_PITCH = 10.0  # degrees that the row's fronts are up while the keys are placed
U_LEAN = SOLVED_PITCH + setting('UPPER_THUMB_TILT', 4.0)  # degrees that the U keys lean ...
EXTRA_DISTANCE = setting('THUMB_DISTANCE', 0.0)  # of T3 from the base key, mm
# Degrees that the whole cluster turns, seen from above, about the back corner of T3 next to the key well: clockwise
# on the left half (the right half is its mirror)
TURN = setting('THUMB_TURN', 3.0)
# Least gap between the case's openings around two keys' caps, where a fin of material stays between
# them, mm: the case would bridge a smaller gap, with slivers.
MIN_FIN = 3.0
ROW_SIZE = setting('THUMB_SIZE', 1.0)  # units
HALF_EXTRA = (ROW_SIZE - 1) * UNIT / 2  # how much longer than a 1u key they are, at each end
HALF_ROW = HALF_1U + HALF_EXTRA
# Of a U key behind the key in front of it, mm: their holders touch. The U keys are searched for from there
LEAST_BEHIND = HALF_ROW + HALF_1U
U_LIFT = setting('UPPER_THUMB_HEIGHT', 3.0)  # how much higher the U keys are than the keys in front of them, mm
CAP_CLEARANCE = setting('CLR', 1.0)  # the case's key_clearance: around a key's cap, its opening
CAP_TOP = setting('CAPZ', 16.0)  # the case's keycap_height: how high a thumb key's cap reaches above its plate

NO_PLACE = (
    'The thumb keys find no place beside the key well: set the thumb options in [layout], or the [well] settings of'
    ' the R, T and inner columns, nearer to their defaults.'
)

U_TOO_LOW = (
    'layout.upper_thumb_height is %g, but there U2 and U3 come too close side by side (their caps less than'
    ' thumb_spacing apart, or the parts below them less than %g mm): with this thumb_spacing and thumb_curve it must'
    ' be at least %.1f.'
)

ROW = ('T3', 'T2', 'N')
THUMBS = (*ROW, 'U2', 'U3')


# ---------------------------------------------------------------- frames: 4 x 4
def shift(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def turn_x(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[1:3, 1:3] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return M


def turn_y(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[0, 0] = M[2, 2] = math.cos(a)
    M[0, 2], M[2, 0] = math.sin(a), -math.sin(a)
    return M


def turn_z(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return M


def front_pitch(frame):
    """Degrees that a key's front is raised."""
    return math.degrees(math.asin(-frame[2, 1]))


def drop(frame):
    """Lower a longer key until the highest corner of its cap is where a 1u key's would be."""
    return frame @ shift(0, 0, -HALF_EXTRA * abs(frame[2, 1]) / frame[2, 2])


# ---------------------------------------------------------------- searches
def bisect(f, low, high, rounds=24):
    """The smallest x with f(x) >= 0, for a rising f."""
    if f(high) < 0:
        sys.exit(NO_PLACE)
    for _ in range(rounds):
        middle = (low + high) / 2
        if f(middle) >= 0:
            high = middle
        else:
            low = middle
    return high


def bisect_to(f, target, low, high, rounds):
    """The x with f(x) = target, for an f that only rises or only falls."""
    if f(high) < f(low):
        x = bisect(lambda x: target - f(x), low, high, rounds)
    else:
        x = bisect(lambda x: f(x) - target, low, high, rounds)
    return x


def first_feasible(f, low, high, step=0.25):
    """The smallest x, in steps from low, with f(x) >= 0."""
    first = next((x for x in np.arange(low, high + 1e-9, step) if f(x) >= 0), None)
    if first is None:
        sys.exit(NO_PLACE)
    elif first > low:
        x = bisect(f, max(low, first - step), first, 14)
    else:
        x = low
    return x


# ---------------------------------------------------------------- clearances
with open(sys.argv[1]) as layout_file:
    layout = json.load(layout_file)
well_keys = {k['id']: key_of(k) for k in layout['keys']}
well_solids = {key: KeySolids(k['M'], width=k['width']) for key, k in well_keys.items()}
# The base key's frame, in the layout's axes: where a key of the key well beside T3 would stand
BASE = np.array([
    [0.909343742, 0.142488323, -0.390884835, 16.343447285],
    [0.044439956, 0.900883143, 0.431780684, -9.901983006],
    [0.413665312, -0.41000799, 0.812880362, 27.262227191],
    [0.0, 0.0, 0.0, 1.0],
])


def units(key):
    return ROW_SIZE if key in ROW else 1.0


def thumb_solids(frames):
    return {key: thumb_key(frames[key], THUMB_ROW, units(key)) for key in THUMBS}


def slack(gaps):
    """How much larger the gaps between two keys are than they must be; below 0 they are too small.

    The solvers move a key until its slack is just 0: as close as allowed.
    """
    cap, socket = gaps
    return min(cap - MIN_CAP_GAP, socket - MIN_SOCKET_GAP)


def thumb_slack(a, b, spacing=THUMB_SPACING):
    """The same, of two thumb keys: their real caps spacing apart, the parts below them MIN_SOCKET_GAP."""
    cap, socket = clearances(a, b)
    return min(cap - spacing, socket - MIN_SOCKET_GAP)


def well_slack(key):
    """The same, of a key to all keys of the well near it."""
    near = [
        well_key
        for well_key in well_solids.values()
        if np.linalg.norm(well_key.frame[:3, 3] - key.frame[:3, 3]) <= 70
    ]
    return min(slack(clearances(key, well_key)) for well_key in near)


def wall_between(a, b):
    """How much material is left between two keys."""
    return min(
        gap(a.column, b.column), gap(a.column, b.opening(30.0)), gap(a.opening(30.0), b.column)
    )


def fin_between(a, b):
    """The gap between the holes in the case for two caps."""
    return gap(a.opening(12.0), b.opening(12.0), 10.0)


# ---------------------------------------------------------------- the cluster
# The turn of T3 about the base key's inner edge that makes the row level from side to side
EDGE_TURN = bisect_to(lambda degrees: (BASE @ turn_y(degrees))[2, 0], 0.0, -60, 60, 40)


def t3_frame(stagger, distance, pitch_turn):
    """T3 at a distance from the base key's inner edge, moved `stagger` toward the user. Not lowered yet."""
    at_edge = BASE @ shift(9.0, -stagger, 0) @ turn_y(EDGE_TURN) @ shift(distance + 9.0, 0, 0)
    return at_edge @ shift(0, -HALF_ROW, 0) @ turn_x(pitch_turn) @ shift(0, HALF_ROW, 0)


PITCH_TURN = bisect_to(
    lambda degrees: front_pitch(t3_frame(0.0, 0.0, degrees)), SOLVED_PITCH, -60.0, 60.0, 40
)


def turned(t3):
    """T3 turned by TURN, seen from above, about the back corner of its holder next to the key well: the corner
    stays, and the rest of the cluster, built from T3, turns with it.
    """
    corner = (t3 @ [-HALF_1U, HALF_ROW, 0, 1])[:3]
    return shift(*corner) @ turn_z(-TURN) @ shift(*(-corner)) @ t3


def staggered_t3(distance):
    """T3, before its drop, staggered so that its back rim is level with the base key's centre (as if not turned), then
    turned.
    """

    def behind_rim(stagger):
        return -rim_offset(drop(t3_frame(stagger, distance, PITCH_TURN)))

    stagger = bisect(behind_rim, -15, 40, 30)
    return turned(t3_frame(stagger, distance, PITCH_TURN))


def rim_offset(t3):
    """How far the back edge of T3's switch hole is behind the middle of the base key."""
    along = BASE[:2, 1] / np.linalg.norm(BASE[:2, 1])
    return float(((t3 @ [0, HOLDER_HOLE, 0, 1])[:2] - BASE[:2, 3]) @ along)


def row_frames(t3, pitch):
    """T3, T2 and N, lowered. pitch: the distance between them."""
    step = shift(pitch / 2, 0, 0) @ turn_y(ROLL_STEP) @ shift(pitch / 2, 0, 0)
    t2 = t3 @ step
    return {'T3': drop(t3), 'T2': drop(t2), 'N': drop(t2 @ step)}


def u_frame(lower, behind, lift):
    """A U key behind its lower key, lift higher than the lower key's middle will be once levelled.

    Levelling turns the lower key about the back edge of its holder, HALF_ROW behind its middle, until it is level:
    its middle ends at the height of that edge. So the U key is lift above that edge.
    """
    up = (lift - (behind - HALF_ROW) * lower[2, 1]) / lower[2, 2]
    return lower @ shift(0, behind, up) @ turn_x(U_LEAN)


def u_frames(row, u2_behind, u3_behind, lift):
    return {
        'U2': u_frame(row['T2'], u2_behind, lift),
        'U3': u_frame(row['N'], u3_behind, lift),
    }


# ---------------------------------------------------------------- solve
def solve_t3(base):
    """The smallest distance from T3 to the base key (its solids: base)."""

    def feasible(distance):
        t3 = KeySolids(drop(staggered_t3(distance)), HALF_ROW)
        return min(slack(clearances(t3, base)), fin_between(t3, base) - MIN_FIN)

    return bisect(feasible, -4.0, 20.0, 20)


def solve_row_pitch(t3, spacing):
    """The least distance between the centres of T3, T2 and N, with their caps spacing apart once levelled."""

    def gap_slack(pitch):
        frames = level_row(row_frames(t3, pitch))
        a, b, c = (thumb_key(frames[key], THUMB_ROW, ROW_SIZE) for key in ROW)
        return min(thumb_slack(a, b, spacing), thumb_slack(b, c, spacing))

    return bisect(gap_slack, 15.0, 30.0, 22)


def anchor_pitch(t3):
    """The distance between the centres of T3, T2 and N with their holders ANCHOR_HOLDER_GAP apart: it puts N."""

    def gap_slack(pitch):
        frames = row_frames(t3, pitch)
        a, b, c = (KeySolids(frames[key], HALF_ROW) for key in ROW)
        return min(gap(a.holder, b.holder), gap(b.holder, c.holder)) - ANCHOR_HOLDER_GAP

    return bisect(gap_slack, 15.0, 30.0, 22)


def anchored_row(t3):
    """T3, T2 and N THUMB_SPACING apart, with N where anchor_pitch puts it: their turns do not depend on the
    spacing, so the row only moves.
    """
    anchor = row_frames(t3, anchor_pitch(t3))['N']
    row = row_frames(t3, solve_row_pitch(t3, THUMB_SPACING))
    move = shift(*(anchor[:3, 3] - row['N'][:3, 3]))
    return {key: move @ frame for key, frame in row.items()}


def solve_u_keys(row):
    """How far U2 and U3 are behind the lower keys. Their limits are checked on the keys as they end up, levelled
    (level): levelling puts U3 straight behind N again, which moves it, so a limit checked before it would not hold.
    """

    def u_keys(u2_behind, u3_behind, lift):
        """The thumb keys' frames, levelled, with the U keys this far behind and this high."""
        return level({**row, **u_frames(row, u2_behind, u3_behind, lift)})

    def row_slack(u, frames):
        """How much room a U key has to the lower row: its keys, the walls between them, and the board below them.
        The board is laid out only where the keys and walls leave room: nearer, it can't be.
        """
        solids = thumb_solids(frames)
        values = [thumb_slack(solids[u], solids[t]) for t in ROW]
        values += [wall_between(solids[u], solids[t]) - MIN_WALL for t in ROW]
        if min(values) >= 0:
            board = thumb_board.rows_room({key: switch_frame(frames[key], units(key)) for key in THUMBS})
            values += [board[u, t] for t in ROW]
        return min(values)

    def u2_slack(behind, lift):
        # U3 as far behind: the board's arm runs past its outer side, and lays out the lower keys
        return row_slack('U2', u_keys(behind, behind, lift))

    @functools.cache
    def u3_slacks(u2_behind, behind, lift):
        """How much room U3 has to the lower row, and to U2."""
        frames = u_keys(u2_behind, behind, lift)
        solids = thumb_solids(frames)
        return row_slack('U3', frames), thumb_slack(solids['U3'], solids['U2'])

    def u_places(lift):
        """How far U2 and U3 are behind the lower keys at this height, as near as the lower row lets them."""
        u2_behind = first_feasible(lambda behind: u2_slack(behind, lift), LEAST_BEHIND, 40.0)
        return u2_behind, first_feasible(lambda behind: u3_slacks(u2_behind, behind, lift)[0], LEAST_BEHIND, 40.0)

    def least_lift(places):
        """The least height at which U2 and U3 are far enough apart, at these places."""
        return math.ceil(bisect(lambda lift: u3_slacks(*places, lift)[1], U_LIFT, U_LIFT + 20.0) * 10) / 10

    # The keys of the well are beside a U key, not in front of it: moving it back does not take it
    # away from them, it only slides it along them. So it stays where its own row puts it; where a well key is too
    # close there, the whole cluster moves away from the key well (room).
    # U2 and U3 are side by side, on keys of the row that roll apart: the lower they are, the nearer. Farther back
    # U3 only comes nearer to U2, until it is wholly behind it, which is no place for it. The places move a little
    # with the height: the least height is found again at the places of the first one found.
    u2_behind, u3_free = u_places(U_LIFT)
    if u3_slacks(u2_behind, u3_free, U_LIFT)[1] < 0:
        least = least_lift(u_places(least_lift((u2_behind, u3_free))))
        sys.exit(U_TOO_LOW % (U_LIFT, MIN_SOCKET_GAP, least))
    u3_behind = first_feasible(lambda behind: min(u3_slacks(u2_behind, behind, U_LIFT)), LEAST_BEHIND, 40.0)

    def way_in(extra):
        """With U2 and U3 extra farther back: way_in_room."""
        return way_in_room(u_keys(u2_behind + extra, u3_behind + extra, U_LIFT))

    # farther back, the upper row only comes farther from the lower one: only the places found are checked
    if way_in(0.0) < 0:
        extra = bisect(way_in, 0.0, 10.0, 14)
        u2_behind, u3_behind = u2_behind + extra, u3_behind + extra
    return u2_behind, u3_behind


def way_in_room(frames):
    """How much less than MAX_ROWS_OVERLAP (mm3) the thumb board's upper row goes into the lower one on its way into
    the case, with the keys at these frames (levelled): the boards as pcb/thumbs/geom.py lays them out for them, the
    right one mirrored, as the case takes them. Below 0, too much.
    """
    holders = {key: switch_frame(frames[key], units(key)) for key in THUMBS}
    made = [thumb_board.layout_of(side, holders) for side in 'LR']
    if None in made:
        room = -math.inf
    else:
        left, right = made[0][0], mirror_layout(made[1][0], made[0][0])
        pieces = {key: np.array(left['keys'][key]['M']) for key in THUMBS}
        room = MAX_ROWS_OVERLAP - ThumbRows([left, right], pieces, left['pcb_t'] / 2).in_each_other()
    return room


def solve(distance):
    """The thumb keys, not levelled yet, with T3 this far from the base key."""
    row = anchored_row(staggered_t3(distance))
    frames = {**row, **u_frames(row, *solve_u_keys(row), U_LIFT)}
    return {key: frame.round(9) for key, frame in frames.items()}


def moved_out(frames, distance, extra):
    """The keys of solve(distance), with T3 extra farther from the base key: the cluster only moves, as its turns and
    its keys' places to each other do not depend on the distance, so it is not solved again.
    """
    step = shift(*(staggered_t3(distance + extra)[:3, 3] - staggered_t3(distance)[:3, 3]))
    return {key: (step @ frame).round(9) for key, frame in frames.items()}


# ---------------------------------------------------------------- level
def levelling_rotation(long_axis):
    """The rotation that makes a long axis level, about a level line across it."""
    level = np.r_[long_axis[:2] / np.linalg.norm(long_axis[:2]), 0.0]
    axis = np.cross(long_axis, level)
    sin, cos = np.linalg.norm(axis), float(long_axis @ level)
    # Rodrigues' formula: the matrix of a turn about an axis
    x, y, z = axis / sin
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    M = np.eye(4)
    M[:3, :3] = np.eye(3) + sin * K + (1 - cos) * K @ K
    return M


def yaw_of(frame):
    return math.atan2(frame[1, 0], frame[0, 0])


def aligned_behind(frame, lower):
    """A U key put straight behind its lower key."""
    turned = yaw_of(lower) - yaw_of(frame)
    cos, sin = math.cos(turned), math.sin(turned)
    turn = np.eye(3)
    turn[:2, :2] = [[cos, -sin], [sin, cos]]
    result = frame.copy()
    result[:3, :3] = turn @ frame[:3, :3]
    # move it level, until it is in line with the lower key
    to_lower = np.linalg.inv(lower)
    behind = float((to_lower @ frame[:, 3])[1])
    to_lower_xy = to_lower[:2, :3]
    now = to_lower_xy @ (frame[:3, 3] - lower[:3, 3])
    result[:2, 3] += np.linalg.solve(to_lower_xy[:, :2], np.array([0.0, behind]) - now)
    return result


def level_row(frames):
    """T3, T2 and N levelled, the other keys as they are."""
    result = dict(frames)
    # one rotation for all three, so that they stay parallel
    rotation = levelling_rotation(frames['T3'][:3, 1])
    for key in ROW:
        back = (frames[key] @ [0, HALF_ROW, 0, 1])[:3]
        result[key] = shift(*back) @ rotation @ shift(*(-back)) @ frames[key]
    return result


def level(frames):
    result = level_row(frames)
    result['U3'] = aligned_behind(frames['U3'], result['N'])
    return result


def case_fin(frames):
    """The case between the openings of the thumb keys on these places and those of the key well, mm, as the case
    cuts the openings (case_keys.thumb_fin).
    """
    thumbs = [{'id': key, 'M': frames[key].round(9), 'u': units(key), 'width': 1.0} for key in THUMBS]
    return thumb_fin([*well_keys.values(), *thumbs], WELL_PROFILE, CAP_TOP, CAP_CLEARANCE)[0]


def room(frames):
    """How much room the thumb keys (solve) leave the key well: below 0, too little. The U keys as they end up,
    levelled (as solve_u_keys places them).
    """
    near = min(well_slack(KeySolids(frames[key], HALF_ROW)) for key in ROW)
    upper = thumb_solids(level(frames))
    near = min(near, *(well_slack(upper[key]) for key in ('U2', 'U3')))
    return min(case_fin(level(frames)) - FIN_MIN, near)


def main():
    distance = solve_t3(KeySolids(BASE)) + EXTRA_DISTANCE
    frames = solve(distance)
    if room(frames) < 0:
        extra = bisect(lambda extra: room(moved_out(frames, distance, extra)), 0.0, 10.0, 14)
        frames = moved_out(frames, distance, extra)
    frames = level(frames)
    for key in THUMBS:
        layout['keys'].append(
            {'id': key, 'group': 'thumb', 'row': None, 'size': '%gu' % units(key), 'matrix': frames[key].round(9).tolist()}
        )
    with open(sys.argv[2], 'w') as f:
        json.dump(layout, f, indent=1)


if __name__ == '__main__':
    main()
