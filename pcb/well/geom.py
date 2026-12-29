"""geom.py: work out the shape of the key-well boards.

    python3 geom.py [L] [R]      -> layout_<side>.json, and prints a report of the bends

The board is flat, but bends to follow the curved key well. So it is cut into islands, one under
each key, parallel to the key's plate and 5 mm below it. Narrow joints connect them and do the
bending:

  neck     between two keys in a column; an S-neck where one key lies below the other's plane
  bridge   a short link between two columns at nearly the same height: c0 to c1, c4 to c5
  loop     a U in front of the bottom row, from c3r4 to c1 and c4 (LOOPS)
  arm      an L from c6 to c5

The outer column (c0) and the inner column (c6) can be left out, as in the case: OUTER=0 and INNER=1 in the environment
are odyssey.toml's outer_column = false and inner_column = true. The board then has no keys and no joint there; the rest
of it, and what is on the connectors' pins, stays the same.

In front of c2 and c3 is a strip for the connectors J1 and J2. On the flat board it is straight in front of the island
of c3r4, and a piece called the spine connects them. c2r4 stands beside c3r4, its front close to the strip: a branch of
the spine joins it straight to the strip. The loops and the spine are one plate in front of the bottom row, which joins
the bottom keys of c1 to c4 to the strip. In the case the strip is a flat piece of its own, which lies where
that plate bends the least (case/generator/strip_place.py). A notch on each side of the spine keeps the loops out of
the key well's floor, and a slot toward c4 lets that loop bend over its whole length.

To find the flat shape, the islands are unfolded one after the other, starting from c5r3. A neck or a bridge is free
from the first pads that hold it flat at each end (bare_depth), and gets the length between them that bends it the least
(flex_layout.least_bend): a strip a little longer bows, one a little shorter pulls straight. Its bend is the tightest
along that curve. Where a key lies below the plane of its neighbour in the column, the curve bends both ways, an S-neck.
At the other joints one island may end up higher than the other, so the joint bends into an S. The layout file has
each strip's curve (its `strip`), for the case and the 3D model.

Flat coordinates, in mm: x to the right, y to the back ("north"), seen from the keycaps. KiCad's y
is the other way round.
"""

import functools
import importlib
import itertools
import json
import math
import os
import re
import sys
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

try:
    import shapely
    import shapely.affinity
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
except ImportError:  # KiCad's python: gen_well.py only needs the constants and strip_parts
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, '..', 'lib')
# the case's code that the boards follow: where the strip lies, the steps beside the islands, the keycaps
CASE_CODE = [os.path.join(HERE, '..', '..', 'case', *folder) for folder in (('generator',), ('source', 'layout'))]
sys.path.insert(0, LIB)
from flex_layout import (  # noqa: E402
    BOARD_BEND,
    BOARD_BENDS,
    CASE_DATA,
    LIP_KEEP,
    LIP_OUT,
    LIP_W,
    MIRROR_X,
    OVERLAP,
    PCB_T,
    SLOT,
    SLOT_BUFFER,
    Z_MID,
    Pose,
    bend_note,
    bend_setting,
    check_outline,
    dihedral,
    flat_angle,
    float_points,
    lay_apart,
    strip_bend,
    strip_record,
    make_outline,
    pcb_frame,
    position_in,
    read_holders,
    rings,
    unfold,
)

COLUMNS = range(7)
LEFT_OUT = {
    column
    for column, variable, default in ((0, 'OUTER', 1), (6, 'INNER', 0))
    if not float(os.environ.get(variable, default))
}
ROOT_KEY = 'c5r3'
STRIP_KEY = 'c3r4'  # the key that the strip hangs on: it is straight in front of its island on the flat board
STRIP = 'strip'  # its own name, where a lip names its key

# an island, in the key's own axes
ISLAND_WEST = -8.7
ISLAND_EAST = 8.4
ISLAND_SOUTH = -7.4
ISLAND_NORTH = 7.6
# the part that sticks out on the right, for a pad of the socket
EAR_EAST = 9.35
EAR_SOUTH = -4.2
EAR_NORTH = -0.85

NECK_WIDTH = 12.0  # wide, for many tracks; that makes it no harder to bend
BRIDGE_WIDTH = 8.0
BRIDGE_OVERHANG = 0.12  # share of a bridge's width that may stick out past the side of an island
BRIDGE_C4_C5_WIDTH = 12.5  # carries the c5 / c6 nets to the c3 strip
# From key a to key b: the bridge's width. These are the usual keys: a bridge joins them, unless it bends more than
# BEND_MAX there or has no room; only then two other keys of these columns (better_pair). The key layout chooses, and
# names the pairs in its file (keyframes.json, `bridges`): the board and all that is made from it take them from there
# (layout_pairs).
BRIDGES = {
    ('c5r3', 'c4r3'): BRIDGE_C4_C5_WIDTH,
    ('c1r4', 'c0r4'): BRIDGE_WIDTH,
}
BRIDGE_PLACES = 0.5  # mm between the places along a key's side that a bridge may leave it at (bridge_places)
ARM_WIDTH = 3.8  # for 8 tracks, as the thumb board's arm: narrow bends and twists easily
# The arm leaves c5r3 as near its front as the ear allows: a slot between them
ARM_Y = EAR_NORTH + SLOT_BUFFER + ARM_WIDTH / 2


class Loop(NamedTuple):
    """The shape of a U in front of the bottom row from key a to key b (LOOPS), mm."""

    depth: float  # from the bottom row's islands to the middle of the loop's front
    leg_a: float  # from the middle of key a to the loop's leg, on the side away from key b (below 0: toward it)
    leg_b: float  # the same at key b


# The loops, from key a, which the board has placed already, to key b, in the order the board unfolds them
LOOPS = {
    ('c4r4', 'c3r4'): Loop(8.5, 2.5, 2.5),  # c4's leg close in, as the case's wall is near
    ('c3r4', 'c1r4'): Loop(8.0, 2.5, -5.5),  # c1's toward c3: it passes in front of c2, between c2 and the strip
}
LOOP_BACK = 5.5  # from the islands to the middle of every loop's back, so that the loop starts close to them
LOOP_WIDTH = BRIDGE_WIDTH  # of a loop's bars: as wide as a bridge

RELIEF_DEPTH = 1.6  # of the slots beside the end of a bridge (bridge_root): the most of a joint that is free there
EDGE_GAP = 0.3  # from a pad to the board's edge: the boards' min_copper_edge_clearance (gen_well.py), as DRC checks
CAP_PAD_REACH = 0.9  # from the middle of the 100 nF 1206 to the ends of its pads, across it

# key-local x, y (mm) and rotation (degrees) of the parts, on every key; in the layout file too, for the pictures
PLACES = {
    'SW': (0.0, 0.0, 180),
    'D': (7.0, 2.7, 270),  # right above socket pad 1, anode next to it, for a short track
    'L': (0.0, 5.08, 0),  # under the switch's LED window
    # next to the LED's power pads, as near the edge as the slots beside a bridge leave it
    'C': (ISLAND_WEST + RELIEF_DEPTH + EDGE_GAP + CAP_PAD_REACH, 4.8, 90),
}

# the connector strip, in the axes of c3r4; x is measured toward c4
STRIP_C4_END = 17.1
STRIP_LENGTH = 46.0  # J2 20.4 + 0.5 + J1 24.35 + 0.3 at both ends
STRIP_DEPTH = 9.8
STRIP_CHAMFER = 2.5  # the case's top is low at this corner
STRIP_GAP = SLOT  # to the loop bars and the islands
STRIP_NORTH = -23.9  # the same on both halves: clear of the loop bars
SPINE_NORTH = -14.0
SPINE_HALF_WIDTH = 6.5  # at the island of c3r4
SPINE_STRIP_HALF_WIDTH = 14.0  # at the strip, fanned out for the routing
# The case's walls between c3 and the columns beside it stand beside c3r4: on both sides of the spine, from SPINE_X out to
# NOTCH_X in the axes of c3r4, the board is cut away behind y NOTCH_END (toward c2, toward c4), so that the loops cross
# the walls in front of the key well's floor, below the case's lip, and not through the floor. Toward c4, which stands
# higher, a slot beside the spine goes on to SPINE_SLOT_END, so that the loop bends over its whole length. Toward c2 there
# is none: the tracks of the columns behind it pass there to the connectors.
SPINE_X = 6.0
SPINE_SLOT_END = -21.0
NOTCH_X = 13.0
NOTCH_END = {'c2r4': -16.5, 'c4r4': -18.5}
# The spine's branch to the key beside c3r4 toward c2: straight from the front of its island to the strip, along c3r4's
# y, its side toward c3 at NOTCH_X, so that it passes beside the case's wall, as close to c3 as that allows
BRANCH_KEY = 'c2r4'
BRANCH_WIDTH = BRIDGE_WIDTH  # as wide as a bridge or a loop's bar: it carries a column's tracks as they do

LIP_CLEARANCE = 0.5  # gap from a lip to anything else

BEND_MAX = BOARD_BENDS[BOARD_BEND]  # the tightest the boards may bend, rad/mm (board_bend)


def key_id(column, row):
    return f'c{column}r{row}'


def case_module(name):
    """A module of the case's code (CASE_CODE), as the case's own stages import it."""
    sys.path[:0] = [folder for folder in CASE_CODE if folder not in sys.path]
    return importlib.import_module(name)


def joint_name(kind, a, b):
    """A joint's name in the reports and in board_room: bridge c1r2-c0r2."""
    return f'{kind} {a}-{b}'


def made_plates():
    """The frames of the keys that the boards are made for (the left half's): the applied layout's, without the columns
    that are left out.
    """
    meta = read_holders()
    return {
        key: np.array(matrix, float).reshape(4, 4)
        for key, matrix in zip(meta['ids'], meta['trsfs'])
        if key.startswith('c') and int(key[1]) not in LEFT_OUT
    }


def made_pairs():
    """The keys that the bridges join on the boards that are made: the applied layout's (layout_pairs)."""
    with open(os.path.join(CASE_DATA, 'keyframes.json')) as f:
        return layout_pairs(json.load(f))


# ---------------------------------------------------------------- islands
def island_edge(x_sign):
    return ISLAND_EAST if x_sign > 0 else ISLAND_WEST


def island_outline(rectangles=None):
    """A key's island in its own axes: the union of its rectangles (island_rectangles('L'), or as given)."""
    rectangles = island_rectangles('L') if rectangles is None else rectangles
    return shapely.geometry.polygon.orient(unary_union([shapely.box(*r) for r in rectangles]), 1.0)


def island_rectangles(side):
    """A key's island (island_outline), as two rectangles (x0, y0, x1, y1) in its board's axes: the island, and its ear,
    which reaches back into it (so that both, shrunk alike, still meet). side 'R': the right board's, as it lies under
    the left half's key: mirrored in x.
    """
    rectangles = [(ISLAND_WEST, ISLAND_SOUTH, ISLAND_EAST, ISLAND_NORTH), (0.0, EAR_SOUTH, EAR_EAST, EAR_NORTH)]
    if side == 'R':
        rectangles = [(-x1, y0, -x0, y1) for x0, y0, x1, y1 in rectangles]
    return rectangles


def overhang(y, width):
    """How much of a bridge whose middle is at y sticks out past the north or south end of an island."""
    return max(y + width / 2 - ISLAND_NORTH, ISLAND_SOUTH - (y - width / 2), 0.0)


def ear_outline():
    return Polygon(
        [
            (ISLAND_EAST, EAR_SOUTH),
            (EAR_EAST, EAR_SOUTH),
            (EAR_EAST, EAR_NORTH),
            (ISLAND_EAST, EAR_NORTH),
        ]
    )


# ---------------------------------------------------------------- the tree of keys
@dataclass
class Joint:
    kind: str  # neck, bridge, loop or arm
    a: str
    b: str
    info: dict  # goes into the layout file
    shape: object = None  # on the flat board

    @property
    def name(self):
        return joint_name(self.kind, self.a, self.b)

    @property
    def words(self):
        """The joint in plain words, for the messages: the loop between the Left key and the Caps key."""
        return f'the {self.kind} between {key_name(self.a)} and {key_name(self.b)}'


class KeyTree:
    """Where every key is on the flat board, and the joints between them. plates: the keys' frames (the left half's,
    as in keyframes.json), without c0 or c6 if the board is; pairs: the keys that the bridges join (layout_pairs).
    """

    def __init__(self, side, plates, pairs, cut=None):
        self.side = side
        self.plates = plates
        self.pairs = {(int(a[1]), int(b[1])): (a, b) for a, b in pairs}
        self.frames = {k: pcb_frame(m, side) for k, m in plates.items()}
        self.cut = cut or {}  # a key's island's rectangles where it is cut back (island_cuts)
        self.rows = {c: sorted(int(k[3]) for k in self.frames if k[1] == str(c)) for c in COLUMNS}
        self.poses = {ROOT_KEY: Pose()}
        self.joints = []
        self.unfold_keys()

    def unfold_keys(self):
        self.add_column(5, 3)
        self.join_column(5, 4)
        for a, b in LOOPS:
            self.add_loop(a, b)
            self.add_column(int(b[1]), int(b[3]))
        # the spine's branch holds BRANCH_KEY (make_strip): it is laid flat beside c3r4, as a loop's key is
        self.attach(STRIP_KEY, BRANCH_KEY, self.midpoint(STRIP_KEY, BRANCH_KEY))
        self.add_column(int(BRANCH_KEY[1]), int(BRANCH_KEY[3]))
        self.move_out(1, BRANCH_KEY)  # c1 unfolds beside c2, which its loop passes in front of
        if self.rows[0]:
            self.join_column(1, 0)
        if self.rows[6]:
            # c6 is placed beside c5r1, the key nearest to it; the arm that holds it can bend to suit
            self.attach('c5r1', 'c6r1', self.midpoint('c5r1', 'c6r1'))
            self.add_column(6, 1)
            self.move_out(6, 'c5r1')
            turn = dihedral(self.frames['c5r3'], self.frames['c6r2'])
            self.joints.append(Joint('arm', 'c5r3', 'c6r2', {'h': 0.0, 'dihedral': turn}))

    def midpoint(self, a, b):
        return (self.frames[a][:3, 3] + self.frames[b][:3, 3]) / 2

    def x_sign(self, a, b):
        """On which side of key a is key b? +1 or -1 in a's x."""
        return 1.0 if position_in(self.frames[a], self.frames[b])[0] > 0 else -1.0

    def island(self, key):
        return self.poses[key].place(island_outline(self.cut.get(key)))

    def attach(self, a, b, pivot=None):
        """Lay key b flat beside a."""
        unfolded = unfold(self.frames[a], self.frames[b], pivot)
        offset = unfolded[:2, 3].copy()
        step = unfolded[2, 3]
        info = {'h': float(step)}
        info['dihedral'] = dihedral(self.frames[a], self.frames[b])
        self.poses[b] = self.poses[a].compose(flat_angle(unfolded), offset)
        return info

    def lay_apart(self, a, b, point_a, point_b, length):
        """Lay key b flat beside a, so that a point of each is `length` apart (flex_layout.lay_apart). Returns b's
        frame unfolded, seen from a.
        """
        self.poses[b], unfolded = lay_apart(self.poses[a], self.frames[a], self.frames[b], point_a, point_b, length)
        return unfolded

    def add_neck(self, a, b):
        """Lay key b flat beside a, so far that the neck between them has the length that bends it the least, between
        the pads that hold its ends (neck_ends)."""
        frame_a, frame_b = self.frames[a], self.frames[b]
        bend, a_frame = neck_bend(self.side, frame_a, frame_b)
        back, front = neck_ends(self.side)
        y_a, y_b = (back, front) if position_in(frame_a, frame_b)[1] > 0 else (front, back)
        unfolded = self.lay_apart(a, b, (0.0, y_a), (0.0, y_b), bend.length)
        info = {
            'h': float(unfolded[2, 3]),
            'dihedral': dihedral(frame_a, frame_b),
            'L': bend.length,
            'kappa': bend.surface_kappa(),
            'twist': math.degrees(bend.twist),
            'bend_kappa': bend.kappa,
            'wid': NECK_WIDTH,
        }
        info['strip'] = strip_record(bend, a if np.array_equal(a_frame, np.eye(4)) else b, (0.0, back), (0.0, 1.0))
        self.joints.append(Joint('neck', a, b, info))

    def add_column(self, column, start_row):
        """Lay the rest of a column flat, starting from a key that is placed already."""
        rows = self.rows[column]
        for row in range(start_row, rows[-1]):
            self.add_neck(key_id(column, row), key_id(column, row + 1))
        for row in range(start_row, rows[0], -1):
            self.add_neck(key_id(column, row), key_id(column, row - 1))

    def join_column(self, column, to):
        """Lay the column `to` flat, from its key that a bridge joins to this column, which is placed already."""
        a, b = self.pairs[column, to]
        place, _ = bridge_place(self.side, self.plates, a, b)
        self.add_bridge(a, b, place, bridge_width(a, b))
        self.add_column(to, int(b[3]))

    def add_loop(self, a, b):
        self.joints.append(Joint('loop', a, b, self.attach(a, b, self.midpoint(a, b))))

    def bridge_ends(self, a, b, y_a, width):
        """Where a bridge from the side of key a, at y_a, goes straight across to b. If more than BRIDGE_OVERHANG of its
        width would stick out past the end of b's island, both its ends move along the keys' sides until no more does.
        Returns the x sign of a's side, its y on a and on b, and b's frame in a's axes.
        """
        sign = self.x_sign(a, b)

        def across(y):
            end = self.frames[a] @ np.array([island_edge(sign), y, 0, 1])
            return float((np.linalg.inv(self.frames[b]) @ end)[1])

        y_b = across(y_a)
        missing = max(overhang(y_b, width) - BRIDGE_OVERHANG * width, 0.0)
        y_a -= math.copysign(missing, y_b) / (across(y_a + 1.0) - y_b)  # y on b moves in proportion to y on a
        return sign, y_a, across(y_a), np.linalg.inv(self.frames[a]) @ self.frames[b]

    def add_bridge(self, a, b, y_a, width):
        """Add a bridge from the side of key a, at y_a, to key b (bridge_ends). It is free as far into both islands as
        the pads that hold it leave (bridge_free); between those, the flat board gives it the length that bends it the
        least, and that is how it bends, for the checks, the case and the 3D model.
        """
        sign, y_a, y_b, relative = self.bridge_ends(a, b, y_a, width)
        free = bridge_free(self.side, sign, y_a, y_b, width)
        bend = bridge_bend(relative, sign, y_a, y_b, width, free)
        held_a, held_b = bridge_held(sign, y_a, y_b, free)
        unfolded = self.lay_apart(a, b, held_a, held_b, bend.length)
        info = {
            'h': float(unfolded[2, 3]),
            'dihedral': dihedral(self.frames[a], self.frames[b]),
            'ya': y_a,
            'yb': y_b,
            'sx': sign,
            'L': bend.length,
            'wid': width,
            'kappa': bend.surface_kappa(),
            'bend_kappa': bend.kappa,
            'twist': math.degrees(bend.twist),
            'free': free,  # of its length, in a's island and in b's
            'strip': strip_record(bend, a, held_a, (sign, 0.0)),
        }
        self.joints.append(Joint('bridge', a, b, info))

    def gap(self, column, beside, offset=0.0):
        """How far a column's islands are from those of the column of key `beside`, with the column moved out by offset
        (mm) along beside's x.
        """
        pose = self.poses[beside]
        outwards = (pose([(1.0, 0)])[0] - pose([(0.0, 0)])[0]) * self.x_sign(beside, key_id(column, self.rows[column][0]))
        others = unary_union([self.island(key_id(int(beside[1]), row)) for row in self.rows[int(beside[1])]])
        return min(
            others.distance(shapely.affinity.translate(self.island(key_id(column, row)), *(offset * outwards)))
            for row in self.rows[column]
        )

    def move_out(self, column, beside):
        """A column that unfolds beside the column of key `beside` lies where it unfolds, but at least SLOT from that
        column's islands: moved out along beside's x by the least offset that leaves SLOT between them (a slot is cut
        there). What joins it bends to suit.
        """
        least, most = 0.0, 0.0
        if self.gap(column, beside) < SLOT:
            most = SLOT
            while self.gap(column, beside, most) < SLOT:
                least, most = most, 2 * most
            while most - least > 1e-6:
                middle = (least + most) / 2
                least, most = (middle, most) if self.gap(column, beside, middle) < SLOT else (least, middle)
        pose = self.poses[beside]
        outwards = (pose([(1.0, 0)])[0] - pose([(0.0, 0)])[0]) * self.x_sign(beside, key_id(column, self.rows[column][0]))
        for row in self.rows[column]:
            key_pose = self.poses[key_id(column, row)]
            key_pose.offset = key_pose.offset + most * outwards


# ---------------------------------------------------------------- necks
DIGITS = 9  # decimals (mm, rad) that where two keys are from each other is rounded to before a bend is measured
BENDS_KEPT = 100000  # the most bends that NECK_BENDS and BRIDGE_BENDS hold; then they start again
NECK_BENDS = {}  # neck_bend by where the back key is from the front one: the board and the layout measure the same
# necks again, and a column that moves as a whole keeps its necks


@functools.cache
def neck_ends(side):
    """Where a neck is held at its ends on that side's board, in the keys' y: at the back of the front key's island and
    at the front of the back key's, as far in as the first pads within its width (bare_depth)."""
    copper, half = board_copper(side), NECK_WIDTH / 2
    return ISLAND_NORTH - bare_depth(copper, 1, -half, half, 1), ISLAND_SOUTH + bare_depth(copper, -1, -half, half, 1)


def neck_bend(side, frame_a, frame_b):
    """How the neck between two keys of a column bends on that side's board, between the pads that hold its ends
    (neck_ends, flex_layout.strip_bend), and a's frame in the axes of the neck's front key: (StripBend, frame).
    Measured from the front key, with where the back key is from it rounded to DIGITS, so that either key's view, and
    the same place, always give the same bend to the last digit: the layout's limits and the checks agree.
    """
    relative = np.linalg.inv(np.asarray(frame_a, float)) @ np.asarray(frame_b, float)
    a_in_front = relative[1, 3] > 0
    back = np.round(relative if a_in_front else np.linalg.inv(relative), DIGITS)
    ends = neck_ends(side)
    key = back.tobytes(), ends
    if key not in NECK_BENDS:
        if len(NECK_BENDS) >= BENDS_KEPT:
            NECK_BENDS.clear()
        NECK_BENDS[key] = strip_bend(back, (0.0, ends[0]), (0.0, ends[1]), (0.0, 1.0), NECK_WIDTH)
    return NECK_BENDS[key], (np.eye(4) if a_in_front else back)


BRIDGE_BENDS = {}  # bridge_bend by all that it depends on, as NECK_BENDS


def bridge_bend(relative, sign, y_a, y_b, width, free):
    """How a bridge from key a's side (x sign `sign`, at y_a) to key b's (at y_b) bends and twists; relative: b's frame
    in a's axes, rounded to DIGITS as neck_bend does; free: how far into a's island and into b's it bends
    (flex_layout.strip_bend).
    """
    start, end = bridge_held(sign, round(y_a, DIGITS), round(y_b, DIGITS), free)
    relative = np.round(relative, DIGITS)
    key = relative.tobytes(), sign, start, end, width
    if key not in BRIDGE_BENDS:
        if len(BRIDGE_BENDS) >= BENDS_KEPT:
            BRIDGE_BENDS.clear()
        BRIDGE_BENDS[key] = strip_bend(relative, start, end, (sign, 0.0), width)
    return BRIDGE_BENDS[key]


def bridge_held(sign, y_a, y_b, free):
    """Where a bridge from key a's side (x sign `sign`, at y_a) to key b's (at y_b) is held, each in its key's axes, as
    far into the islands as `free` says (bridge_free)."""
    return (island_edge(sign) - sign * free[0], y_a), (island_edge(-sign) + sign * free[1], y_b)


def bridge_free(side, sign, y_a, y_b, width):
    """How far into key a's island and into key b's a bridge really bends: to the pads that hold it (bridge_root)."""
    return [bridge_root(side, s, y, width / 2)[1] for s, y in ((sign, y_a), (-sign, y_b))]


def two_keys(frames):
    """A KeyTree of only two keys, by their boards' frames: where a bridge between them goes (KeyTree.bridge_ends)."""
    tree = KeyTree.__new__(KeyTree)
    tree.frames = frames
    return tree


def bridge_kappa(side, frames, a, b, place, width):
    """How tightly the bridge that leaves key a at `place` for key b bends (rad/mm), with its twist, on that side's
    board, as add_bridge measures it: as far into both islands as the pads that hold it leave free (bridge_free).
    frames: that board's frames of both keys.
    """
    sign, y_a, y_b, relative = two_keys(frames).bridge_ends(a, b, place, width)
    free = bridge_free(side, sign, y_a, y_b, width)
    return bridge_bend(relative, sign, y_a, y_b, width, free).surface_kappa()


def bridge_width(a, b):
    """The width of the bridge between these two keys' columns (BRIDGES)."""
    return next(width for pair, width in BRIDGES.items() if (pair[0][1], pair[1][1]) == (a[1], b[1]))


def bridge_places(plates, a, b):
    """The places where a bridge can leave key a for key b, in a's y: every BRIDGE_PLACES along a's side, where
    bridge_ends moves it, if no more of its width sticks out past the end of a's island than BRIDGE_OVERHANG (past b's,
    bridge_ends sees to that).
    """
    width = bridge_width(a, b)
    most = BRIDGE_OVERHANG * width
    front, back = ISLAND_SOUTH + width / 2 - most, ISLAND_NORTH - width / 2 + most
    tree = two_keys(plates_on('L', plates, a, b))
    places = set()
    for step in range(math.ceil(front / BRIDGE_PLACES), math.floor(back / BRIDGE_PLACES) + 1):
        y_a = round(tree.bridge_ends(a, b, step * BRIDGE_PLACES, width)[1], DIGITS)  # one place for all moved to it
        if overhang(y_a, width) <= most + 10.0**-DIGITS:
            places.add(y_a)
    return sorted(places)


def bridge_place(side, plates, a, b):
    """Where the bridge from key a to key b leaves a on that side's board, of its bridge_places, and how tightly it
    bends there (rad/mm): the place nearest the middle of a's side, unless it bends more than BEND_MAX there; only then
    where it bends least. A place counts as the tightest of itself and of those BRIDGE_PLACES to both sides of it: a pad
    beside a bridge's end can hold it, so that half a millimetre along the key changes its bend a lot.
    """
    frames, width = plates_on(side, plates, a, b), bridge_width(a, b)

    @functools.cache
    def kappa(place):
        return max(bridge_kappa(side, frames, a, b, place + step * BRIDGE_PLACES, width) for step in (-1, 0, 1))

    # none left if the keys moved past each other since the pair was chosen: bridge_ends keeps the bridge on b then
    places = bridge_places(plates, a, b) or [0.0]
    place = min(places, key=abs)
    if kappa(place) > BEND_MAX:
        place = min(places, key=kappa)
    return place, kappa(place)


def plates_on(side, plates, *keys):
    """The frames of these keys' boards on that side."""
    return {key: pcb_frame(plates[key], side) for key in keys}


def pair_kappa(plates, pair):
    """How tightly a bridge between these two keys bends, on the board where it bends more, each at its
    bridge_place."""
    return max(bridge_place(side, plates, *pair)[1] for side in 'LR')


def better_pair(plates, pairs, now):
    """The two keys that the bridge between the keys `now` (its usual ones, BRIDGES) joins: those, unless it bends more
    than BEND_MAX between them or has no room there on both boards (board_room); only then, of those and the others of
    the same columns, the two between which it bends least and has room. So the bridge, and the board with it, moves
    only where it must. plates: the well keys' frames; pairs: what the bridges join.
    """

    def has_room(pair):
        room = board_room(plates, [pair if joined == now else joined for joined in pairs])
        return min(value for (part, _), value in room.items() if part == joint_name('bridge', *pair)) >= 0

    found = now
    if pair_kappa(plates, now) > BEND_MAX or not has_room(now):
        columns = [[key for key in plates if key[1] == end[1]] for end in now]
        reached = [pair for pair in itertools.product(*columns) if pair == now or bridge_places(plates, *pair)]
        ranked = (pair for _, pair in sorted((pair_kappa(plates, pair), pair) for pair in reached))
        found = next((pair for pair in ranked if has_room(pair)), now)
    return found


def layout_pairs(layout):
    """The keys that the bridges of a layout (keyframes.json) join: its `bridges`, or the usual ones (BRIDGES)."""
    return [tuple(pair) for pair in layout.get('bridges', BRIDGES)]


def neck_kappa(side, frame_a, frame_b):
    """How tightly the neck between two keys of a column bends on that side's board (rad/mm), with its twist
    (StripBend.surface_kappa), at the length the board gives it. The board (add_neck), the layout's limit and the
    settings' check all take it from here.
    """
    return neck_bend(side, frame_a, frame_b)[0].surface_kappa()


def joint_kappa(a, b, plate_a, plate_b, pairs):
    """How tightly the board between two well keys bends (rad/mm), on the left or the right board, whichever is
    tighter: the boards are not mirror images, as the islands and the bridges' ends are not symmetric. None if
    no neck or bridge joins the keys. plate_a, plate_b: the keys' frames (the left half's, as in keyframes.json);
    pairs: what the bridges join (layout_pairs).
    """
    kappa = None
    same_column, rows_apart = a[1] == b[1], abs(int(a[3]) - int(b[3]))
    bridge = [pair for pair in ((a, b), (b, a)) if pair in pairs]
    if same_column and rows_apart == 1:
        kappa = max(neck_kappa(side, pcb_frame(plate_a, side), pcb_frame(plate_b, side)) for side in 'LR')
    elif bridge:
        plates = {a: plate_a, b: plate_b}
        width = bridge_width(*bridge[0])
        kappa = max(
            bridge_kappa(side, plates_on(side, plates, a, b), *bridge[0], bridge_place(side, plates, *bridge[0])[0],
                         width)
            for side in 'LR'
        )
    return kappa


COLUMN_NAMES = ('outer column', 'Q column', 'W column', 'E column', 'R column', 'T column', 'inner column')
ROW_NAMES = ('number-row', 'Q-row', 'A-row', 'Z-row', 'bottom-row')
KEY_NAMES = (  # by column and row, as on the keymap (firmware/config/); the inner column's by the keys beside them
    ('=', 'Tab', 'Esc', 'Shift', 'Fn'),
    ('1', 'Q', 'A', 'Z', '`'),
    ('2', 'W', 'S', 'X', 'Caps'),
    ('3', 'E', 'D', 'C', 'Left'),
    ('4', 'R', 'F', 'V', 'Right'),
    ('5', 'T', 'G', 'B'),
    ('inner key beside 5', 'inner key beside T', 'inner key beside G'),
)


def key_name(key):
    """A well key in plain words, by its name c<column>r<row>: the Q key, the inner key beside G."""
    name = KEY_NAMES[int(key[1])][int(key[3])]
    return f'the {name}' if name.startswith('inner') else f'the {name} key'


def strip_name(a, b):
    """Where the strip between two well keys is, in plain words: the outer column and the number row first."""
    (column_a, row_a), (column_b, row_b) = sorted((int(key[1]), int(key[3])) for key in (a, b))
    if column_a == column_b:
        name = f'in the {COLUMN_NAMES[column_a]}, between its {ROW_NAMES[row_a]} and {ROW_NAMES[row_b]} keys'
    else:
        name = (
            f'between the {ROW_NAMES[row_a]} key of the {COLUMN_NAMES[column_a]} and the {ROW_NAMES[row_b]} key of'
            f' the {COLUMN_NAMES[column_b]}'
        )
    return name


def radius(kappa):
    """How tightly a strip that bends kappa (rad/mm) bends, for a stop: its radius in mm, rounded down to 0.1 mm, so
    that it never reads as the least radius that it falls short of.
    """
    return math.floor(10 / kappa) / 10


def too_tight(kappa, where, least):
    """How a stop for a board that bends too tightly starts: the radius where it bends kappa (rad/mm), and the least
    radius, that of the bend `least` (rad/mm).
    """
    return (
        f'the key-well board bends to a radius of {radius(kappa):.1f} mm {where}, but {1 / least:.1f} mm is'
        ' the least'
    )


def listed(names, conjunction):
    """Names in a sentence: a, b and c."""
    return names[0] if len(names) == 1 else f"{', '.join(names[:-1])} {conjunction} {names[-1]}"


def columns_of(keys):
    """The columns of these keys, in a sentence: the Q column or the W column."""
    return listed([f'the {COLUMN_NAMES[column]}' for column in sorted({int(key[1]) for key in keys})], 'or')


def columns_hint(*keys):
    """What to change where parts of the board under these keys come too close: the [well] settings of their columns."""
    return f'change the [well] settings of {columns_of(keys)}'


def check_bends(tree):
    """Necks and bridges that bend more than BEND_MAX: the key layout (tools/assets.py inputs) refuses those."""
    for joint in tree.joints:
        kappa = joint.info.get('kappa')
        if kappa is not None and kappa > BEND_MAX:
            advice = ''
            if kappa <= BOARD_BENDS['tight']:
                advice = f'set board_bend = "tight" in [case], which allows {1 / BOARD_BENDS["tight"]:.1f} mm, or '
            yield (
                f'{too_tight(kappa, strip_name(joint.a, joint.b), BEND_MAX)}{bend_setting(BOARD_BEND)}: {advice}make'
                ' the key layout again (python tools/assets.py inputs), which says what to change'
            )


FRONT_BEND_MAX = BOARD_BENDS['tight']  # the tightest the board in front of the bottom row may bend, rad/mm


def check_front_bend(kappa, pieces):
    """The board in front of the bottom row, its loops and the spine with its branch as one piece, which has no curve
    of its own, bends no tighter than FRONT_BEND_MAX away from the slots' ends and the inner corners. kappa: its
    tightest bend (rad/mm); pieces: the loops (a, b) and the spine's branch (BRANCH_KEY, STRIP) that hold a part of it
    which bends more (strip_place.front_bend). The stop names them, by the bottom keys that they join, or else the spine.
    """
    if kappa > FRONT_BEND_MAX:
        keys = sorted(
            (next(key for key in piece if key not in (STRIP_KEY, STRIP)) for piece in pieces), key=lambda key: key[1]
        )
        names = [
            f'the branch of the spine from {key_name(key)}'
            if key == BRANCH_KEY
            else f'the loop from {key_name(key)} to {key_name(STRIP_KEY)}'
            for key in keys
        ]
        if names:
            where = f'in {names[0]}' if len(names) == 1 else f"where {listed(names, 'and')} meet"
        else:
            where = f'in the spine between {key_name(STRIP_KEY)} and the connector strip'
        yield (
            f'{too_tight(kappa, f"in front of the bottom row, {where}", FRONT_BEND_MAX)}: change well.height, well.tilt'
            f' or well.curve of {columns_of(keys or [STRIP_KEY])}'
        )


def arm_bend(layout):
    """How tightly the arm to the inner column bends (rad/mm), as the board in front of the bottom row is measured
    (strip_place.plate_bends): the arm is loose, as the case has it (board_layouts.BentBoard), and takes the shape that
    bends it the least between the islands that hold it; its tightest bend over the points within its width of its
    middle line. None for a board without the inner column. layout: the board's (layout_document).
    """
    arm = next((joint for joint in layout['joints'] if joint['kind'] == 'arm'), None)
    kappa = None
    if arm is not None:
        boards, place = case_module('board_layouts'), case_module('strip_place')
        frames = {key: np.asarray(entry['M'], float) for key, entry in layout['keys'].items()}
        nodes, bends = place.plate_bends(boards.BentBoard(layout, frames, place.GRID))
        held = shapely.dwithin(LineString(arm['path']), shapely.points(nodes), arm['wid'] / 2)
        kappa = float(bends[held].max(initial=0.0))
    return kappa


def check_arm_bend(layout):
    """The arm to the inner column, if it bends more than BEND_MAX (arm_bend): its kappa is in the layout."""
    for joint in layout['joints']:
        if joint['kind'] == 'arm' and joint['kappa'] > BEND_MAX:
            where = f"in the arm from {key_name(joint['A'])} to {key_name(joint['B'])}"
            yield (
                f"{too_tight(joint['kappa'], where, BEND_MAX)}{bend_setting(BOARD_BEND)}:"
                f" {columns_hint(joint['A'], joint['B'])}"
            )


def tightest_bend(tree):
    """The neck or bridge that bends the most: (kappa, a, b)."""
    return max((joint.info['kappa'], joint.a, joint.b) for joint in tree.joints if 'kappa' in joint.info)


def well_joints(keys, pairs):
    """The necks and bridges between these well keys: (a, b), as the board joins them."""
    joints = []
    for column in COLUMNS:
        rows = sorted(int(key[3]) for key in keys if key[1] == str(column))
        joints += [(key_id(column, row), key_id(column, row + 1)) for row in rows[:-1] if row + 1 in rows]
    return joints + [pair for pair in pairs if set(pair) <= set(keys)]


def bend_hint(a, b):
    """What lets the strip between two well keys bend less: the [well] settings of their column or columns."""
    columns = sorted({int(a[1]), int(b[1])})
    names = [COLUMN_NAMES[column] for column in columns]
    if len(columns) == 1:  # a neck
        hint = f'set a larger well.row_gap or a smaller well.curve of the {names[0]}'
    else:  # a bridge: it joins a key of each column that stand side by side
        hint = (
            f'change well.offset, well.height or well.roll of the {names[0]} or the {names[1]}, or well.column_gap'
            ' between them, so that a key of each stands beside the other'
        )
    return hint


def layout_plates(keyframes, columns):
    """From keyframes.json: the frames of the well keys of these columns (the left half's), and what the bridges join
    (layout_pairs). columns: those the boards have (outer_column, inner_column).
    """
    with open(keyframes) as f:
        layout = json.load(f)
    plates = {
        key['id']: np.array(key['matrix'], float)
        for key in layout['keys']
        if key['id'][0] == 'c' and int(key['id'][1]) in columns
    }
    return plates, layout_pairs(layout)


def layout_bend_problems(keyframes, columns, bend):
    """For tools/assets.py inputs, in a few seconds, from keyframes.json: the necks and bridges of the key-well boards
    that bend more than board_bend `bend` allows, and a line about the tightest of all, or None
    (flex_layout.bend_note). columns: those the boards have (outer_column, inner_column).
    """
    plates, pairs = layout_plates(keyframes, columns)
    kappa_max = BOARD_BENDS[bend]
    problems, tightest = [], (0.0, None, None)
    for a, b in well_joints(plates, pairs):
        kappa = joint_kappa(a, b, plates[a], plates[b], pairs)
        tightest = max(tightest, (kappa, a, b))
        if kappa > kappa_max:
            problems.append(f'{too_tight(kappa, strip_name(a, b), kappa_max)}{bend_setting(bend)}: {bend_hint(a, b)}')
    kappa, a, b = tightest
    return problems, bend_note('key-well board', kappa, strip_name(a, b))


def layout_board_problems(keyframes, columns):
    """For tools/assets.py inputs, from keyframes.json: all that keeps the key-well boards from being made but a neck
    or bridge that bends too tightly (layout_bend_problems), on both boards, as build checks them (checked_board). The
    islands are whole: build cuts some back beside the case's steps (island_cuts), for the applied layout only.
    columns: those the boards have (outer_column, inner_column).
    """
    plates, pairs = layout_plates(keyframes, columns)
    turns = strip_turns(plates, pairs)
    problems = []
    for side in 'LR':
        problems += checked_board(KeyTree(side, plates, pairs), turns[side])[0]['problems']
    return list(dict.fromkeys(problems))  # once, where both boards have the same


# ---------------------------------------------------------------- joint shapes
def shape_neck(tree, joint):
    """A neck: a strip straight from one island to the next in its column."""
    pose_a, pose_b = tree.poses[joint.a], tree.poses[joint.b]
    b_is_south = position_in(tree.frames[joint.a], tree.frames[joint.b])[1] < 0
    if b_is_south:
        y_a, y_b, inwards = ISLAND_SOUTH, ISLAND_NORTH, OVERLAP
    else:
        y_a, y_b, inwards = ISLAND_NORTH, ISLAND_SOUTH, -OVERLAP
    half = NECK_WIDTH / 2
    points = np.r_[
        pose_a([(-half, y_a + inwards), (half, y_a + inwards)]),
        pose_b([(half, y_b - inwards), (-half, y_b - inwards)]),
    ]
    back, front = neck_ends(tree.side)
    held_a, held_b = (front, back) if b_is_south else (back, front)
    joint.info['gap'] = float(np.linalg.norm(pose_a([(0, held_a)])[0] - pose_b([(0, held_b)])[0]))  # what of it bends
    joint.shape = Polygon(points).convex_hull


def bare_depth(copper, sign, low, high, axis=0):
    """How far in from an island's edge, between two places along it, the board bends with a joint that leaves it
    there: to the first pad of the key's parts, which holds it flat (copper: board_copper), at most RELIEF_DEPTH; below
    0 where a pad reaches past the edge, as the socket's pad in the ear does past the island's side. axis 0: the side
    toward x sign `sign`, low and high in y; axis 1: the back end (sign 1) or the front end, low and high in x. Necks
    and bridges are both free as far as this says (neck_ends, bridge_root).
    """
    edge = island_edge(sign) if axis == 0 else (ISLAND_NORTH if sign > 0 else ISLAND_SOUTH)
    inner, outer = sorted((edge - RELIEF_DEPTH * sign, edge + RELIEF_DEPTH * sign))
    box = shapely.box(inner, low, outer, high) if axis == 0 else shapely.box(low, inner, high, outer)
    held = copper.intersection(box)
    reach = held.bounds[2 + axis] if sign > 0 else held.bounds[axis]  # the pad that reaches furthest out
    return RELIEF_DEPTH if held.is_empty else sign * (edge - reach)


def bridge_root(side, sign, bridge_y, half_width):
    """The slots in an island beside the end of a bridge (in the key's axes), and how far into the island the bridge
    bends with them (bare_depth). Slots only where they let more of it bend: where a slot cuts the bridge's root off
    from a pad beside it that holds the island's side flat nearer to its edge than any pad behind the root does. None
    where a pad is in its way, or where the bridge reaches past the island's end.
    """
    copper, edge = board_copper(side), island_edge(sign)
    x0, x1 = sorted(((EAR_EAST if sign > 0 else edge) + 0.6 * sign, edge - RELIEF_DEPTH * sign))
    south, north = bridge_y - half_width, bridge_y + half_width
    slots = {}
    if south > ISLAND_SOUTH:
        slots['south'] = shapely.box(x0, south - SLOT, x1, south)
    if north < ISLAND_NORTH:
        slots['north'] = shapely.box(x0, north, x1, north + SLOT)
    slots = {end: slot for end, slot in slots.items() if slot.distance(copper) >= EDGE_GAP}

    def freed(ends):
        """bare_depth of what bends with the bridge: up to its slots at these ends, else to the island's end."""
        return bare_depth(
            copper, sign, south if 'south' in ends else ISLAND_SOUTH, north if 'north' in ends else ISLAND_NORTH
        )

    for end in list(slots):
        if freed(slots) < freed(slots.keys() - {end}) + 1e-3:
            del slots[end]
    return list(slots.values()), freed(slots)


def shape_bridge(tree, joint):
    """Shape a bridge. Returns its relief slots."""
    info = joint.info
    pose_a, pose_b = tree.poses[joint.a], tree.poses[joint.b]
    sign, y_a, y_b = info['sx'], info['ya'], info['yb']
    edge_a, edge_b = island_edge(sign), island_edge(-sign)
    root_a, root_b = edge_a - OVERLAP * sign, edge_b + OVERLAP * sign
    half = info['wid'] / 2
    points = np.r_[
        pose_a([(root_a, y_a - half), (root_a, y_a + half)]),
        pose_b([(root_b, y_b + half), (root_b, y_b - half)]),
    ]
    joint.shape = Polygon(points).convex_hull

    held_a, held_b = bridge_held(sign, y_a, y_b, info['free'])
    info['gap'] = float(np.linalg.norm(pose_a([held_a])[0] - pose_b([held_b])[0]))  # what of it bends (bridge_free)
    ends = (pose_a, sign, y_a), (pose_b, -sign, y_b)
    return [pose.place(slot) for pose, s, y in ends for slot in bridge_root(tree.side, s, y, half)[0]]


def strip_along(path, width):
    return LineString(path).buffer(width / 2, cap_style=2, join_style=2)


def loop_leg_x(tree, loop, key):
    """x of a loop's leg in the axes of one of its keys (LOOPS)."""
    a, b = loop
    other, leg = (b, LOOPS[loop].leg_a) if key == a else (a, LOOPS[loop].leg_b)
    return -tree.x_sign(key, other) * leg


def shape_loop(tree, joint):
    """A U: out from the front of island a, across, and back into island b."""
    loop = joint.a, joint.b
    x_a, x_b = (loop_leg_x(tree, loop, key) for key in loop)
    root = ISLAND_SOUTH + OVERLAP

    def path_at(depth):
        bar = ISLAND_SOUTH - depth
        return np.r_[
            tree.poses[joint.a]([(x_a, root), (x_a, bar)]),
            tree.poses[joint.b]([(x_b, bar), (x_b, root)]),
        ]

    path = path_at(LOOPS[loop].depth)
    joint.info.update(path=path.tolist(), flat_len=float(LineString(path).length), wid=LOOP_WIDTH)
    joint.shape = strip_along(path, LOOP_WIDTH).union(strip_along(path_at(LOOP_BACK), LOOP_WIDTH))


def shape_arm(tree, joint):
    """An L: out of the side of c5r3, then back into the front of c6r2, as far out as c6's front lip allows (a slot
    between them): the longer its legs, the less it bends.
    """
    pose_a, pose_b = tree.poses[joint.a], tree.poses[joint.b]
    sign = tree.x_sign(joint.a, joint.b)
    outer, lip_x = c6_lip_x(tree, joint.b)
    start = pose_a([(island_edge(sign) - OVERLAP * sign, ARM_Y)])[0]
    end = pose_b([(lip_x - outer * (LIP_W / 2 + SLOT_BUFFER + ARM_WIDTH / 2), ISLAND_SOUTH + OVERLAP)])[0]
    out_of_a = pose_a([(sign, 0.0)])[0] - pose_a([(0.0, 0.0)])[0]
    out_of_b = pose_b([(0.0, -1.0)])[0] - pose_b([(0.0, 0.0)])[0]
    distance, _ = np.linalg.solve(np.array([out_of_a, -out_of_b]).T, end - start)
    path = np.array([start, start + distance * out_of_a, end])
    joint.info.update(path=path.tolist(), flat_len=float(LineString(path).length), wid=ARM_WIDTH)
    joint.shape = strip_along(path, ARM_WIDTH)


def shape_joints(tree):
    """Shape every joint. Returns the relief slots to cut."""
    slots = []
    for joint in tree.joints:
        if joint.kind == 'neck':
            shape_neck(tree, joint)
        elif joint.kind == 'bridge':
            slots += shape_bridge(tree, joint)
        elif joint.kind == 'loop':
            shape_loop(tree, joint)
        else:
            shape_arm(tree, joint)
    return slots


# ---------------------------------------------------------------- connector strip
@dataclass
class Strip:
    c4_sign: float  # +1 if c4 is in the positive x direction from c3r4 (left half), else -1
    c2_end: float
    c4_end: float
    outline: list  # in the axes of c3r4
    spine_outline: list
    branch_outline: list  # the spine's branch to BRANCH_KEY, in the axes of c3r4
    branch_path: list  # its middle line on the flat board, from the key's island to the strip
    shape: object  # on the flat board
    spine: object  # with its branch
    turn: np.ndarray  # its frame in the case, in the axes of c3r4

    @property
    def south(self):
        return STRIP_NORTH - STRIP_DEPTH

    def off_spine(self):
        """The part of the strip that must not touch the loops."""
        return self.shape.difference(self.spine.buffer(STRIP_GAP))


def spine_slots(tree):
    """What is cut away between the spine and the loops: the notches, and the slot toward c4."""
    cuts = []
    for key, notch_end in NOTCH_END.items():
        cut = shapely.box(SPINE_X, notch_end, NOTCH_X, ISLAND_SOUTH)
        if key == 'c4r4':
            cut = cut.union(shapely.box(SPINE_X, SPINE_SLOT_END, SPINE_X + SLOT, ISLAND_SOUTH))
        cut = shapely.affinity.scale(cut, tree.x_sign(STRIP_KEY, key), 1, origin=(0, 0))
        cuts.append(tree.poses[STRIP_KEY].place(cut).difference(tree.island(key)))
    return cuts


def strip_turns(plates, pairs, cut=None):
    """Where the strip lies in the case on each board, in the axes of c3r4: {side: turn}. It lies where the board in
    front of the bottom row bends the least on the left board (strip_place.best_turn); the right board's is its
    mirror image. plates, pairs: as KeyTree takes them; cut: the left board's islands cut back (cut_rectangles).
    """
    tree = KeyTree('L', plates, pairs, cut)
    strip, lips, _, _, outline_rings = shape_board(tree)
    layout = layout_document('L', tree, strip, lips, outline_rings, [])
    turn = case_module('strip_place').best_turn(layout, ISLAND_SOUTH, strip.south)
    return {'L': turn, 'R': MIRROR_X @ turn @ MIRROR_X}


@functools.lru_cache(maxsize=None)
def made_strip_turns():
    """strip_turns on the boards that are made: the applied layout's, with their islands cut back (island_cuts)."""
    return strip_turns(made_plates(), made_pairs(), cut_rectangles(island_cuts()[0], 'L'))


def make_strip(tree, keep_clear, turn):
    """The strip, as long as STRIP_LENGTH, unless keep_clear (strip_keep_clear) reaches in across the pads of J2 at its
    c2 end: then it ends where keep_clear stops, so that J2, which is placed from that end, keeps its pads as far from
    the board's edge as they are when nothing reaches in.
    """
    c4_sign = tree.x_sign(STRIP_KEY, 'c4r4')
    c4_end = c4_sign * STRIP_C4_END
    c2_end = c4_sign * (STRIP_C4_END - STRIP_LENGTH + strip_end_cut(tree, keep_clear, c4_sign))

    north, south = STRIP_NORTH, STRIP_NORTH - STRIP_DEPTH
    outline = [
        (c2_end, north),
        (c4_end, north),
        (c4_end, south + STRIP_CHAMFER),
        (c4_end - c4_sign * STRIP_CHAMFER, south),
        (c2_end, south),
    ]
    spine_outline = [
        (-SPINE_HALF_WIDTH, SPINE_NORTH),
        (SPINE_HALF_WIDTH, SPINE_NORTH),
        (SPINE_STRIP_HALF_WIDTH, north - OVERLAP),
        (-SPINE_STRIP_HALF_WIDTH, north - OVERLAP),
    ]
    branch_outline = spine_branch(tree, north)
    (x0, top0), (_, bottom), (x1, _), (_, top1) = branch_outline
    pose = tree.poses[STRIP_KEY]
    branch_path = pose([((x0 + x1) / 2, (top0 + top1) / 2), ((x0 + x1) / 2, bottom)]).tolist()
    shape = Polygon(pose(outline))
    spine = Polygon(pose(spine_outline)).union(Polygon(pose(branch_outline)))
    return Strip(c4_sign, c2_end, c4_end, outline, spine_outline, branch_outline, branch_path, shape, spine, turn)


def spine_branch(tree, north):
    """The spine's branch to BRANCH_KEY, in the axes of c3r4: from NOTCH_X out by BRANCH_WIDTH, from the front edge of
    the key's island to the strip's back edge (north), OVERLAP into both.
    """
    toward = tree.x_sign(STRIP_KEY, BRANCH_KEY)
    outline = []
    for x in (toward * NOTCH_X, toward * (NOTCH_X + BRANCH_WIDTH)):
        # the key's y along the line x of c3r4 is linear in c3r4's y: where it is the island's front, OVERLAP into it
        y_key = tree.poses[BRANCH_KEY].inv(tree.poses[STRIP_KEY]([(x, 0.0), (x, 1.0)]))[:, 1]
        top = (ISLAND_SOUTH + OVERLAP - y_key[0]) / (y_key[1] - y_key[0])
        outline += [(x, float(top)), (x, north - OVERLAP)]
    return [outline[0], outline[1], outline[3], outline[2]]


def strip_end_cut(tree, keep_clear, c4_sign):
    """How far keep_clear reaches into the strip from its c2 end, across the pads of J2, in c3r4's x toward c4."""
    end, depth = STRIP_C4_END - STRIP_LENGTH, CONNECTOR_PADS['J2'][1]
    north = STRIP_NORTH - CONNECTOR_Y + depth / 2
    band = [(end, north), (end + CONNECTOR_END_GAP + J2_LENGTH, north)]
    band += [(x, north - depth) for x, _ in reversed(band)]
    pose = tree.poses[STRIP_KEY]
    cut = Polygon(pose([(c4_sign * x, y) for x, y in band])).intersection(keep_clear)
    if cut.is_empty:
        reach = 0.0
    else:
        reach = float(np.max(c4_sign * pose.inv(shapely.get_coordinates(cut))[:, 0])) - end
    return reach


# ---------------------------------------------------------------- lips
def bottom_lip_position(tree, strip, column):
    """Where a column's front lip is: the key, or the strip, and the middle of the edge in its axes."""
    key = key_id(column, tree.rows[column][-1])
    loop = next((loop for loop in LOOPS if key in loop), None)
    x, y = 0.0, ISLAND_SOUTH
    if column in (2, 3):
        # on the strip's front edge
        centre = tree.poses[key]([(0.0, 0.0)])
        key = STRIP
        x = float(tree.poses[STRIP_KEY].inv(centre)[0][0])
        y = strip.south
    elif loop:
        # on its loop's front, in front of its leg
        x = loop_leg_x(tree, loop, key)
        y = ISLAND_SOUTH - LOOPS[loop].depth - LOOP_WIDTH / 2
    elif column == 6:
        # beside the arm
        x = c6_lip_x(tree, key)[1]
    return key, x, y


def c6_lip_x(tree, key):
    """c6's front lip, at the outer corner of key's island, its keep-out flush with the island's side: the side away
    from c5 (+1 or -1 in key's x), and the lip's middle.
    """
    outer = -tree.x_sign(key, ROOT_KEY)
    return outer, island_edge(outer) - outer * (LIP_W / 2 + LIP_KEEP)


def make_lip(tree, column, end, key, x, y, strip):
    """A lip's entry in the layout file. Its points are in the case's coordinates."""
    sign = 1.0 if end == 'top' else -1.0
    west, east = x - LIP_W / 2, x + LIP_W / 2
    inner, outer = y - sign * OVERLAP, y + sign * LIP_OUT
    lip = Polygon([(west, inner), (east, inner), (east, outer), (west, outer)])
    west, east = west - LIP_KEEP, east + LIP_KEEP
    inner, outer = y - sign * LIP_KEEP, y + sign * (LIP_OUT + LIP_KEEP)
    keepout = Polygon([(west, inner), (east, inner), (east, outer), (west, outer)])

    if key == STRIP:
        pose, frame = tree.poses[STRIP_KEY], tree.frames[STRIP_KEY] @ strip.turn
    else:
        pose, frame = tree.poses[key], tree.frames[key]
    centre = frame @ np.array([x, y + sign * LIP_OUT / 2, 0, 1])
    edge = frame @ np.array([x, y + sign * LIP_OUT, 0, 1])
    return {
        'col': column,
        'end': end,
        'key': key,
        'local': [x, y, sign],
        'flat': float_points(pose.place(lip).exterior.coords),
        'keep': float_points(pose.place(keepout).exterior.coords),
        'centre': centre[:3].tolist(),
        'out': (frame[:3, :3] @ [0, sign, 0]).tolist(),
        'along': (frame[:3, :3] @ [1, 0, 0]).tolist(),
        'normal': frame[:3, 2].tolist(),
        'edge': edge[:3].tolist(),
    }


def make_lips(tree, strip):
    lips = []
    for column in (c for c in COLUMNS if tree.rows[c]):
        top_key = key_id(column, tree.rows[column][0])
        lips.append(make_lip(tree, column, 'top', top_key, 0.0, ISLAND_NORTH, strip))
        key, x, y = bottom_lip_position(tree, strip, column)
        lips.append(make_lip(tree, column, 'bottom', key, x, y, strip))
    return lips


# ---------------------------------------------------------------- outline
def strip_keep_clear(islands):
    """What the strip keeps clear of: the islands around it, and a slot."""
    return unary_union([shape for key, shape in islands.items() if key != STRIP_KEY]).buffer(SLOT_BUFFER)


def trim_strip(strip, keep_clear):
    """Cut the strip's corners back from the islands around it (strip_keep_clear)."""
    strip.shape = strip.shape.difference(keep_clear)


def trim_joints(tree, strip, lip_shapes):
    """Cut a slot between each joint and anything that it must not touch."""
    ears = [tree.poses[key].place(ear_outline()) for key in tree.frames]
    strip_off_spine = strip.off_spine()
    for joint in tree.joints:
        if joint.kind != 'neck':
            avoid = [shape for shape in ears + lip_shapes if not shape.intersects(joint.shape)]
            avoid.append(strip_off_spine)
            trimmed = joint.shape.difference(unary_union(avoid).buffer(SLOT_BUFFER))
            if trimmed.area < joint.shape.area - 1e-6:
                joint.info['trimmed'] = round(joint.shape.area - trimmed.area, 3)
                joint.shape = trimmed


# ---------------------------------------------------------------- islands beside the case's steps
# Where the case steps down from a key's column to its neighbour, the step's face may not stand far enough out to keep
# the case's cover over the key's board: then its island and its ear come in from their edge that faces the step, as
# far as the case's rule asks (case/generator/case_steps.py board_trims, with the case's default settings). They never
# come nearer than EDGE_GAP to the copper of the key's parts.
def board_copper(side):
    """The pads of a key's parts on the side's board, in its own axes (shapely): from well_<side>.kicad_pcb. Every key's
    parts lie alike (PLACES), so those on its first socket's key's island; the socket is at the key's
    middle, turned 180 degrees.
    """
    return _board_copper(os.path.join(HERE, f'well_{side}.kicad_pcb'))


@functools.lru_cache(maxsize=None)
def _board_copper(path):
    with open(path) as f:
        tokens = re.findall(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+', f.read())
    stack = [[]]
    for token in tokens:
        if token == '(':
            stack.append([])
        elif token == ')':
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(token.strip('"'))

    def items(node, name):
        return [item for item in node if isinstance(item, list) and item and item[0] == name]

    def turned(x, y, degrees):  # KiCad's angles turn counter-clockwise on its screen, whose y points down
        a = math.radians(-degrees)
        return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)

    pads, socket = [], None
    for footprint in items(stack[0][0], 'footprint'):
        at = items(footprint, 'at')[0]
        x, y, angle = float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0
        reference = [item[2] for item in items(footprint, 'property') if item[1] == 'Reference'][0]
        if socket is None and reference.startswith('SW'):
            socket = x, y, angle
        for pad in items(footprint, 'pad'):
            pad_at, size = items(pad, 'at')[0], items(pad, 'size')[0]
            dx, dy = turned(float(pad_at[1]), float(pad_at[2]), angle)
            w, h, pad_angle = float(size[1]), float(size[2]), float(pad_at[3]) if len(pad_at) > 3 else 0.0
            pads.append([(x + dx + a, y + dy + b) for a, b in (turned(u * w / 2, v * h / 2, pad_angle)
                                                              for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)))])
    x0, y0, angle = socket
    a = math.radians(angle - 180)
    to_key = np.array([[math.cos(a), -math.sin(a)], [-math.sin(a), -math.cos(a)]])  # flat y points up
    island = island_outline()
    return unary_union([pad for pad in (Polygon((np.array(pad) - (x0, y0)) @ to_key.T) for pad in pads)
                        if pad.intersects(island)])


def key_boards(key):
    """A key's boards as case_steps.layout_step takes them, as they lie under the left half's key: the rectangles of the
    left and the right board (island_rectangles), the boards' middle and half thickness, and their copper
    (board_copper; the right board's mirrored too) with the least gap an edge keeps to it.
    """
    mirrored = shapely.affinity.scale(board_copper('R'), -1, 1, origin=(0, 0))
    return (island_rectangles('L'), island_rectangles('R')), Z_MID, PCB_T / 2, (board_copper('L'), mirrored, EDGE_GAP)


@functools.lru_cache(maxsize=None)
def island_cuts():
    """case_steps.board_trims at every step of the well (case_steps.layout_step), with the case's default settings:
    {key: [(side, (cuts of the left board's rectangles, of the right's))]}, in the left half's key axes, side +1 or -1
    in x; and the problems: a cut nearer than EDGE_GAP to copper (case_steps.trim_rooms).
    """
    case_keys = case_module('case_keys')  # the keys as the case sees them
    case_steps = case_module('case_steps')  # the case's steps (and their rule for the boards)
    envelopes = case_module('envelopes')  # the keycaps
    plates = made_plates()
    keys = [key for key in case_keys.layout_keys(os.path.join(CASE_DATA, 'keyframes.json')) if key['id'] in plates]
    rule = case_steps.rule({})
    cuts, problems = {}, []
    for column in range(min(int(key['id'][1]) for key in keys), max(int(key['id'][1]) for key in keys)):
        left, right = ([key for key in keys if key['id'][1] == str(c)] for c in (column, column + 1))
        step = case_steps.layout_step(rule, left, right, envelopes.WELL_PROFILE, key_boards)
        if step is not None:
            _, high, _, _, side, found, _ = step
            for key, s in zip(high.keys, side):
                cuts.setdefault(key['id'], []).append((s, found[key['id']]))
            for key, room in case_steps.trim_rooms(found, high.keys, key_boards, side).items():
                if room < 0:
                    problems.append(f'the island of {key_name(key)} is cut back to within {EDGE_GAP + room:.2f} mm'
                                    ' of its copper for the step beside it')
    return cuts, problems


def made_boards(key):
    """key_boards, with the islands as the boards were made (layout_<side>.json: cut back by island_cuts)."""
    found = {}
    for side in ('L', 'R'):
        with open(os.path.join(HERE, f'layout_{side}.json')) as f:
            found[side] = {kid: v['rectangles'] for kid, v in json.load(f)['keys'].items() if v.get('rectangles')}
    return boards_cut(key, found)


PLANNED_CUTS = {}  # planned_boards' cut islands, by side


def planned_boards(key):
    """key_boards, with the islands as the boards are made for the applied layout (island_cuts): made_boards once
    the boards are made again for it."""
    if not PLANNED_CUTS:
        cuts = island_cuts()[0]
        PLANNED_CUTS.update({side: cut_rectangles(cuts, side) for side in ('L', 'R')})
    return boards_cut(key, PLANNED_CUTS)


def boards_cut(key, cut):
    """key_boards, with a key's islands cut back where cut has them: {side: {key: rectangles in its board's axes}}."""
    (left, right), z_mid, half, copper = key_boards(key)
    made = []
    for side, rectangles in (('L', left), ('R', right)):
        found = cut[side].get(key['id'])
        if found is not None and side == 'R':  # under the left half's key
            found = [(-x1, y0, -x0, y1) for x0, y0, x1, y1 in found]
        made.append(rectangles if found is None else [tuple(r) for r in found])
    return tuple(made), z_mid, half, copper


def cut_rectangles(cuts, side):
    """The islands that island_cuts cuts back, on the side's board, in its own axes: {key: rectangles}."""
    board = 0 if side == 'L' else 1
    found = {}
    for key, steps in cuts.items():
        rectangles = island_rectangles(side)  # as they lie under the left half's key
        for s, board_cuts in steps:
            rectangles = [(x0, y0, x1 - c, y1) if s > 0 else (x0 + c, y0, x1, y1)
                          for (x0, y0, x1, y1), c in zip(rectangles, board_cuts[board])]
        if any(c > 0 for _, board_cuts in steps for c in board_cuts[board]):
            if side == 'R':  # back into the right board's own axes
                rectangles = [(-x1, y0, -x0, y1) for x0, y0, x1, y1 in rectangles]
            found[key] = [tuple(float(v) for v in r) for r in rectangles]
    return found


# ---------------------------------------------------------------- checks
def too_close(distance, minimum=SLOT):
    return distance < minimum - 1e-3


def island_gaps(tree, islands):
    """How far apart the islands of every two keys are that no joint joins (a slot is cut between them): {(a, b):
    mm}.
    """
    joined = {frozenset((joint.a, joint.b)) for joint in tree.joints}
    return {
        (a, b): islands[a].distance(islands[b])
        for a, b in itertools.combinations(islands, 2)
        if frozenset((a, b)) not in joined
    }


def check_islands(tree, islands):
    for (a, b), distance in island_gaps(tree, islands).items():
        if too_close(distance):
            yield (
                f'the islands of {key_name(a)} and {key_name(b)} are only {distance:.2f} mm apart, but {SLOT:.1f} mm is'
                f' the least: {columns_hint(a, b)}'
            )


def board_room(plates, pairs):
    """How much room the boards have where moving keys can take it, on the left or the right board, whichever has
    less, as build shapes them and check_joints and check_connectors measure them: {(part, what): mm}, below 0 too
    little. How much further than SLOT each bridge, loop and arm is from the island of every other key: (joint,
    'island ' + key); the islands of two keys that no joint joins from each other (check_islands): ('island ' + a,
    'island ' + b); how much further than EDGE_GAP the pads of J1 and J2 are inside the outline: (connector, 'board
    edge'). plates: the well keys' frames (the left half's, as in keyframes.json); pairs: what the bridges join
    (layout_pairs).
    """
    room = {}
    for side in 'LR':
        tree = KeyTree(side, plates, pairs)
        strip, lips, islands, outline, outline_rings = shape_board(tree)
        found = {
            (joint.name, 'island ' + key): joint.shape.distance(island) - SLOT
            for joint in tree.joints
            for key, island in islands.items()
            if joint.kind != 'neck' and key not in (joint.a, joint.b)
        }
        found.update((('island ' + a, 'island ' + b), gap - SLOT) for (a, b), gap in island_gaps(tree, islands).items())
        found.update(((name, 'board edge'), value) for name, value in connector_room(tree, strip, outline).items())
        for name, value in found.items():
            room[name] = min(room.get(name, np.inf), value)
    return room


def check_joints(tree, islands):
    for joint in tree.joints:
        for key, island in islands.items():
            distance = joint.shape.distance(island)
            if key not in (joint.a, joint.b) and too_close(distance):
                yield (
                    f'{joint.words} comes within {distance:.2f} mm of the island of {key_name(key)}, but {SLOT:.1f} mm'
                    f' is the least: {columns_hint(joint.a, joint.b, key)}'
                )


def lip_name(lip):
    """A lip in plain words: the front lip of the ` key, the back lip of the 1 key."""
    end = 'back' if lip['end'] == 'top' else 'front'
    return f"the {end} lip of {'the connector strip' if lip['key'] == STRIP else key_name(lip['key'])}"


def check_lips(tree, islands, strip, lips):
    for lip in lips:
        key, name = lip['key'], lip_name(lip)
        keepout = Polygon(lip['keep'])
        holder = STRIP_KEY if key == STRIP else key  # the key whose column moves the lip
        for other, island in islands.items():
            distance = keepout.distance(island)
            if other != key and distance < LIP_CLEARANCE:
                yield (
                    f'{name} comes within {distance:.2f} mm of the island of {key_name(other)}:'
                    f' {columns_hint(holder, other)}'
                )
        for joint in tree.joints:
            distance = keepout.distance(joint.shape)
            if key not in (joint.a, joint.b) and distance < LIP_CLEARANCE:
                yield (
                    f'{name} comes within {distance:.2f} mm of {joint.words}:'
                    f' {columns_hint(holder, joint.a, joint.b)}'
                )
        distance = keepout.distance(strip.shape)
        if key != STRIP and distance < LIP_CLEARANCE:
            yield f'{name} comes within {distance:.2f} mm of the connector strip: {columns_hint(holder)}'


def check_strip(tree, islands, strip):
    spine = f'the spine between {key_name(STRIP_KEY)} and the connector strip'
    for key, island in islands.items():
        if key != STRIP_KEY:
            for name, shape in (('the connector strip', strip.shape), (spine, strip.spine)):
                distance = shape.distance(island)
                if too_close(distance) and not (shape is strip.spine and key == BRANCH_KEY):
                    yield (
                        f'{name} comes within {distance:.2f} mm of the island of {key_name(key)}:'
                        f' {columns_hint(STRIP_KEY, key)}'
                    )
    # the spine's branch starts on the front edge of its key's island
    top = tree.poses[BRANCH_KEY].inv(tree.poses[STRIP_KEY]([strip.branch_outline[0], strip.branch_outline[3]]))[:, 0]
    if top.min() < ISLAND_WEST or top.max() > ISLAND_EAST:
        yield (
            f'the branch of the spine misses the front of the island of {key_name(BRANCH_KEY)}:'
            f' {columns_hint(STRIP_KEY, BRANCH_KEY)}'
        )
    # the strip may touch the loops only through the spine
    off_spine = strip.off_spine()
    for joint in tree.joints:
        if joint.kind == 'loop':
            distance = off_spine.distance(joint.shape)
            close = distance < STRIP_GAP - 0.01
        else:
            distance = strip.shape.distance(joint.shape)
            close = too_close(distance)
        if close:
            yield (
                f'the connector strip comes within {distance:.2f} mm of {joint.words}:'
                f' {columns_hint(STRIP_KEY, joint.a, joint.b)}'
            )


def connector_room(tree, strip, outline):
    """How much further than EDGE_GAP the pads of J1 and J2 are inside the outline: {connector: mm}, below 0 too
    near the edge or past it.
    """
    room = {}
    for name, (x, y) in strip_parts({'strip': strip_document(strip)}).items():
        along, across = CONNECTOR_PADS[name]
        corners = [(x + along * u / 2, y + across * v / 2) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        pads = Polygon(tree.poses[STRIP_KEY](corners))
        outside = pads.difference(outline)
        if outside.is_empty:
            inside = outline.boundary.distance(pads)
        else:
            inside = -max(outline.distance(Point(point)) for point in shapely.get_coordinates(outside))
        room[name] = inside - EDGE_GAP
    return room


def check_connectors(tree, strip, outline):
    for name, room in connector_room(tree, strip, outline).items():
        if too_close(room + EDGE_GAP, EDGE_GAP):  # the layout moves keys until the room is 0, not past it
            yield (
                f"the pads of the connector {name} come within {room + EDGE_GAP:.2f} mm of the board's edge:"
                f' {columns_hint(STRIP_KEY)}'
            )


# ---------------------------------------------------------------- the layout
def strip_document(strip):
    return {
        'parent': STRIP_KEY,
        'poly': [list(map(float, point)) for point in strip.outline],
        'x0': strip.c2_end,
        'x1': strip.c4_end,
        's4': strip.c4_sign,
        'turn': strip.turn.tolist(),
        'yn': STRIP_NORTH,
        'd': STRIP_DEPTH,
        'spine': [list(point) for point in strip.spine_outline],
        'branch': {'key': BRANCH_KEY, 'path': strip.branch_path, 'wid': BRANCH_WIDTH},  # path: on the flat board
    }


def no_via_areas(tree):
    """Where the board bends and no via may be: the arm, between its islands (as the thumb board's joints), and all that
    bends of a bridge, or of a neck that bends more than "safe" allows (BOARD_BENDS). A via there would crack first.
    """
    areas = []
    for joint in tree.joints:
        if joint.kind == 'arm':  # none without c6
            bends = joint.shape.difference(tree.island(joint.a)).difference(tree.island(joint.b))
        elif joint.kind == 'bridge' or joint.info.get('kappa', 0.0) > BOARD_BENDS['safe']:
            bends = tree.poses[joint.info['strip']['key']].place(strip_plan(joint.info['strip']))
        else:
            continue
        areas.append([rings(piece) for piece in shapely.get_parts(bends) if piece.area > 1e-6])
    return areas


def strip_plan(strip):
    """The part of a neck or bridge that bends (strip_record), flat, in the axes of the key that it starts at."""
    start, along = np.array(strip['start']), np.array(strip['along'])
    across = np.array([-along[1], along[0]]) * strip['width'] / 2
    end = start + along * strip['length']
    return Polygon([start - across, end - across, end + across, start + across])


def layout_document(side, tree, strip, lips, outline_rings, problems):
    return {
        'side': side,
        'z_mid': Z_MID,
        'pcb_t': PCB_T,
        'keys': {
            key: {'pose': tree.poses[key].tolist(), 'M': frame.tolist(), 'parts': PLACES}
            | ({'island': list(island_outline(tree.cut[key]).exterior.coords), 'rectangles': tree.cut[key]}
               if key in tree.cut else {})
            for key, frame in tree.frames.items()
        },
        'island': list(island_outline().exterior.coords),
        'outline': outline_rings,
        'joints': [{'kind': j.kind, 'A': j.a, 'B': j.b, **j.info} for j in tree.joints],
        'strip': strip_document(strip),
        'lips': lips,
        'novia': no_via_areas(tree),
        'problems': problems,
    }


def joint_report(joint):
    """One line about a joint. kappa: how tightly it bends, radians per mm."""
    info = joint.info
    line = f"{joint.kind:6s} {joint.a}-{joint.b}: dihedral {info['dihedral']:5.1f}"
    if 'gap' in info:
        line += f" gap {info['gap']:5.2f}"
    if 'twist' in info:
        line += f" twist {info['twist']:+5.1f} deg, bend alone {info['bend_kappa']:.4f}"
    if 'kappa' in info:
        line += f" kappa {info['kappa']:.4f} (radius {1 / max(info['kappa'], 1e-9):.1f} mm)"
    if 'fit' in info:
        line += f" fits {-info['fit'][0]:+.3f}..{info['fit'][1]:+.3f} mm"
    if 'flat_len' in info:
        line += f" flat {info['flat_len']:.1f}"
    return line


def print_report(document, tree, strip, outline):
    print(
        f"== {document['side']}: outline {outline.bounds}, area {outline.area:.0f} mm2; "
        f'strip c3r4-local x {strip.c2_end:.2f} (c2 end)..{strip.c4_end:.2f} (c4 end), '
        f'y {strip.south:.2f}..{STRIP_NORTH:.2f}'
    )
    for joint in tree.joints:
        print(joint_report(joint))
    kappa = document['front_kappa']
    print(f'front  in front of the bottom row: kappa {kappa:.4f} (radius {1 / kappa:.1f} mm)')
    for joint in document['joints']:
        if joint['kind'] == 'loop':
            kappa = joint['kappa']
            print(f"  loop {joint['A']}-{joint['B']}: kappa {kappa:.4f} (radius {1 / max(kappa, 1e-9):.1f} mm)")
    kappa = document['strip']['branch']['kappa']
    print(f'  spine branch {BRANCH_KEY}-{STRIP}: kappa {kappa:.4f} (radius {1 / max(kappa, 1e-9):.1f} mm)')
    for joint in document['joints']:
        if joint['kind'] == 'arm':
            kappa = joint['kappa']
            print(f"arm    {joint['A']}-{joint['B']}: kappa {kappa:.4f} (radius {1 / max(kappa, 1e-9):.1f} mm)")
    for problem in document['problems']:
        print('  PROBLEM', problem)


def shape_board(tree, turn=np.eye(4)):
    """Shape the joints, the strip and the lips of a board, and its outline: strip, lips, islands, outline and its
    rings. turn: where the strip lies in the case (strip_turns), which the flat board does not depend on.
    """
    slots = shape_joints(tree) + spine_slots(tree)
    islands = {key: tree.island(key) for key in tree.frames}
    keep_clear = strip_keep_clear(islands)
    strip = make_strip(tree, keep_clear, turn)
    lips = make_lips(tree, strip)
    lip_shapes = [Polygon(lip['flat']) for lip in lips]

    trim_strip(strip, keep_clear)
    trim_joints(tree, strip, lip_shapes)
    joint_shapes = [joint.shape for joint in tree.joints]
    parts = [*islands.values(), *joint_shapes, strip.shape, strip.spine, *lip_shapes]
    outline, outline_rings = make_outline(unary_union(parts).difference(unary_union(slots)))
    return strip, lips, islands, outline, outline_rings


def checked_board(tree, turn, found=()):
    """Shape a board (shape_board) and check it: its layout document (layout_document), whose problems are those
    `found` and all that keeps the board from being made but a neck or bridge that bends too tightly (check_bends);
    and its strip and outline. turn: where the strip lies in the case (strip_turns).
    """
    strip, lips, islands, outline, outline_rings = shape_board(tree, turn)
    problems = [
        *found,
        *check_islands(tree, islands),
        *check_joints(tree, islands),
        *check_lips(tree, islands, strip, lips),
        *check_strip(tree, islands, strip),
        *check_connectors(tree, strip, outline),
        *check_outline(outline),
    ]
    document = layout_document(tree.side, tree, strip, lips, outline_rings, problems)
    document['front_kappa'], kappas, pieces = case_module('strip_place').front_bend(document, FRONT_BEND_MAX)
    for joint in document['joints']:
        if joint['kind'] == 'loop':
            joint['kappa'] = kappas[joint['A'], joint['B']]
    document['strip']['branch']['kappa'] = kappas[BRANCH_KEY, STRIP]
    document['problems'].extend(check_front_bend(document['front_kappa'], pieces))
    arm = arm_bend(document)
    for joint in document['joints']:
        if joint['kind'] == 'arm':
            joint['kappa'] = arm
    document['problems'].extend(check_arm_bend(document))
    return document, strip, outline


def build(side):
    cuts, cut_problems = island_cuts()
    tree = KeyTree(side, made_plates(), made_pairs(), cut_rectangles(cuts, side))
    for joint in tree.joints:  # for the report: how much the case and the board may be off by at each neck
        if joint.kind == 'neck':
            joint.info['fit'] = neck_bend(side, tree.frames[joint.a], tree.frames[joint.b])[0].fit_range(BEND_MAX)
    document, strip, outline = checked_board(tree, made_strip_turns()[side], [*cut_problems, *check_bends(tree)])
    with open(os.path.join(HERE, f'layout_{side}.json'), 'w') as f:
        json.dump(document, f, indent=1)
    print_report(document, tree, strip, outline)
    return document['problems'], tightest_bend(tree)


# ---------------------------------------------------------------- strip connectors
J1_LENGTH = 24.35  # of the Molex connector that the place was made for
J2_LENGTH = 20.4  # of the 2x8 header
J2_BOX = (J2_LENGTH, 5.1, 7.0)  # the angled 2x8 header: length, depth, height (the case leaves room)
CONNECTOR_END_GAP = 0.3  # from a connector to the strip's end
CONNECTOR_Y = 3.9  # from the strip's back edge to the middle of the connectors
CONNECTOR_PADS = {'J1': (16.4, 3.4), 'J2': (19.48, 4.24)}  # the extent of their pads, along and across the strip


def strip_parts(layout):
    """The middles of J1 and J2, in the axes of c3r4."""
    strip = layout['strip']
    y = strip['yn'] - CONNECTOR_Y
    j1_inset = CONNECTOR_END_GAP + J1_LENGTH / 2
    j2_inset = CONNECTOR_END_GAP + J2_LENGTH / 2
    return {
        'J1': (strip['x1'] - strip['s4'] * j1_inset, y),
        'J2': (strip['x0'] + strip['s4'] * j2_inset, y),
    }


if __name__ == '__main__':
    problems, tightest = [], []
    for side in sys.argv[1:] or ['L', 'R']:
        side_problems, side_tightest = build(side)
        problems += side_problems
        tightest.append(side_tightest)
    kappa, a, b = max(tightest)
    note = bend_note('key-well board', kappa, strip_name(a, b))
    if note and not problems:
        print(note)
    if problems:
        sys.exit(
            'the key-well board cannot be made, for the reasons above: bring the [well] settings in odyssey.toml'
            ' closer to their defaults'
        )
