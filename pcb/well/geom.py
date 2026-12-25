"""geom.py: work out the shape of the key-well boards.

    python3 geom.py [L] [R]      -> layout_<side>.json, and prints a report of the bends

The board is flat, but bends to follow the curved key well. So it is cut into islands, one under
each key, parallel to the key's plate and 5 mm below it. Narrow joints connect them and do the
bending:

  neck     between two keys in a column; an S-neck where one key lies below the other's plane
  bridge   a short link between two columns at nearly the same height: c0 to c1, c1 to c2, c4 to c5
  loop     a U in front of the bottom row, for columns at different heights: c2 to c3, c3 to c4
  arm      an L from c6 to c5

The outer column (c0) and the inner column (c6) can be left out, as in the case: OUTER=0 and INNER=1 in the environment
are odyssey.toml's outer_column = false and inner_column = true. The board then has no keys and no joint there; the rest
of it, and what is on the connectors' pins, stays the same.

In front of c2 and c3 is a strip for the connectors J1 and J2. On the flat board it is straight in front of the island
of c3r4, and a piece called the spine connects them. In the case it is a flat piece of its own, which lies where the
board between it and the bottom row bends the least (case/generator/strip_place.py). A notch on each side of the
spine keeps the loops out of the key well's floor, and a slot toward c4 lets that loop bend over its whole length.

To find the flat shape, the islands are unfolded one after the other, starting from c5r3. A neck gets
the length that bends it the least (flex_layout.least_bend): the switches hold both its ends flat, and
a neck a little longer bows, one a little shorter pulls straight. Its bend is the tightest along that
curve. Where a key lies below its column's arc (pinky_number_row_back moves c0r0 and c1r0 back), the
curve bends both ways, an S-neck. At the other joints one island may end up higher than the other, so
the joint bends into an S. The layout file has each strip's curve (its `strip`), for the case and the
3D model.

Flat coordinates, in mm: x to the right, y to the back ("north"), seen from the keycaps. KiCad's y
is the other way round.
"""

import functools
import itertools
import json
import math
import os
import re
import sys
from dataclasses import dataclass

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
# From key a to key b: where the bridge leaves a, in a's y; its width. The key layout spaces the keys with these. They
# are the usual ones: where a bridge bends clearly less between two other keys of these columns, it joins those
# (better_pair). The key layout chooses, and names the pairs in its file (keyframes.json, `bridges`): the board and all
# that is made from it take them from there (layout_pairs).
BRIDGES = {
    ('c5r3', 'c4r3'): (2.5, BRIDGE_C4_C5_WIDTH),
    ('c2r4', 'c1r3'): (-0.5, BRIDGE_WIDTH),
    ('c1r2', 'c0r2'): (4.0, BRIDGE_WIDTH),
}
BRIDGE_PLACES = 0.5  # mm between the places tried (bridge_place)
BRIDGE_GAIN = 0.02  # rad/mm: how much less a bridge must bend between other keys than between the usual ones
ARM_WIDTH = 3.8  # for 8 tracks, as the thumb board's arm: narrow bends and twists easily
# The arm leaves c5r3 as near its front as the ear allows: a slot between them
ARM_Y = EAR_NORTH + SLOT_BUFFER + ARM_WIDTH / 2
# from the bottom row's islands to the middle of a loop's front: of c3r4's with c2r4, and with c4r4
LOOP_DEPTH = {'c2r4': 8.0, 'c4r4': 8.5}
LOOP_BACK = 5.5  # and to the middle of its back, so that the loop starts close to the islands
# a loop's leg is this far from the middle of its key
LOOP_LEG_X = {
    'c2r4': 5.5,  # at the far side: a longer c2-c3 bar
    'c3r4': 2.5,
    'c4r4': 2.5,  # close in, as the case's wall is near
}

RELIEF_DEPTH = 1.6  # of the slots beside the end of a bridge (bridge_root): the most of it that is free there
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

LIP_CLEARANCE = 0.5  # gap from a lip to anything else

KAPPA_MAX = BOARD_BENDS['safe']  # the key layout keeps the keys this far apart, whatever board_bend is (spacing_kappa)
BEND_MAX = BOARD_BENDS[BOARD_BEND]  # the tightest the boards may bend, rad/mm (board_bend)
NUMBER_ROW = ('c0r0', 'c1r0')  # the keys that pinky_number_row_back moves back
NUMBER_ROW_LEVEL = 'c2r0'  # ... at most until they are level with this one


def key_id(column, row):
    return f'c{column}r{row}'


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
        return f'{self.kind} {self.a}-{self.b}'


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
        self.add_loop('c4r4', 'c3r4')
        self.add_column(3, 4)
        self.add_loop('c3r4', 'c2r4')
        self.add_column(2, 4)
        self.join_column(2, 1)
        if self.rows[0]:
            self.join_column(1, 0)
        if self.rows[6]:
            # c6 is placed beside c5r1, the key nearest to it; the arm that holds it can bend to suit
            self.attach('c5r1', 'c6r1', self.midpoint('c5r1', 'c6r1'))
            self.add_column(6, 1)
            self.place_c6()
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
        """Lay key b flat beside a, so far that the neck between them has the length that bends it the least."""
        frame_a, frame_b = self.frames[a], self.frames[b]
        bend, a_frame = neck_bend(frame_a, frame_b)
        north = 1.0 if position_in(frame_a, frame_b)[1] > 0 else -1.0
        y_a, y_b = (ISLAND_NORTH, ISLAND_SOUTH) if north > 0 else (ISLAND_SOUTH, ISLAND_NORTH)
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
        front = a if np.array_equal(a_frame, np.eye(4)) else b  # neck_bend measures from the front key
        info['strip'] = strip_record(bend, front, (0.0, ISLAND_NORTH), (0.0, 1.0))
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
        self.add_bridge(a, b, place, usual_place(a, b)[1])
        self.add_column(to, int(b[3]))

    def add_loop(self, a, b):
        self.joints.append(Joint('loop', a, b, self.attach(a, b, self.midpoint(a, b))))

    def bridge_ends(self, a, b, y_a, width):
        """Where a bridge from the side of key a, at y_a, goes straight across to b. If it would miss much of b, both
        ends share that. Returns the x sign of a's side, its y on a and on b, and b's frame in a's axes.
        """
        sign = self.x_sign(a, b)

        def across(y):
            end = self.frames[a] @ np.array([island_edge(sign), y, 0, 1])
            return end, (np.linalg.inv(self.frames[b]) @ end)[1]

        y_b = across(y_a)[1]
        missing = max(overhang(y_b, width) - BRIDGE_OVERHANG * width, 0.0)
        y_a -= math.copysign(missing / 2, y_b)
        y_b = float(across(y_a)[1])
        return sign, y_a, y_b, np.linalg.inv(self.frames[a]) @ self.frames[b]

    def add_bridge(self, a, b, y_a, width):
        """Add a bridge from the side of key a, at y_a, to key b (bridge_ends). Its length on the flat board is
        that of the bridge that spaces the keys (spacing_kappa); how it bends, for the checks, the case and the 3D
        model, is measured with what is free of it at each end.
        """
        sign, y_a, y_b, relative = self.bridge_ends(a, b, y_a, width)
        spaced = bridge_bend(relative, sign, y_a, y_b, width, SPACING_FREE)
        free = bridge_free(self.side, sign, y_a, y_b, width)
        bend = bridge_bend(relative, sign, y_a, y_b, width, free)
        edge_a, edge_b = (island_edge(sign), y_a), (island_edge(-sign), y_b)
        unfolded = self.lay_apart(a, b, edge_a, edge_b, spaced.length - sum(SPACING_FREE))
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
            'strip': strip_record(bend, a, (island_edge(sign) - sign * free[0], y_a), (sign, 0.0)),
        }
        self.joints.append(Joint('bridge', a, b, info))

    def c6_gap(self, offset=0.0):
        """How far c6's islands are from c5's, with c6 moved out by offset (mm) along c5r1's x."""
        pose = self.poses['c5r1']
        outwards = (pose([(1.0, 0)])[0] - pose([(0.0, 0)])[0]) * self.x_sign('c5r1', 'c6r1')
        c5 = unary_union([self.island(key_id(5, row)) for row in self.rows[5]])
        return min(
            c5.distance(shapely.affinity.translate(self.island(key_id(6, row)), *(offset * outwards)))
            for row in self.rows[6]
        )

    def place_c6(self):
        """c6 lies where it unfolds beside c5r1, but at least SLOT from c5's islands: moved out along c5r1's x by
        the least offset that leaves SLOT between them (a slot is cut there). The arm from c5r3 bends to suit.
        """
        least, most = 0.0, 0.0
        if self.c6_gap() < SLOT:
            most = SLOT
            while self.c6_gap(most) < SLOT:
                least, most = most, 2 * most
            while most - least > 1e-6:
                middle = (least + most) / 2
                least, most = (middle, most) if self.c6_gap(middle) < SLOT else (least, middle)
        pose = self.poses['c5r1']
        outwards = (pose([(1.0, 0)])[0] - pose([(0.0, 0)])[0]) * self.x_sign('c5r1', 'c6r1')
        for row in self.rows[6]:
            key_pose = self.poses[key_id(6, row)]
            key_pose.offset = key_pose.offset + most * outwards


# ---------------------------------------------------------------- necks
NECK_BENDS = {}  # neck_bend by where the back key is from the front one: the board and the layout measure the same
# necks again, and a column that moves as a whole keeps its necks


def neck_bend(frame_a, frame_b):
    """How the neck between two keys of a column bends (flex_layout.strip_bend), and a's frame in the axes of the
    neck's front key: (StripBend, frame). Measured from the front key, with where the back key is from it rounded to
    1e-9 mm and rad, so that either key's view, and the same place, always give the same bend to the last digit: the
    layout's limits and the checks agree.
    """
    relative = np.linalg.inv(np.asarray(frame_a, float)) @ np.asarray(frame_b, float)
    a_in_front = relative[1, 3] > 0
    back = np.round(relative if a_in_front else np.linalg.inv(relative), 9)
    key = back.tobytes()
    if key not in NECK_BENDS:
        if len(NECK_BENDS) >= 100000:
            NECK_BENDS.clear()
        NECK_BENDS[key] = strip_bend(back, (0.0, ISLAND_NORTH), (0.0, ISLAND_SOUTH), (0.0, 1.0), NECK_WIDTH)
    return NECK_BENDS[key], (np.eye(4) if a_in_front else back)


SPACING_FREE = (RELIEF_DEPTH, RELIEF_DEPTH)  # the bridge that spaces the keys is free this far into both islands


BRIDGE_BENDS = {}  # bridge_bend by all that it depends on, as NECK_BENDS


def bridge_bend(relative, sign, y_a, y_b, width, free):
    """How a bridge from key a's side (x sign `sign`, at y_a) to key b's (at y_b) bends and twists; relative: b's frame
    in a's axes, taken to 1e-9 mm and rad, as neck_bend does; free: how far into a's island and into b's it bends
    (flex_layout.strip_bend).
    """
    start = (island_edge(sign) - sign * free[0], round(y_a, 9))
    end = (island_edge(-sign) + sign * free[1], round(y_b, 9))
    relative = np.round(relative, 9)
    key = relative.tobytes(), sign, start, end, width
    if key not in BRIDGE_BENDS:
        if len(BRIDGE_BENDS) >= 100000:
            BRIDGE_BENDS.clear()
        BRIDGE_BENDS[key] = strip_bend(relative, start, end, (sign, 0.0), width)
    return BRIDGE_BENDS[key]


def bridge_free(side, sign, y_a, y_b, width):
    """How far into key a's island and into key b's a bridge really bends: to the pads that hold it (bridge_root)."""
    return [bridge_root(side, s, y, width / 2)[1] for s, y in ((sign, y_a), (-sign, y_b))]


def bridge_kappa(side, frames, a, b, place, width, free=None):
    """How tightly the bridge that leaves key a at `place` for key b bends (rad/mm), with its twist, on that side's
    board, as add_bridge measures it. frames: that board's frames of both keys; free: how far into both islands it
    bends (None: to the pads that hold it, bridge_free).
    """
    tree = KeyTree.__new__(KeyTree)  # only these two keys
    tree.frames = frames
    sign, y_a, y_b, relative = tree.bridge_ends(a, b, place, width)
    free = free or bridge_free(side, sign, y_a, y_b, width)
    return bridge_bend(relative, sign, y_a, y_b, width, free).surface_kappa()


def usual_place(a, b):
    """Where the usual bridge of these two keys' columns leaves its key (BRIDGES), None if it joins other keys; and its
    width."""
    place, width = next(value for pair, value in BRIDGES.items() if (pair[0][1], pair[1][1]) == (a[1], b[1]))
    return place if (a, b) in BRIDGES else None, width


def bridge_places(plates, a, b):
    """The places where a bridge can leave key a for key b: every BRIDGE_PLACES with its whole width on a's side, and
    the usual one. Between other keys than the usual ones, only those from which it goes straight across, with no more
    of its width past the end of b's island than BRIDGE_OVERHANG.
    """
    usual, width = usual_place(a, b)
    first = 0.0 if usual is None else usual
    front, back = ISLAND_SOUTH + width / 2, ISLAND_NORTH - width / 2
    steps = range(math.ceil((front - first) / BRIDGE_PLACES), math.floor((back - first) / BRIDGE_PLACES) + 1)
    places = [first + step * BRIDGE_PLACES for step in steps]
    if usual is None:
        tree = KeyTree.__new__(KeyTree)  # only these two keys
        tree.frames = plates_on('L', plates, a, b)
        places = [place for place in places if tree.bridge_ends(a, b, place, width)[1] == place]
    elif usual not in places:
        places.append(usual)
    return places


def bridge_place(side, plates, a, b, most=np.inf):
    """Where the bridge from key a to key b bends least on that side's board, of its bridge_places, and how tightly
    (rad/mm); (None, inf) if it bends more than `most` at all of them. A place counts as the tightest of itself and of
    those BRIDGE_PLACES to both sides of it: a pad beside a bridge's end can hold it, so that half a millimetre along
    the key changes its bend a lot.
    """
    frames, (_, width) = plates_on(side, plates, a, b), usual_place(a, b)

    @functools.cache
    def kappa(place):
        return bridge_kappa(side, frames, a, b, place, width)

    best, least = None, most
    # none left if the keys moved past each other since the pair was chosen: bridge_ends keeps the bridge on both then
    for i, place in enumerate(bridge_places(plates, a, b) or [0.0]):
        steps = sorted((-1, 0, 1), key=lambda step: (i + step) % 3)  # one bend too tight rules out three places at once
        around = [place + step * BRIDGE_PLACES for step in steps]
        if all(kappa(near) <= least for near in around):
            best, least = place, max(kappa(near) for near in around)
    return best, least if best is not None else np.inf


def plates_on(side, plates, *keys):
    """The frames of these keys' boards on that side."""
    return {key: pcb_frame(plates[key], side) for key in keys}


def pair_kappa(plates, pair, most=np.inf):
    """How tightly a bridge between these two keys bends, on the board where it bends more, each at its bridge_place;
    inf if it bends more than `most`."""
    left = bridge_place('L', plates, *pair, most)[1]
    return max(left, bridge_place('R', plates, *pair, most)[1]) if left <= most else np.inf


def better_pair(plates, pairs, now):
    """The two keys that the bridge between the keys `now` had better join: others of the same columns, if it bends
    less between those, by at least BRIDGE_GAIN, and has room there on both boards (board_room). Else `now`. Never the
    number row's keys: those move back alone. plates: the well keys' frames; pairs: what the bridges join.
    """
    most = pair_kappa(plates, now) - BRIDGE_GAIN
    others = []
    if most > 0:
        columns = [[key for key in plates if key[1] == end[1] and key not in NUMBER_ROW] for end in now]
        reached = [pair for pair in itertools.product(*columns) if pair != now and bridge_places(plates, *pair)]
        others = [(pair_kappa(plates, pair, most), pair) for pair in reached]
    for _, pair in sorted(other for other in others if other[0] < np.inf):
        room = board_room(plates, [pair if joined == now else joined for joined in pairs])
        if min(value for (part, _), value in room.items() if part == 'bridge %s-%s' % pair) >= 0:
            return pair
    return now


def layout_pairs(layout):
    """The keys that the bridges of a layout (keyframes.json) join: its `bridges`, or the usual ones (BRIDGES)."""
    return [tuple(pair) for pair in layout.get('bridges', BRIDGES)]


def neck_kappa(frame_a, frame_b):
    """How tightly the neck between two keys of a column bends (rad/mm), with its twist (StripBend.surface_kappa), at
    the length the board gives it. The board (add_neck), the layout's limit and the settings' check all take it from
    here.
    """
    return neck_bend(frame_a, frame_b)[0].surface_kappa()


def joint_kappa(a, b, plate_a, plate_b, pairs, spacing=False):
    """How tightly the board between two well keys bends (rad/mm), on the left or the right board, whichever is
    tighter: the boards are not mirror images, as the islands and the bridges' ends are not symmetric. None if
    no neck or bridge joins the keys. plate_a, plate_b: the keys' frames (the left half's, as in keyframes.json);
    pairs: what the bridges join (layout_pairs); spacing: a bridge as spacing_kappa takes it.
    """
    kappa = None
    same_column, rows_apart = a[1] == b[1], abs(int(a[3]) - int(b[3]))
    bridge = [pair for pair in ((a, b), (b, a)) if pair in pairs]
    if same_column and rows_apart == 1:
        kappa = max(neck_kappa(pcb_frame(plate_a, side), pcb_frame(plate_b, side)) for side in 'LR')
    elif bridge:
        plates = {a: plate_a, b: plate_b}
        usual, width = usual_place(*bridge[0])
        kappa = 0.0
        for side in 'LR':
            place, free = usual or 0.0, SPACING_FREE
            if not spacing:
                place, free = bridge_place(side, plates, *bridge[0])[0], None
            there = bridge_kappa(side, plates_on(side, plates, a, b), *bridge[0], place, width, free)
            kappa = max(kappa, there)
    return kappa


def spacing_kappa(a, b, plate_a, plate_b, pairs):
    """What the key layout keeps to KAPPA_MAX, so that the keys never come closer: the bend of the neck between two
    keys, and for a bridge, whose real ends depend on the parts around them, the bend of one at its usual place, or at
    the middle of other keys than the usual ones, that is free as far as a slot reaches (SPACING_FREE) at both ends.
    That spaces the columns; it is not how tightly the real bridge bends. Where a pad holds one nearer to its island's
    edge it bends tighter: joint_kappa, which is held to board_bend. None where neither joins the keys.
    """
    return joint_kappa(a, b, plate_a, plate_b, pairs, spacing=True)


# ---------------------------------------------------------------- the number row of the pinky
def number_row_kappa(frames, key):
    """How tightly the neck from the key in front of a number-row key bends (rad/mm)."""
    column = int(key[1])
    return neck_kappa(frames[key_id(column, 1)], frames[key])


def back_direction(frames):
    """Straight back along the pinky columns: level, square to the x of c0r0 and c1r0 seen from above. Both keys move
    the same way (number_row_moved), so they stay as far apart as they were.
    """
    across = frames['c0r0'][:2, 0] + frames['c1r0'][:2, 0]
    direction = np.array([-across[1], across[0], 0.0])
    return direction / np.linalg.norm(direction)


def number_row_moved(frames, distance):
    """The frames with the number row moved back by this much more (or less, if negative)."""
    moved = dict(frames)
    for key in NUMBER_ROW:
        moved[key] = frames[key].copy()
        moved[key][:3, 3] += distance * back_direction(frames)
    return moved


def number_row_room(frames):
    """How much further back the number row can go before one of its keys is level with NUMBER_ROW_LEVEL: case/source
    /layout/shape.py stops there. frames: the plates' frames (the keys' own, not the boards').
    """
    level = frames[NUMBER_ROW_LEVEL][:3, 3]
    return min((level - frames[key][:3, 3]) @ back_direction(frames) for key in NUMBER_ROW)


def number_row_limit(plates, back):
    """How far back the number row can go in all, from where it was before it moved back by `back` (number_row_room)."""
    return number_row_room(number_row_moved(plates, -back))


def number_row_ranges(frames, back, limit, kappa_max, step=0.1):
    """The ranges of pinky_number_row_back, from 0 to limit, that the board can bend to, bending at most kappa_max.
    frames: those of the board under the keys when it is `back`.
    """
    start = number_row_moved(frames, -back)
    ranges = []
    for distance in np.append(np.arange(0.0, limit, step), limit):
        moved = number_row_moved(start, distance)
        if max(number_row_kappa(moved, key) for key in NUMBER_ROW) <= kappa_max:
            if ranges and ranges[-1][1] >= distance - step - 1e-9:
                ranges[-1][1] = distance
            else:
                ranges.append([distance, distance])
    return ranges


COLUMN_NAMES = ('outer column', 'Q column', 'W column', 'E column', 'R column', 'T column', 'inner column')
ROW_NAMES = ('number-row', 'Q-row', 'A-row', 'Z-row', 'bottom-row')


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


def check_bends(tree):
    """Necks and bridges that bend more than BEND_MAX: the key layout (tools/assets.py inputs) refuses those."""
    for joint in tree.joints:
        kappa = joint.info.get('kappa')
        if kappa is not None and kappa > BEND_MAX:
            advice = ''
            if kappa <= BOARD_BENDS['tight']:
                advice = f'set board_bend = "tight" in [case], which allows {1 / BOARD_BENDS["tight"]:.1f} mm, or '
            yield (
                f'the key-well board bends to a radius of {1 / kappa:.1f} mm {strip_name(joint.a, joint.b)}, but'
                f' {1 / BEND_MAX:.1f} mm is the least{bend_setting(BOARD_BEND)}: {advice}make the key layout again'
                ' (python tools/assets.py inputs), which says what to change'
            )


def check_front_bend(layout):
    """The board between the bottom row and the connectors, which has no curve of its own, bends no tighter than a neck
    may.
    """
    import strip_place  # noqa: E402  the case's (strip_turn)

    kappa = strip_place.front_bend(layout)
    side, where = layout['side'], 'between the bottom row and the connectors'
    print(f'front {side}: kappa {kappa:.4f} (radius {1 / kappa:.1f} mm) {where}')
    if kappa > BOARD_BENDS['tight']:
        yield (
            f'the key-well board bends to a radius of {1 / kappa:.1f} mm between the bottom row and its connectors, but'
            f' {1 / BOARD_BENDS["tight"]:.1f} mm is the least: the bottom keys of the W, E and R columns lie at too'
            ' different heights: change the tightness or the well settings'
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


def layout_bend_problems(keyframes, columns, settings, bend):
    """For tools/assets.py inputs, in a few seconds, from keyframes.json: the necks and bridges of the key-well boards
    that bend more than board_bend `bend` allows, and a line about the tightest of all, or None
    (flex_layout.bend_note). columns: those the boards have (outer_column, inner_column); settings: pinky_number_row_back,
    pinky_stagger and tightness.
    """
    with open(keyframes) as f:
        layout = json.load(f)
    plates = {key['id']: np.array(key['matrix'], float) for key in layout['keys']}
    keys = [key for key in plates if key[0] == 'c' and int(key[1]) in columns]
    pairs = layout_pairs(layout)
    back = settings['pinky_number_row_back']
    kappa_max = BOARD_BENDS[bend]
    problems, tightest = [], (0.0, None, None)
    for a, b in well_joints(keys, pairs):
        kappa = joint_kappa(a, b, plates[a], plates[b], pairs)
        tightest = max(tightest, (kappa, a, b))
        if kappa > kappa_max:
            at = f'the key-well board bends to a radius of {1 / kappa:.1f} mm {strip_name(a, b)}, but'
            at += f' {1 / kappa_max:.1f} mm is the least{bend_setting(bend)}'
            if {a, b} & set(NUMBER_ROW) and back > 0:
                frames = {key: pcb_frame(plate, 'L') for key, plate in plates.items()}
                limit = number_row_limit(plates, back)
                ranges = number_row_ranges(frames, back, limit, kappa_max)
                allowed = ' or '.join(f'{x:.1f} to {math.floor(y * 10 + 1e-6) / 10:.1f}' for x, y in ranges)
                at += (
                    f'. With pinky_stagger {settings["pinky_stagger"]:g} and tightness {settings["tightness"]:g},'
                    f' pinky_number_row_back (now {back:g}) may be {allowed or "nothing"} (at {limit:.2f} the number'
                    ' row is level with c2r0); a higher pinky_stagger or a lower tightness allows more'
                )
            elif a[1] == b[1]:
                at += f': lower the tightness (now {settings["tightness"]:g}), or set a larger well_row_gap'
            else:
                at += '. No other two keys of these columns let it bend clearly less: set a larger well_column_gap'
                at += f', or change the tightness (now {settings["tightness"]:g})'
            problems.append(at)
    kappa, a, b = tightest
    return problems, bend_note('key-well board', kappa, strip_name(a, b))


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
    joint.info['gap'] = float(np.linalg.norm(pose_a([(0, y_a)])[0] - pose_b([(0, y_b)])[0]))  # its bend: neck_kappa
    joint.shape = Polygon(points).convex_hull


def bare_depth(copper, sign, south, north):
    """How far in from an island's side, between two y, the board can bend: to the first pad of the key's parts, which
    hold it flat (copper: board_copper), at most RELIEF_DEPTH.
    """
    edge = island_edge(sign)
    x0, x1 = sorted((edge, edge - RELIEF_DEPTH * sign))
    held = copper.intersection(shapely.box(x0, south, x1, north))
    return RELIEF_DEPTH if held.is_empty else min(abs(edge - held.bounds[0]), abs(edge - held.bounds[2]))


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

    gap = float(np.linalg.norm(pose_a([(edge_a, y_a)])[0] - pose_b([(edge_b, y_b)])[0]))
    info['gap'] = gap + sum(info['free'])  # what of it bends (bridge_free)
    ends = (pose_a, sign, y_a), (pose_b, -sign, y_b)
    return [pose.place(slot) for pose, s, y in ends for slot in bridge_root(tree.side, s, y, half)[0]]


def strip_along(path, width):
    return LineString(path).buffer(width / 2, cap_style=2, join_style=2)


def loop_leg_x(tree, key, other):
    """x of a loop's leg, on the side of its key away from the other key."""
    return -tree.x_sign(key, other) * LOOP_LEG_X[key]


def shape_loop(tree, joint):
    """A U: out from the front of island a, across, and back into island b."""
    x_a = loop_leg_x(tree, joint.a, joint.b)
    x_b = tree.x_sign(joint.a, joint.b) * LOOP_LEG_X[joint.b]
    root = ISLAND_SOUTH + OVERLAP

    def path_at(depth):
        bar = ISLAND_SOUTH - depth
        return np.r_[
            tree.poses[joint.a]([(x_a, root), (x_a, bar)]),
            tree.poses[joint.b]([(x_b, bar), (x_b, root)]),
        ]

    path = path_at(LOOP_DEPTH[joint.a if joint.b == STRIP_KEY else joint.b])
    joint.info.update(path=path.tolist(), flat_len=float(LineString(path).length))
    joint.shape = strip_along(path, BRIDGE_WIDTH).union(strip_along(path_at(LOOP_BACK), BRIDGE_WIDTH))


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
    joint.info.update(path=path.tolist(), flat_len=float(LineString(path).length), w=ARM_WIDTH)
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
    shape: object  # on the flat board
    spine: object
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


@functools.lru_cache(maxsize=None)
def strip_turn(side):
    """Where the strip lies in the case, in the axes of c3r4: worked out on the left board; the right half is its
    mirror image.
    """
    if side == 'R':
        turn = MIRROR_X @ strip_turn('L') @ MIRROR_X
    else:
        sys.path.insert(0, os.path.join(HERE, '..', '..', 'case', 'generator'))
        import strip_place  # noqa: E402  the case's: how a board bends

        tree = KeyTree('L', made_plates(), made_pairs(), cut_rectangles(island_cuts()[0], 'L'))
        strip, lips, _, _, outline_rings = shape_board(tree)
        layout = layout_document('L', tree, strip, lips, outline_rings, [])
        turn = strip_place.best_turn(layout, ISLAND_SOUTH, strip.south)
    return turn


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
    pose = tree.poses[STRIP_KEY]
    shape, spine = Polygon(pose(outline)), Polygon(pose(spine_outline))
    return Strip(c4_sign, c2_end, c4_end, outline, spine_outline, shape, spine, turn)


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
    x, y = 0.0, ISLAND_SOUTH
    if column in (2, 3):
        # on the strip's front edge
        centre = tree.poses[key]([(0.0, 0.0)])
        key = STRIP
        x = float(tree.poses[STRIP_KEY].inv(centre)[0][0])
        y = strip.south
    elif column == 4:
        # on the loop
        x = loop_leg_x(tree, key, 'c3r4')
        y = ISLAND_SOUTH - LOOP_DEPTH[key] - BRIDGE_WIDTH / 2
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
    here = os.path.join(HERE, '..', '..', 'case')
    sys.path[:0] = [os.path.join(here, 'generator'), os.path.join(here, 'source', 'layout')]
    import case_keys  # noqa: E402  the keys as the case sees them
    import case_steps  # noqa: E402  the case's steps (and their rule for the boards)
    import envelopes  # noqa: E402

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
                    problems.append(f'island {key} cut back within {EDGE_GAP + room:.2f} mm of its copper for the '
                                    f'step beside it')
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
            yield f'islands {a} {b} only {distance:.2f} mm apart'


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
                yield f'{joint.name} within {distance:.2f} mm of island {key}'


def check_lips(tree, islands, strip, lips):
    for lip in lips:
        key, name = lip['key'], f"lip {lip['key']} {lip['end']}"
        keepout = Polygon(lip['keep'])
        for other, island in islands.items():
            distance = keepout.distance(island)
            if other != key and distance < LIP_CLEARANCE:
                yield f'{name} within {distance:.2f} mm of island {other}'
        for joint in tree.joints:
            distance = keepout.distance(joint.shape)
            if key not in (joint.a, joint.b) and distance < LIP_CLEARANCE:
                yield f'{name} within {distance:.2f} mm of {joint.name}'
        if key != STRIP and keepout.distance(strip.shape) < LIP_CLEARANCE:
            yield f'{name} near the strip'


def check_strip(tree, islands, strip):
    for key, island in islands.items():
        if key != STRIP_KEY:
            for name, shape in (('strip', strip.shape), ('spine', strip.spine)):
                distance = shape.distance(island)
                if too_close(distance):
                    yield f'{name} within {distance:.2f} mm of island {key}'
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
            yield f'strip within {distance:.2f} mm of {joint.name}'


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
            yield f'{name} pads within {room + EDGE_GAP:.2f} mm of the board edge'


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
    }


def no_via_areas(tree):
    """Where the board bends and no via may be: the arm, between its islands (as the thumb board's joints), and all that
    bends of a bridge, or of a neck that bends more than "safe" allows (BOARD_BENDS). A via there would crack first.
    """
    areas = []
    for joint in tree.joints:
        if joint.kind == 'arm':  # none without c6
            bends = joint.shape.difference(tree.island(joint.a)).difference(tree.island(joint.b))
        elif joint.kind == 'bridge' or joint.info.get('kappa', 0.0) > KAPPA_MAX:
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


def print_report(side, tree, strip, outline, problems):
    print(
        f'== {side}: outline {outline.bounds}, area {outline.area:.0f} mm2; '
        f'strip c3r4-local x {strip.c2_end:.2f} (c2 end)..{strip.c4_end:.2f} (c4 end), '
        f'y {strip.south:.2f}..{STRIP_NORTH:.2f}'
    )
    for joint in tree.joints:
        print(joint_report(joint))
    for problem in problems:
        print('  PROBLEM', problem)


def shape_board(tree, turn=np.eye(4)):
    """Shape the joints, the strip and the lips of a board, and its outline: strip, lips, islands, outline and its
    rings. turn: where the strip lies in the case (strip_turn), which the flat board does not depend on.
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


def build(side):
    cuts, cut_problems = island_cuts()
    tree = KeyTree(side, made_plates(), made_pairs(), cut_rectangles(cuts, side))
    strip, lips, islands, outline, outline_rings = shape_board(tree, strip_turn(side))

    problems = [
        *cut_problems,
        *check_islands(tree, islands),
        *check_joints(tree, islands),
        *check_lips(tree, islands, strip, lips),
        *check_strip(tree, islands, strip),
        *check_connectors(tree, strip, outline),
        *check_outline(outline),
        *check_bends(tree),
    ]
    for joint in tree.joints:  # for the report: how much the case and the board may be off by at each neck
        if joint.kind == 'neck':
            joint.info['fit'] = neck_bend(tree.frames[joint.a], tree.frames[joint.b])[0].fit_range(BEND_MAX)
    document = layout_document(side, tree, strip, lips, outline_rings, problems)
    problems += check_front_bend(document)
    with open(os.path.join(HERE, f'layout_{side}.json'), 'w') as f:
        json.dump(document, f, indent=1)
    print_report(side, tree, strip, outline, problems)
    return problems, tightest_bend(tree)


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
            'the key-well board cannot be made, for the reasons above: bring the options of [layout] in '
            'odyssey.toml closer to their defaults'
        )
