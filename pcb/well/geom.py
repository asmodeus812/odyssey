"""geom.py: work out the shape of the key-well boards.

    python3 geom.py [L] [R]      -> layout_<side>.json, and prints a report of the bends

The board is flat, but bends to follow the curved key well. So it is cut into islands, one under
each key, parallel to the key's plate and 5 mm below it. Narrow joints connect them and do the
bending:

  neck     between two keys in a column; an S-neck where one key lies below the other's plane
  bridge   a short link between two columns at nearly the same height: c0 to c1, c1 to c2, c4 to c5
  loop     a U in front of the bottom row, for columns at different heights: c2 to c3, c3 to c4
  arm      an L from c6 to c5

In front of c2 and c3 is a strip for the connectors J1 and J2. It belongs to the island of c3r4, and
a piece called the spine connects them.

To find the flat shape, the islands are unfolded one after the other, starting from c5r3. At a neck,
two islands unfold exactly about the line where their planes meet. At the other joints one may end up
higher than the other, so the joint bends into an S. So does a neck whose line lies outside the gap
between its islands (pinky_number_row_back moves c0r0 and c1r0 back and below their column's arc):
it gets the length of its flattest S, two arcs and a straight piece, and the layout file has that
curve.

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
    LIP_KEEP,
    LIP_OUT,
    LIP_W,
    OVERLAP,
    PCB_T,
    S_BEND_EXCESS,
    SLOT,
    SLOT_BUFFER,
    Z_MID,
    Pose,
    check_outline,
    dihedral,
    flat_angle,
    float_points,
    hinge_point,
    make_outline,
    pcb_frame,
    position_in,
    read_holders,
    rings,
    unfold,
)

COLUMNS = range(7)
ROOT_KEY = 'c5r3'
STRIP_KEY = 'c3r4'  # the key whose island the strip belongs to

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
# From key a to key b: where the bridge leaves a, in a's y; its width. c2r4 and c1r3 are tilted to each other mostly
# about a line along the bridge, so their bridge leaves c2r4 just in front of where their planes meet: it twists more
# than it steps, and stays as flat when c1 is nearer c2.
BRIDGES = {
    ('c5r3', 'c4r3'): (2.5, BRIDGE_C4_C5_WIDTH),
    ('c2r4', 'c1r3'): (-0.5, BRIDGE_WIDTH),
    ('c1r2', 'c0r2'): (4.0, BRIDGE_WIDTH),
}
ARM_WIDTH = 3.8  # for 8 tracks, as the thumb board's arm: narrow bends and twists easily
# The arm leaves c5r3 as near its front as the ear allows: a slot between them
ARM_Y = EAR_NORTH + SLOT_BUFFER + ARM_WIDTH / 2
LOOP_DEPTH = 5.5  # from the bottom row's islands to the middle of the loop
# a loop's leg is this far from the middle of its key
LOOP_LEG_X = {
    'c2r4': 5.5,  # at the far side: a longer c2-c3 bar
    'c3r4': 2.5,
    'c4r4': 2.5,  # close in, as the case's wall is near
}

# slots beside the end of a bridge: their depth, and where (in y) they must not be because of parts
RELIEF_DEPTH = 1.6
RELIEF_AVOID_EAST = [(-4.64, 5.65)]  # a pad, a diode
RELIEF_AVOID_WEST = [(-7.18, -2.98)]  # a pad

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

LIP_CLEARANCE = 0.5  # gap from a lip to anything else

KAPPA_MAX = 0.06  # the tightest bend allowed, rad/mm: about 14 degrees over 4.2 mm
S_ARC_MAX = math.pi / 2  # an arc of an S-neck turns at most this much
S_STEP = 0.5  # mm between the points of an S-neck's curve in the layout file
NUMBER_ROW = ('c0r0', 'c1r0')  # the keys that pinky_number_row_back moves back
NUMBER_ROW_LEVEL = 'c2r0'  # ... at most until they are level with this one


def key_id(column, row):
    return f'c{column}r{row}'


def key_frames(side):
    meta = read_holders()
    return {
        key: pcb_frame(np.array(matrix, float).reshape(4, 4), side)
        for key, matrix in zip(meta['ids'], meta['trsfs'])
        if key.startswith('c')
    }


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
    as in keyframes.json), if not those of the applied layout.
    """

    def __init__(self, side, plates=None, cut=None):
        self.frames = key_frames(side) if plates is None else {k: pcb_frame(m, side) for k, m in plates.items()}
        self.cut = cut or {}  # a key's island's rectangles where it is cut back (island_cuts)
        self.rows = {c: sorted(int(k[3]) for k in self.frames if k[1] == str(c)) for c in COLUMNS}
        self.poses = {ROOT_KEY: Pose()}
        self.joints = []
        self.unfold_keys()

    def unfold_keys(self):
        self.add_column(5, 3)
        self.add_bridge('c5r3', 'c4r3', *BRIDGES['c5r3', 'c4r3'])
        self.add_column(4, 3)
        self.add_loop('c4r4', 'c3r4')
        self.add_column(3, 4)
        self.add_loop('c3r4', 'c2r4')
        self.add_column(2, 4)
        self.add_bridge('c2r4', 'c1r3', *BRIDGES['c2r4', 'c1r3'])
        self.add_column(1, 3)
        self.add_bridge('c1r2', 'c0r2', *BRIDGES['c1r2', 'c0r2'])
        self.add_column(0, 2)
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

    def attach(self, a, b, pivot=None, s_bend=None):
        """Lay key b flat beside a. s_bend: direction and length of a joint that bends into an S."""
        unfolded = unfold(self.frames[a], self.frames[b], pivot)
        offset = unfolded[:2, 3].copy()
        step = unfolded[2, 3]
        info = {'h': float(step)}
        if s_bend is not None and abs(step) > 1e-6:
            direction, length = s_bend
            info['excess'] = S_BEND_EXCESS * step * step / length
            offset = offset + info['excess'] * direction
        info['dihedral'] = dihedral(self.frames[a], self.frames[b])
        self.poses[b] = self.poses[a].compose(flat_angle(unfolded), offset)
        return info

    def add_neck(self, a, b):
        bend = s_neck(self.frames[a], self.frames[b])
        info = self.attach(a, b) if bend is None else self.attach_s_neck(a, b, bend)
        info['kappa'] = neck_kappa(self.frames[a], self.frames[b])
        self.joints.append(Joint('neck', a, b, info))

    def attach_s_neck(self, a, b, bend):
        """Lay key b flat beside a, so far that the neck between them is as long as its S."""
        frame_a, frame_b = self.frames[a], self.frames[b]
        start = frame_a @ np.array([0.0, bend.y_a, 0, 1])
        end = frame_b @ np.array([0.0, bend.y_b, 0, 1])
        unfolded = unfold(frame_a, frame_b, (start[:3] + end[:3]) / 2)
        reach = (unfolded @ np.array([0.0, bend.y_b, 0, 1]))[:2] - (0.0, bend.y_a)
        distance = float(np.linalg.norm(reach))
        offset = unfolded[:2, 3] + (bend.length - distance) * reach / distance
        self.poses[b] = self.poses[a].compose(flat_angle(unfolded), offset)
        return {
            'h': float(unfolded[2, 3]),
            'dihedral': dihedral(frame_a, frame_b),
            'bend': math.degrees(max(abs(bend.arcs[0]), abs(bend.arcs[2]))),
            'L': bend.length,
            'wid': NECK_WIDTH,
            'curve': bend.points(),
        }

    def add_column(self, column, start_row):
        """Lay the rest of a column flat, starting from a key that is placed already."""
        rows = self.rows[column]
        for row in range(start_row, rows[-1]):
            self.add_neck(key_id(column, row), key_id(column, row + 1))
        for row in range(start_row, rows[0], -1):
            self.add_neck(key_id(column, row), key_id(column, row - 1))

    def add_loop(self, a, b):
        self.joints.append(Joint('loop', a, b, self.attach(a, b, self.midpoint(a, b))))

    def add_bridge(self, a, b, y_a, width=BRIDGE_WIDTH):
        """Add a bridge from the side of key a, at y_a, straight across to b. If it would miss much of b,
        both ends share that.
        """
        sign = self.x_sign(a, b)

        def across(y):
            end = self.frames[a] @ np.array([island_edge(sign), y, 0, 1])
            return end, (np.linalg.inv(self.frames[b]) @ end)[1]

        y_b = across(y_a)[1]
        missing = max(overhang(y_b, width) - BRIDGE_OVERHANG * width, 0.0)
        y_a -= math.copysign(missing / 2, y_b)
        end_a, y_b = across(y_a)
        end_b = self.frames[b] @ np.array([island_edge(-sign), y_b, 0, 1])
        length = float(np.linalg.norm(end_b[:3] - end_a[:3]))
        pivot = (end_a[:3] + end_b[:3]) / 2
        info = self.attach(a, b, pivot, s_bend=(np.array([sign, 0.0]), max(length, 1.0)))
        info.update(ya=y_a, yb=float(y_b), sx=sign, L=length, wid=width)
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


# ---------------------------------------------------------------- S-necks
@dataclass
class SNeck:
    """The flattest S of a neck, in the cross-section of its column: u along the neck from key a's edge,
    v up from a's plane. Two arcs of the same radius, with a straight piece between them.
    """

    north: float  # +1 if key b is behind key a, else -1
    y_a: float  # the neck's ends, in the y of a and of b
    y_b: float
    kappa: float  # 1 / the arcs' radius
    arcs: tuple  # the first arc's turn (radians, + up), the straight piece's length, the second arc's turn

    @property
    def length(self):
        first, straight, second = self.arcs
        return float((abs(first) + abs(second)) / self.kappa + straight)

    def points(self):
        """The curve's middle line, every S_STEP mm, as y, z in the axes of key a."""
        first, straight, second = self.arcs
        pieces = [(first / self.kappa, math.copysign(self.kappa, first)), (straight, 0.0)]
        pieces.append((second / self.kappa, math.copysign(self.kappa, second)))
        u, v, heading = 0.0, 0.0, 0.0
        points = [(u, v)]
        for length, kappa in pieces:
            steps = max(int(math.ceil(abs(length) / S_STEP)), 1)
            for _ in range(steps):
                ds = abs(length) / steps
                turn = kappa * ds
                chord = ds if turn == 0 else 2 * math.sin(turn / 2) / kappa
                u += chord * math.cos(heading + turn / 2)
                v += chord * math.sin(heading + turn / 2)
                heading += turn
                points.append((u, v))
        return [[self.y_a + self.north * u, v] for u, v in points]


def two_arc_curves(end, turn, radius):
    """The curves from (0, 0), heading along u, to `end`, heading at the angle `turn`: an arc, a straight
    piece and an arc, both arcs of this radius and turning at most S_ARC_MAX. As (first arc, straight
    piece, second arc), the arcs' turns signed.
    """
    curves = []
    for first in (1.0, -1.0):
        for second in (1.0, -1.0):
            centre_a = np.array([0.0, first * radius])
            centre_b = end + second * radius * np.array([-math.sin(turn), math.cos(turn)])
            between = centre_b - centre_a
            distance = float(np.linalg.norm(between))
            heading = math.atan2(between[1], between[0])
            if first == second:
                straight = distance
            elif distance >= 2 * radius:
                straight = math.sqrt(distance * distance - 4 * radius * radius)
                heading += first * math.atan2(2 * radius, straight)
            else:
                continue
            arc_a = (first * heading) % (2 * math.pi)
            arc_b = (second * (turn - heading)) % (2 * math.pi)
            if arc_a <= S_ARC_MAX and arc_b <= S_ARC_MAX:
                curves.append((first * arc_a, straight, second * arc_b))
    return curves


def flattest_s(end, turn):
    """The two-arc curve to `end` and `turn` whose arcs bend the least: kappa, arcs. kappa is inf if even
    a radius of 1 mm can't get there.
    """
    low, high = 0.0, 1.0
    curves = two_arc_curves(end, turn, 1 / high)
    if curves:
        for _ in range(40):
            middle = (low + high) / 2
            if two_arc_curves(end, turn, 1 / middle):
                high = middle
            else:
                low = middle
        radius = 1 / high
        arcs = min(two_arc_curves(end, turn, radius), key=lambda c: (abs(c[0]) + abs(c[2])) * radius + c[1])
    else:
        high, arcs = math.inf, (0.0, 0.0, 0.0)
    return high, arcs


FLATTEST_NECKS = {}  # flattest_neck by its two frames' bytes: the board and the layout measure the same necks again


def flattest_neck(frame_a, frame_b):
    """The flattest S (or C) of the neck between two keys of a column (the same frames: the same SNeck, unchanged)."""
    frame_a, frame_b = np.asarray(frame_a, float), np.asarray(frame_b, float)
    key = frame_a.tobytes() + frame_b.tobytes()
    if key not in FLATTEST_NECKS:
        if len(FLATTEST_NECKS) >= 100000:
            FLATTEST_NECKS.clear()
        FLATTEST_NECKS[key] = measure_flattest_neck(frame_a, frame_b)
    return FLATTEST_NECKS[key]


def measure_flattest_neck(frame_a, frame_b):
    north = 1.0 if position_in(frame_a, frame_b)[1] > 0 else -1.0
    y_a, y_b = (ISLAND_NORTH, ISLAND_SOUTH) if north > 0 else (ISLAND_SOUTH, ISLAND_NORTH)
    to_a = np.linalg.inv(frame_a)
    end = to_a @ frame_b @ np.array([0.0, y_b, 0, 1])
    heading = to_a[:3, :3] @ frame_b[:3, 1] * north
    target = np.array([north * (end[1] - y_a), end[2]])
    kappa, arcs = flattest_s(target, math.atan2(heading[2], north * heading[1]))
    return SNeck(north, y_a, y_b, kappa, arcs)


def s_neck(frame_a, frame_b):
    """The flattest S of the neck between two keys of a column, or None if it bends into a C: where
    the line where the two planes meet lies in the gap between the islands. Else one island lies below
    the other's plane, and unfolding about that line would make the neck too short, or negative.
    """
    bend = flattest_neck(frame_a, frame_b)
    start = (frame_a @ np.array([0.0, bend.y_a, 0, 1]))[:3]
    end = (frame_b @ np.array([0.0, bend.y_b, 0, 1]))[:3]
    hinge = hinge_point(frame_a, frame_b)
    along_a, along_b = frame_a[:3, 1] * bend.north, frame_b[:3, 1] * bend.north
    in_gap = (hinge - start) @ along_a >= 0 and (end - hinge) @ along_b >= 0
    return None if in_gap else bend


def bridge_kappa(frames, a, b):
    """How tightly the bridge from key a to key b bends (rad/mm), as shape_bridge measures it. frames: the boards'
    frames of both keys.
    """
    tree = KeyTree.__new__(KeyTree)  # only these two keys, a where the flat board starts
    tree.frames, tree.poses, tree.joints = frames, {a: Pose()}, []
    tree.add_bridge(a, b, *BRIDGES[a, b])
    shape_bridge(tree, tree.joints[-1])
    return tree.joints[-1].info['kappa']


def neck_kappa(frame_a, frame_b):
    """How tightly the neck between two keys of a column bends (rad/mm): an S-neck its flattest S, else the dihedral
    over the gap between the islands, laid flat. The board (add_neck) and the layout's limit both take it from here.
    """
    bend = s_neck(frame_a, frame_b)
    if bend is None:
        bend = flattest_neck(frame_a, frame_b)
        flat = unfold(frame_a, frame_b) @ np.array([0.0, bend.y_b, 0, 1])
        gap = float(np.linalg.norm(flat[:2] - (0.0, bend.y_a)))
        kappa = math.radians(dihedral(frame_a, frame_b)) / max(gap, 0.1)
    else:
        kappa = bend.kappa
    return kappa


def joint_kappa(a, b, plate_a, plate_b):
    """How tightly the board between two well keys bends (rad/mm), on the left or the right board, whichever is
    tighter: the boards are not mirror images, as the islands and the bridges' ends are not symmetric. None if
    no neck or bridge joins the keys. plate_a, plate_b: the keys' frames (the left half's, as in keyframes.json).
    """
    kappa = None
    same_column, rows_apart = a[1] == b[1], abs(int(a[3]) - int(b[3]))
    bridge = [pair for pair in ((a, b), (b, a)) if pair in BRIDGES]
    if same_column and rows_apart == 1:
        kappa = max(neck_kappa(pcb_frame(plate_a, side), pcb_frame(plate_b, side)) for side in 'LR')
    elif bridge:
        plates = {a: plate_a, b: plate_b}
        boards = [{key: pcb_frame(plate, side) for key, plate in plates.items()} for side in 'LR']
        kappa = max(bridge_kappa(frames, *bridge[0]) for frames in boards)
    return kappa


# ---------------------------------------------------------------- the number row of the pinky
def number_row_kappa(frames, key):
    """How tightly the neck from the key in front of a number-row key bends, at least (rad/mm)."""
    column = int(key[1])
    return flattest_neck(frames[key_id(column, 1)], frames[key]).kappa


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


def number_row_ranges(frames, back, limit, step=0.1):
    """The ranges of pinky_number_row_back, from 0 to limit, that the board can bend to. frames: those of the
    board under the keys when it is `back`.
    """
    start = number_row_moved(frames, -back)
    ranges = []
    for distance in np.append(np.arange(0.0, limit, step), limit):
        moved = number_row_moved(start, distance)
        if max(number_row_kappa(moved, key) for key in NUMBER_ROW) <= KAPPA_MAX:
            if ranges and ranges[-1][1] >= distance - step - 1e-9:
                ranges[-1][1] = distance
            else:
                ranges.append([distance, distance])
    return ranges


def check_number_row(frames):
    """The necks to c0r0 and c1r0 bend too tightly: pinky_number_row_back takes them off their column's arc."""
    for key in NUMBER_ROW:
        kappa = number_row_kappa(frames, key)
        if kappa > KAPPA_MAX:
            yield (
                f'the board between {key_id(int(key[1]), 1)} and {key} bends to a radius of {1 / kappa:.1f} mm, but'
                f' {1 / KAPPA_MAX:.1f} is the least: change pinky_number_row_back, or raise pinky_stagger or'
                ' well_row_gap, or lower curl_c0_c1 (python tools/assets.py inputs says which values work)'
            )


def number_row_problems(keyframes, back, stagger, curl):
    """For tools/assets.py inputs, in about a second, from keyframes.json: what is wrong with the board under
    the pinky's number row (pinky_number_row_back, pinky_stagger and curl_c0_c1 as they are set).
    """
    with open(keyframes) as f:
        keys = json.load(f)['keys']
    plates = {key['id']: np.array(key['matrix'], float) for key in keys}
    frames = {key: pcb_frame(plate, 'L') for key, plate in plates.items()}
    worst = max(NUMBER_ROW, key=lambda key: number_row_kappa(frames, key))
    kappa = number_row_kappa(frames, worst)
    problems = []
    if kappa > KAPPA_MAX:
        limit = number_row_limit(plates, back)
        ranges = number_row_ranges(frames, back, limit)
        allowed = ' or '.join(f'{a:.1f} to {math.floor(b * 10 + 1e-6) / 10:.1f}' for a, b in ranges) or 'nothing'
        problems.append(
            f'pinky_number_row_back {back:g} bends the key-well board between {key_id(int(worst[1]), 1)} and'
            f' {worst} to a radius of {1 / kappa:.1f} mm, but {1 / KAPPA_MAX:.1f} mm is the least. With'
            f' pinky_stagger {stagger:g} and curl_c0_c1 {curl:g} it may be {allowed} (at {limit:.2f} the number'
            ' row is level with c2r0); a higher pinky_stagger or a lower curl_c0_c1 allows more'
        )
    return problems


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


def relief_slot_y(y, direction, avoid):
    """y of a relief slot: the first that doesn't cut into parts. None if there is none."""
    result = None
    for _ in range(40):
        if not any(y0 - SLOT / 2 < y < y1 + SLOT / 2 for y0, y1 in avoid):
            result = y
            break
        y += 0.1 * direction
    return result


def relief_slots(pose, sign, bridge_y, half_width):
    """Slots in an island beside the end of a bridge. They let more of the bridge bend."""
    edge = island_edge(sign)
    outer = (EAR_EAST if sign > 0 else edge) + 0.6 * sign
    x0, x1 = sorted((outer, edge - RELIEF_DEPTH * sign))
    avoid = RELIEF_AVOID_EAST if sign > 0 else RELIEF_AVOID_WEST
    slots = []
    for direction in (-1, 1):
        y = bridge_y + direction * (half_width + SLOT / 2)
        y = relief_slot_y(y, direction, avoid)
        if y is not None:
            y0, y1 = y - SLOT / 2, y + SLOT / 2
            slots.append(Polygon(pose([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])))
    return slots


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
    gap += 2 * RELIEF_DEPTH
    step = abs(info['h'])
    # the S is two equal arcs
    info.update(
        gap=gap,
        bend=math.degrees(math.atan2(2 * step, gap)) + info['dihedral'] / 2,
        kappa=4 * step / gap**2 + math.radians(info['dihedral']) / gap,
    )
    return relief_slots(pose_a, sign, y_a, half) + relief_slots(pose_b, -sign, y_b, half)


def strip_along(path, width):
    return LineString(path).buffer(width / 2, cap_style=2, join_style=2)


def loop_leg_x(tree, key, other):
    """x of a loop's leg, on the side of its key away from the other key."""
    return -tree.x_sign(key, other) * LOOP_LEG_X[key]


def shape_loop(tree, joint):
    """A U: out from the front of island a, across, and back into island b."""
    x_a = loop_leg_x(tree, joint.a, joint.b)
    x_b = tree.x_sign(joint.a, joint.b) * LOOP_LEG_X[joint.b]
    root, bar = ISLAND_SOUTH + OVERLAP, ISLAND_SOUTH - LOOP_DEPTH
    path = np.r_[
        tree.poses[joint.a]([(x_a, root), (x_a, bar)]),
        tree.poses[joint.b]([(x_b, bar), (x_b, root)]),
    ]
    joint.info.update(path=path.tolist(), flat_len=float(LineString(path).length))
    joint.shape = strip_along(path, BRIDGE_WIDTH)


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

    @property
    def south(self):
        return STRIP_NORTH - STRIP_DEPTH

    def off_spine(self):
        """The part of the strip that must not touch the loops."""
        return self.shape.difference(self.spine.buffer(STRIP_GAP))


def make_strip(tree, keep_clear):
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
    return Strip(c4_sign, c2_end, c4_end, outline, spine_outline, shape, spine)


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
    """Where a column's front lip is: the key, and the middle of the edge in the key's axes."""
    key = key_id(column, tree.rows[column][-1])
    x, y = 0.0, ISLAND_SOUTH
    if column in (2, 3):
        # on the strip's front edge
        centre = tree.poses[key]([(0.0, 0.0)])
        key = STRIP_KEY
        x = float(tree.poses[STRIP_KEY].inv(centre)[0][0])
        y = strip.south
    elif column == 4:
        # on the loop
        x = loop_leg_x(tree, key, 'c3r4')
        y = ISLAND_SOUTH - LOOP_DEPTH - BRIDGE_WIDTH / 2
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


def make_lip(tree, column, end, key, x, y):
    """A lip's entry in the layout file. Its points are in the case's coordinates."""
    sign = 1.0 if end == 'top' else -1.0
    west, east = x - LIP_W / 2, x + LIP_W / 2
    inner, outer = y - sign * OVERLAP, y + sign * LIP_OUT
    lip = Polygon([(west, inner), (east, inner), (east, outer), (west, outer)])
    west, east = west - LIP_KEEP, east + LIP_KEEP
    inner, outer = y - sign * LIP_KEEP, y + sign * (LIP_OUT + LIP_KEEP)
    keepout = Polygon([(west, inner), (east, inner), (east, outer), (west, outer)])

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
    for column in COLUMNS:
        top_key = key_id(column, tree.rows[column][0])
        lips.append(make_lip(tree, column, 'top', top_key, 0.0, ISLAND_NORTH))
        key, x, y = bottom_lip_position(tree, strip, column)
        lips.append(make_lip(tree, column, 'bottom', key, x, y))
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
    parts lie alike (gen_well.py PLACES), so those on its first socket's key's island; the socket is at the key's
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
def island_cuts(plates=None):
    """case_steps.board_trims at every step of the well (case_steps.layout_step), with the case's default settings:
    {key: [(side, (cuts of the left board's rectangles, of the right's))]}, in the left half's key axes, side +1 or -1
    in x; and the problems: a cut nearer than EDGE_GAP to copper (case_steps.trim_rooms). plates: the left half's
    key frames, as a tuple of (key, frame) (default: the applied layout's).
    """
    here = os.path.join(HERE, '..', '..', 'case')
    sys.path[:0] = [os.path.join(here, 'generator'), os.path.join(here, 'source', 'layout')]
    import case_steps  # noqa: E402  the case's steps (and their rule for the boards)
    import envelopes  # noqa: E402

    if plates is None:
        meta = read_holders()
        plates = tuple((k, np.array(m, float).reshape(4, 4)) for k, m in zip(meta['ids'], meta['trsfs']) if k[0] == 'c')
    keys = [{'id': k, 'M': np.asarray(m, float), 'u': 1.0} for k, m in plates]
    rule = case_steps.rule({})
    cuts, problems = {}, []
    for column in range(6):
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
    (left, right), z_mid, half, copper = key_boards(key)
    made = []
    for side, rectangles in (('L', left), ('R', right)):
        with open(os.path.join(HERE, f'layout_{side}.json')) as f:
            found = json.load(f)['keys'].get(key['id'], {}).get('rectangles')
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


def board_room(plates):
    """How much room the boards have where moving keys can take it, on the left or the right board, whichever has
    less, as build shapes them and check_joints and check_connectors measure them: {(part, what): mm}, below 0 too
    little. How much further than SLOT each bridge, loop and arm is from the island of every other key: (joint,
    'island ' + key); the islands of two keys that no joint joins from each other (check_islands): ('island ' + a,
    'island ' + b); how much further than EDGE_GAP the pads of J1 and J2 are inside the outline: (connector, 'board
    edge'). plates: the well keys' frames (the left half's, as in keyframes.json).
    """
    room = {}
    for side in 'LR':
        tree = KeyTree(side, plates)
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
        if key != STRIP_KEY and keepout.distance(strip.shape) < LIP_CLEARANCE:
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
        'yn': STRIP_NORTH,
        'd': STRIP_DEPTH,
        'spine': [list(point) for point in strip.spine_outline],
    }


def no_via_areas(tree):
    """Where the board bends and no via may be: the arm, between its islands (as the thumb board's joints)."""
    arm = next(joint for joint in tree.joints if joint.kind == 'arm')
    free = arm.shape.difference(tree.island(arm.a)).difference(tree.island(arm.b))
    return [[rings(piece) for piece in shapely.get_parts(free) if piece.area > 1e-6]]


def layout_document(side, tree, strip, lips, outline_rings, problems):
    return {
        'side': side,
        'z_mid': Z_MID,
        'pcb_t': PCB_T,
        'keys': {
            key: {'pose': tree.poses[key].tolist(), 'M': frame.tolist()}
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
    if 'bend' in info:
        line += f" h {info['h']:+5.2f} bend/end {info['bend']:5.1f} deg"
    if 'kappa' in info:
        line += f" kappa {info['kappa']:.3f}"
        if info['kappa'] > KAPPA_MAX * 1.35:
            line += ' HIGH'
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


def shape_board(tree):
    """Shape the joints, the strip and the lips of a board, and its outline: strip, lips, islands, outline and its
    rings.
    """
    slots = shape_joints(tree)
    islands = {key: tree.island(key) for key in tree.frames}
    keep_clear = strip_keep_clear(islands)
    strip = make_strip(tree, keep_clear)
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
    tree = KeyTree(side, cut=cut_rectangles(cuts, side))
    strip, lips, islands, outline, outline_rings = shape_board(tree)

    problems = [
        *cut_problems,
        *check_islands(tree, islands),
        *check_joints(tree, islands),
        *check_lips(tree, islands, strip, lips),
        *check_strip(tree, islands, strip),
        *check_connectors(tree, strip, outline),
        *check_outline(outline),
        *check_number_row(tree.frames),
    ]
    document = layout_document(side, tree, strip, lips, outline_rings, problems)
    with open(os.path.join(HERE, f'layout_{side}.json'), 'w') as f:
        json.dump(document, f, indent=1)
    print_report(side, tree, strip, outline, problems)
    return problems


# ---------------------------------------------------------------- strip connectors
J1_LENGTH = 24.35  # of the Molex connector that the place was made for
J2_LENGTH = 20.4  # of the 2x8 header
J2_BOX = (J2_LENGTH, 5.1, 12.0)  # the 2x8 header with a plug: length, depth, height (the case leaves room)
CONNECTOR_END_GAP = 0.3  # from a connector to the strip's end
CONNECTOR_Y = 3.9  # from the strip's back edge to the middle of the connectors
CONNECTOR_PADS = {'J1': (15.5, 5.5), 'J2': (19.48, 4.24)}  # the extent of their pads, along and across the strip
EDGE_GAP = 0.3  # from a pad to the board's edge: the boards' min_copper_edge_clearance (gen_well.py), as DRC checks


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
    problems = [problem for side in sys.argv[1:] or ['L', 'R'] for problem in build(side)]
    if problems:
        sys.exit(
            'the key-well board cannot be made, for the reasons above: bring the options of [layout] in '
            'odyssey.toml closer to their defaults'
        )
