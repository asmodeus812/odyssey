"""geom.py: work out the shape of the thumb boards.

    python3 geom.py [L] [R]      -> layout_<side>.json, and prints a report of the joints

Like the key-well board (well/geom.py), the board is cut into islands, one under each key, connected
by narrow joints that bend:

    connectors and U2
      |-- neck to U3
      |-- arm, past U3's outer side, to N
            |-- neck to T2
                  |-- neck to T3

The upper keys are about 3 mm higher than the lower ones, so the arm bends into an S. It can't go
between U2 and U3, where the gap is too narrow.

Flat coordinates, in mm: x and y of the key U2, seen from the keycaps. KiCad's y is the other way
round. The right half's keys are mirrored in x, but its parts can't be: they are turned instead.

A lower key's island is laid out in axes along the key (x) and along the row (y). A lower key longer than 1u has its
switch turned a quarter in its holder (case/source/holders/holders.py switch_frame), so the switch's axes are those.
A 1u key's switch sits as the key, as on the upper keys and the key-well board: the island's axes are the switch's
turned a quarter (ROW_TURN), and the parts lie in them turned back.
"""

import itertools
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'case', 'generator'))
try:
    from shapely.geometry import LineString, Polygon, box
    from shapely.ops import unary_union
    from thumb_way_in import MAX_ROWS_OVERLAP, ThumbRows  # the board's upper row on its way into the case
except ImportError:  # KiCad's python: gen_thumbs.py only needs the constants
    pass

LIB = os.path.join(HERE, '..', 'lib')
sys.path.insert(0, LIB)
from flex_layout import (  # noqa: E402
    BOARD_BEND,
    BOARD_BENDS,
    LIP_KEEP,
    LIP_OUT,
    LIP_W,
    OVERLAP,
    PCB_T,
    SLOT,
    SLOT_BUFFER,
    Z_MID,
    Pose,
    check_outline,
    dihedral,
    flat_angle,
    float_points,
    hinge_axis,
    hinge_point,
    lay_apart,
    make_outline,
    pcb_frame,
    position_in,
    read_holders,
    rings,
    strip_bend,
    strip_record,
    unfold,
)

KEYS = ('U2', 'U3', 'N', 'T2', 'T3')
U_KEYS = ('U2', 'U3')
T_KEYS = ('N', 'T2', 'T3')
T_NECKS = (('N', 'T2'), ('T2', 'T3'))

# A lower key's island axes from its switch's, when the switch sits as the key (1u): x along the key, y along the row
ROW_TURN = np.array([[0.0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

# ---- parts, in the switch's own axes
SOCKET_PADS = ((-7.36, 2.54), (6.09, 5.08))  # Hotswap_MX_CPG151101S11-16
SOCKET_PAD_HALF = (1.275, 1.25)
LED = (0.0, -5.08)  # SK6812MINI-E reverse mount, under the MX LED window
# half the size of the area that the pads cover
LED_HALF = (3.4, 1.16)
DIODE_HALF = (2.10, 0.60)  # 1N4148W SOD-123
CAP_HALF = (2.05, 0.9)  # 100 nF 1206 (pcb/lib/parts.py)
CAP_LED_GAP = 0.89  # from the LED's pads to the cap's

# ---- islands
U_HALF_LENGTH = 8.6
U_OUTER = 8.0  # the case is close at the outer front corners
U_GAP_SIDE = 6.45  # as narrow as the parts allow, on the side of the other U key
U_BUMP_ROOT = 6.0  # where the bumps around the socket's pads start
PAD_EDGE = 0.35  # from a pad to the edge: 0.05 more than the rule
T_Y0, T_Y1 = -7.1, 7.0  # 0.5 past the hole for the LED
T_FRONT_MARGIN = 0.5  # past the diode
T_BACK_MARGIN = 0.85  # past the socket pad
T_BACK_STRIP = 2.5  # for tracks behind the sockets; narrower if the upper keys are close

# ---- joints
ARM_WIDTH = 3.8  # for 8 tracks
T_NECK_WIDTH = 5.0
U_NECK_Y = (10.0, 16.0)  # the U2|U3 neck, behind the keys
U_NECK_BEND = 3.0  # length of it that can bend
HOLDER_HALF = 9.0  # half the width of N's holder
TAB_PAST_HOLDER = 0.5  # N's tab ends this far past the holder, and only then can the arm bend
TAB_HALF_WIDTH = ARM_WIDTH / 2 + 0.6
KAPPA_MAX = BOARD_BENDS['safe']  # a strip that bends more, rad/mm: a warning, as on the key-well board
# the tightest each kind of strip may bend, rad/mm. The arm: a radius of 30 mm, where the surface stretches by 1 %,
# whatever board_bend is. The necks: board_bend, as on the key-well board.
BEND_MAX = {'arm': 1 / 30.0, 'neck': BOARD_BENDS[BOARD_BEND]}

# ---- the "zone", where the connectors are, in U2's axes; x is measured toward U3
ZONE_FRONT, ZONE_BACK = 8.0, 26.5
ZONE_BLOCK_FRONT = U_NECK_Y[1] + SLOT  # front of the part behind U3
ROOT_Y_MAX = ZONE_BLOCK_FRONT  # the arm starts in front of the connectors
ZONE_EAST = 31.2  # at least; it goes out to the arm's outer edge
# the side away from U3: straight, then leaning out to avoid the key-well board
ZONE_WEST_X, ZONE_WEST_BEND, ZONE_WEST_LEAN = 2.0, 12.1, 0.195
# a corner is cut off here, to make room for a clip
ZONE_CHAMFER_Y, ZONE_CHAMFER_X, ZONE_CHAMFER_CORNER = 21.5, 7.5, (6.0, 24.0)
U3_EXTENSION_X = 2.0  # U3's back extension goes this far past U3's middle
MOLEX_AT = (10.3, 20.6)  # the middle of J1: its pads stay clear of the edge cut back for the key-well board
HEADER_AT = (24.7, 21.0)  # the middle of J2
# room for the connectors: length, depth, height below the board
MOLEX_BOX = (14.45, 5.4, 5.6)  # Molex 39-53-2105
HEADER_BOX = (12.7, 5.1, 12.0)  # a 2x5 header with a plug


def holder_frames():
    """The thumb keys' switch frames (the holders'), the left half's, from the case's holders."""
    meta = read_holders()
    frames = {}
    for key, matrix in zip(meta['ids'], meta['trsfs']):
        if key in KEYS:
            frame = np.array(matrix, float).reshape(4, 4)
            frame[2, 3] -= meta['floorZ']
            frames[key] = frame
    return frames


def key_frames(side, holders):
    """The keys' board frames, from their switches' (holders: holder_frames), and how far each key's switch is turned
    in its frame, degrees: a quarter on the lower keys when their switches sit as the keys, their x along the row.
    """
    frames = {key: pcb_frame(frame, side) for key, frame in holders.items()}
    turns = dict.fromkeys(KEYS, 0.0)
    x, y, _ = position_in(frames['N'], frames['T2'])
    if abs(x) > abs(y):
        for key in T_KEYS:
            frames[key] = frames[key] @ ROW_TURN
            turns[key] = 90.0
    return frames, turns


def key_signs(frames):
    """Sign of a direction in the key's axes: for a U key toward the other one, for a T key to the
    front.
    """
    return {
        'U2': 1.0 if position_in(frames['U2'], frames['U3'])[0] > 0 else -1.0,
        'U3': 1.0 if position_in(frames['U3'], frames['U2'])[0] > 0 else -1.0,
        **{key: 1.0 if frames[key][1, 0] < 0 else -1.0 for key in T_KEYS},
    }


def box_between(xa, xb, ya, yb):
    return box(min(xa, xb), min(ya, yb), max(xa, xb), max(ya, yb))


def centred_box(x, y, half_x, half_y):
    return box(x - half_x, y - half_y, x + half_x, y + half_y)


# ---------------------------------------------------------------- per-key parts and islands
def sits_as_key(key, turn):
    """Does the key's switch sit as the key, with its LED to the back, as on the key-well board? The upper keys' do,
    and the lower keys' when they are 1u (turned in their frames)."""
    return key in U_KEYS or bool(turn)


def on_board(at, key, turn):
    """A place x, y, angle in the switch footprint's axes, in the key's board axes: turned 180 degrees about the key's
    centre where the switch sits as the key (socket south, LED north), then by the switch's turn in the frame."""
    x, y, rotation = at
    if sits_as_key(key, turn):
        x, y, rotation = -x, -y, (rotation + 180.0) % 360
    if turn:
        c, s = round(math.cos(math.radians(turn))), round(math.sin(math.radians(turn)))
        x, y, rotation = c * x - s * y, s * x + c * y, (rotation + turn) % 360
    return x, y, rotation


def key_parts(key, sign, turn):
    """Where a key's switch, LED, diode and capacitor are, in its board axes: x, y, angle."""
    parts = {'SW': (0.0, 0.0, 0.0), 'L': (*LED, 0.0)}
    # the cap: upright beside the LED, on the side away from the diode, on every key
    cap_x = LED_HALF[0] + CAP_LED_GAP + CAP_HALF[1]
    if sits_as_key(key, turn):
        # upright beside the LED, as the holder's wall is in the way at the front
        parts['D'] = (sign * 4.9, -4.0, 90.0)
    else:
        # at the front, along the key; the lip there leaves no room for the cap
        parts['D'] = (sign * 9.3, -3.7, 90.0)
    parts['C'] = (-sign * cap_x, -4.0, 90.0)
    return {name: on_board(at, key, turn) for name, at in parts.items()}


def socket_pad_boxes(key, turn):
    return [centred_box(*on_board((x, y, 0.0), key, turn)[:2], *SOCKET_PAD_HALF) for x, y in SOCKET_PADS]


def pad_boxes(key, sign, turn):
    """The area that the pads of a key's parts cover, in its board axes."""
    parts = key_parts(key, sign, turn)
    boxes = socket_pad_boxes(key, turn)
    for name, (along, across) in (('L', LED_HALF), ('D', DIODE_HALF), ('C', CAP_HALF)):
        x, y, rotation = parts[name]
        if rotation % 180:
            along, across = across, along
        boxes.append(centred_box(x, y, along, across))
    return boxes


def u_island(key, sign):
    """The island of an upper key (U2, U3): a rectangle, cut short on the side of the gap between the two,
    with bumps where a socket pad would otherwise be too near its edge.
    """
    y0, y1 = -U_HALF_LENGTH, U_HALF_LENGTH
    if sign > 0:
        beyond_gap_side = box(U_GAP_SIDE, y0 - 1, 20, y1 + 1)
    else:
        beyond_gap_side = box(-20, y0 - 1, -U_GAP_SIDE, y1 + 1)
    island = box(-U_OUTER, y0, U_OUTER, y1).difference(beyond_gap_side)
    for pad in socket_pad_boxes(key, 0.0):
        needed = pad.buffer(PAD_EDGE, join_style=2)
        if not needed.within(island):
            x0, pad_y0, x1, pad_y1 = needed.bounds
            if x0 < 0:
                bump = box(x0, pad_y0, -U_BUMP_ROOT, pad_y1)
            else:
                bump = box(U_BUMP_ROOT, pad_y0, x1, pad_y1)
            island = island.union(bump)
    return island


def t_body(key, sign, back_strip, turn):
    """The body of a lower key's island (T3, T2, N): a rectangle along the key around all its pads, at least
    U_HALF_LENGTH to either end as on the upper keys (so that the lips' keep-outs stay off the socket), T_Y0 to T_Y1
    along the row."""
    pads = pad_boxes(key, sign, turn)
    xs = [pad.bounds[0] for pad in pads] + [pad.bounds[2] for pad in pads]
    front = max(max(sign * x for x in xs) + T_FRONT_MARGIN, U_HALF_LENGTH)
    back = max(max(-sign * x for x in xs) + T_BACK_MARGIN + back_strip, U_HALF_LENGTH)
    x0, x1 = sorted((sign * front, -sign * back))
    return box(x0, T_Y0, x1, T_Y1)


def t_island(key, sign, back_strip, turn):
    """The island of a lower key: its body, with a bump where a pad would otherwise be too near its edge (the socket's
    pads stick out along the row where the switch sits as the key)."""
    island = t_body(key, sign, back_strip, turn)
    for pad in pad_boxes(key, sign, turn):
        needed = pad.buffer(PAD_EDGE, join_style=2)
        if not needed.within(island):
            island = island.union(needed)
    return island


def island_outline(key, sign, back_strip, turn):
    return u_island(key, sign) if key in U_KEYS else t_island(key, sign, back_strip, turn)


class Edge(NamedTuple):
    """A straight edge of an island, in the key's axes."""

    axis: str  # the edge faces along x or y
    sign: float  # in this direction
    position: float

    def point(self, along, out):
        """The point at a position along the edge, and a distance out from it."""
        across = self.position + self.sign * out
        return (across, along) if self.axis == 'x' else (along, across)

    def rectangle(self, along, half_width, inside, outside):
        a0, a1 = along - half_width, along + half_width
        return Polygon(
            [
                self.point(a0, -inside),
                self.point(a1, -inside),
                self.point(a1, outside),
                self.point(a0, outside),
            ]
        )

    def vectors(self):
        """Unit vectors out from the edge and along it."""
        if self.axis == 'x':
            result = (self.sign, 0, 0), (0, 1, 0)
        else:
            result = (0, self.sign, 0), (1, 0, 0)
        return result


def t_edges(island, sign):
    """The front and back edge of a lower thumb key's island."""
    x0, _, x1, _ = island.bounds
    front, back = (x1, x0) if sign > 0 else (x0, x1)
    return Edge('x', sign, front), Edge('x', -sign, back)


# ---------------------------------------------------------------- the board
class Board:
    """The keys of one half, where they are on the flat board, and the board's parts."""

    def __init__(self, side, back_strip, holders):
        self.frames, self.turns = key_frames(side, holders)
        self.signs = key_signs(self.frames)
        self.g = self.signs['U2']  # direction of U3 in x
        # in the keys' axes
        self.islands = {key: island_outline(key, self.signs[key], back_strip, self.turns[key]) for key in KEYS}
        self.bodies = {key: t_body(key, self.signs[key], back_strip, self.turns[key]) for key in T_KEYS}
        # where the line where the U2 and U3 planes meet crosses the U2|U3 neck: the middle of the bend
        self.u_hinge_x = self.hinge_x_at('U2', 'U3', sum(U_NECK_Y) / 2)
        self.poses = {'U2': Pose()}
        u2_end, u3_end, along, along_u3 = self.u_neck_ends()
        self.u_neck = self.strip_bend('U2', 'U3', u2_end, u3_end, along, U_NECK_Y[1] - U_NECK_Y[0], along_u3)
        self.poses['U3'], _ = lay_apart(self.poses['U2'], self.frames['U2'], self.frames['U3'], u2_end, u3_end,
                                        self.u_neck.length)
        self.parts = []  # polygons that make up the board
        self.owners = []  # (key, polygon): the key that each part of the board bends along with
        self.no_vias = []
        self.joints = []

    def strip_bend(self, a, b, point_a, point_b, along, width, along_b=None):
        """How a strip from a's island (at point_a, in a's axes) to b's (point_b) bends (flex_layout.strip_bend)."""
        relative = np.linalg.inv(self.frames[a]) @ self.frames[b]
        return strip_bend(relative, point_a, point_b, along, width, along_b)

    def u_neck_ends(self):
        """Where the U2|U3 neck may start to bend, U_NECK_BEND / 2 to either side of the line where the planes of U2
        and U3 meet, in U2's axes and, folded over that line, in U3's; and the way it runs in each: (point in U2,
        point in U3, along in U2, along in U3)."""
        g, half, middle = self.g, U_NECK_BEND / 2, sum(U_NECK_Y) / 2
        folded = np.linalg.inv(unfold(self.frames['U2'], self.frames['U3']))  # U2's flat axes to U3's
        in_u3 = folded @ np.array([self.u_hinge_x + g * half, middle, 0.0, 1.0])
        return (self.u_hinge_x - g * half, middle), tuple(in_u3[:2]), (g, 0.0), tuple(folded[:2, 0] * g)

    def t_neck_ends(self, a, b):
        """Where the neck between two lower keys leaves each island, and the way it runs: the middle of the back
        strip at the edge facing the other key."""
        side = 1.0 if position_in(self.frames[a], self.frames[b])[1] > 0 else -1.0  # is b behind or in front of a?
        y_a, y_b = (T_Y1, T_Y0) if side > 0 else (T_Y0, T_Y1)
        return (np.mean(back_strip(self, a)), y_a), (np.mean(back_strip(self, b)), y_b), (0.0, side)

    def t_neck_bend(self, a, b):
        return self.strip_bend(a, b, *self.t_neck_ends(a, b), T_NECK_WIDTH)

    def hinge_in(self, a, b):
        """A point on the line where the planes of a and b meet, in a's axes."""
        point = hinge_point(self.frames[a], self.frames[b])
        return (np.linalg.inv(self.frames[a]) @ np.r_[point, 1])[:2]

    def hinge_x_at(self, a, b, y):
        """The x, in a's axes, where the line where the planes of a and b meet crosses y."""
        point, direction = self.hinge_in(a, b), self.hinge_direction_in(a, b)
        return float(point[0] + direction[0] * (y - point[1]) / direction[1])

    def hinge_direction_in(self, a, b):
        axis, _ = hinge_axis(self.frames[a], self.frames[b])
        return (np.linalg.inv(self.frames[a])[:3, :3] @ axis)[:2]

    def dihedral(self, a, b):
        return dihedral(self.frames[a], self.frames[b])

    def flat_island(self, key):
        return self.poses[key].place(self.islands[key])

    def outermost(self, polygon):
        """How far a polygon reaches toward U3's outer side."""
        return max(self.g * x for x, _ in polygon.exterior.coords)

    def add_part(self, polygon, owner=None):
        self.parts.append(polygon)
        if owner is not None:
            self.owners.append((owner, polygon))


# ---------------------------------------------------------------- arm
@dataclass
class ArmRoute:
    """The arm's way past U3. x is measured toward U3's outer side."""

    inner_x: float  # one slot past U3's extension
    centre_x: float
    root_y: float  # where the arm starts
    u3_outer_x: float


def arm_route(board, root_shift):
    """The zone reaches down beside U3's extension and ends a little behind U3. From there the arm
    goes on, one slot away from U3. With a root_shift, it starts this much further back.
    """
    u3 = board.flat_island('U3')
    u3_outer = board.outermost(u3)
    extension_end = (-board.signs['U3'] * U3_EXTENSION_X, board.islands['U3'].bounds[3])
    return ArmRoute(
        inner_x=board.g * board.poses['U3']([extension_end])[0][0] + SLOT,
        centre_x=u3_outer + SLOT + ARM_WIDTH / 2,
        root_y=max(y for _, y in u3.exterior.coords) + LIP_OUT + SLOT + root_shift,
        u3_outer_x=u3_outer,
    )


@dataclass
class TabPlan:
    """The tab on N's outer side, where the arm ends."""

    edge: Edge
    length: float
    start: float  # where along the edge to try first
    direction: float  # and in which direction to go on


def plan_tab(board):
    """Where the arm arrives at N: on the edge of N's island that faces outward the most, as near to U3 as
    possible. A tab sticks out there for the arm to land on.
    """
    # the pivot doesn't matter here: it changes N's position but not its angle
    angle = flat_angle(unfold(board.frames['U2'], board.frames['N']))
    c, s = math.cos(angle), math.sin(angle)
    flat_x, flat_y = np.array([c, s]), np.array([-s, c])  # N's axes on the flat board

    x0, y0, x1, y1 = board.bodies['N'].bounds
    edges = [Edge('x', -1, x0), Edge('x', 1, x1), Edge('y', -1, y0), Edge('y', 1, y1)]

    def outwardness(edge):
        axis = flat_x if edge.axis == 'x' else flat_y
        return board.g * (edge.sign * axis)[0]

    edge = max(edges, key=outwardness)
    if edge.axis == 'x':
        low, high, towards_u3 = y0, y1, flat_y[1]
    else:
        low, high, towards_u3 = x0, x1, flat_x[1]
    if towards_u3 > 0:
        start = high - TAB_HALF_WIDTH - 0.3
    else:
        start = low + TAB_HALF_WIDTH + 0.3
    length = HOLDER_HALF + TAB_PAST_HOLDER - abs(edge.position)
    return TabPlan(edge, length, start, -np.sign(towards_u3))


@dataclass
class Arm:
    route: ArmRoute
    tab_along: float  # where the tab is along N's edge
    tab_length: float
    tab: object  # on the flat board
    shape: object
    path: np.ndarray  # the arm's middle line
    free_length: float
    step: float
    poses: dict
    islands: dict  # on the flat board
    clearance: float  # gap to the other islands
    n_clearance: float
    bend: tuple = None  # arm_bend's, once measured


def unfold_n(board, root, tab_end):
    """N unfolded onto U2's plane, about the middle between a point in U2's axes and one in N's (the arm's ends): its
    Pose, and the arm's step in height."""
    start = board.frames['U2'] @ np.r_[root, 0, 1]
    end = board.frames['N'] @ np.r_[tab_end, 0, 1]
    unfolded = unfold(board.frames['U2'], board.frames['N'], (start[:3] + end[:3]) / 2)
    return Pose(flat_angle(unfolded), *unfolded[:2, 3]), float(unfolded[2, 3])


def lay_t_row(board, pose_n):
    """Where all the keys are, with N at pose_n and T2 and T3 beside it, each neck as long as bends it the least."""
    poses = {**board.poses, 'N': pose_n}
    for a, b in T_NECKS:
        point_a, point_b, _ = board.t_neck_ends(a, b)
        length = board.t_neck_bend(a, b).length
        poses[b], _ = lay_apart(poses[a], board.frames[a], board.frames[b], point_a, point_b, length)
    return poses


def arm_line(board, route, plan, along, pose_n):
    """The arm's middle line on the flat board, to N's tab at pose_n: from the zone, past U3's outer side to where it
    turns toward the tab, across to the tab's end. And the tab's end and the way out of N there."""
    g, edge = board.g, plan.edge
    tab_end = np.array(edge.point(along, plan.length))
    end = pose_n([tab_end])[0]
    outwards = pose_n([edge.point(along, plan.length + 1.0)])[0] - end
    approach = end + 1.0 * outwards
    beyond_holder = board.outermost(pose_n.place(board.bodies['N'])) + plan.length + ARM_WIDTH / 2
    leg_x = g * max(route.centre_x, g * approach[0], beyond_holder)
    return np.array([[leg_x, route.root_y], [leg_x, approach[1]], approach, end]), end, outwards


def make_arm(board, route, plan, along):
    """The arm to a tab at a position along N's edge, and the lower keys placed by it. N is unfolded, then moved
    along the arm's run past U3 until the run is as long as bends it the least, as the necks are: that leaves the run's
    ends where they are on U2 and on N, so it bends the same."""
    g, edge = board.g, plan.edge
    tab_end = np.array(edge.point(along, plan.length))
    root = np.array([g * route.centre_x, route.root_y])
    pose_n, step = unfold_n(board, root, tab_end)
    centre, _, _ = arm_line(board, route, plan, along, pose_n)
    bend, _, run = run_bend(board, centre, pose_n)
    flat = float(np.linalg.norm(centre[1] - centre[0]))
    pose_n = Pose(pose_n.angle, *(pose_n.offset + (bend.length - flat) * run))
    centre, end, outwards = arm_line(board, route, plan, along, pose_n)
    poses = lay_t_row(board, pose_n)
    islands = {key: poses[key].place(board.islands[key]) for key in KEYS}
    tab = pose_n.place(edge.rectangle(along, TAB_HALF_WIDTH, OVERLAP, plan.length))
    path = np.vstack([centre[0] + [0, OVERLAP], centre[1:-1], end - OVERLAP * outwards])
    shape = LineString(path).buffer(ARM_WIDTH / 2, cap_style=2, join_style=2)

    in_zone = box_between(-60, 60, route.root_y - 0.01, 60)
    free = shape.difference(in_zone).difference(tab.buffer(0.01))
    others = [islands[key] for key in KEYS if key != 'N']
    arm_clearance = min(free.distance(island) for island in others)
    tab_clearance = min(tab.distance(island) for island in others)
    return Arm(
        route=route,
        tab_along=along,
        tab_length=plan.length,
        tab=tab,
        shape=shape,
        path=path,
        free_length=float(LineString(centre).length),
        step=step,
        poses=poses,
        islands=islands,
        clearance=min(arm_clearance, tab_clearance - 0.2),
        n_clearance=free.distance(islands['N']),
    )


def find_arm(board, route, plan):
    """The arm whose tab is nearest to U3, with room for the slots."""
    result = None
    for i in range(60):
        along = float(plan.start + plan.direction * 0.2 * i)
        arm = make_arm(board, route, plan, along)
        if arm.clearance >= SLOT - 1e-6 and arm.n_clearance >= plan.length - 0.05:
            result = arm
            break
    return result


def possible_arms(side, holders):
    """The boards and arms to choose from, the best first. An arm that starts further back is longer, and so
    bends less. Lower islands with a narrower strip at the back stay further from the upper keys.
    """
    for back_strip in np.arange(T_BACK_STRIP, -1e-6, -0.1):
        board = Board(side, back_strip, holders)
        plan = plan_tab(board)
        root_shift = 0.0
        while arm_route(board, root_shift).root_y <= ROOT_Y_MAX:
            arm = find_arm(board, arm_route(board, root_shift), plan)
            if arm is not None:
                board.poses = arm.poses
                yield board, arm
            root_shift += 0.5


def choose_arm(side, holders):
    """The keys on the board, and the arm: the first without a problem. If all have one, the first of all. None if
    there is no arm at all.
    """
    first, good = None, None
    for board, arm in possible_arms(side, holders):
        first = first or (board, arm)
        problems = [
            *check_islands(arm.islands),
            *check_lips(arm.islands, make_lips(board)),
            *check_arm_bend(board, arm),
        ]
        if not problems:
            good = board, arm
            break
    chosen = good or first
    if chosen is not None:
        chosen[0].poses = chosen[1].poses
    return chosen


def rows_room(holders):
    """How much room the board has between an upper key and the lower keys, as choose_arm lays it out and
    check_islands and check_lips measure it: how much further than SLOT the upper key's island is from each lower key's,
    and the lips of each from the other's island, on the left or the right board, whichever has less: {(upper key,
    lower key): mm}, below 0 too little. holders: the keys' switch frames, the left half's, as holder_frames.
    """
    room = {}
    for side in 'LR':
        chosen = choose_arm(side, holders)
        if chosen is None:
            found = dict.fromkeys(itertools.product(U_KEYS, T_KEYS), -np.inf)
        else:
            board, arm = chosen
            lips = make_lips(board)
            found = {}
            for upper, lower in itertools.product(U_KEYS, T_KEYS):
                pieces = [(arm.islands[upper], arm.islands[lower])]
                pieces += [
                    (Polygon(lip['flat']), arm.islands[other])
                    for lip in lips
                    for key, other in ((upper, lower), (lower, upper))
                    if lip['key'] == key
                ]
                found[upper, lower] = min(a.distance(b) for a, b in pieces) - SLOT
        for pair, value in found.items():
            room[pair] = min(room.get(pair, np.inf), value)
    return room


# ---------------------------------------------------------------- zone and joints
def zone_west(y):
    return ZONE_WEST_X - ZONE_WEST_LEAN * max(0.0, y - ZONE_WEST_BEND)


def make_zone(board, route, arm):
    """The stiff area behind U2 that carries the connectors, and from which the arm starts."""
    neck_x = board.g * board.u_hinge_x - U_NECK_BEND / 2
    east = max(ZONE_EAST, board.outermost(arm.shape))
    points = [
        (zone_west(ZONE_FRONT), ZONE_FRONT),
        (neck_x, ZONE_FRONT),
        (neck_x, ZONE_BLOCK_FRONT),
        (route.inner_x, ZONE_BLOCK_FRONT),
        (route.inner_x, route.root_y),
        (east, route.root_y),
        (east, ZONE_BACK),
        (ZONE_CHAMFER_X, ZONE_BACK),
        ZONE_CHAMFER_CORNER,
        (zone_west(ZONE_CHAMFER_Y), ZONE_CHAMFER_Y),
        (zone_west(ZONE_WEST_BEND), ZONE_WEST_BEND),
    ]
    return Polygon([(board.g * x, y) for x, y in points])


def make_u3_extension(board):
    """The rectangle behind U3."""
    sign = board.signs['U3']
    back = board.islands['U3'].bounds[3]
    ends = board.poses['U3']([(-sign * U3_EXTENSION_X, back), (sign * 6.0, back)])
    neck_x = board.u_hinge_x + board.g * U_NECK_BEND / 2
    return box_between(neck_x, ends[0][0], min(ends[:, 1]) - OVERLAP, U_NECK_Y[1])


def add_u_neck(board):
    """The joint between U2 and U3: a straight strip over the line where their planes meet."""
    x, g = board.u_hinge_x, board.g
    half, rooted = U_NECK_BEND / 2, U_NECK_BEND / 2 + OVERLAP
    turn = board.dihedral('U2', 'U3')
    start, end, along, _ = board.u_neck_ends()
    gap = float(np.linalg.norm(board.poses['U2']([start])[0] - board.poses['U3']([end])[0]))
    bend = board.u_neck.at(gap)  # at its length on the flat board
    board.add_part(box_between(x - g * rooted, x + g * rooted, *U_NECK_Y))
    board.no_vias.append(box_between(x - g * half, x + g * half, *U_NECK_Y))
    board.joints.append(
        {
            'kind': 'neck',
            'A': 'U2',
            'B': 'U3',
            'dihedral': turn,
            'gap': gap,
            'width': U_NECK_Y[1] - U_NECK_Y[0],
            'where': 'behind the keys, on the hinge line',
            'hinge_x': x,
            'kappa': bend.surface_kappa(),
            'twist': math.degrees(bend.twist),
            'strip': strip_record(bend, 'U2', start, along),
        }
    )


def add_arm(board, arm, zone):
    """Add the arm to the board."""
    board.add_part(arm.shape, owner='arm')
    bending = LineString(arm.path[:-1]).buffer(ARM_WIDTH / 2 + 0.2, cap_style=2, join_style=2)
    board.no_vias.append(
        bending.difference(zone).difference(arm.islands['N']).difference(arm.tab)
    )
    turn = board.dihedral('U2', 'N')
    length = arm.free_length
    bend, _, _ = arm_bend(board, arm)
    board.joints.append(
        {
            'kind': 'arm',
            'A': 'U2',
            'B': 'N',
            'dihedral': turn,
            'h': arm.step,
            'gap': length,
            'width': ARM_WIDTH,
            'kappa': bend.surface_kappa(),
            'twist': math.degrees(bend.twist),
            'n_root_y': arm.tab_along,
            'n_tab': arm.tab_length,
            'arm_clear': arm.clearance,
            'arm_x': board.g * arm.route.centre_x,
            'slots': (arm.route.centre_x - ARM_WIDTH / 2 - arm.route.u3_outer_x,),
            'path': arm.path.tolist(),
            'where': 'zone outer end -> U3 outer side -> N outer side',
            'strip': arm_strip(board, arm),
        }
    )


def run_bend(board, centre, pose_n):
    """How the arm's run past U3 bends and twists (strip_bend), from the zone to where it turns toward N's tab, as a
    strip from U2 to N: centre is the arm's middle line on the flat board (arm_line), N at pose_n. The short way across
    to the tab moves with N. Returns the StripBend at the length that bends it the least, and where the run starts and
    the way it runs on the flat board, in U2's axes."""
    root, corner = centre[0], centre[1]
    along = (corner - root) / np.linalg.norm(corner - root)
    along_n = pose_n.inv([along])[0] - pose_n.inv([(0.0, 0.0)])[0]
    return board.strip_bend('U2', 'N', root, pose_n.inv([corner])[0], along, ARM_WIDTH, along_n), root, along


def arm_bend(board, arm):
    """How the arm's run past U3 bends and twists at its length on the flat board (run_bend), for its check and the 3D
    model: the StripBend, and where the run starts and the way it runs, in U2's axes. Cached on the Arm."""
    if arm.bend is None:
        root, corner = np.array([arm.path[1][0], arm.route.root_y]), arm.path[1]  # on the flat board: U2's axes
        bend, root, along = run_bend(board, np.array([root, corner]), arm.poses['N'])
        arm.bend = bend.at(float(np.linalg.norm(corner - root))), root, along
    return arm.bend


def arm_strip(board, arm):
    """How the arm bends, for the 3D model of the bent board (strip_record)."""
    bend, root, along = arm_bend(board, arm)
    return strip_record(bend, 'U2', root, along)


def back_strip(board, key):
    """From which x to which x the neck behind a lower key goes."""
    _, back = t_edges(board.islands[key], board.signs[key])
    return sorted((back.position + board.signs[key] * T_NECK_WIDTH, back.position))


def add_t_neck(board, a, b):
    """The joint between two neighbouring lower keys, at the back of the gap between them."""
    pose_a, pose_b = board.poses[a], board.poses[b]
    xs_a, xs_b = back_strip(board, a), back_strip(board, b)
    side = 1.0 if position_in(board.frames[a], board.frames[b])[1] > 0 else -1.0  # is b behind or in front of a?
    y_a, y_b = (T_Y1, T_Y0) if side > 0 else (T_Y0, T_Y1)
    root_a, root_b = y_a - side * OVERLAP, y_b + side * OVERLAP
    neck = Polygon(
        np.r_[
            pose_a([(xs_a[0], root_a), (xs_a[1], root_a)]),
            pose_b([(xs_b[1], root_b), (xs_b[0], root_b)]),
        ]
    ).convex_hull
    board.add_part(neck)
    board.no_vias.append(neck.difference(board.flat_island(a)).difference(board.flat_island(b)))

    # each half of the neck moves with the key on its side
    hinge = board.hinge_in(a, b)
    origin = pose_a([hinge])[0]
    direction = pose_a([hinge + board.hinge_direction_in(a, b)])[0] - origin
    normal = np.array([-direction[1], direction[0]])
    towards_b = np.sign((pose_b([(0, 0)])[0] - origin) @ normal)

    def half_plane(sign):
        start, end = origin - 40 * direction, origin + 40 * direction
        return Polygon([start, end, end + sign * 40 * normal, start + sign * 40 * normal])

    board.owners.append((a, neck.intersection(half_plane(-towards_b))))
    board.owners.append((b, neck.intersection(half_plane(towards_b))))

    middle_a = pose_a([(np.mean(xs_a), y_a)])[0]
    middle_b = pose_b([(np.mean(xs_b), y_b)])[0]
    gap = float(np.linalg.norm(middle_a - middle_b))  # its length on the flat board
    hinge_offset = abs((middle_a + middle_b) / 2 - origin) @ normal
    turn = board.dihedral(a, b)
    bend = board.t_neck_bend(a, b).at(gap)  # at that length
    start, _, along = board.t_neck_ends(a, b)
    board.joints.append(
        {
            'kind': 'neck',
            'A': a,
            'B': b,
            'dihedral': turn,
            'gap': gap,
            'width': T_NECK_WIDTH,
            'kappa': bend.surface_kappa(),
            'twist': math.degrees(bend.twist),
            'hinge_off': float(abs(hinge_offset)),
            'where': 'back of the gap, on the hinge line',
            'strip': strip_record(bend, a, start, along),
        }
    )


# ---------------------------------------------------------------- lips
def u_lip_edges(board, key):
    """A U key's two lips, as (end, edge, position along the edge)."""
    sign = board.signs[key]
    _, front_y, _, back_y = board.islands[key].bounds
    front, back = Edge('y', -1.0, front_y), Edge('y', 1.0, back_y)
    # the front lip is at the corner farther from the lip of the key in front
    below = {'U2': 'T2', 'U3': 'N'}[key]
    _, (_, below_edge, below_along) = t_lip_edges(board, below)
    below_lip = board.poses[below]([below_edge.point(below_along, 0)])[0]

    def distance(along):
        return float(np.linalg.norm(board.poses[key]([(along, front_y)])[0] - below_lip))

    front_along = max((-sign * 5.5, sign * 5.5), key=distance)
    # the back one is at the outer side, as the zone is in the way on the other
    return ('front', front, front_along), ('back', back, -sign * 5.0)


def t_lip_edges(board, key):
    front, back = t_edges(board.islands[key], board.signs[key])
    return ('front', front, 3.0), ('back', back, 2.5)


def make_lip(board, key, end, edge, along):
    """A lip's entry in the layout file. Its points are in the case's coordinates."""
    lip = edge.rectangle(along, LIP_W / 2, OVERLAP, LIP_OUT)
    keepout = edge.rectangle(along, LIP_W / 2 + LIP_KEEP, LIP_KEEP, LIP_OUT + LIP_KEEP)
    out_vector, along_vector = edge.vectors()
    frame, pose = board.frames[key], board.poses[key]
    rotation = frame[:3, :3]

    def to_case(point):
        return (frame @ np.r_[point, 0, 1])[:3].tolist()

    return {
        'key': key,
        'end': end,
        'local_keep': list(keepout.exterior.coords)[:-1],
        'flat': float_points(pose.place(lip).exterior.coords),
        'keep': float_points(pose.place(keepout).exterior.coords),
        'centre': to_case(edge.point(along, LIP_OUT / 2)),
        'edge': to_case(edge.point(along, LIP_OUT)),
        'out': (rotation @ out_vector).tolist(),
        'along': (rotation @ along_vector).tolist(),
        'normal': frame[:3, 2].tolist(),
    }


def make_lips(board):
    lips = []
    for key in KEYS:
        edges = u_lip_edges(board, key) if key in U_KEYS else t_lip_edges(board, key)
        lips += [make_lip(board, key, *lip) for lip in edges]
    return lips


# ---------------------------------------------------------------- outline
def trim_parts(board, arm, lip_shapes):
    """Cut a slot between each part and the lips that it must not touch, and between the lower keys'
    necks and the arm. Returns what was cut off each part, by its index.
    """
    free_arm = arm.shape.difference(arm.tab.buffer(0.01)).difference(
        arm.islands['N'].buffer(0.01)
    )
    first_t_neck = len(board.parts) - len(T_NECKS)
    trims = {}
    for i, part in enumerate(board.parts):
        avoid = [lip for lip in lip_shapes if not lip.intersects(part)]
        if i >= first_t_neck:
            avoid.append(free_arm)
        if avoid:
            trimmed = part.difference(unary_union(avoid).buffer(SLOT_BUFFER))
            if trimmed.area < part.area - 1e-6:
                trims[i] = round(part.area - trimmed.area, 3)
                board.parts[i] = trimmed
    return trims


# ---------------------------------------------------------------- checks
def too_close(distance):
    return distance < SLOT - 1e-3


def check_islands(islands):
    for a, b in itertools.combinations(KEYS, 2):
        distance = islands[a].distance(islands[b])
        if too_close(distance):
            yield f'islands {a} {b} {distance:.2f} mm apart'


def check_lips(islands, lips):
    for lip in lips:
        for key in KEYS:
            distance = islands[key].distance(Polygon(lip['flat']))
            if key != lip['key'] and too_close(distance):
                yield f"{lip['key']}'s {lip['end']} lip is {distance:.2f} mm from island {key}"


# what to change when a strip bends more than board_bend allows
BEND_HINTS = {
    'arm': 'lower upper_thumb_height or upper_thumb_tilt, or move thumb_curve closer to its default',
    'neck': 'move thumb_curve closer to its default',
}


def check_bend(kind, a, b, kappa):
    """A strip, the arm or a neck, that bends more than its BEND_MAX. kappa: its bend with its twist
    (StripBend.surface_kappa), as on the key-well board."""
    setting = '' if kind == 'arm' or BOARD_BEND == 'safe' else f' with board_bend "{BOARD_BEND}"'
    if kappa > BEND_MAX[kind]:
        yield (
            f'the thumb board\'s {kind} between {a} and {b} bends to a radius of {1 / kappa:.1f} mm, but'
            f' {1 / BEND_MAX[kind]:.1f} is the least{setting}: {BEND_HINTS[kind]}'
        )


def check_arm_bend(board, arm):
    """The arm's check, before the board is shaped (choose_arm, layout_of)."""
    yield from check_bend('arm', 'U2', 'N', arm_bend(board, arm)[0].surface_kappa())


def check_bends(joints):
    for joint in joints:
        yield from check_bend(joint['kind'], joint['A'], joint['B'], joint['kappa'])


def bend_warnings(joints):
    """The strips that bend more than KAPPA_MAX but no more than their BEND_MAX: (kappa, a, b)."""
    for joint in joints:
        if KAPPA_MAX < joint['kappa'] <= BEND_MAX[joint['kind']]:
            yield joint['kappa'], joint['A'], joint['B']


def check_arm(arm, zone):
    outside_zone = arm.shape.difference(zone)
    for key in ('U3', 'T2', 'T3'):
        distance = outside_zone.distance(arm.islands[key])
        if too_close(distance):
            yield f'arm within {distance:.2f} mm of island {key}'
    free = arm.shape.difference(zone.buffer(0.01)).difference(arm.islands['N'].buffer(0.01))
    distance = free.distance(arm.islands['U2'])
    if too_close(distance):
        yield f'arm within {distance:.2f} mm of island U2'


def check_zone(zone, u3_island, u3_extension):
    for name, shape in ((' of U3', u3_island), (' of the U3 extension', u3_extension)):
        distance = zone.distance(shape)
        if too_close(distance):
            yield f'zone within {distance:.2f}{name}'


# ---------------------------------------------------------------- the layout
def polygon_rings(shape):
    """The rings of a polygon or several, without slivers."""
    if shape.is_empty:
        pieces = []
    elif hasattr(shape, 'geoms'):
        pieces = shape.geoms
    else:
        pieces = [shape]
    return [rings(piece) for piece in pieces if piece.area > 1e-6]


def layout_document(side, board, zone, lips, outline_rings, trims, problems):
    g, signs = board.g, board.signs
    return {
        'side': side,
        'z_mid': Z_MID,
        'pcb_t': PCB_T,
        'g': g,
        'signs': {key: {'g' if key in U_KEYS else 'f': sign} for key, sign in signs.items()},
        'hinge_u_x': board.u_hinge_x,
        'keys': {
            key: {
                'pose': board.poses[key].tolist(),
                'M': board.frames[key].tolist(),
                'island': list(board.islands[key].exterior.coords),
                'parts': {name: list(at) for name, at in key_parts(key, signs[key], board.turns[key]).items()},
            }
            for key in KEYS
        },
        'outline': outline_rings,
        'owner': [(owner, polygon_rings(shape)) for owner, shape in board.owners],
        'novia': [polygon_rings(shape) for shape in board.no_vias if not shape.is_empty],
        'joints': board.joints,
        'lips': lips,
        'zone': {
            'poly': list(zone.exterior.coords),
            'molex': [g * MOLEX_AT[0], MOLEX_AT[1]],
            'header': [g * HEADER_AT[0], HEADER_AT[1]],
            'molex_box': MOLEX_BOX,
            'header_box': HEADER_BOX,
        },
        'trims': trims,
        'problems': problems,
    }


def joint_report(joint):
    """One line about a joint. kappa: how tightly it bends, radians per mm."""
    kappa = joint['kappa']
    line = f"  {joint['kind']:5s} {joint['A']}-{joint['B']}: dihedral {joint['dihedral']:5.2f} deg"
    line += f", free length {joint['gap']:5.2f} mm"
    if 'h' in joint:
        line += f", step h {joint['h']:+.2f} mm"
    if 'twist' in joint:
        line += f", twist {joint['twist']:+.1f} deg"
    radius = f'radius {1 / kappa:.1f} mm' if kappa > 1e-6 else 'straight'
    line += f', kappa {kappa:.4f} rad/mm ({radius}), strain {100 * kappa * PCB_T / 2:.2f} %'
    if kappa > BEND_MAX[joint['kind']]:
        line += '  HIGH'
    return line


def print_report(side, board, outline, problems):
    bounds = np.round(outline.bounds, 1)
    print(
        f'== {side}: outline {bounds}, area {outline.area:.0f} mm2,'
        f' U2|U3 hinge x {board.u_hinge_x:+.2f}'
    )
    for joint in board.joints:
        print(joint_report(joint))
    for problem in problems:
        print('  PROBLEM', problem)


def rows_go_in(document):
    """Does the board's upper row go into the case past its lower row (thumb_way_in)?"""
    pieces = {key: np.array(document['keys'][key]['M']) for key in KEYS}
    return ThumbRows([document], pieces, PCB_T / 2).in_each_other() <= MAX_ROWS_OVERLAP


def layout_of(side, holders):
    """The layout of one half's board for the keys' switch frames (holders, as holder_frames), as build writes it,
    the board and its outline. Of the boards that choose_arm chooses from, the first without a problem whose upper row
    goes into the case past its lower row: where it does not, a narrower strip behind the lower keys leaves more room.
    If none goes in, the first without a problem; if all have one, the first. None if the board has no room for its
    arm.
    """
    first, fallback, tried = None, None, None
    for board, arm in possible_arms(side, holders):
        first = first or (board, arm)
        if board is tried:  # its upper row went into the lower one: the next has a narrower strip
            continue
        problems = [
            *check_islands(arm.islands),
            *check_lips(arm.islands, make_lips(board)),
            *check_arm_bend(board, arm),
        ]
        if not problems:
            made = shaped(side, board, arm)
            if rows_go_in(made[0]):
                return made
            fallback, tried = fallback or made, board
    if fallback is None and first is not None:
        fallback = shaped(side, *first)
    return fallback


def shaped(side, board, arm):
    """The board with this arm, all its parts: its layout, the board and its outline."""
    board.poses = arm.poses
    route = arm.route

    for key in KEYS:
        board.add_part(arm.islands[key], owner=key)
    board.add_part(arm.tab, owner='N')
    zone = make_zone(board, route, arm)
    u3_extension = make_u3_extension(board)
    board.add_part(zone, owner='U2')
    board.add_part(u3_extension, owner='U3')
    add_u_neck(board)
    add_arm(board, arm, zone)
    for a, b in T_NECKS:
        add_t_neck(board, a, b)
    lips = make_lips(board)
    lip_shapes = [Polygon(lip['flat']) for lip in lips]
    board.owners += [(lip['key'], shape) for lip, shape in zip(lips, lip_shapes)]

    trims = trim_parts(board, arm, lip_shapes)
    outline, outline_rings = make_outline(unary_union(board.parts + lip_shapes))
    problems = [
        *check_islands(arm.islands),
        *check_lips(arm.islands, lips),
        *check_arm(arm, zone),
        *check_bends(board.joints),
        *check_zone(zone, arm.islands['U3'], u3_extension),
        *check_outline(outline),
    ]
    return layout_document(side, board, zone, lips, outline_rings, trims, problems), board, outline


def build(side):
    made = layout_of(side, holder_frames())
    if made is None:
        sys.exit(
            'the thumb board has no room for the arm between the upper and the lower thumb keys:'
            ' move the thumb options in [layout] closer to their defaults'
        )
    document, board, outline = made
    with open(os.path.join(HERE, f'layout_{side}.json'), 'w') as f:
        json.dump(document, f, indent=1)
    print_report(side, board, outline, document['problems'])
    return document['problems'], list(bend_warnings(board.joints))


if __name__ == '__main__':
    problems, tightest = [], {}
    for side in sys.argv[1:] or ['L', 'R']:
        side_problems, warnings = build(side)
        problems += side_problems
        for kappa, a, b in warnings:  # the tighter of the two boards
            tightest[a, b] = max(kappa, tightest.get((a, b), 0.0))
    for (a, b), kappa in sorted(tightest.items()):
        print(
            f'WARNING: the thumb board bends tighter than the safe {1 / KAPPA_MAX:.1f} mm: to {1 / kappa:.1f} mm'
            f' between {a} and {b}'
        )
    if problems:
        sys.exit('the board layout has problems, listed above: it cannot be made')
