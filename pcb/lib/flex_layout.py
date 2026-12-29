"""Work out how the board of a curved set of keys looks when it lies flat. For well/geom.py and
thumbs/geom.py.

A key's frame is a 4x4 matrix: the position and tilt of the piece of board under the key. Its x
points right, y to the back, z to the keycap.
"""

import json
import math
import os
from dataclasses import dataclass

import numpy as np

try:
    from shapely.geometry import MultiPolygon, Polygon
except ImportError:  # KiCad's python, which only needs Pose
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
CASE_DATA = os.path.join(HERE, '..', '..', 'case', 'generator', 'data')

# mm
PCB_T = 0.6
Z_MID = -5.0 - PCB_T / 2  # the PCB mid plane, below the plate's top
OVERLAP = 0.5  # how far joints and lips reach into what they join, for a clean union
# JLC mills slots with bits of 1.0 mm and up: 1.2 has a margin, and the inner corners get the radius
# the bit leaves anyway
SLOT = 1.2
CORNER_RADIUS = 0.5
SLOT_BUFFER = SLOT + 0.01  # plus the chord error of the round buffer
MAX_SLIVER_AREA = 4.0  # mm2: smaller holes between joints and islands are filled
# retention lips, held by ledges in the case: width, overhang past the edge, keep-out margin around it
LIP_W, LIP_OUT, LIP_KEEP = 4.0, 1.5, 0.5

# board_bend in [case]: the tightest bend allowed for a strip of board between two keys, rad/mm. "safe": a radius of
# 16.7 mm, about 14 degrees over 4.2 mm, to be cautious. "tight", the default: 9.5 mm, which a printed board takes. The
# keys never move for it: tools/assets.py inputs and build pcb stop where a strip bends tighter
BOARD_BENDS = {'safe': 0.06, 'tight': 1 / 9.5}
BOARD_BEND_DEFAULT = 'tight'
BOARD_BEND = os.environ.get('BOARD_BEND', BOARD_BEND_DEFAULT)  # the build passes board_bend on


def bend_setting(bend):
    """For the messages: the board_bend that sets the least radius, unless it is the default."""
    return '' if bend == BOARD_BEND_DEFAULT else f' with board_bend "{bend}"'


def bend_note(board, tightest, where):
    """One line about a board's tightest strip (tightest: its bend, rad/mm), or None if it bends no more than "safe"
    allows.
    """
    note = None
    if tightest > BOARD_BENDS['safe']:
        note = f'the tightest strip of the {board} bends to {1 / tightest:.1f} mm, {where}'
        note += f' (the least is {1 / BOARD_BENDS["tight"]:.1f} mm)'
    return note


PARALLEL = 1e-6  # planes are parallel if the sine of their angle is below this
MIRROR_X = np.diag([-1.0, 1, 1, 1])


class Pose:
    """Position and angle of a key on the flat board. Calling it converts the key's x, y to the
    board's.
    """

    def __init__(self, angle=0.0, x=0.0, y=0.0):
        self.angle = angle
        self.offset = np.array([x, y], float)

    def __call__(self, points):
        points = np.atleast_2d(np.asarray(points, float))
        c, s = math.cos(self.angle), math.sin(self.angle)
        return points @ np.array([[c, s], [-s, c]]) + self.offset

    def inv(self, points):
        points = np.atleast_2d(np.asarray(points, float)) - self.offset
        c, s = math.cos(self.angle), math.sin(self.angle)
        return points @ np.array([[c, -s], [s, c]])

    def compose(self, angle, offset):
        """The pose of something that is at this angle and offset within this pose."""
        return Pose(self.angle + angle, *self([offset])[0])

    def place(self, polygon):
        return Polygon(self(np.array(polygon.exterior.coords)))

    def tolist(self):
        return [self.angle, float(self.offset[0]), float(self.offset[1])]


def read_holders():
    """The case's switch holders (left half): ids and trsfs (row by row) of the keys, floorZ, ..."""
    with open(os.path.join(CASE_DATA, 'holders_L.meta.json')) as f:
        return json.load(f)


def pcb_frame(key_frame, side):
    """The frame of the board under a key, from that of the left key. The right half is mirrored in
    x.
    """
    if side == 'R':
        key_frame = MIRROR_X @ key_frame @ MIRROR_X
    down = np.eye(4)
    down[2, 3] = Z_MID
    return key_frame @ down


def position_in(frame, other):
    """Where the origin of the other frame is, seen from this one."""
    return (np.linalg.inv(frame) @ other[:, 3])[:3]


def dihedral(a, b):
    """Angle between two pieces of board, in degrees."""
    return math.degrees(math.acos(np.clip(a[:3, 2] @ b[:3, 2], -1, 1)))


def rotation_about(axis, angle, point):
    """A rotation about the line through a point, as a 4x4 matrix."""
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    turn = np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * cross @ cross
    result = np.eye(4)
    result[:3, :3] = turn
    result[:3, 3] = point - turn @ point
    return result


def hinge_axis(a, b):
    """Direction of the line where two pieces' planes meet, and the sine of the angle between them.
    Parallel planes don't meet: then the line across the middle between the pieces counts.
    """
    axis = np.cross(b[:3, 2], a[:3, 2])
    sine = np.linalg.norm(axis)
    if sine < PARALLEL:
        axis = np.cross(a[:3, 2], b[:3, 3] - a[:3, 3])
    return axis / np.linalg.norm(axis), sine


def hinge_point(a, b):
    """The point on that line that is closest to both."""
    axis, sine = hinge_axis(a, b)
    normal_a, normal_b = a[:3, 2], b[:3, 2]
    origin_a, origin_b = a[:3, 3], b[:3, 3]
    middle = (origin_a + origin_b) / 2
    if sine < PARALLEL:
        point = middle
    else:
        planes = np.array([normal_a, normal_b, axis])
        point = np.linalg.solve(planes, [normal_a @ origin_a, normal_b @ origin_b, axis @ middle])
    return point


def unfold(a, b, pivot=None):
    """Unfold piece b, so that it is parallel to piece a. Returns its frame, seen from a.

    Without a pivot, it turns about the line where the two planes meet, and ends up level with a.
    With a pivot, it turns about that point, and may end up higher or lower than a. The joint
    between them must then bend into an S.
    """
    axis, sine = hinge_axis(a, b)
    if sine < PARALLEL:
        turn = np.eye(4)
    else:
        if pivot is None:
            pivot = hinge_point(a, b)
        turn = rotation_about(axis, math.atan2(sine, a[:3, 2] @ b[:3, 2]), pivot)
    return np.linalg.inv(a) @ turn @ b


def lay_apart(pose_a, frame_a, frame_b, point_a, point_b, length):
    """Where piece b goes on the flat board beside piece a (at pose_a), so that a point of each (x, y in its own axes)
    is `length` apart: unfolded about the middle between them, then moved along the line between them. Returns its
    Pose and its frame unfolded, seen from a.
    """
    point_a, point_b = np.array([*point_a, 0.0, 1.0]), np.array([*point_b, 0.0, 1.0])
    middle = ((frame_a @ point_a)[:3] + (frame_b @ point_b)[:3]) / 2
    unfolded = unfold(frame_a, frame_b, middle)
    reach = (unfolded @ point_b)[:2] - point_a[:2]
    distance = float(np.linalg.norm(reach))
    offset = unfolded[:2, 3] + (length - distance) * reach / distance
    return pose_a.compose(flat_angle(unfolded), offset), unfolded


def flat_angle(frame):
    """How far an unfolded frame is turned on the flat board."""
    return math.atan2(frame[1, 0], frame[0, 0])


def make_outline(shape):
    """The outline of a board from the union of its parts, and its rings.

    Inner corners get the mill's radius. The outer ones keep their exact vertices, thanks to the union.
    """
    outline = shape.buffer(0.0)
    closed = outline.buffer(CORNER_RADIUS, quad_segs=16).buffer(-CORNER_RADIUS, quad_segs=16)
    outline = outline.union(closed).buffer(0.0)
    if isinstance(outline, MultiPolygon):
        outline_rings = [list(piece.exterior.coords) for piece in outline.geoms]
    else:
        holes = [ring for ring in outline.interiors if Polygon(ring).area > MAX_SLIVER_AREA]
        outline = Polygon(outline.exterior, holes)
        outline_rings = rings(outline)
    return outline, outline_rings


def check_outline(outline):
    if isinstance(outline, MultiPolygon):
        yield f'outline has {len(outline.geoms)} pieces'


def rings(polygon):
    return [list(polygon.exterior.coords)] + [list(ring.coords) for ring in polygon.interiors]


def float_points(points):
    """The points of a ring as plain lists, for JSON, without the last one, which repeats the first.
    """
    return [list(map(float, point)) for point in points][:-1]


# ---------------------------------------------------------------- how a strip of board bends
# A switch holds each island flat, so a strip between two islands is clamped at both ends, and the flat board gives it
# its length. Between its ends it takes the shape that bends it the least for that length, an elastica: with the
# stiffness 1, its bend kappa changes along it as kappa' = nx sin(theta) - ny cos(theta), theta its heading and
# (nx, ny) the force that it carries. A strip a little longer than it needs bows, one a little shorter pulls straight:
# both bend it much more. So neither a sharp fold at the line where the islands' planes meet nor the flattest curve
# between them is its shape or its bend; least_bend finds the length that bends it the least, and how much it does.
# In the strip's plane: u along it from its first end, v up from the first island; it starts at (0, 0) heading along u.
ELASTICA_STEPS = 16  # steps along a strip (Runge-Kutta): within 0.0003 rad/mm of a fine solution
ELASTICA_GRID = 12  # lengths tried at once, in each narrower round
LEAST_BEND_CLOSE = 2e-5  # rad/mm: least_bend narrows until the best length's neighbours bend within this of it,
LEAST_BEND_SPAN = 1e-6  # mm: or lie within this of each other, where the strip's shape jumps to another beside the best
LEAST_BEND_ROUNDS = 24
BEAM_TURN = 0.35  # rad: the most that a strip's ends turn from the line between them as a slightly bent beam's do
STRAIGHT = 1e-6  # rad/mm: a strip that would bend less than this as a slightly bent beam is straight


def elastica_run(lengths, start):
    """Follow elasticas along their lengths. start: per length, its bend at the start and the force (kappa0, nx, ny).
    Returns where they end (u, v, heading), their tightest bend and the derivatives of the end by the start.
    """
    count = len(lengths)
    step = (lengths / ELASTICA_STEPS)[:, None]
    nx, ny = start[:, 1], start[:, 2]
    state = np.zeros((count, 16))  # u, v, heading, kappa, then their derivatives by kappa0, nx and ny
    state[:, 3] = start[:, 0]
    state[:, 13] = 1.0

    def rate(state):
        heading = state[:, 2]
        cos, sin = np.cos(heading), np.sin(heading)
        by = state[:, 4:].reshape(count, 4, 3)
        result = np.empty_like(state)
        result[:, 0], result[:, 1], result[:, 2] = cos, sin, state[:, 3]
        result[:, 3] = nx * sin - ny * cos
        rate_by = result[:, 4:].reshape(count, 4, 3)
        rate_by[:, 0] = -sin[:, None] * by[:, 2]
        rate_by[:, 1] = cos[:, None] * by[:, 2]
        rate_by[:, 2] = by[:, 3]
        rate_by[:, 3] = (nx * cos + ny * sin)[:, None] * by[:, 2]
        rate_by[:, 3, 1] += sin
        rate_by[:, 3, 2] -= cos
        return result

    tightest = np.abs(start[:, 0])
    for _ in range(ELASTICA_STEPS):
        k1 = rate(state)
        k2 = rate(state + step / 2 * k1)
        k3 = rate(state + step / 2 * k2)
        k4 = rate(state + step * k3)
        state = state + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        tightest = np.maximum(tightest, np.abs(state[:, 3]))
    return state[:, :3], tightest, state[:, 4:].reshape(count, 4, 3)[:, :3]


def elastica_fit(end, turn, lengths, start):
    """The elasticas of these lengths from (0, 0) to `end`, heading `turn` (radians) there: their tightest bend (inf
    where none was found) and their start (kappa0, nx, ny), by Newton's method from `start`.
    """
    target = np.array([end[0], end[1], turn])
    for _ in range(30):
        reached, tightest, by = elastica_run(lengths, start)
        miss = reached - target
        if np.abs(miss).max() < 1e-10:
            break
        try:
            change = np.linalg.solve(by, -miss[..., None])[..., 0]
        except np.linalg.LinAlgError:  # a strip that lies straight: its force does not move its end, at first
            change = (np.linalg.pinv(by) @ -miss[..., None])[..., 0]
        # at most half a radian more turn along the strip in one step, so it finds the nearest shape
        share = np.minimum(1.0, 0.5 / np.maximum(np.abs(change[:, 0]) * lengths, 1e-12))
        start = start + share[:, None] * change
    reached, tightest, _ = elastica_run(lengths, start)
    found = np.abs(reached - target).max(axis=1) < 1e-7
    return np.where(found, tightest, np.inf), start


def least_bend(end, turn):
    """The length of strip from (0, 0) to `end`, heading `turn` there, that bends the least: its length, its tightest
    bend (rad/mm) and its start (kappa0, nx, ny), for elastica_run. A slightly bent beam (beam_shape) says about how
    much longer than the straight line it is: lengths from a quarter to 4 times that are tried, each from that beam's
    shape; then narrower around the best, each from the shape at the nearest length tried, until the best's neighbours
    bend within LEAST_BEND_CLOSE of it. A strip may take more than one shape: the one that bends the least counts. The
    best must lie inside the lengths tried, else they reach further. A length beside the best that finds no shape lies
    inside them: the lengths narrow around the best, so that those near it start from its shape. Where the shape jumps
    to another beside the best, they narrow until they are LEAST_BEND_SPAN apart.
    """
    end = np.asarray(end, float)
    straight = float(np.hypot(*end))
    extra, (bend, change) = beam_shape(end, turn, straight)
    if max(abs(bend), abs(bend + change * straight)) < STRAIGHT:  # a straight strip: any longer, it would bow
        return straight, 0.0, np.zeros(3)
    lengths = straight + extra * np.geomspace(0.25, 4.0, ELASTICA_GRID)
    tightest, start = elastica_fit(end, turn, lengths, beam_starts(end, turn, lengths))
    for _ in range(LEAST_BEND_ROUNDS):
        best = int(np.argmin(tightest))
        if not np.isfinite(tightest[best]):
            raise ValueError(f'no strip found to {end} heading {turn}')
        last = len(lengths) - 1
        at_straight = best == 0 and lengths[0] - straight < 1e-9 * straight
        if best == 0 and not at_straight:  # reach nearer the straight line, from the best shape
            low, high = straight + (lengths[best] - straight) / 16, lengths[min(best + 1, last)]
        elif best == last:  # reach further
            low, high = lengths[max(best - 1, 0)], straight + 4 * (lengths[best] - straight)
        # its neighbours bend within LEAST_BEND_CLOSE of it, or lie within LEAST_BEND_SPAN of it: one neighbour where it
        # is the straight line
        elif (
            tightest[max(best - 1, 0) : best + 2].max() - tightest[best] < LEAST_BEND_CLOSE
            or lengths[best + 1] - lengths[max(best - 1, 0)] < LEAST_BEND_SPAN
        ):
            break
        else:
            low, high = lengths[max(best - 1, 0)], lengths[best + 1]
        found = np.isfinite(tightest)
        tried, tried_start = lengths[found], start[found]
        lengths = np.linspace(low, high, ELASTICA_GRID)
        nearest = np.abs(lengths[:, None] - tried[None, :]).argmin(axis=1)  # each from the nearest shape found
        tightest, start = elastica_fit(end, turn, lengths, tried_start[nearest])
        lost = ~np.isfinite(tightest)
        if lost.any():
            tightest[lost], start[lost] = elastica_fit(end, turn, lengths[lost], beam_starts(end, turn, lengths[lost]))
    else:  # it jumps between two shapes: neither is known to bend the least
        raise ValueError(f'the search for a strip to {end} heading {turn} does not settle')
    best = int(np.argmin(tightest))
    return float(lengths[best]), float(tightest[best]), start[best]


def beam_shape(end, turn, length):
    """A slightly bent beam of this length between (0, 0), level, and `end`, heading `turn` there: the cubic over the
    straight line between them. How much longer than that line it is, and its bend and its bend's change at the start.
    """
    first = -math.atan2(end[1], end[0])  # its headings at both ends, from that line
    last = turn + first
    extra = (2 * first**2 - first * last + 2 * last**2) * length / 30
    return extra, (-(4 * first + 2 * last) / length, 6 * (first + last) / length**2)


def beam_starts(end, turn, lengths):
    """Starts for elastica_fit: the slightly bent beam's (beam_shape) over these lengths: its bend at the start, no
    force along it and the force across it that changes its bend as the beam's does. A strip that turns more than
    BEAM_TURN from the straight line between its ends is no slightly bent beam: it is bent there in steps, each from the
    shape of the one before, so that it never jumps to another shape.
    """
    straight = float(np.hypot(*end))
    rise = math.atan2(end[1], end[0])
    steps = max(1, math.ceil(max(abs(rise), abs(turn - rise)) / BEAM_TURN))

    def part_way(share):  # the same strip, its ends turned by this share only
        way = straight * np.array([math.cos(share * rise), math.sin(share * rise)])
        return way, share * turn, straight + share**2 * (lengths - straight)

    way, turned, parts = part_way(1 / steps)
    start = np.zeros((len(lengths), 3))
    for i, length in enumerate(parts):
        _, (bend, change) = beam_shape(way, turned, length)
        start[i] = (bend, 0.0, -change)
    for step in range(1, steps):
        _, start = elastica_fit(*part_way(step / steps), start)
    return start


@dataclass
class StripBend:
    """How a strip of board between two islands bends and twists (strip_bend)."""

    length: float  # the length that bends it the least, which the flat board gives it (or its length, at)
    kappa: float  # its tightest bend there, rad/mm
    start: np.ndarray  # its bend and force where it leaves the first island (least_bend)
    twist: float  # the angle between the islands about it, radians, spread along its length
    end: tuple  # where it ends, (u, v), and its heading there (radians), as least_bend took them
    turn: float
    width: float

    def surface_kappa(self):
        """The bend that would stretch the board's surface as much as this bend and twist do together (rad/mm): the
        greatest stretch on its surface, from the bend, from the twist's longer edges (rate^2 width^2 / 12 more than
        the middle) and from the twist's shear (rate * thickness), as a bend of the board's thickness. Without a
        twist, its bend.
        """
        rate = abs(self.twist) / self.length
        stretch = self.kappa * PCB_T / 2 + rate**2 * self.width**2 / 12
        shear = rate * PCB_T
        greatest = stretch / 2 + math.hypot(stretch / 2, shear / 2)
        return 2 * greatest / PCB_T

    def fit_range(self, limit):
        """How much shorter and longer it may be before it bends more than `limit` (fit_range)."""
        return fit_range(self.end, self.turn, self.length, self.start, limit)

    def at(self, length):
        """The same strip at the length the flat board gives it, as laid out: how it bends then."""
        tightest, start = elastica_fit(self.end, self.turn, np.array([length]), self.start[None, :])
        if not np.isfinite(tightest[0]):
            raise ValueError(f'no strip found to {self.end} heading {self.turn} at a length of {length} mm')
        return StripBend(float(length), float(tightest[0]), start[0], self.twist, self.end, self.turn, self.width)


def fit_range(end, turn, length, start, limit):
    """How much shorter and longer than `length` the strip may be before it bends more than `limit` (rad/mm), as
    (shorter, longer) in mm: what the case and the board may be off by. 0 for a side where it bends more already.
    """
    room = []
    for direction in (-1.0, 1.0):
        near, far = 0.0, 0.3
        for _ in range(22):
            middle = (near + far) / 2
            tightest, _ = elastica_fit(end, turn, np.array([length + direction * middle]), start[None, :])
            if tightest[0] <= limit:
                near = middle
            else:
                far = middle
        room.append(near)
    return tuple(room)


def strip_bend(relative, point_a, point_b, along, width, along_b=None):
    """How a strip from key a's island to key b's bends and twists. relative: b's frame in a's axes; point_a,
    point_b: where it leaves each island (x, y in its key's axes); along: the way it runs on the flat board, a unit
    (x, y) in a's axes, and along_b in b's (if not the same). It bends in the plane of `along` and a's z: from point_a,
    heading along it, to point_b, heading along b's (least_bend); it twists about itself by the angle between the
    islands about it. width: the strip's, for its twist. It spans the whole distance between its ends in a's plane, also
    what the end lies to the side of `along`: the board does not bend in its own plane, so that is length it must have.
    Returns a StripBend.
    """
    along_b = along if along_b is None else along_b
    along3, along3_b = np.array([along[0], along[1], 0.0]), np.array([along_b[0], along_b[1], 0.0])
    side3, side3_b = np.array([-along[1], along[0], 0.0]), np.array([-along_b[1], along_b[0], 0.0])
    start = np.array([point_a[0], point_a[1], 0.0])
    end = (relative @ np.array([point_b[0], point_b[1], 0.0, 1.0]))[:3] - start
    target = (float(math.hypot(end @ along3, end @ side3)), float(end[2]))
    heading = relative[:3, :3] @ along3_b
    turn = math.atan2(heading[2], heading @ along3)
    side = relative[:3, :3] @ side3_b
    twist = math.atan2(side[2], side @ side3)
    length, kappa, bend_start = least_bend(target, turn)
    return StripBend(length, kappa, bend_start, twist, target, turn, width)


def strip_record(bend, key, start, along):
    """How a strip bends, for the case's room around it and the 3D model of the bent board (board_layouts.Strip in
    case/generator): it leaves `key`'s island at `start`, heading `along` (x, y in that key's axes), and bends as
    `bend` (a StripBend) says."""
    return {
        'key': key,
        'start': [float(v) for v in start],
        'along': [float(v) for v in along],
        'length': float(bend.length),
        'bend_start': [float(v) for v in bend.start],
        'twist': float(bend.twist),
        'width': float(bend.width),
    }
