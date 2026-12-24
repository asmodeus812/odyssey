"""The curves of the key-well columns, from a hand: how far each row tilts to the home row (shape.py).

A finger is three bones between its knuckle, its two joints and the ball at its end, in the plane of the column of its
home key. It rests on that key; to press another one it straightens or curls, and the hand stays where it is. Points are
(back, up) in mm, tilts in degrees, + toward the user.
"""

import functools
import os
import sys

import numpy as np
from scipy.optimize import brentq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import keycaps  # noqa: E402

FINGER_OF = {0: 'pinky', 1: 'pinky', 2: 'ring', 3: 'middle', 4: 'index', 5: 'index'}  # by column
# The reference of the curves: what tightness 0 and 1 mean, and how a hand rests. To take another keyboard as one end of
# the scale, put the room here that its keys leave a finger.
ROOMS = (2.5, 0.7)  # mm from a finger that presses a key to the caps in front and behind, at tightness 0 and at 1
# deg that the bones of a relaxed finger point below level: its knuckle is behind the bottom row
REST = (15.0, 55.0, 85.0)
STRAIGHT = 0.995  # of its length: as far as a finger stretches
EDGE = 2.0  # mm from the edge of a cap's top that a finger still presses it
MOST_BENT = 110.0  # deg, its middle joint
CURL = 0.75  # deg that the middle joint bends for each degree of the knuckle, as a finger curls
ROWS = (0, 1, 3, 4)  # the rows of a curve, in its order: number, Q, Z and bottom row
MOST = (50.0, 30.0, 25.0, 40.0)  # deg, by row of a curve: more, and the case's steps between columns or the boards fail


def measured(finger):
    """A finger's bones and thicknesses, as odyssey.toml [hand] gives them (odyssey.py, HAND)."""
    values = [float(value) for value in os.environ['HAND_' + finger.upper()].split(',')]
    return tuple(values[:3]), tuple(values[3:])


@functools.cache
def column_curve(column, lean):
    """The curve of a column, {row: tilt}, for the hand and tightness of the settings (curve). lean: its home key's."""
    gap = max(float(os.environ['WELL_ROW_GAP']), keycaps.PROFILES[os.environ['WELL_KEYCAP_PROFILE']]['least_gap'])
    profile, tightness = os.environ['WELL_KEYCAP_PROFILE'], float(os.environ['TIGHTNESS'])
    tilts = curve(*measured(FINGER_OF[column]), profile, lean, gap, tightness)
    return dict(zip(ROWS, tilts))


def turned(degrees):
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    return np.array([[c, -s], [s, c]])


def polygon_distance(points, corners):
    """How far points are from a convex polygon (counterclockwise): below 0, inside."""
    edges = np.roll(corners, -1, 0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    to = points[:, None] - corners
    outside = (to @ np.array([[0, 1], [-1, 0]]) * edges).sum(2) / lengths  # + to the right of an edge
    along = np.clip((to * edges).sum(2) / lengths**2, 0, 1)
    apart = np.linalg.norm(to - along[..., None] * edges, axis=2).min(1)
    return np.where(outside.max(1) <= 0, outside.max(1), apart)


class Cap:
    """A keycap from the side: its outline not pressed, the one it sweeps, and the middle of its top."""

    def __init__(self, profile, row):
        import scipy.spatial

        def outline(points):
            return points[scipy.spatial.ConvexHull(points).vertices]
        swept = keycaps.cap_points(profile, row)[:, 1:]
        self.swept, self.rest = outline(swept), outline(swept[len(swept) // 2:])
        data = keycaps.PROFILES[profile]
        _, back, z_back, front, z_front = data['rows'][data['well_rows'][row]]['top']
        self.faces = np.array([z_front - z_back, back + front]) / np.hypot(z_front - z_back, back + front)
        low = keycaps.skirt_heights(profile)[0]
        self.front = (back + front) / 2  # of its top, from the middle
        self.top = np.array([(back - front) / 2, low + (z_back + z_front) / 2]) - data['dish'][0] * self.faces


class Finger:
    def __init__(self, bones, thick):
        self.radii = np.array(thick, float) / 2  # at the knuckle, the two joints and the nail
        self.ball = self.radii[3]
        self.bones = np.array(bones, float) - (0, 0, self.ball)
        a, b, c = REST
        self.follow = (c - b) / (b - a)  # the end joint bends this much for each degree of the middle one
        self.tip_at_rest = self.joints((a, b - a))[3]
        bent = np.linspace(0, MOST_BENT, 441)
        ends = np.array([self.joints((0, q))[3] for q in bent])
        far = np.hypot(*ends.T)
        n = np.argmin(far) + 1
        self.table = bent[:n], far[:n], np.degrees(np.arctan2(-ends[:n, 1], ends[:n, 0]))

    def joints(self, q):
        """The knuckle (at 0), the two joints and the middle of the ball, for the angles of the knuckle and the middle
        joint."""
        a = np.radians([q[0], q[0] + q[1], q[0] + (1 + self.follow) * q[1]])
        return np.r_[[[0, 0]], np.cumsum(self.bones[:, None] * np.c_[np.cos(a), -np.sin(a)], 0)]

    def reach(self, tip):
        bent, far, below = self.table
        q = np.interp(-np.hypot(*tip), -far, bent)
        return np.array([np.degrees(np.arctan2(-tip[1], tip[0])) - np.interp(q, bent, below), q])

    def push(self, tip):
        """The way a curling finger pushes there: 0 straight down, + away from the user."""
        q = self.reach(tip)
        a, b = self.joints(q)[3], self.joints(q + 0.05 * np.array([1, CURL]))[3]
        return np.degrees(np.arctan2(b[0] - a[0], a[1] - b[1]))

    def room(self, tip, corners):
        """The room between the finger, its ball at tip, and a cap (its corners from the side)."""
        points = self.joints(self.reach(tip))
        share = np.linspace(0, 1, 25)[:, None]
        bones = [(1 - share) * points[i] + share * points[i + 1] for i in range(3)]
        radii = [(1 - share[:, 0]) * self.radii[i] + share[:, 0] * self.radii[i + 1] for i in range(3)]
        return (polygon_distance(np.concatenate(bones), corners) - np.concatenate(radii)).min()


class Column:
    """A finger resting on its home key (lean: how far that plate leans to the user), and the keys it presses there, a
    gap apart. A key is (row, place, lean)."""

    def __init__(self, finger, profile, lean, gap):
        self.finger, self.gap = finger, gap
        self.caps = [Cap(profile, row) for row in range(5)]
        self.home = (2, np.zeros(2), lean)
        self.knuckle = self.ball(self.home, 0.0)[0] - finger.tip_at_rest

    def ball(self, key, down):
        """The middle of the finger's ball on a key that is down so far, and how far the cap's top there leans."""
        row, place, lean = key
        cap = self.caps[row]
        ball = place + turned(lean) @ (cap.top - (0, down) + self.finger.ball * cap.faces)
        return ball, lean + np.degrees(np.arctan2(-cap.faces[0], cap.faces[1]))

    def press(self, key):
        """The middle of the ball, from the knuckle, as the finger presses a key all the way down: in the middle of its
        cap or, if it is too short for that, nearer to the user. Too short for that too, it is stretched over it."""
        row, _, lean = key
        cap, longest = self.caps[row], STRAIGHT * self.finger.bones.sum()
        middle = self.ball(key, keycaps.TRAVEL)[0] - self.knuckle
        toward = turned(lean) @ (-cap.faces[1], cap.faces[0])

        def over(nearer):
            return np.hypot(*(middle + nearer * toward)) - longest
        if over(0.0) <= 0:
            return middle
        if over(cap.front - EDGE) <= 0:
            return middle + brentq(over, 0.0, cap.front - EDGE) * toward
        way = self.ball(key, 0.0)[0] - self.knuckle + (cap.front - EDGE) * toward
        return way * min(longest / np.hypot(*way), 1.0)

    def outline(self, key, swept=False):
        row, place, lean = key
        return (self.caps[row].swept if swept else self.caps[row].rest) @ turned(lean).T + place

    def next(self, key, row, lean):
        """The key of the next row out, its cap the gap from this one's, pressed or not: the plates' middles on a line
        that leans halfway between the two."""
        way = turned((key[2] + lean) / 2)[:, 0] * (1 if row < key[0] else -1)
        a = self.outline(key, True)

        def apart(d):
            b = self.outline((row, key[1] + d * way, lean), True)
            return min(polygon_distance(a, b).min(), polygon_distance(b, a).min()) - self.gap
        return row, key[1] + brentq(apart, 10, 40, xtol=1e-4) * way, lean

    def room(self, key, new):
        """The room that the finger keeps between a key and the next row out as it presses one of them all the way down.
        Above the home row that is to the new row's cap: the steeper that row, the further it lifts the finger off the
        key behind."""
        def pressing(a, b):
            return self.finger.room(self.press(a), self.outline(b) - self.knuckle)
        return pressing(key, new) if new[0] < 2 else min(pressing(key, new), pressing(new, key))

    def off_press(self, key):
        """How much more a key's top leans than the finger's press asks. Above the home row the finger straightens and
        pushes along the line from its knuckle; below it the finger curls, and the top turns with its push."""
        ball, lean = self.ball(key, 0.0)
        tip = ball - self.knuckle
        if key[0] < 2:
            return lean - np.degrees(np.arctan2(tip[0], -tip[1]))
        home, home_lean = self.ball(self.home, 0.0)
        return (lean - home_lean) - (self.finger.push(tip) - self.finger.push(home - self.knuckle))


def least_room(tightness):
    """The room that a pressing finger keeps to the caps in front and behind, in mm."""
    return ROOMS[0] + tightness * (ROOMS[1] - ROOMS[0])


def curve(bones, thick, profile, lean, gap, tightness):
    """The tilts of the number, Q, Z and bottom row to the home row, of the columns of one finger (ROWS): each row turns
    as far as the finger keeps its room (ROOMS) to the caps, but no further than its press asks, nor than MOST.
    bones, thick: the finger's three bones, and its thickness at the knuckle, the two joints and the nail; lean: the
    home key's plate's; gap: between the caps of two rows."""
    column, tilts = Column(Finger(bones, thick), profile, lean, gap), {}
    for way, rows in ((1, (1, 0)), (-1, (3, 4))):
        tilts.update(zip(rows, side_tilts(column, way, rows, least_room(tightness))))
    return [round(float(tilts[row]), 2) for row in ROWS]


def side_tilts(column, way, rows, least):
    """The tilts of the two rows on one side of the home row, from it out. way: +1 above it, -1 below. A row that the
    finger has less room to at every tilt gets the tilt with the most."""
    key, home, tilts = column.home, column.home[2], []
    for row in rows:

        def turned_by(turn):
            return column.next(key, row, key[2] + way * turn)

        def fits(turn):
            new = turned_by(turn)
            return min(column.room(key, new) - least, -way * column.off_press(new))
        so_far = abs(key[2] - home)
        turns = np.linspace(0, max(MOST[ROWS.index(row)] - so_far, 0), 41)
        good = np.nonzero([fits(turn) > 0 for turn in turns])[0]
        if not len(good):
            turn = turns[np.argmax([column.room(key, turned_by(turn)) for turn in turns])]
        elif good[-1] == len(turns) - 1:
            turn = turns[-1]
        else:
            turn = brentq(fits, turns[good[-1]], turns[good[-1] + 1], xtol=1e-3)
        key = turned_by(turn)
        tilts.append(abs(key[2] - home))
    return tilts
