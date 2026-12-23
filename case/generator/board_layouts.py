"""The boards' layouts (pcb/well and pcb/thumbs layout_<side>.json): a right board's mirrored into the left half's
frame, a key's points on the flat board and on its own piece, and the strips of board that bend between two keys as they
lie in the case. Shared by the case (stage 02), thumb_way_in and the 3D model of the bent boards (place_pcb.py).
"""

import os
import sys
from dataclasses import dataclass

import numpy as np
import shapely

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'pcb', 'lib'))
from flex_layout import elastica_run  # noqa: E402


def mirror_x(points):
    """Points mirrored in x."""
    points = np.asarray(points, float)
    return (points * [-1.0, 1.0, 1.0][: points.shape[-1]]).tolist()


MIRROR_X = np.diag([-1.0, 1.0, 1.0])


def key_mirror(key, left_key):
    """From the axes of a right board's key to those of the left board's (left_key), mirrored: they are the mirror image
    of the right key's in x, or, where the right key's are turned a quarter as the left key's are (a 1u lower thumb key,
    pcb/thumbs/geom.py ROW_TURN), in y.
    """
    left_axes, right_axes = (np.asarray(k['M'], float)[:3, :3] for k in (left_key, key))
    return (left_axes.T @ MIRROR_X @ right_axes)[:2, :2].round()


def mirror_key(key, left_key):
    """A right board's key, mirrored into the left board, in the axes of the left board's key (left_key)."""
    angle, tx, ty = key['pose']
    mirror = key_mirror(key, left_key)
    if mirror[0, 0] < 0:  # in x: exactly
        pose = [-angle, -tx, ty]
    else:
        c, s = np.cos(angle), np.sin(angle)
        flat = MIRROR_X[:2, :2] @ np.array([[c, -s], [s, c]]) @ mirror.T  # the left key's axes to the flat board
        pose = [float(np.arctan2(flat[1, 0], flat[0, 0])), -tx, ty]
    mirrored = dict(key, pose=pose)
    if 'island' in key:
        mirrored['island'] = (np.asarray(key['island'], float) @ mirror.T).tolist()
    return mirrored


def mirror_joint(joint, layout, left):
    """A right board's joint, with the strip that it bends along mirrored into the left board's (left)."""
    mirrored = dict(joint)
    if 'strip' in joint:
        strip = joint['strip']
        mirror = key_mirror(layout['keys'][strip['key']], left['keys'][strip['key']])
        start, along = (np.asarray(strip[part], float) @ mirror.T for part in ('start', 'along'))
        mirrored['strip'] = dict(strip, start=start.tolist(), along=along.tolist(), twist=-strip['twist'])
    return mirrored


def mirror_layout(layout, left):
    """A right board's layout, mirrored into the left board's (left)."""
    mirrored = dict(layout)
    mirrored['outline'] = [mirror_x(ring) for ring in layout['outline']]
    mirrored['keys'] = {kid: mirror_key(key, left['keys'][kid]) for kid, key in layout['keys'].items()}
    mirrored['joints'] = [mirror_joint(joint, layout, left) for joint in layout['joints']]
    if 'island' in layout:
        mirrored['island'] = mirror_x(layout['island'])
    if 'strip' in layout:
        strip = layout['strip']
        poly, spine = mirror_x(strip['poly']), mirror_x(strip['spine'])
        mirrored['strip'] = dict(strip, poly=poly, spine=spine)
    if 'zone' in layout:
        mirrored['zone'] = dict(layout['zone'], poly=mirror_x(layout['zone']['poly']))
    if 'owner' in layout:
        mirrored['owner'] = [
            (owner, [[mirror_x(ring) for ring in polygon] for polygon in polygons])
            for owner, polygons in layout['owner']
        ]
    mirrored['lips'] = [
        dict(lip, flat=mirror_x(lip['flat']), out=mirror_x(lip['out'])) for lip in layout['lips']
    ]
    return mirrored


def flat_to_local(pose, points):
    angle, tx, ty = pose
    c, s = np.cos(angle), np.sin(angle)
    return (np.asarray(points, float) - [tx, ty]) @ np.array([[c, -s], [s, c]])


def local_to_flat(pose, points):
    angle, tx, ty = pose
    c, s = np.cos(angle), np.sin(angle)
    return np.asarray(points, float) @ np.array([[c, s], [-s, c]]) + [tx, ty]


# ---------------------------------------------------------------- strips that bend
@dataclass
class Strip:
    """A strip of board that bends between two keys (a joint's `strip` in the layout): it leaves `key`'s island at
    `start` and runs `along` (in that key's axes) for `length` to `other`'s, bending and twisting as the layout
    measured it (pcb/lib/flex_layout.py strip_record)."""

    key: str
    other: str
    start: np.ndarray
    along: np.ndarray
    length: float
    width: float
    bend_start: np.ndarray
    twist: float

    @property
    def side(self):
        return np.array([-self.along[1], self.along[0]])

    def flat(self, pose):
        """Its outline on the flat board."""
        half = self.width / 2
        corners = [(0, -half), (self.length, -half), (self.length, half), (0, half)]
        local = [self.start + u * self.along + w * self.side for u, w in corners]
        return shapely.Polygon(local_to_flat(pose, local))

    def bend(self, u, w, z):
        """Points of it, u along it, w across and z up from the middle of the board, where they are once it bends, in
        its key's axes: along its curve (flex_layout's elastica), twisted about it evenly along its length."""
        curve, _, _ = elastica_run(u, np.repeat(self.bend_start[None, :], len(u), axis=0))
        along3, side3, up = np.r_[self.along, 0.0], np.r_[self.side, 0.0], np.array([0.0, 0.0, 1.0])
        heading, twist = curve[:, 2:3], (self.twist * u / self.length)[:, None]
        normal = -np.sin(heading) * along3 + np.cos(heading) * up
        side = np.cos(twist) * side3 + np.sin(twist) * normal
        normal = np.cos(twist) * normal - np.sin(twist) * side3
        middle = np.r_[self.start, 0.0] + curve[:, :1] * along3 + curve[:, 1:2] * up
        return middle + w[:, None] * side + z[:, None] * normal

    def place(self, local, keys):
        """Points of it in its key's axes as they lie flat (x, y, z from the middle of the board), in the case (keys:
        their T and pose, as BOARD_KEYS). The layout measures the strip as if it ran straight ahead, so its far end
        may miss the other key's piece by a few tenths of a mm: that is spread along it, so that it meets both
        pieces."""
        flat = local[:, :2] - self.start
        u, w, z = flat @ self.along, flat @ self.side, local[:, 2]
        key, other = keys[self.key], keys[self.other]
        bent = to_world(key, self.bend(u, w, z))
        far = self.start + self.length * self.along + w[:, None] * self.side
        far_flat = local_to_flat(key['pose'], far)
        meets = to_world(other, np.c_[flat_to_local(other['pose'], far_flat), z])
        misses = meets - to_world(key, self.bend(np.full(len(u), self.length), w, z))
        share = np.clip(u / self.length, 0.0, 1.0)
        share = share * share * (3 - 2 * share)  # 0 at its start, 1 at its end, level at both
        return bent + share[:, None] * misses, np.linalg.norm(misses, axis=1).max(initial=0.0)


def to_world(key, local):
    """Points in a key's axes (z from the middle of the board), in the case. key: its T, as BOARD_KEYS has it."""
    return (np.c_[local, np.ones(len(local))] @ key['T'].T)[:, :3]


def read_strips(layout):
    """The strips that bend, as a board's layout measured them."""
    strips = []
    for joint in (j for j in layout['joints'] if 'strip' in j):
        record = joint['strip']
        strips.append(
            Strip(
                record['key'],
                joint['B'] if record['key'] == joint['A'] else joint['A'],
                np.array(record['start']),
                np.array(record['along']),
                record['length'],
                record['width'],
                np.array(record['bend_start']),
                record['twist'],
            )
        )
    return strips
