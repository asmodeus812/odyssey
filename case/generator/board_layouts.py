"""The boards' layouts (pcb/well and pcb/thumbs layout_<side>.json): a right board's mirrored into the left half's
frame, and a key's points on the flat board and on its own piece. Shared by the case (stage 02) and thumb_way_in.
"""

import numpy as np


def mirror_x(points):
    """Points mirrored in x."""
    points = np.asarray(points, float)
    return (points * [-1.0, 1.0, 1.0][: points.shape[-1]]).tolist()


MIRROR_X = np.diag([-1.0, 1.0, 1.0])


def mirror_key(key, left_key):
    """A right board's key, mirrored into the left board, in the axes of the left board's key (left_key). They are
    the mirror image of the right key's in x, or, where the right key's are turned a quarter as the left key's are (a
    1u lower thumb key, pcb/thumbs/geom.py ROW_TURN), in y.
    """
    angle, tx, ty = key['pose']
    left_axes, right_axes = (np.asarray(k['M'], float)[:3, :3] for k in (left_key, key))
    mirror = (left_axes.T @ MIRROR_X @ right_axes)[:2, :2].round()  # the right key's axes to the left key's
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


def mirror_layout(layout, left):
    """A right board's layout, mirrored into the left board's (left)."""
    mirrored = dict(layout)
    mirrored['outline'] = [mirror_x(ring) for ring in layout['outline']]
    mirrored['keys'] = {kid: mirror_key(key, left['keys'][kid]) for kid, key in layout['keys'].items()}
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
