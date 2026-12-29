"""The keys as the case sees them: where they are, the space that their caps take, and how much higher one column
stands than the next. The generator's stages (00, 03) and odyssey.py's checks before a build both read the keys
through these functions, so both see the same keys.

A key is a dict (key_of): id, M (its 4 x 4 key-to-world matrix; z = 0 is the top of its plate), u (its length along
itself in units: its cap's, plate's and holder's), width (its cap's, across it, in units: its plate and holder stay
1u wide).
"""

import json
import os
import sys

import numpy as np
from shapely.geometry import MultiPoint, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'source', 'layout'))
import keycaps  # noqa: E402  the keycap profiles

THUMB_IDS = {'T3', 'T2', 'N', 'U2', 'U3'}
E_COLUMN = 3  # the key-well column that stands where it is: the others are placed outward from it (well.py)


def gap_column(a, b):
    """Of two neighbouring key-well columns, the one whose well.column_gap parts them: the one farther from the E
    column.
    """
    return max(a, b, key=lambda column: abs(column - E_COLUMN))


def key_of(key):
    """A key of the layout's file (keyframes.json) as a key dict. Its size is its length; a cap wider than 1u has a
    width too (case/source/layout/well.py).
    """
    return {
        'id': key['id'],
        'M': np.array(key['matrix'], float).reshape(4, 4),
        'u': float(key.get('size', '1u').rstrip('u')),
        'width': float(key.get('width', '1u').rstrip('u')),
    }


def layout_keys(keyframes):
    """The keys of the layout (keyframes.json), in its axes: it stands them on the floor of their switch holders."""
    with open(keyframes) as f:
        return [key_of(key) for key in json.load(f)['keys']]


def load_keys(keyframes, holders_meta):
    """The keys of the layout in the case's axes: lifted, so that the parts under them clear the bottom cover
    (holders_meta: floorZ and lift, from case/source/holders).
    """
    keys = layout_keys(keyframes)
    for key in keys:
        key['M'][2, 3] -= holders_meta['floorZ'] - holders_meta['lift']
    return keys


def key_to_world(key, points):
    """World positions of points given in a key's own axes."""
    return (np.c_[points, np.ones(len(points))] @ key['M'].T)[:, :3]


# A key-well cap is one of its profile's (case/source/layout/keycaps.py), for the key's row, as wide as the key: the
# hull of the cap from pressed to not pressed. A thumb key's cap is a block up to cap_top on the footprint of the
# profile's bottom-row cap, as long as the key (keycaps.skirt): the real cap's outline, as in the key well. Both reach
# down to `low` above the plate, and both are convex: the hull of corners, in the key's own axes.
THUMB_ROW = 4  # the thumb keys have the bottom row's caps


def cap_corners(key, profile, cap_top, margin=0.0, low=1.0):
    """The corners of the space of a key's cap. profile: the key well's keycap profile; cap_top: how high a thumb
    key's cap reaches above its plate; margin: added to each side, across and along the key; low: how far above the
    plate the space starts.
    """
    if key['id'] in THUMB_IDS:
        half_x, back, front = keycaps.skirt(profile, THUMB_ROW, key['u'])
        x, y0, y1 = half_x + margin, -front - margin, back + margin
        corners = [[cx, cy, z] for z in (low, cap_top) for cx, cy in ((-x, y0), (x, y0), (x, y1), (-x, y1))]
    else:
        corners = keycaps.cap_corners(profile, int(key['id'][3]), margin, low, key['width'])
    return np.array(corners, float)


def cap_outline(key, profile, cap_top, clearance):
    """Plan outline of a key's opening: its cap with the clearance. The whole height of the cap counts: the cap of a
    tilted key leans out over its neighbours.
    """
    return MultiPoint(key_to_world(key, cap_corners(key, profile, cap_top, clearance, 0.0))[:, :2]).convex_hull


# Between the opening of a thumb key and that of a key-well key, the case keeps a fin at least FIN_MIN thick.
# odyssey.py check_openings refuses a key_clearance that leaves less, and thumbs.py moves the thumb keys out where the
# fin on their final places would be thinner: both measure it here, on the openings the stages cut.
FIN_MIN = 0.4


def thumb_fin(keys, profile, cap_top, clearance):
    """The least plan distance between the opening (cap_outline) of a thumb key and that of a key-well key, and the
    two keys: (mm, thumb key id, key-well key id).
    """
    outlines = {key['id']: cap_outline(key, profile, cap_top, clearance) for key in keys}
    thumbs = sorted(key for key in outlines if key in THUMB_IDS)
    return min((outlines[t].distance(outlines[w]), t, w) for t in thumbs for w in outlines if w not in THUMB_IDS)


# ---------------------------------------------------------------- a column's opening
# A column's opening is the hull of its keys' openings (cap_outline), with nearly straight runs made exactly straight.
def cross2(u, v):
    return u[0] * v[1] - u[1] * v[0]


def strong_corners(points, min_turn):
    """Indices of the corners that turn by at least min_turn degrees (at least three corners)."""
    before = points - np.roll(points, 1, 0)
    after = np.roll(points, -1, 0) - points
    turn = np.arctan2(
        before[:, 0] * after[:, 1] - before[:, 1] * after[:, 0], (before * after).sum(1)
    )
    turn = np.degrees(np.abs(turn))
    if (turn >= min_turn).sum() >= 3:
        corners = list(np.nonzero(turn >= min_turn)[0])
    else:
        corners = sorted(np.argsort(-turn)[:3])
    return corners


def supporting_lines(run, tolerance):
    """Straight lines, each a point and a direction, that run along these points without cutting any
    off. The points go counter-clockwise. A line is split in two until no point is farther than
    `tolerance` from it.
    """
    start, end = run[0], run[-1]
    direction = (end - start) / np.linalg.norm(end - start)
    outward = np.array([direction[1], -direction[0]])
    bulge = (run - start) @ outward
    farthest = int(np.argmax(bulge))
    if bulge[farthest] <= tolerance or len(run) <= 2:
        lines = [(start + max(bulge.max(), 0.0) * outward, direction)]
    else:
        lines = supporting_lines(run[: farthest + 1], tolerance)
        lines += supporting_lines(run[farthest:], tolerance)
    return lines


def merge_straight_runs(poly, tol, strong=20.0):
    """A polygon whose nearly straight runs are exactly straight. It only ever grows."""
    points = np.asarray(orient(poly, 1.0).exterior.coords[:-1])
    n = len(points)
    corners = strong_corners(points, strong)
    lines = []
    for start, end in zip(corners, corners[1:] + corners[:1]):
        run = [(start + m) % n for m in range((end - start) % n + 1)]
        lines += supporting_lines(points[run], tol)
    # the new corners: where each line crosses the one before it
    vertices = []
    for i in range(len(lines)):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        cross = cross2(d1, d2)
        if abs(cross) < 1e-9:
            vertices.append(p2)
        else:
            vertices.append(p1 + d1 * (cross2(p2 - p1, d2) / cross))
    return orient(Polygon(vertices), 1.0)


def column_opening(outlines, tolerance):
    """The opening of a column: the hull of its keys' openings (cap_outline), its runs straight to a tolerance (mm)."""
    return merge_straight_runs(unary_union(outlines).convex_hull, tolerance)


# ---------------------------------------------------------------- how high a column stands
# Keys of two columns this close along y are neighbours: a key and the one beside it in the next column.
NEIGHBOUR_Y = 12.0


def plane_gradient(key):
    """dz/dx and dz/dy of a key's plate."""
    n = key['M'][:3, 2]
    return np.array([-n[0] / n[2], -n[1] / n[2]])


def plane_height(key, points):
    """Height of a key's plate, extended as a plane, at plan points."""
    c = key['M'][:3, 3]
    return c[2] + (np.asarray(points, float)[..., :2] - c[:2]) @ plane_gradient(key)


def plane_difference(left, right):
    """How much higher one column's plates are than the other's: the median over neighbouring keys of the difference
    of their planes, halfway between them. Stage 03 makes a step between the two where it is MIN_STEP_HEIGHT or more.
    """
    differences = []
    for a in left:
        for b in right:
            if abs(a['M'][1, 3] - b['M'][1, 3]) <= NEIGHBOUR_Y:
                middle = 0.5 * (a['M'][:2, 3] + b['M'][:2, 3])
                differences.append(plane_height(b, middle) - plane_height(a, middle))
    return float(np.median(differences))
