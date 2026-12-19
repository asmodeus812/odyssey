"""keycap_hulls.py PROFILE SOLIDS.npz: the real caps of a keycap profile of keycaps.py, from its maker's 3D model, as
keycaps.cap_points uses them: writes keycaps_PROFILE.npz here.

SOLIDS.npz: every solid of the maker's STEP file, tessellated (0.05 mm), in the order the file has them: the vertices
v<i> and the triangles t<i> of solid i. The profile's 'model' says which solid is the cap of which row, and how far the
model is turned (degrees, about its z) to have the cap's back toward +y. Each row's cap is kept as the corners of its
convex hull, in the cap's own axes: x across, y to the back, z up from the bottom of its skirt, the middle of its
footprint at x = y = 0. That is all of the cap that two keys' caps can meet: its outside.
"""

import math
import os
import sys

import numpy as np
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import keycaps  # noqa: E402


def cap_hull(vertices, turn):
    """The corners of a cap's convex hull, in its own axes."""
    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    v = np.asarray(vertices, float) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    low, high = v.min(axis=0), v.max(axis=0)
    v -= [(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]]
    return v[ConvexHull(v).vertices]


def main():
    profile, source = sys.argv[1], sys.argv[2]
    model = keycaps.PROFILES[profile]['model']
    solids = np.load(source)
    rows = {row: cap_hull(solids['v%d' % solid], model['turn']) for row, solid in model['solids'].items()}
    target = os.path.join(HERE, keycaps.SHAPES % profile)
    np.savez_compressed(target, **rows)
    for row, corners in rows.items():
        print('%s %s: %d corners, %.2f x %.2f x %.2f mm' % (profile, row, len(corners), *np.ptp(corners, axis=0)))
    print('wrote', target)


if __name__ == '__main__':
    main()
