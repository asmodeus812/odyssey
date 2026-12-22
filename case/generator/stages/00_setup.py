"""Stage 00: imports, settings and the keys, for all the later stages.

The stages build the left half of the case. The right half is its mirror image. Lengths are in mm.
x points to the inner side (the thumbs), y to the back, z up. The desk is z = 0.

Words used in all stages:
  key id        c<column>r<row>: c0 is the little finger's column, r0 the number row. The thumb keys
                are U2 and U3 (upper row), T3, T2 and N (lower row).
  plan          the view from above; a "plan outline" has only x and y
  cap           keycap
  plate         the flat surface around a switch, which the switch clips into. Each key has its own
                and they all tilt differently. The "holder" is the plate with the frame below it.
  opening       a hole in the top of the case for keys: the "main well" for the fingers, and one for
                the thumbs
  lip, rim      the edge of the case around an opening
  step          the wall between two key columns at different heights
  shelf         the flat part of the top between the number row and the thumbs, with the display
  palm          the palm rest, in front of the keys
  skin          the case's top, seen as a layer with a thickness
  flex board    a key's circuit board: thin, and cut so that it bends to follow the keys. An "island"
                is the flat piece of it under one key.

Ways of computing used in all stages:
  key matrix    key['M'] turns a point in a key's own axes (x across the key, y along it, z up from
                the plate) into world coordinates. Its first three columns are the directions of
                those axes, the fourth is the middle of the plate.
  mask          an array of yes / no; values[mask] picks the values where it says yes
  height field  the top is a table of heights, one for each point of a grid of x and y
  smoothstep    a share that goes from 0 to 1 without a corner at either end. Surface a changes into
                b smoothly as a + share * (b - a).
  soft minimum  the lower of two surfaces, with the crease where they cross rounded off
  least squares the surface or curve that breaks a list of wishes ("be flat here", "stay near this
                height") the least
  solids        shapely has the flat shapes, manifold3d (m3) the solids: a + b joins two solids, a - b
                cuts b out of a, a ^ b is what both share, a hull wraps tightly around points

Takes:    from generator.py: SETTINGS, and output_prefix, the path of the case's file without '.stl'
Provides: setting(name, default)       a setting as a number
          data_path(...)               path of a file in data/
          KEYS, KEY                    the keys as a list / by id: dicts with id, M (key-to-world
                                       matrix), u (size)
          THUMB_IDS, NUMBER_ROW_IDS, FRONT_IDS
                                       ids of the thumb keys, the number row, the front key of each
                                       column
          OUTER_COLUMN, OUTER_COL      whether there is an outer column (c0, case.outer_column); the outermost
                                       column, c0 or else c1
          OUTER_TOP                    the outermost column's number-row key
          INNER_COLUMN, INNER_COL      whether there is an inner column (c6, case.inner_column); the innermost
                                       column, c6 or else c5
          INNER_IDS, INNER_TOP, INNER_FRONT
                                       the innermost column's keys; its number-row key and its front key
          CAP_OUTLINES                 by key id: plan outline of the key's cap with clearance
          CAP_TOP                      height of a thumb key's cap above its plate (keycap_height)
          WELL_PROFILE                 the keycaps of the key well (layout.well_keycap_profile)
          cap_corners, cap_planes, cap_side_view, cap_surface
                                       the space of a key's cap: its corners, its sides as planes, seen from
                                       its side, points on it
          SKIRT_CLEAR, SKIRT_DEPTH, skirt_corners
                                       a pressed cap's skirt, as the case keeps clear of it: its corners
          KEY_LIFT                     how much the keys are lifted so that the parts under them clear
                                       the bottom cover (case/source/holders)
          COVER_T                      the bottom cover's thickness, that the keys were placed for
          key_to_world, cap_half_size  a key: its points in the world; half sizes of its cap with
                                       clearance, where it is widest
          plate_z                      a plate's height at a plan point
          largest_polygon              the largest polygon of a region
          add_touching                 some regions plus one that touches them
          controller_box               plan of the controller's reserved box
          controller_box_z0, controller_box_z1
                                       its bottom and top
          RIM_SIDES, RIM_FRONT, SIDE_RULE, FRONT_RULE
                                       the heights of the case's sides and front above the plates, and how much
                                       of them the lip rule beside each key sets (stage 05; stage 03's pinky bridge)
          solid_from_mesh, mesh_from_solid
                                       from triangles to a solid, and back
"""

import json
import os
import sys
import time

import manifold3d as m3
import numpy as np
import shapely
import trimesh
from scipy import sparse
from scipy.interpolate import RectBivariateSpline
from scipy.ndimage import gaussian_filter1d
from scipy.sparse.linalg import spsolve
from scipy.spatial import ConvexHull, cKDTree
from shapely.geometry import LineString, MultiPoint, Point, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

import case_keys  # the keys and the space of their caps, shared with odyssey.py's checks

HERE = os.path.dirname(os.path.abspath(__file__))

start_time = time.time()


def setting(name, default):
    return float(SETTINGS.get(name, default))


def data_path(*path):
    return os.path.join(HERE, 'data', *path)


# ---------------------------------------------------------------- geometry helpers
key_to_world = case_keys.key_to_world  # world positions of points given in a key's own axes


def plate_z(key, p):
    """Height of a key's plate, extended as a plane, at a point seen from above."""
    n, c = key['M'][:3, 2], key['M'][:3, 3]
    return c[2] - (n[0] * (p[0] - c[0]) + n[1] * (p[1] - c[1])) / n[2]


def world_axis(low, high, step):
    """Grid lines every step from about low to high, on whole multiples of step from the world's origin. A grid laid
    from the case's own bounds would move all of its points when any part of the case moves (the thumbs turning moves
    the outline's front and side), and so would change the surfaces solved or sampled on it everywhere, a little."""
    return step * np.arange(np.floor(low / step), np.ceil(high / step))


def largest_polygon(region):
    """The largest polygon of a region."""
    if region.geom_type == 'Polygon':
        polygon = region
    else:
        polygon = max(region.geoms, key=lambda q: q.area)
    return polygon


def add_touching(regions, added):
    """Some regions plus one that touches them.

    Their shared edges can differ by a rounding error, which can leave a hairline crack between them.
    Then the regions first get a corner wherever the added one has a corner on their edges. A crack
    shorter than half a mm does no harm.
    """
    union = unary_union([*regions, added])
    closed = union.buffer(1e-6, join_style=2).buffer(-1e-6, join_style=2)
    if union.geom_type != 'Polygon' or union.length > closed.length + 1.0:
        union = unary_union([*(shapely.snap(region, added, 1e-6) for region in regions), added])
    return union


# ---------------------------------------------------------------- the space of a keycap
# As case_keys.cap_corners: a key-well cap is one of WELL_PROFILE's, a thumb key's cap a block up to CAP_TOP on the
# footprint of the profile's bottom-row cap.
def cap_corners(key, margin=0.0, low=1.0):
    """The corners of the space of a key's cap. margin: added to each side, across and along the key; low: how far
    above the plate the space starts.
    """
    return case_keys.cap_corners(key, WELL_PROFILE, CAP_TOP, margin, low)


# A pressed cap's skirt, as the case keeps clear of it: the bottom of the cap's space, from SKIRT_CLEAR above the plate,
# SKIRT_DEPTH deep. The fit check tests that the case and the palm stay out of it (stage 19); the free floor stays below
# the cap's space from SKIRT_CLEAR on, and has a line of its mesh along the skirt's outline (stage 09).
SKIRT_CLEAR, SKIRT_DEPTH = 0.5, 0.5


def skirt_corners(key):
    """The corners of the space of a pressed cap's skirt, in the key's axes."""
    corners = cap_corners(key, low=SKIRT_CLEAR)
    bottom = corners[corners[:, 2] < SKIRT_CLEAR + 1e-9]
    return np.r_[bottom, bottom + [0.0, 0.0, SKIRT_DEPTH]]


def cap_planes(key, margin=0.0, low=1.0):
    """The sides of the space of a key's cap, as planes in its own axes: normals n and offsets d, inside where
    n . p + d <= 0. Each side once. margin (a number, or one for each point the planes are used for) moves each side
    out by that much times its share that faces sideways, as the margin of cap_corners does; low: as cap_corners.
    """
    equations = np.unique(ConvexHull(cap_corners(key, low=low)).equations.round(9), axis=0)
    normals = equations[:, :3]
    sideways = np.hypot(normals[:, 0], normals[:, 1])
    return normals, [offset - np.asarray(margin) * share for offset, share in zip(equations[:, 3], sideways)]


def cap_side_view(key):
    """The space of a key's cap seen from its side: a polygon in its y (along the key) and z."""
    return MultiPoint(cap_corners(key)[:, 1:]).convex_hull


def cap_surface(key, spacing):
    """Points on the sides of the space of a key's cap, about `spacing` apart, in the world."""
    corners = cap_corners(key)
    points = []
    for a, b, c in corners[ConvexHull(corners).simplices]:
        n = max(int(np.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a)) / spacing)), 1)
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        inside = i + j <= n
        points.append(a + np.c_[i[inside], j[inside]] / n @ np.array([b - a, c - a]))
    return key_to_world(key, np.vstack(points))


def cap_half_size(key):
    """Half the width and depth of a cap with its clearance, where it is widest, in the key's own axes."""
    corners = cap_corners(key, CAP_CLEARANCE)
    return np.abs(corners[:, 0]).max(), np.abs(corners[:, 1]).max()


def cap_outline(key):
    """Plan outline of a cap with its clearance (case_keys.cap_outline)."""
    return case_keys.cap_outline(key, WELL_PROFILE, CAP_TOP, CAP_CLEARANCE)


def solid_from_mesh(vertices, triangles):
    """A solid for manifold3d (m3), the library that adds and subtracts shapes."""
    return m3.Manifold(
        m3.Mesh(
            vert_properties=np.asarray(vertices, np.float32),
            tri_verts=np.asarray(triangles, np.uint32),
        )
    )


def mesh_from_solid(solid, merge=False):
    """A solid as a trimesh mesh. merge: join vertices that are in the same place."""
    mesh = solid.to_mesh()
    vertices = np.asarray(mesh.vert_properties)[:, :3]
    return trimesh.Trimesh(vertices, np.asarray(mesh.tri_verts), process=merge)


# ---------------------------------------------------------------- the lips' heights
# The case at the sides of the keys stands RIM_SIDES above the plates, in front of the bottom row RIM_FRONT. Up to
# SIDE_KEY_LIP and FRONT_KEY_LIP, the lip beside each key is that key's own: it follows the key's plate, its height and
# tilt (stage 05; and stage 03's pinky bridge). The rest of the way the case rises as one smooth curve per side (stage
# 06), so that each key's height and tilt don't show as steps along the top. SIDE_RULE and FRONT_RULE are the part the
# lip beside each key sets.
SIDE_KEY_LIP = 4.5
FRONT_KEY_LIP = 3.0
RIM_SIDES = setting('RIM_S', 6.5)
RIM_FRONT = setting('RIM_F', 5)
SIDE_RULE = min(RIM_SIDES, SIDE_KEY_LIP)
FRONT_RULE = min(RIM_FRONT, FRONT_KEY_LIP)

# ---------------------------------------------------------------- keys
CAP_CLEARANCE = setting('CLR', 1.0)
CAP_TOP = setting('CAPZ', 16)
if CAP_TOP < 2:
    sys.exit('keycap_height must be at least 2 (it is %.2f)' % CAP_TOP)
THUMB_IDS = case_keys.THUMB_IDS
with open(data_path('layout.json')) as f:
    WELL_PROFILE = json.load(f)['WELL_KEYCAP_PROFILE']

with open(data_path('holders_L.meta.json')) as f:
    holders_meta = json.load(f)
floor_z, KEY_LIFT = holders_meta['floorZ'], holders_meta['lift']
COVER_T = setting('COV_T', 3.0)  # thickness of the bottom cover
if holders_meta['cover_thickness'] != COVER_T:
    sys.exit(
        'cover_thickness is %g, but the keys were placed for %g: run python tools/assets.py inputs'
        % (COVER_T, holders_meta['cover_thickness'])
    )
KEYS = case_keys.load_keys(data_path('keyframes.json'), holders_meta)
# The outer column (c0, outside the Q column) can be left out (case.outer_column). Then c1, the Q column, is the
# outermost column: the case is built as if the layout had no c0 keys, and the board's c0 piece is cut off.
OUTER_COLUMN = setting('OUTER', 1.0) > 0
if not OUTER_COLUMN:
    KEYS = [k for k in KEYS if not k['id'].startswith('c0')]
OUTER_COL = 0 if OUTER_COLUMN else 1  # the outermost column
OUTER_TOP = 'c%dr0' % OUTER_COL
# The inner column (c6: its number, Q and A rows beside T) can be left out (case.inner_column). Then c5, the T column,
# is the innermost column: the case is built as if the layout had no c6 keys, and the board's c6 strip is cut off.
INNER_COLUMN = setting('INNER', 0.0) > 0
if not INNER_COLUMN:
    KEYS = [k for k in KEYS if not k['id'].startswith('c6')]
INNER_COL = 6 if INNER_COLUMN else 5  # the innermost column; 'c6' in the names of later stages means this column
INNER_IDS = sorted(k['id'] for k in KEYS if k['id'].startswith('c%d' % INNER_COL))  # its keys, number row first
INNER_TOP, INNER_FRONT = INNER_IDS[0], INNER_IDS[-1]
NUMBER_ROW_IDS = [f'c{i}r0' for i in range(OUTER_COL, INNER_COL + 1)]
FRONT_IDS = {'c0r4', 'c1r4', 'c2r4', 'c3r4', 'c4r4', 'c5r3', 'c6r2'} & {k['id'] for k in KEYS}
KEY = {k['id']: k for k in KEYS}
CAP_OUTLINES = {k['id']: cap_outline(k) for k in KEYS}

# ---------------------------------------------------------------- the controller's box
reserved = np.load(data_path('board_box.npz'))  # written by case/source/board_box.py
controller_box = Polygon(reserved['board'])
controller_box_z0, controller_box_z1 = reserved['box_z']
