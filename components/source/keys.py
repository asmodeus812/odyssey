"""keys.py [OUT_DIR]: models of the switches and keycaps for the pictures -> components/ (or OUT_DIR)

  switch.stl              a switch, at height 0 where it meets its plate. tools/render/render.py
                          colours it by height: above 6.0 is the stem, below -5.0 are the pins.
  keycap_r0.stl ... r4    the key well's keycaps, by row: r0 is the number row, r4 the bottom row
  keycap_r0_1.25u.stl ... r4_1.25u
                          the same, 1.25u wide: the outer column's, by layout.outer_key_size
  keycap_thumb_1u.stl, keycap_thumb_1.25u.stl, keycap_thumb_1.5u.stl
                          the thumb keys' keycaps, by size

The keycaps are of the profile of the layout (well_keycap_profile): the real outside of each row's cap
(case/source/layout/keycaps.py), with the profile's dish cut back in. A thumb key has the bottom row's
cap, as in the case (case_keys.py): the longer caps of a set are that row's. A cap longer than 1u lies along the key,
turned a quarter, its low back toward the key well, as its switch (holders.switch_frame); a 1u cap sits as on the key
well, its low back to the back. A wider cap of the key well sits as its 1u one, with a straight middle across the key.

In mm. Not for printing.
"""

import json
import os
import sys

import manifold3d as m3
import numpy as np
import trimesh

COMPONENTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GENERATOR = os.path.join(COMPONENTS, '..', 'case', 'generator')
sys.path.insert(0, GENERATOR)
from case_keys import THUMB_ROW, keycaps  # noqa: E402

THUMB_SIZES = ('1u', '1.25u', '1.5u')
WIDE_SIZES = ('1.25u',)  # of a key-well cap wider than 1u
QUARTER_TURN = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])  # of points: x to the back, y to the left
INSIDE = (0.87, 0.87, 0.8)  # the hollow inside a keycap, as a share of its outside

SLAB = 0.01  # thickness of the thin slabs that the shapes are made from


def box(x, y, z):
    return m3.Manifold.cube([x, y, z], center=True)


def cylinder(height, bottom_radius, top_radius, segments):
    return m3.Manifold.cylinder(height, bottom_radius, top_radius, segments)


def rounded_slab(width, depth, radius):
    core = m3.CrossSection.square([width - 2 * radius, depth - 2 * radius], center=True)
    outline = core.offset(radius, m3.JoinType.Round, circular_segments=32)
    return m3.Manifold.extrude(outline, SLAB)


def frustum(bottom, top, z0, z1):
    """A shape that narrows from bottom to top. Both are (width, depth, corner radius)."""
    lower = rounded_slab(*bottom).translate([0, 0, z0])
    upper = rounded_slab(*top).translate([0, 0, z1 - SLAB])
    return m3.Manifold.batch_hull([lower, upper])


def make_dish(profile, cap):
    """The corners of the solid that cuts the dish into the top of a profile's cap."""
    half_w, back, z_back, front, z_front = cap['top']
    depth, radius, run = keycaps.PROFILES[profile]['dish']
    ball = m3.Manifold.sphere(radius, 256).to_mesh().vert_properties[:, :3] + [0, 0, radius - depth]
    dish = np.r_[ball - (0, run, 0), ball + (0, run, 0)]
    dish[:, 2] += z_back + (dish[:, 1] - back) * (z_back - z_front) / (back + front)
    return dish


def unfold_walls(outer):
    """A cap's hull with its side walls put back as they are: twisted, as the top is tilted and the bottom is not,
    with straight lines from the lower edge to the upper one. A hull folds such a wall along a diagonal.
    """
    outer = outer.simplify(0.01)  # thin triangles along the fold would show
    mesh = outer.to_mesh()
    triangles = mesh.vert_properties[:, :3][mesh.tri_verts]
    facing = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])[:, 0]
    wall = triangles[np.argsort(facing)[-2:]].reshape(-1, 3)  # the right wall: the two largest triangles
    a, b, c, d = [wall[np.argmax(wall @ [0, y, z])][:, None] for z in (-1, 1) for y in (-1, 1)]  # its corners

    def place(points):
        x, y, z = points.T
        up = 0.5
        for _ in range(10):  # where the point is on the wall, 0 to 1 along it and up it
            low, high = a + up * (c - a), b + up * (d - b)
            along = (y - low[1]) / (high[1] - low[1])
            low, high = a + along * (b - a), c + along * (d - c)
            up = (z - low[2]) / (high[2] - low[2])
        wall_x = low[0] + up * (high[0] - low[0])
        return np.c_[np.clip(x, -wall_x, wall_x), y, z]

    return outer.refine_to_length(2.0).warp_batch(place)


def make_keycap(profile, row, thumb_units=None, width=1.0):
    """A hollow keycap of a key-well row, on its switch, width units wide; or a thumb key's, thumb_units long."""
    data = keycaps.PROFILES[profile]
    name = data['well_rows'][row]
    outside = keycaps.real_caps(profile)[name]
    corners = [outside, outside * INSIDE, make_dish(profile, data['rows'][name])]
    outer, inner, dish = [m3.Manifold.hull_points(c) for c in corners]
    solids = [unfold_walls(outer), inner, dish]
    if thumb_units and thumb_units > 1:
        solids = [s.warp_batch(lambda p: keycaps.stretched(p @ QUARTER_TURN, thumb_units, 1)) for s in solids]
    if width > 1:
        solids = [s.warp_batch(lambda p: keycaps.stretched(p, width, 0)) for s in solids]
    outer, inner, dish = solids
    post = cylinder(20, 2.75, 2.75, 48).translate([0, 0, data['stem_inset']])
    post = post - box(4.1, 1.25, 60) - box(1.25, 4.1, 60)  # fits onto the switch
    return (outer - dish - (inner - post)).translate([0, 0, keycaps.skirt_heights(profile)[0]])


def make_switch():
    """The parts of a switch: housings, stem, pins."""
    bottom = box(14.0, 14.0, 5.0).translate([0, 0, -2.5])
    clips = box(15.0, 5.0, 1.5).translate([0, 0, -1.2])
    post = cylinder(3.3, 2.0, 1.8, 32).translate([0, 0, -8.3])
    flange = box(15.6, 15.6, 0.8).translate([0, 0, 0.4])
    top = frustum((15.0, 15.0, 1.0), (11.0, 12.0, 1.5), 0.8, 6.0)
    housings = bottom + clips + post + flange + top

    cross = (box(4.1, 1.17, 4.0) + box(1.17, 4.1, 4.0)).translate([0, 0, 8.0])
    stem = cross + box(6.0, 5.0, 0.4).translate([0, 0, 6.2])

    flat_pin = box(0.8, 0.3, 3.3).translate([-3.81, 2.54, -6.65])
    round_pin = cylinder(3.3, 0.5, 0.5, 16).translate([2.54, 5.08, -8.3])
    return housings, stem, flat_pin + round_pin


def to_trimesh(solid):
    mesh = solid.to_mesh()
    return trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=True)


def write_models(out, profile):
    """Write the switch and the caps of a keycap profile to the folder out."""
    os.makedirs(out, exist_ok=True)
    m3.set_circular_segments(48)
    shells = [to_trimesh(shell) for shell in make_switch()]
    trimesh.util.concatenate(shells).export(os.path.join(out, 'switch.stl'))
    caps = {'r%d' % row: make_keycap(profile, row) for row in range(5)}
    for size in WIDE_SIZES:
        caps |= {'r%d_%s' % (row, size): make_keycap(profile, row, width=float(size[:-1])) for row in range(5)}
    caps |= {'thumb_' + u: make_keycap(profile, THUMB_ROW, float(u[:-1])) for u in THUMB_SIZES}
    for name, cap in caps.items():
        to_trimesh(cap).export(os.path.join(out, 'keycap_%s.stl' % name))


def main():
    out = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else COMPONENTS
    with open(os.path.join(GENERATOR, 'data', 'layout.json')) as f:
        write_models(out, json.load(f)['WELL_KEYCAP_PROFILE'])
    print('wrote', out)


if __name__ == '__main__':
    main()
