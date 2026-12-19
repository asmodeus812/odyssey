"""Stage 11: the corner ears.

The boards' rooms, the space that the bent circuit boards need inside the case, are made in stage 03.
Nothing is cut for them here either. Stage 13 makes the case thinner over the boards, and stage 20
reports any spot where the case is still in the way.

Takes:    the boards' rooms (03); the outline; body (09); the dimensions of stage 10.
Provides: MIN_CUT_WALL, HOLDER_WEB_Z, CABLE_ROOM
                                       dimensions, see below
          corner_ears, ear_ring        the corner ears as (name, position); the ring that they lie
                                       on
          ear, vertical_cylinder       solids
          open_interior_plan           plan of the open interior
"""

from scipy.ndimage import maximum_filter, minimum_filter

MIN_CUT_WALL = setting('FX_WMIN', 2.0)  # a cut must leave this much wall behind a visible surface
HOLDER_WEB_Z = setting('FX_WEB', -4.5)  # bottom of the holders, for the wall checks
# the flat cables: height of the channels they run in
CABLE_ROOM = setting('FFC_H', 2.0)


# ---------------------------------------------------------------- corner ears
# The case has ears at its two back corners, the palm rest at its two front ones. Stage 17 adds two
# more to each, beside the seam between them.
# Seen from above, an ear lies where a line from the outline's sharp corner crosses the ring. So it
# follows its corner. The angles are the lines' directions, in degrees.
back_pinky, _, back_inner, _, front_inner, front_pinky = sharp_outline.exterior.coords[:-1]
CORNERS = [
    ('back-pinky', back_pinky, -67.0),
    ('back-inner', back_inner, -114.38),
    ('front-inner', front_inner, 137.51),
    ('front-pinky', front_pinky, 41.76),
]
ear_ring = case_outline.buffer(-EAR_INSET, join_style=1).exterior


def corner_ear(corner, angle):
    """The position of the ear in a corner."""
    corner, direction = Point(corner), np.radians(angle)
    far = (corner.x + 300 * np.cos(direction), corner.y + 300 * np.sin(direction))
    crossings = ear_ring.intersection(LineString([corner, far]))
    return np.array(shapely.ops.nearest_points(corner, crossings)[1].coords[0])


# where the inside is open from below, so that a bolt can be reached
open_interior_plan = case_outline.buffer(-BOTTOM_INSET, join_style=1).difference(
    joined_opening.buffer(WELL_WALL, join_style=1)
)


def vertical_cylinder(centre, diameter, z0, z1):
    cylinder = m3.Manifold.cylinder(z1 - z0, diameter / 2, diameter / 2, 64)
    return cylinder.translate([centre[0], centre[1], z0])


# An insert needs ABOVE_INSERT_HOLE of material over its hole. Where the case as it stands (its top, a key's switch
# cavity or room) or a board's room leaves less, the ear moves along the ring to the nearest place where it doesn't, at
# most CORNER_EAR_REACH away. It is measured like stage 14's fit check measures the finished case.
CORNER_EAR_REACH = 20.0
CORNER_MOVERS = {
    'back-pinky': 'case.back_margin, case.pinky_margin',
    'back-inner': 'case.back_margin, case.thumb_margin',
    'front-inner': 'case.palm_length, case.palm_front_height',
    'front-pinky': 'case.palm_length, case.palm_front_pinky_height',
}
insert_room = body - flex_room


def insert_is_clear(centre):
    above = fit_check.material_above(insert_room, [centre], INSERT_HOLE, COVER_T + INSERT_HOLE_DEPTH, vertical_cylinder)
    return above >= ABOVE_INSERT_HOLE


def clear_corner_ear(name, corner, angle):
    """The position of the ear in a corner, moved along the ring if the case is in the way of its insert."""
    first = corner_ear(corner, angle)
    chosen = first
    if not insert_is_clear(first):
        start = ear_ring.project(Point(first))
        shifts = sorted(np.arange(-CORNER_EAR_REACH, CORNER_EAR_REACH + 0.25, 0.5), key=abs)
        places = (np.array(ear_ring.interpolate((start + d) % ear_ring.length).coords[0]) for d in shifts)
        chosen = next((p for p in places if insert_is_clear(p)), None)
        if chosen is None:
            sys.exit(
                'the keys, boards or top leave no room over the cover screw insert in the %s corner: use a shorter'
                ' case.insert_length or a thinner cover_thickness, or more room there (%s)'
                % (name, CORNER_MOVERS[name])
            )
        print(
            'corner ear %s: moved %.1f mm along the wall, a key, board or the top is over its insert at (%.1f, %.1f)'
            % (name, np.linalg.norm(chosen - first), *first)
        )
    return chosen


corner_ears = [(name, clear_corner_ear(name, corner, angle)) for name, corner, angle in CORNERS]
insert_room = None  # a copy of the body: freed, as it grows with the fine grid


def ear_plan(centre):
    """An ear seen from above: a disc, with rounded corners where it meets the wall."""
    disc = Point(centre).buffer(EAR_D / 2, quad_segs=32)
    wall = case_outline.difference(case_outline.buffer(-OUTER_WALL_T, join_style=1))
    nearby_wall = wall.intersection(Point(centre).buffer(EAR_D / 2 + 4 * EAR_FILLET))
    joined = unary_union([disc, nearby_wall])
    filled = joined.buffer(EAR_FILLET, join_style=1, quad_segs=32)
    filled = filled.buffer(-EAR_FILLET, join_style=1, quad_segs=32)
    fillets = [
        q
        for q in polygons_of(filled.difference(joined))
        if q.area > 1e-3 and q.distance(disc) < 1e-6
    ]
    inside = case_outline.buffer(-0.3, join_style=1)
    return orient(largest_polygon(unary_union([disc] + fillets).intersection(inside)), 1.0)


def ear(centre, z0=None):
    """The solid of an ear, and how far its top rises up the wall."""
    z0 = COVER_T - 1.0 if z0 is None else z0
    rim_z = COVER_T + EAR_HEIGHT
    plan = ear_plan(centre)
    wall_core = case_outline.difference(
        case_outline.buffer(-OUTER_WALL_T, join_style=1).buffer(0.3, join_style=1)
    )
    reach = plan.buffer(0.5, join_style=1)
    contact = reach.intersection(wall_core)
    # it rises as far as it stands out from the wall, which makes 45 degrees
    rise = max(Point(p).distance(contact) for p in plan.exterior.coords)
    # the rim reaches into the wall as far as the top does, so that none of its sides lies on the wall's inner face
    # (the interior's, stage 13): one owner per face, no zero-thickness slivers between the two
    wall = case_outline.difference(case_outline.buffer(-OUTER_WALL_T, join_style=1))
    rim = prism(unary_union([plan, reach.intersection(wall)]), z0, rim_z - EAR_CHAMFER)
    top = m3.Manifold.batch_hull(
        [
            prism(plan, rim_z - EAR_CHAMFER - 0.01, rim_z - EAR_CHAMFER),
            prism(plan.buffer(-EAR_CHAMFER, join_style=1), rim_z - 0.01, rim_z),
            prism(contact, rim_z + rise - 0.01, rim_z + rise),
        ]
    )
    top = top ^ prism(case_outline.buffer(-0.3, join_style=1), z0, 300)
    solid = rim + top
    if (solid ^ flex_room).volume() > 1e-3:  # more than rounding: like the collars, it leaves the boards room
        solid = solid - flex_room
    return solid, rise
