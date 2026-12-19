"""Stage 13: hollow out the case.

What is left is the top, the "skin", and the outer wall. Also kept are the switch holders, a collar
around each keycap, the ears, and a ledge around the bottom for the cover.

The skin is TOP_T thick. Where a board is close below it, it is thinner, to leave a gap of SKIN_BOARD_GAP,
but never thinner than SKIN_MIN. A board closer than SKIN_MIN to the visible top stops the build here (the fit
check); stage 20 reports the rest of the boards that still don't fit. Between two thin
spots, a narrow ridge of thick skin is smoothed away (SKIN_BLEND).

Takes:    the top on the fine grid (07); the well floor and the holders (09); the board clearance
          (03); the dimensions of stage 10; body.
Provides: body                                with the recess for the cover and the interior cut
          visible_top                         height of the visible top on the fine grid: the floor in
                                              the opening, the top elsewhere
          interior_top, interior_top_clamped  the interior's top on that grid; the same, at least
                                              0.5
          cut_limit_top                       the visible top offset down by MIN_CUT_WALL
          is_skin_thinned, is_near_thinned    where the skin is thinned; within the blend around it
          all_holders, hollow, recess         all holders; the interior; the cover's recess
          interior_cut_mesh                   the interior, lip pockets and cable channels, as a mesh
          ear_rise                            the farthest that an ear rises to the wall
          body_volume_before, holder_bottoms  for stage 14's log
          skin_samples                        points on the visible top
"""

from edgeband import sample_line
from scipy.ndimage import distance_transform_edt, grey_dilation, grey_erosion

SKIN_BLEND = setting('SKIN_BLEND', 2.5)

# ---------------------------------------------------------------- the visible top
floor_height = mtri.LinearTriInterpolator(
    mtri.Triangulation(floor_xy[:, 0], floor_xy[:, 1], floor_triangles), floor_heights
)
floor_z = np.ma.filled(floor_height(fine_grid_x, fine_grid_y), np.nan)
# The floor is seen only in the opening, which the shell has a hole for, and there it is all that is seen: the top's
# heights in the opening only shape its edge (stage 07 continues its bend into the opening, down to the outline's
# height beside a narrow strip). Past it, the floor reaches on under the case's top (FLOOR_REACH), where the top is what
# is seen. As off_grid_samples and skin_samples.
in_opening_fine = ~np.isnan(floor_z) & shapely.contains_xy(joined_opening, fine_grid_x, fine_grid_y)
visible_top = np.where(in_opening_fine, floor_z, top_z)
visible_top[~in_outline_fine] = (
    0.0  # so that the skin is measured from the outer walls too
)


# ---------------------------------------------------------------- measuring on the fine grid
def disc(radius):
    """The grid squares within a radius, and their squared distances."""
    r = int(np.ceil(radius / FINE_STEP))
    y, x = np.mgrid[-r : r + 1, -r : r + 1]
    dist2 = (x**2 + y**2) * FINE_STEP * FINE_STEP
    return dist2 <= radius * radius, dist2


def ball(radius):
    """A ball, as the shape that scipy's grey_erosion and grey_dilation roll along a surface."""
    footprint, dist2 = disc(radius)
    height = np.sqrt(np.maximum(radius * radius - dist2, 0.0))
    return dict(footprint=footprint, structure=np.where(footprint, height, 0.0), mode='nearest')


def offset_down(z, distance):
    """Heights moved down by a distance, and away from lower neighbours by the same."""
    return minimum_filter(z, footprint=disc(distance)[0], mode='nearest') - distance


# ---------------------------------------------------------------- the visible surface, sampled
def off_grid_samples():
    """Points on the visible surface that its heights on the fine grid miss. In the opening that is the floor, which
    the shell has a hole for, even where the top's height there is lower: points on the floor's own mesh, as its steps
    are exact there and not on the grid. Elsewhere it is the top, on the fine grid, also where the floor reaches on
    under it; where it drops more than a grid square between two squares, points on the wall between them. The
    shell's wall at the opening is where the opening's edge is, from the floor up to the top: points on it, not on the
    grid, where a coarse grid would put it up to half a square off.
    """
    seen = np.where(in_opening_fine, floor_z, top_z)
    on_top = in_outline_fine & ~in_opening_fine
    points = [np.zeros((0, 3))]
    mid_x, mid_y = (fine_grid_x[:, :-1] + fine_grid_x[:, 1:]) / 2, (
        fine_grid_y[:-1, :] + fine_grid_y[1:, :]
    ) / 2
    for z0, z1, top_side, x, y in (
        (seen[:-1, :], seen[1:, :], on_top[:-1, :] & on_top[1:, :], fine_grid_x[:-1, :], mid_y),
        (seen[:, :-1], seen[:, 1:], on_top[:, :-1] & on_top[:, 1:], mid_x, fine_grid_y[:, :-1]),
    ):
        step = (np.abs(z0 - z1) > FINE_STEP) & top_side
        low, high = np.minimum(z0, z1)[step], np.maximum(z0, z1)[step]
        for px, py, pz0, pz1 in zip(x[step], y[step], low, high):
            z = np.arange(pz0, pz1, FINE_STEP)
            points.append(np.c_[np.full(len(z), px), np.full(len(z), py), z])
    rings = [ring for polygon in polygons_of(joined_opening) for ring in (polygon.exterior, *polygon.interiors)]
    edge = np.vstack([sample_line(ring, EDGE_STEP) for ring in rings])
    edge_floor, edge_top = np.ma.filled(floor_height(edge[:, 0], edge[:, 1]), np.nan), top_height(edge)
    for (px, py), pz0, pz1 in zip(edge, edge_floor, edge_top):
        z = np.arange(pz0, pz1, EDGE_STEP) if pz1 > pz0 else []
        points.append(np.c_[np.full(len(z), px), np.full(len(z), py), z])
    floor = trimesh.Trimesh(np.c_[floor_xy, floor_heights], floor_triangles, process=False)
    on_floor = np.r_[floor.vertices, trimesh.sample.sample_surface(floor, int(floor.area / 0.01), seed=2)[0]]
    points.append(on_floor[shapely.contains_xy(joined_opening, on_floor[:, 0], on_floor[:, 1])])
    points = np.vstack(points)
    return points[points[:, 2] > 0.05]


def skin_samples():
    """Points on the visible surface: the top on the fine grid, and off_grid_samples."""
    on_top = in_outline_fine & ~in_opening_fine
    points = np.r_[np.c_[fine_grid_x[on_top], fine_grid_y[on_top], top_z[on_top]], surface_off_grid]
    return points[points[:, 2] > 0.05]


surface_off_grid = off_grid_samples()


# ---------------------------------------------------------------- the thinnest skin
# How high the skin's underside may come: SKIN_MIN below the visible surface, where a ball of SKIN_MIN rolled under
# it reaches (ball_under). On the corners of the grid's squares it is measured from the visible top on the grid and from
# the points of the surface that the grid misses (off_grid_samples). Between the corners the underside is straight:
# the two triangles of each square (height_field_solid). So each corner comes down by the most that the measure, at
# the middles of its triangles' edges and at their middles (UNDER_POINTS), lies below those triangles (sag_guard).
UNDER_POINTS = {'corner': (0, 0), 'x': (0.5, 0), 'y': (0, 0.5), 'middle': (0.5, 0.5), 'abc': (2 / 3, 1 / 3),
                'acd': (1 / 3, 2 / 3)}  # (x, y) in squares from a square's first corner


def ball_under(shift, extra, radius=SKIN_MIN):
    """The lowest that a ball of radius rolled under the visible surface reaches, at each grid corner moved by shift
    (x, y in squares): from the visible top on the grid (shift 0: grey_erosion's ball) and from the extra points."""
    reach = int(np.ceil(radius / FINE_STEP)) + 1
    rows, columns = visible_top.shape
    padded = np.pad(visible_top, reach, mode='edge')
    low = np.full(visible_top.shape, np.inf)
    i0 = np.floor((extra[:, 1] - fine_y[0]) / FINE_STEP - shift[1]).astype(int)
    j0 = np.floor((extra[:, 0] - fine_x[0]) / FINE_STEP - shift[0]).astype(int)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            dist2 = ((dx - shift[0]) ** 2 + (dy - shift[1]) ** 2) * FINE_STEP * FINE_STEP
            if dist2 <= radius * radius:
                window = padded[reach + dy : reach + dy + rows, reach + dx : reach + dx + columns]
                low = np.minimum(low, window - np.sqrt(radius * radius - dist2))
            i, j = i0 + dy, j0 + dx
            dist2 = (fine_x[0] + (j + shift[0]) * FINE_STEP - extra[:, 0]) ** 2 + (
                fine_y[0] + (i + shift[1]) * FINE_STEP - extra[:, 1]) ** 2
            near = (dist2 <= radius * radius) & (i >= 0) & (i < rows) & (j >= 0) & (j < columns)
            np.minimum.at(low, (i[near], j[near]), extra[near, 2] - np.sqrt(radius * radius - dist2[near]))
    return low


def sag_guard(z, under):
    """How far each grid corner of a surface z on the grid comes down so that its straight triangles stay below under
    (by UNDER_POINTS) at their edges' middles and their middles: the most it lies below a triangle there, of the
    triangles around the corner. A square's corners: a (i, j), b (i, j + 1), c (i + 1, j + 1), d (i + 1, j); its
    triangles abc and acd (height_field_solid)."""
    a, b, c, d = z[:-1, :-1], z[:-1, 1:], z[1:, 1:], z[1:, :-1]

    def sag(*pairs):
        return np.maximum.reduce([line - at for line, at in pairs] + [np.zeros(a.shape)])

    abc = sag(((a + b) / 2, under['x'][:-1, :-1]), ((b + c) / 2, under['y'][:-1, 1:]),
              ((a + c) / 2, under['middle'][:-1, :-1]), ((a + b + c) / 3, under['abc'][:-1, :-1]))
    acd = sag(((a + c) / 2, under['middle'][:-1, :-1]), ((c + d) / 2, under['x'][1:, :-1]),
              ((d + a) / 2, under['y'][:-1, :-1]), ((a + c + d) / 3, under['acd'][:-1, :-1]))
    guard = np.zeros(z.shape)
    for rows, columns, values in ((slice(None, -1), slice(None, -1), abc), (slice(None, -1), slice(None, -1), acd),
                                  (slice(None, -1), slice(1, None), abc), (slice(1, None), slice(1, None), abc),
                                  (slice(1, None), slice(1, None), acd), (slice(1, None), slice(None, -1), acd)):
        guard[rows, columns] = np.maximum(guard[rows, columns], values)
    return guard


# ---------------------------------------------------------------- the interior's top
def named_board_parts():
    """The parts that the skin gets thinner for, as (name, key ids, solid), as stage 20 names them: what keeps the
    cover (case_steps.rule), a board with its socket, a connector's room, a bend's room."""
    socket_bottom = -BOARD_HALF - 1.85
    parts = []
    for kid, solid in zip(flat_pieces, piece_solids):
        island = Polygon(BOARD_KEYS[kid]['island']).buffer(-0.3)
        parts.append((kid, [kid], solid + board_slab(kid, island, socket_bottom, -BOARD_HALF)))
    parts += [(name, [kid], room) for name, kid, room in connector_rooms]
    parts += [('bend %s|%s' % (bend['a'], bend['b']), [bend['a'], bend['b']], bend['m']) for bend in board_bends]
    return parts


def board_parts():
    """Everything that the skin gets thinner for."""
    return m3.Manifold.batch_boolean([part for *_, part in named_board_parts()], m3.OpType.Add)


def height_field_of(solid):
    """The highest point of a solid in each grid square (-1000: none), and how many points were
    used.
    """
    surface = mesh_from_solid(solid)
    n = int(surface.area / 0.02)
    samples, _ = trimesh.sample.sample_surface(surface, n, seed=7)
    points = np.r_[samples, surface.vertices]
    column = np.clip(np.rint((points[:, 0] - fine_x[0]) / FINE_STEP).astype(int), 0, len(fine_x) - 1)
    row = np.clip(np.rint((points[:, 1] - fine_y[0]) / FINE_STEP).astype(int), 0, len(fine_y) - 1)
    z = np.full(visible_top.shape, -1e3)
    np.maximum.at(z, (row, column), points[:, 2])
    return z, n


# The walls have their own thickness, so the top's is measured without what is outside the outline.
full_skin = offset_down(np.where(in_outline_fine, visible_top, np.inf), TOP_T)
clear_of_walls = minimum_filter(in_outline_fine, footprint=disc(OUTER_WALL_T)[0], mode='nearest')
full_skin[~clear_of_walls] = -TOP_T
under_skin = {name: ball_under(shift, surface_off_grid) for name, shift in UNDER_POINTS.items()}
thin_skin = under_skin['corner']


def below_skin(z, what):
    """A surface on the grid (height_field_solid's), brought down where its straight triangles would come nearer to
    the visible surface than SKIN_MIN (sag_guard)."""
    guard = sag_guard(z, under_skin)
    print('thin skin: %s brought down for its straight triangles: most %.3f mm, %.0f mm2 by more than 0.01'
          % (what, guard.max(), (guard > 0.01).sum() * FINE_STEP * FINE_STEP))
    return z - guard


print('thin skin: %d points off the grid' % len(surface_off_grid))
full_skin = np.minimum(full_skin, thin_skin)
parts_z, sample_count = height_field_of(board_parts())
# the gap, plus a bit because positions were rounded to grid squares
near_parts = disc(SKIN_BOARD_GAP + FINE_STEP * 0.75)[0]
parts_room = maximum_filter(parts_z, footprint=near_parts, mode='constant', cval=-1e3) + SKIN_BOARD_GAP

unblended = np.maximum(full_skin, np.minimum(thin_skin, parts_room))
thinned = unblended > full_skin + 1e-6
is_near_thinned = distance_transform_edt(~thinned) * FINE_STEP <= 2 * SKIN_BLEND
blend_ball = ball(SKIN_BLEND)
closed = grey_erosion(grey_dilation(unblended, **blend_ball), **blend_ball)
interior_top = below_skin(np.where(
    is_near_thinned, np.maximum(unblended, np.minimum(closed, thin_skin)), unblended
), 'the interior top')
is_skin_thinned = (interior_top > full_skin + 0.01) & in_outline_fine
interior_top_clamped = np.maximum(interior_top, 0.5)  # above the bottom of height_field_solid
print(
    'variable skin: SKIN %.1f, SKIN_MIN %.1f, CLR %.1f, blend ball %.1f; parts %d samples; plan area'
    ' thinned below SKIN %.0f mm2 (%.0f mm2 by the parts, rest the blend)'
    % (
        TOP_T,
        SKIN_MIN,
        SKIN_BOARD_GAP,
        SKIN_BLEND,
        sample_count,
        is_skin_thinned.sum() * FINE_STEP * FINE_STEP,
        (thinned & in_outline_fine).sum() * FINE_STEP * FINE_STEP,
    )
)

# ---------------------------------------------------------------- the interior
cover_opening = case_outline.buffer(-BOTTOM_INSET, join_style=1)
# it slopes up to the wall at 45 degrees, to print without support
ledge_z = COVER_T + LEDGE_HEIGHT + np.maximum(BOTTOM_INSET - outline_dist, 0.0)
inside_walls = prism(cover_opening, COVER_T - 0.1, 300) + (
    prism(case_outline.buffer(-OUTER_WALL_T, join_style=1), COVER_T + LEDGE_HEIGHT, 300)
    - height_field_solid(np.minimum(ledge_z, 290.0), -2.0)
)
open_interior = height_field_solid(np.maximum(interior_top, -0.5), -1.0) ^ inside_walls
inside_walls = None
all_holders = m3.Manifold.batch_boolean(holders, m3.OpType.Add)


def collar(key, depth=COLLAR_DEPTH):
    """The block under a key that the collar is part of, depth deep."""
    half_x, half_y = 9.5 + COLLAR_WIDTH, (19 * key['u'] - 1) / 2 + 0.5 + COLLAR_WIDTH
    block = m3.Manifold.cube([2 * half_x, 2 * half_y, depth + 0.01])
    return block.translate([-half_x, -half_y, -depth]).transform(key['M'][:3, :4])


if COLLAR_DEPTH > 0:
    collars = m3.Manifold.batch_boolean([collar(key) for key in KEYS], m3.OpType.Add)
else:
    collars = m3.Manifold()
# The collars make room for a neighbouring key's parts: everywhere for what keeps the cover (named_board_parts: a board
# with its socket, a connector's room, a bend's room), which stays below the visible surface by its cover (the fit
# check below stops where one comes nearer than SKIN_MIN), and for the boards' clearance down to SKIN_MIN. That limit
# is the grid's (below_skin), which at a cliff of the skin comes down past it, beside the cliff too: it may hold a
# collar's cut for a board's clearance, not for what keeps the cover.
board_room = m3.Manifold.batch_boolean(list(piece_rooms.values()), m3.OpType.Add) ^ height_field_solid(
    below_skin(np.maximum(thin_skin, -0.5), 'the collars\' cut'), -1.0)
board_room = board_room + board_parts()
uncut_volume = collars.volume()
collars = collars - board_room
board_room = None
# A board's room and the switch cavities can cut the bottom off a collar. That would hang loose in the hollow: only
# what still reaches up to the key stays.
collar_tops = m3.Manifold.batch_boolean([collar(key, 0.3) for key in KEYS], m3.OpType.Add)
collar_pieces = (collars ^ body).decompose()
hanging = [q.volume() > 1e-4 and (q ^ collar_tops).volume() < 1e-6 for q in collar_pieces]
if any(hanging):
    collars = collars - m3.Manifold.batch_boolean([q for q, off in zip(collar_pieces, hanging) if off], m3.OpType.Add)
    print('variable skin: %d collar pieces cut off below a board dropped' % sum(hanging))
collar_pieces = collar_tops = None
print(
    'variable skin: collars cut back to the parts clearance below the SKIN_MIN offset: %.1f mm3'
    % (uncut_volume - collars.volume())
)

ears_and_rises = [ear(position) for _, position in corner_ears]
ear_rise = max(rise for _, rise in ears_and_rises)
ears = m3.Manifold.batch_boolean([solid for solid, _ in ears_and_rises], m3.OpType.Add)


def is_open_below(solid):
    """Is this part of the hollow big enough to keep, and open at the bottom?"""
    return solid.volume() > 20.0 and np.asarray(solid.bounding_box())[2] < COVER_T


hollows = (
    open_interior - m3.Manifold.batch_boolean([all_holders, collars, ears], m3.OpType.Add)
).decompose()
hollow = m3.Manifold.batch_boolean(
    [q for q in hollows if is_open_below(q)] or [m3.Manifold()], m3.OpType.Add
)
print(
    'interior: SKIN %.1f, WALLT %.1f, ledge %.1f x %.1f + 45 deg; %d pieces -> %d open to the bottom,'
    ' %.0f mm3 (dropped %.0f mm3 sealed / crumbs)'
    % (
        TOP_T,
        OUTER_WALL_T,
        LEDGE_WIDTH,
        LEDGE_HEIGHT,
        len(hollows),
        len(hollow.decompose()),
        hollow.volume(),
        sum(q.volume() for q in hollows) - hollow.volume(),
    )
)
print(
    'flex: ear clash with the clearance %.3f mm3; ears vs controller (+0.5) %.3f mm3'
    % ((flex_room ^ ears).volume(), (grown_controller ^ ears).volume())
)

# ---------------------------------------------------------------- cuts
# Channels for the flat cables, and pockets for the board lips without a clip. They leave
# MIN_CUT_WALL behind every visible surface.
cut_limit_top = offset_down(visible_top, MIN_CUT_WALL)
below_walls = height_field_solid(np.maximum(cut_limit_top, -0.5), -1.0)


def ribbon_channels():
    plans = [plan.intersection(cover_opening) for _, plan, _ in cable_channels]
    channels = [prism(plan, COVER_T - 0.2, COVER_T + CABLE_ROOM) for plan in plans]
    return (m3.Manifold.batch_boolean(channels, m3.OpType.Add) ^ below_walls) - ears


def lip_pockets():
    """Room in the walls for the board lips that no clip holds."""
    pockets = [
        cut
        for cut, lip in zip(lip_rooms, left_lips + extra_right_lips)
        if lip.name not in clip_lip_names
    ]
    return m3.Manifold.batch_boolean(pockets, m3.OpType.Add) ^ below_walls


channel_cut, lip_pocket_cut = ribbon_channels(), lip_pockets()
below_walls = None
interior_cuts = (
    m3.Manifold.batch_boolean([hollow, lip_pocket_cut, channel_cut], m3.OpType.Add) - all_holders
)
recess = prism(case_outline.buffer(-COVER_INSET, join_style=1), -1.0, COVER_T)
body_volume_before = body.volume()
holder_bottoms = [round(np.asarray(holder.bounding_box())[2], 2) for holder in holders]
body = body - m3.Manifold.batch_boolean([recess, interior_cuts], m3.OpType.Add)
# The solids above are each as large as the fine grid: free them, so that the finest grids fit in memory.
open_interior = hollows = channel_cut = lip_pocket_cut = under_skin = None
# stage 20 only needs the interior's surface: as a mesh, it takes far less memory than the solid
interior_cut_mesh = mesh_from_solid(interior_cuts)
interior_cuts = None

# ---------------------------------------------------------------- fit check (see fit.py)
# The skin keeps SKIN_MIN over the boards (above). A part (a bend: its room) that comes closer than that to the visible
# top would be in the case.
fit_check.begin()
fit_skin_tree = cKDTree(skin_samples())
fit_depths = []
for fit_name, fit_kids, fit_part in named_board_parts():
    fit_points = trimesh.sample.sample_surface_even(mesh_from_solid(fit_part), 4000, seed=1)[0]
    fit_depths.append((float(fit_skin_tree.query(fit_points)[0].min()), fit_name, fit_kids))
fit_depth, fit_name, fit_kids = min(fit_depths, key=lambda depth: depth[0])
fit_check.pair('visible top', fit_name + ' (case.skin_min)', SKIN_MIN, fit_depth, part_movers(fit_kids))
fit_check.stop_if_failed('13')
fit_skin_tree = fit_depths = None
