"""Stage 13: hollow out the case.

What is left is the top, the "skin", and the outer wall, and in the opening the well's shell: the floor that the keys
sit on, the walls between the columns, and the opening's own wall. Also kept are the switch holders, the ears, and a
ledge around the bottom for the cover.

The skin is TOP_T thick. Where a board is close below it, it is thinner, to leave a gap of SKIN_BOARD_GAP,
but never thinner than SKIN_MIN. A board closer than SKIN_MIN to the visible top stops the build here (the fit
check); stage 20 reports the rest of the boards that still don't fit. Between two thin
spots, a narrow ridge of thick skin is smoothed away (SKIN_BLEND).

The well's shell has one thickness everywhere, WELL_WALL, measured square to what is seen of it (sheets.py): so the
hollow under it follows the well's own shape, with no ledges, steps or thicker corners.

Takes:    the top on the fine grid (07); the well floor, the holders and WALL_EPSILON (09); the board clearance
          (03); the dimensions of stage 10; body.
Provides: body                                with the recess for the cover and the interior cut
          visible_top                         height of the visible top on the fine grid: the floor in
                                              the opening, the top elsewhere
          interior_top, interior_top_clamped  the interior's top on that grid; the same, at least
                                              0.5
          cut_limit_top                       the visible top offset down by MIN_CUT_WALL
          is_skin_thinned, is_near_thinned    where the skin is thinned; within the blend around it, or by the well
          all_holders, hollow, recess         all holders; the interior; the cover's recess
          interior_cut_mesh                   the interior, lip pockets and cable channels, as a mesh
          ear_rise                            the farthest that an ear rises to the wall
          body_volume_before, holder_bottoms  for stage 14's log
          skin_samples                        points on the visible top
"""

import case_steps
import sheets
from edgeband import sample_line
from scipy.ndimage import distance_transform_edt, grey_dilation, grey_erosion
from step_profile import section_geometry, section_rounds

SKIN_BLEND = setting('SKIN_BLEND', 2.5)
# The well's shell: the floor, the walls between the columns, the opening's wall. A board close to it can take it down
# to SKIN_MIN.
WELL_WALL = max(setting('WELL_WALL', 1.2), SKIN_MIN)
# A holder's two sides without a clip's notch: as thick as what the notches leave of the other two (holder.step).
HOLDER_SIDE = setting('HOLDER_SIDE', 1.2)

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


# ---------------------------------------------------------------- points on a surface, exact and fixed in the world
# A surface's points lie where it crosses the lines of a lattice on whole multiples of a step from the world's origin
# (as world_axis), or on the grid's lines: each point depends only on the triangle it is on, so a change of the
# surface in one place moves no point anywhere else (random samples, counted by the surface's area, would all move).
FLOOR_STEP = 0.1  # mm between the lines that the floor's points lie on


def lattice_hits(triangles, axis, step, origin=(0.0, 0.0, 0.0)):
    """Where triangles (n, 3 corners, xyz) cross the lines along an axis whose other two coordinates are whole
    multiples of step from origin."""
    u, v = [k for k in range(3) if k != axis]
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    area = (b[:, u] - a[:, u]) * (c[:, v] - a[:, v]) - (b[:, v] - a[:, v]) * (c[:, u] - a[:, u])
    at = np.array([origin[u], origin[v]])
    low = np.ceil((triangles[:, :, [u, v]].min(axis=1) - at) / step).astype(int)
    span = np.maximum(np.floor((triangles[:, :, [u, v]].max(axis=1) - at) / step).astype(int) - low + 1, 0)
    count = span[:, 0] * span[:, 1] * (np.abs(area) > 1e-12)
    t = np.repeat(np.arange(len(triangles)), count)
    k = np.arange(len(t)) - np.repeat(np.cumsum(count) - count, count)
    pu, pv = at[0] + (low[t, 0] + k % span[t, 0]) * step, at[1] + (low[t, 1] + k // span[t, 0]) * step
    wb = ((pu - a[t, u]) * (c[t, v] - a[t, v]) - (pv - a[t, v]) * (c[t, u] - a[t, u])) / area[t]
    wc = ((b[t, u] - a[t, u]) * (pv - a[t, v]) - (b[t, v] - a[t, v]) * (pu - a[t, u])) / area[t]
    wa = 1.0 - wb - wc
    inside = (wa >= -1e-9) & (wb >= -1e-9) & (wc >= -1e-9)
    points = np.empty((inside.sum(), 3))
    points[:, u], points[:, v] = pu[inside], pv[inside]
    points[:, axis] = (wa * a[t, axis] + wb * b[t, axis] + wc * c[t, axis])[inside]
    return points


def plane_hits(segments, axis, step, origin):
    """Where segments (n, 2 ends, xyz) cross the planes across an axis at whole multiples of step from origin."""
    p, q = segments[:, 0], segments[:, 1]
    low = np.ceil((np.minimum(p[:, axis], q[:, axis]) - origin) / step).astype(int)
    high = np.floor((np.maximum(p[:, axis], q[:, axis]) - origin) / step).astype(int)
    count = np.maximum(high - low + 1, 0) * (p[:, axis] != q[:, axis])
    s = np.repeat(np.arange(len(segments)), count)
    k = low[s] + np.arange(len(s)) - np.repeat(np.cumsum(count) - count, count)
    along = (origin + k * step - p[s, axis]) / (q[s, axis] - p[s, axis])
    return p[s] + along[:, None] * (q[s] - p[s])


# ---------------------------------------------------------------- the visible surface, sampled
def off_grid_samples():
    """Points on the visible surface that its heights on the fine grid miss. In the opening that is the floor, which
    the shell has a hole for, even where the top's height there is lower: points on the floor's own mesh, as its steps
    are exact there and not on the grid (lattice_hits, FLOOR_STEP apart). Elsewhere it is the top, on the fine grid,
    also where the floor reaches on under it; where it drops more than a grid square between two squares, points on
    the slope between them. The shell's wall at the opening is where the opening's edge is, from the floor up to the
    top: points on it, not on the grid, where a coarse grid would put it up to half a square off.
    As (the points on the top, the points in the opening and on its wall).
    """
    seen = np.where(in_opening_fine, floor_z, top_z)
    on_top = in_outline_fine & ~in_opening_fine
    points = [np.zeros((0, 3))]
    in_opening = [np.zeros((0, 3))]
    grid = np.dstack([fine_grid_x, fine_grid_y, seen])
    for a, b, top_side in ((grid[:-1], grid[1:], on_top[:-1] & on_top[1:]),
                           (grid[:, :-1], grid[:, 1:], on_top[:, :-1] & on_top[:, 1:])):
        for p, q in zip(*(each[(np.abs(a[..., 2] - b[..., 2]) > FINE_STEP) & top_side] for each in (a, b))):
            points.append(p + np.arange(0, 1, FINE_STEP / abs(q[2] - p[2]))[:, None] * (q - p))
    rings = [ring for polygon in polygons_of(joined_opening) for ring in (polygon.exterior, *polygon.interiors)]
    edge = np.vstack([sample_line(ring, EDGE_STEP) for ring in rings])
    edge_floor, edge_top = np.ma.filled(floor_height(edge[:, 0], edge[:, 1]), np.nan), top_height(edge)
    for (px, py), pz0, pz1 in zip(edge, edge_floor, edge_top):
        z = np.arange(pz0, pz1, EDGE_STEP) if pz1 > pz0 else []
        in_opening.append(np.c_[np.full(len(z), px), np.full(len(z), py), z])
    floor = np.c_[floor_xy, floor_heights][floor_triangles]
    on_floor = np.r_[np.c_[floor_xy, floor_heights], *(lattice_hits(floor, axis, FLOOR_STEP) for axis in range(3))]
    in_opening.append(on_floor[shapely.contains_xy(joined_opening, on_floor[:, 0], on_floor[:, 1])])
    points, in_opening = np.vstack(points), np.vstack(in_opening)
    return points[points[:, 2] > 0.05], in_opening[in_opening[:, 2] > 0.05]


def skin_samples():
    """Points on the visible surface: the top on the fine grid, and off_grid_samples."""
    on_top = in_outline_fine & ~in_opening_fine
    points = np.r_[np.c_[fine_grid_x[on_top], fine_grid_y[on_top], top_z[on_top]], surface_off_grid]
    return points[points[:, 2] > 0.05]


top_off_grid, opening_off_grid = off_grid_samples()
surface_off_grid = np.r_[top_off_grid, opening_off_grid]


# ---------------------------------------------------------------- the thinnest skin
# How high the skin's underside may come: SKIN_MIN below the visible surface, where a ball of SKIN_MIN rolled under
# it reaches (ball_under). On the corners of the grid's squares it is measured from the visible top on the grid and from
# the points of the surface that the grid misses (off_grid_samples). Between the corners the underside is straight:
# the two triangles of each square (height_field_solid). So each corner comes down by the most that the measure, at
# the middles of its triangles' edges and at their middles (UNDER_POINTS), lies below those triangles (sag_guard).
UNDER_POINTS = {'corner': (0, 0), 'x': (0.5, 0), 'y': (0, 0.5), 'middle': (0.5, 0.5), 'abc': (2 / 3, 1 / 3),
                'acd': (1 / 3, 2 / 3)}  # (x, y) in squares from a square's first corner


def ball_under(shift, extra, heights, radius=SKIN_MIN):
    """The lowest that a ball of radius rolled under the visible surface reaches, at each grid corner moved by shift
    (x, y in squares): from the surface's heights on the grid (shift 0: grey_erosion's ball) and from the extra
    points."""
    reach = int(np.ceil(radius / FINE_STEP)) + 1
    rows, columns = heights.shape
    padded = np.pad(heights, reach, mode='edge')

    def depth(dist2):
        return np.sqrt(radius * radius - dist2)

    low = np.full(visible_top.shape, np.inf)
    i0 = np.floor((extra[:, 1] - fine_y[0]) / FINE_STEP - shift[1]).astype(int)
    j0 = np.floor((extra[:, 0] - fine_x[0]) / FINE_STEP - shift[0]).astype(int)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            dist2 = ((dx - shift[0]) ** 2 + (dy - shift[1]) ** 2) * FINE_STEP * FINE_STEP
            if dist2 <= radius * radius:
                window = padded[reach + dy : reach + dy + rows, reach + dx : reach + dx + columns]
                low = np.minimum(low, window - depth(dist2))
            i, j = i0 + dy, j0 + dx
            dist2 = (fine_x[0] + (j + shift[0]) * FINE_STEP - extra[:, 0]) ** 2 + (
                fine_y[0] + (i + shift[1]) * FINE_STEP - extra[:, 1]) ** 2
            near = (dist2 <= radius * radius) & (i >= 0) & (i < rows) & (j >= 0) & (j < columns)
            np.minimum.at(low, (i[near], j[near]), extra[near, 2] - depth(dist2[near]))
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
    for kid, solid in piece_solids.items():
        if kid in BOARD_KEYS:
            island = Polygon(BOARD_KEYS[kid]['island']).buffer(-0.3)
            solid = solid + board_slab(kid, island, socket_bottom, -BOARD_HALF)
        parts.append((kid, [kid], solid))
    parts += [(name, [kid], room) for name, kid, room in connector_rooms]
    parts += [(bend['name'], bend['kids'], bend['m']) for bend in board_bends]
    return parts


def board_parts():
    """Everything that the skin gets thinner for."""
    return m3.Manifold.batch_boolean([part for *_, part in named_board_parts()], m3.OpType.Add)


def height_field_of(solid):
    """The highest point of a solid in each grid square (-1000: none), and how many points were used. Exact: the
    highest point of a triangle in a square is a corner of its part in the square, which is one of the triangle's
    corners, where one of its sides crosses a side of the square (plane_hits), or where it passes over a corner of the
    square (lattice_hits). A point counts in each square that it is in or on the side of."""
    surface = mesh_from_solid(solid)
    sides = surface.vertices[surface.edges_unique]
    corner = np.array([fine_x[0], fine_y[0], 0.0]) - FINE_STEP / 2  # the squares' corners, around the grid's
    points = np.r_[surface.vertices, plane_hits(sides, 0, FINE_STEP, corner[0]),
                   plane_hits(sides, 1, FINE_STEP, corner[1]), lattice_hits(surface.triangles, 2, FINE_STEP, corner)]
    z = np.full(visible_top.shape, -1e3)
    u, v = (points[:, 0] - fine_x[0]) / FINE_STEP, (points[:, 1] - fine_y[0]) / FINE_STEP
    for column in (np.ceil(u - 0.5 - 1e-9), np.floor(u + 0.5 + 1e-9)):
        for row in (np.ceil(v - 0.5 - 1e-9), np.floor(v + 0.5 + 1e-9)):
            np.maximum.at(z, (np.clip(row.astype(int), 0, len(fine_y) - 1),
                              np.clip(column.astype(int), 0, len(fine_x) - 1)), points[:, 2])
    return z, len(points)


# Past the opening, the skin is measured from the top alone (outside the outline at 0, so that it is measured from the
# outer walls too). The round of the opening's lip is not the top's: it belongs to the opening's wall, which is the
# well's shell's (below). Where the shell starts, the skin ends. The measure is good a little farther, for the grid
# squares across that edge, and from there on it stays as it is (no_measure).
well_reach = joined_opening.buffer(WELL_WALL, quad_segs=32)  # from above, the well's shell
in_reach = shapely.contains_xy(well_reach, fine_grid_x, fine_grid_y)
past_lip = joined_opening.buffer(OPENING_ROUND)
top_past_lip = np.where(
    in_outline_fine & shapely.contains_xy(past_lip, fine_grid_x, fine_grid_y), np.inf, visible_top)
off_grid_past_lip = top_off_grid[~in_region(past_lip, top_off_grid)]
no_measure = shapely.contains_xy(joined_opening.buffer(WELL_WALL / 2), fine_grid_x, fine_grid_y)
nearest_measured = tuple(distance_transform_edt(no_measure, return_distances=False, return_indices=True))
clear_of_walls = minimum_filter(in_outline_fine, footprint=disc(OUTER_WALL_T)[0], mode='nearest')
under_top = {
    name: ball_under(shift, off_grid_past_lip, top_past_lip)[nearest_measured]
    for name, shift in UNDER_POINTS.items()
}
thin_skin = under_top['corner']
# Beside the well the full skin is measured square to the top, as the shell is: the top falls to the lip there, and
# offset_down's flat disc would make terraces of that. SQUARE_BESIDE mm out of the well the one goes over to the other.
SQUARE_BESIDE = (6.0, 16.0)
flat_share = smoothstep(np.clip(
    (shapely.distance(well_reach, fine_points).reshape(in_reach.shape) - SQUARE_BESIDE[0])
    / (SQUARE_BESIDE[1] - SQUARE_BESIDE[0]), 0, 1))
top_alone = np.where(in_outline_fine, top_past_lip, np.inf)  # the outer walls are inside_walls' own
square = ball_under((0, 0), off_grid_past_lip, top_alone, TOP_T)[nearest_measured]
flat = offset_down(top_alone, TOP_T)[nearest_measured]
with np.errstate(invalid='ignore'):  # far outside the outline there is nothing to measure from
    full_skin = np.fmin(square + flat_share * (flat - square), thin_skin)


def below_skin(z, what):
    """A surface on the grid (height_field_solid's), brought down where its straight triangles would come nearer to
    the visible top than SKIN_MIN (sag_guard)."""
    guard = sag_guard(z, under_top)
    print('thin skin: %s brought down for its straight triangles: most %.3f mm, %.0f mm2 by more than 0.01'
          % (what, guard.max(), (guard > 0.01).sum() * FINE_STEP * FINE_STEP))
    return z - guard


print('thin skin: %d points off the grid' % len(surface_off_grid))
parts_z, sample_count = height_field_of(board_parts())
# the gap, plus a bit because positions were rounded to grid squares
near_parts = disc(SKIN_BOARD_GAP + FINE_STEP * 0.75)[0]
parts_room = maximum_filter(parts_z, footprint=near_parts, mode='constant', cval=-1e3) + SKIN_BOARD_GAP
blend_ball = ball(SKIN_BLEND)
# the full skin, thinned to the thin one near the parts; between two thin spots, a narrow ridge of thick skin is
# smoothed away
unblended = np.maximum(full_skin, np.minimum(thin_skin, parts_room))
thinned = unblended > full_skin + 1e-6
is_near_thinned = distance_transform_edt(~thinned) * FINE_STEP <= 2 * SKIN_BLEND
closed = grey_erosion(grey_dilation(unblended, **blend_ball), **blend_ball)
skin_underside = np.where(is_near_thinned, np.maximum(unblended, np.minimum(closed, thin_skin)), unblended)
skin_underside = below_skin(skin_underside, 'the interior top past the well')
is_skin_thinned = (skin_underside > full_skin + 0.01) & in_outline_fine & ~in_reach
is_near_thinned |= shapely.contains_xy(well_reach.buffer(TOP_T), fine_grid_x, fine_grid_y)
print(
    'variable skin: SKIN %.1f, SKIN_MIN %.1f, CLR %.1f, blend ball %.1f; parts %d points; plan area'
    ' thinned below SKIN %.0f mm2 (%.0f mm2 by the parts, rest the blend)'
    % (
        TOP_T,
        SKIN_MIN,
        SKIN_BOARD_GAP,
        SKIN_BLEND,
        sample_count,
        is_skin_thinned.sum() * FINE_STEP * FINE_STEP,
        (thinned & in_outline_fine & ~in_reach).sum() * FINE_STEP * FINE_STEP,
    )
)

# ---------------------------------------------------------------- the well's shell
# Everything that is seen in the opening is WELL_WALL thick, square to what is seen: the opening's own wall, which is
# upright (well_reach), the round of its lip, the floor, and the walls between columns at different heights (STEPS).
# Each smooth piece of the floor is a sheet with an inside of its own (sheets.py), and the solids behind them are cut
# with each other, so that the edges between floor and walls are straight and sharp. A sheet has to go on past its edge
# for that, as straight as it gets there: the high floor to the wall's corner, the low floor on under the wall, the wall
# up and down, and all of them out through the opening's wall.
SHELL_STEP = setting('SHELL_STEP', 0.3)  # mm between the lattice points that the insides are found on
FLAT_WITHIN = 0.001  # mm; what is flat to this gets as few triangles as it needs, not the lattice's
PAST_EDGE = 3.0  # mm that the sheets go on past the opening's edge
SEAM = 0.6  # mm of floor on each side of a step that is made from the step's own planes;
SEAM_PAST_EDGE = 2.5  # past the opening's edge, where no other floor is known beside it
HIGH_FLOOR_SEEN = 0.8  # mm of a high floor beside a step that counts as floor; less is only the step's round
UP = np.array([0.0, 0.0, 1.0])


def carried_on(values, slope, before, after):
    """Values per station, and those of more stations before and after them: straight on (slope 1), or the same (0)."""
    k = min(6, len(values) - 1)
    first, last = (values[0] - values[k]) / k * slope, (values[-1] - values[-1 - k]) / k * slope
    steps = np.arange(1, max(before, after) + 1).reshape(-1, *[1] * (values.ndim - 1))
    return np.concatenate([(values[0] + steps[:before] * first)[::-1], values, values[-1] + steps[:after] * last])


def long_step(S, index):
    """A step's stations in index (consecutive), and more where it runs out of the opening: their P and N, the planes
    of floor and face, and what follows from them (step_profile)."""
    apart = np.linalg.norm(np.diff(S['P'][index], axis=0), axis=1).mean()
    ends = shapely.contains_xy(joined_opening.buffer(-1.0), S['P'][index][[0, -1]])
    more = [0 if inside else int(np.ceil(PAST_EDGE / apart)) for inside in ends]
    T = {name: carried_on(S[name][index], name in ('P', 'zH0', 'zLw'), *more)
         for name in ('P', 'N', 'zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam', 'rT', 'rB')}
    T['top_z'], T['foot_z'], T['foot_s'], *turns, _, _ = section_geometry(
        *(T[name] for name in ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam')))
    T['ts'], T['te'], T['fs'], T['fe'] = section_rounds(
        *(T[name] for name in ('gH', 'gL', 'st', 'lam', 'rT', 'rB', 'foot_s')), *turns)
    T['ends'] = MultiPoint(S['P'][index][[0, -1]][ends])  # where it ends in the opening
    edge = T['P'] + (T['ts'] - HIGH_FLOOR_SEEN)[:, None] * T['N']
    T['high_seen'] = shapely.contains_xy(joined_opening, edge)
    T['seam'] = np.where(shapely.contains_xy(joined_opening, T['P']), SEAM, SEAM_PAST_EDGE)
    # what is no floor: the step, and a high floor beside it that isn't seen
    T['band'] = step_strip(T, np.where(T['high_seen'], T['ts'], T['ts'] - SEAM - PAST_EDGE), T['fe'])
    return T


def step_strip(T, s_from, s_to):
    """The step's stations from s_from to s_to, seen from above."""
    sides = [T['P'] + s[:, None] * T['N'] for s in (s_from, s_to)]
    quads = np.stack([sides[0][:-1], sides[0][1:], sides[1][1:], sides[1][:-1]], axis=1)
    return unary_union([quad for quad in shapely.polygons(quads) if quad.is_valid])


def step_ribbon(T, s, z, values, way):
    """A sheet through the points s (station, column) of the step's sections, at the heights z. Where the step bends,
    the sections run into each other on its inner side: there each keeps only what is nearest to its own station."""
    points = np.concatenate([T['P'][:, None] + s[..., None] * T['N'][:, None], z[..., None]], axis=2)
    vertices, triangles, values = sheets.ribbon(points, values)
    middle, own = vertices[triangles].mean(axis=1)[:, :2], triangles.min(axis=1) // s.shape[1]
    nearest = cKDTree(T['P']).query(middle)[1]
    apart = np.linalg.norm(T['P'][nearest] - T['P'][own], axis=1)
    triangles = triangles[apart < 0.15 * np.linalg.norm(middle - T['P'][own], axis=1) + 0.25]
    return vertices, sheets.turned(vertices, triangles, way[triangles.min(axis=1) // s.shape[1]]), values


def high_plane(T, s):
    return T['zH0'][:, None] + T['gH'][:, None] * s


def low_plane(T, s):
    return T['zLw'][:, None] + T['gL'][:, None] * (s - T['w'][:, None])


def floor_mesh(steps):
    """The floor in the opening and as far past it as it is known, without the steps: (vertices, triangles, middles)."""
    vertices = np.c_[floor_xy, floor_heights]
    triangles = sheets.turned(vertices, floor_triangles, UP)
    middles = vertices[triangles].mean(axis=1)[:, :2]
    triangles = triangles[in_region(joined_opening.buffer(FLOOR_REACH - 0.2), middles)]
    # small triangles beside the steps, so that what is left of the floor ends where they start
    bands = unary_union([T['band'] for T in steps])
    beside = in_region(bands.buffer(SEAM), vertices[triangles].reshape(-1, 3)).reshape(-1, 3).any(axis=1)
    beside |= shapely.intersects(bands, shapely.polygons(vertices[triangles][..., :2]))
    small = sheets.split(vertices, triangles[beside], SEAM / 2)
    vertices, triangles = np.r_[vertices, small[0]], np.r_[triangles[~beside], small[1] + len(vertices)]
    middles = vertices[triangles].mean(axis=1)[:, :2]
    free = ~in_region(bands.buffer(0.02), middles)
    return vertices, triangles[free], middles[free]


def floor_past_edge(steps):
    """The floor carried on from where the mesh ends past the opening's edge, straight out from the edge. Round an
    inner corner of the opening, two sides run into each other: each keeps what is nearest to its own place."""
    start = FLOOR_REACH - 0.3
    ring = shapely.get_coordinates(orient(joined_opening.buffer(start), 1.0).exterior.segmentize(0.3))[:-1]
    ring = ring[np.linalg.norm(np.roll(ring, -1, axis=0) - ring, axis=1) > 1e-4]
    along = np.roll(ring, -1, axis=0) - np.roll(ring, 1, axis=0)
    outward = np.c_[along[:, 1], -along[:, 0]] / np.linalg.norm(along, axis=1)[:, None]
    behind = ring - 0.8 * outward
    z, z_behind = (np.ma.filled(floor_height(*at.T), np.nan) for at in (ring, behind))
    slope = (z - z_behind) / 0.8
    bands = unary_union([T['band'] for T in steps])
    straight = np.isfinite(slope) & (np.abs(slope) < 2.0)
    straight &= ~shapely.intersects(bands, shapely.linestrings(np.stack([behind, ring], axis=1)))
    out = np.r_[-0.3, np.arange(0.0, PAST_EDGE + 0.1, 0.75)]
    points = np.concatenate([ring[:, None] + out[:, None] * outward[:, None],
                             (np.nan_to_num(z)[:, None] + out * np.nan_to_num(slope)[:, None])[..., None]], axis=2)
    closed = np.r_[np.arange(len(ring)), 0]
    vertices, triangles, values = sheets.ribbon(points[closed], np.zeros(len(closed)))
    station, column = triangles // len(out), triangles % len(out)
    middles = vertices[triangles].mean(axis=1)[:, :2]
    kept = straight[closed][station].all(axis=1) & ~in_region(bands, middles)
    kept &= shapely.distance(joined_opening, shapely.points(middles)) > start + out[column].mean(axis=1) - 0.15
    return vertices, sheets.turned(vertices, triangles[kept], UP), values


def above_floor(points):
    """Are these points above the floor? By its height on the grid; past it, by the nearest."""
    row, column = (np.clip(np.rint((points[:, k] - first[0]) / FINE_STEP).astype(int), 0, len(first) - 1)
                   for k, first in ((1, fine_y), (0, fine_x)))
    return points[:, 2] > floor_z_everywhere[row, column]


SHELL_TOP = visible_top[in_outline_fine & shapely.contains_xy(past_lip, fine_grid_x, fine_grid_y)].max() + 1.0


def solid_behind(distance, plan, rate=1.0, hollow=True):
    """The solid under the plan where distance(points) is more than 0. All of them have their points on one lattice, on
    whole multiples of its step from the world's origin: where two of them follow the same piece of the floor, their
    faces are the same, so that cutting one with the other leaves no scratches there."""
    x0, y0, x1, y1 = np.array(plan.bounds) // SHELL_STEP * SHELL_STEP + np.array([-2, -2, 3, 3]) * SHELL_STEP
    low, high = (x0, y0, -7 * SHELL_STEP), (x1, y1, SHELL_TOP)
    return solid_from_mesh(*sheets.solid_where(distance, low, high, SHELL_STEP, plan, rate, hollow))


def worked_out(solid):
    """The solid, cut now and not when it is first used: until then manifold3d keeps all that it is made of."""
    solid.num_tri()
    return solid


def corner_cut(T, face_way, low_way):
    """How much less than twice WELL_WALL a point may be behind a step's face and the low floor, both added up, so that
    it is still WELL_WALL from the round between the two. The step's sections are upright, and the round is a circle in
    them, but its foot can rise steeply from one section to the next: the planes' own normals tell."""
    foot = np.c_[T['P'] + T['foot_s'][:, None] * T['N'], T['foot_z']]
    along = np.gradient(foot, axis=0)
    both = np.zeros_like(foot)  # the two planes' normals, added up
    for down, way in ((np.c_[T['N'] * T['lam'][:, None], -np.ones(len(foot))], face_way),
                      (np.c_[T['N'], T['gL']], low_way)):
        normal = np.cross(down, along)
        normal *= np.sign((normal * way).sum(axis=1))[:, None]
        both += normal / np.linalg.norm(normal, axis=1)[:, None]
    # from the foot to the round's centre, in the section
    centre = (face_way + low_way) * (T['rB'] / (1 + (face_way * low_way).sum(axis=1)))[:, None]
    in_section = np.hypot((both[:, :2] * T['N']).sum(axis=1), both[:, 2])
    cut = WELL_WALL * (2 - np.linalg.norm(both, axis=1)) + (both * centre).sum(axis=1) - T['rB'] * in_section
    # where the foot's slope changes, what lies behind one section is close to the next ones too: the least of them
    apart = np.linalg.norm(np.diff(foot, axis=0), axis=1).mean()
    return minimum_filter(cut, size=2 * int(np.ceil(WELL_WALL / apart)) + 1)


def step_wall(T, floor_vertices, floor_triangles_, middles):
    """The wall of a step as a solid: what is nearer than WELL_WALL to its face or to the low floor carried on under it,
    less the corner between the two. That is cut off by a flat face, as far from the step's rounded foot as the shell
    is thick."""
    n = len(T['P'])
    face_len, low_len = np.sqrt(1 + T['lam'] ** 2), np.sqrt(1 + T['gL'] ** 2)
    face_way = np.c_[T['N'] / face_len[:, None], T['lam'] / face_len]
    low_way = np.c_[-T['N'] * (T['gL'] / low_len)[:, None], 1 / low_len]
    reach = 2.5 * WELL_WALL + PAST_EDGE
    height = (T['top_z'] - T['foot_z']) * face_len
    down = np.stack([np.full(n, -8.0), np.full(n, -4.0), np.zeros(n), height, height + reach / 2, height + reach], 1)
    face = sheets.Sheet(step_ribbon(T, T['st'][:, None] + down * (T['lam'] / face_len)[:, None],
                                    T['top_z'][:, None] - down / face_len[:, None],
                                    corner_cut(T, face_way, low_way), face_way))
    beside = in_region(step_strip(T, T['fe'], T['fe'] + 8.0), middles)
    under = np.c_[T['fe'][:, None] - reach * np.linspace(1, 0, 8), T['fe'] + T['seam']]
    low = sheets.Sheet(sheets.joined(
        (floor_vertices, floor_triangles_[beside], np.zeros(len(floor_vertices))),
        step_ribbon(T, under, low_plane(T, under), np.zeros(n), np.tile(UP, (n, 1)))))

    def past_corner(points):
        (from_face, corner), from_low = face.behind(points), low.behind(points)[0]
        return from_face + from_low - 2 * WELL_WALL + corner

    plan = step_strip(T, np.minimum(T['te'], T['fs']) - 1.5 * WELL_WALL - 1.5, T['fe'] + 1.0)
    return worked_out(prism(plan, -3.0, 300) - m3.Manifold.batch_boolean([
        solid_behind(lambda points: face.behind(points)[0] - WELL_WALL, plan),
        solid_behind(lambda points: low.behind(points)[0] - WELL_WALL, plan),
        solid_behind(past_corner, plan, rate=2.0)], m3.OpType.Add))


def seen_edges(steps):
    """What is seen and is neither the floor's nor a step's: the opening's own wall, the round of its lip, and the
    steps' faces where they end in the opening, as a step's own wall stops there too. From the shell's mesh."""
    seen = mesh_from_solid(shell)
    vertices, triangles = np.asarray(seen.vertices, float), np.asarray(seen.faces)
    middles, normals = vertices[triangles].mean(axis=1), sheets.normals(vertices[triangles])
    region = unary_union([T['band'] & T['ends'].buffer(T['fe'].max() + 2 * WELL_WALL) for T in steps])
    region |= past_lip.buffer(FINE_STEP) - joined_opening.buffer(-0.05)
    kept = in_region(region, middles) & (normals[:, 2] > -0.1 * np.linalg.norm(normals, axis=1))  # not from below
    return sheets.joined((vertices, triangles[kept], np.zeros(len(vertices))))


def well_shell():
    """The well's shell, up to over the top: what the hollow leaves of the case in well_reach."""
    steps = []
    for S in STEPS:
        valid = np.nonzero(S['valid'])[0]
        runs = np.split(valid, np.nonzero(np.diff(valid) > 1)[0] + 1)
        steps += [long_step(S, run) for run in runs if len(run) > 1]
    vertices, triangles, middles = floor_mesh(steps)
    edges = seen_edges(steps)
    pieces = [(vertices, triangles, np.zeros(len(vertices))), floor_past_edge(steps), edges]
    for T in steps:
        n, seen = len(T['P']), T['high_seen']
        s = np.stack([T['ts'] - T['seam'], T['ts'], T['st']], axis=1)
        high = step_ribbon(T, s, high_plane(T, s), np.zeros(n), np.tile(UP, (n, 1)))
        on_seen = seen[high[1] // s.shape[1]].all(axis=1)
        s = np.stack([T['fe'], T['fe'] + T['seam']], axis=1)
        pieces += [(high[0], high[1][on_seen], high[2]),
                   step_ribbon(T, s, low_plane(T, s), np.zeros(n), np.tile(UP, (n, 1)))]
    floor = sheets.Sheet(sheets.joined(*pieces), above_floor)
    hollow = solid_behind(lambda points: floor.behind(points)[0] - WELL_WALL, well_reach.buffer(1.0))
    floor = None  # large, as its hollow is
    walls = [step_wall(T, vertices, triangles, middles) for T in steps]
    hollow = worked_out(hollow - m3.Manifold.batch_boolean(walls, m3.OpType.Add))
    shell_in_reach = worked_out(prism(well_reach, -2.0, 300) - hollow)
    # past well_reach, what the skin leaves of the lip's round
    lip = sheets.Sheet(edges)
    around = past_lip.buffer(2 * WELL_WALL) - joined_opening
    past_reach = solid_behind(lambda points: WELL_WALL - np.abs(lip.behind(points)[0]), around, hollow=False)
    shell_of_well = shell_in_reach + (past_reach - prism(well_reach.buffer(-WALL_EPSILON), -3.0, 300))
    return worked_out(shell_of_well.simplify(FLAT_WITHIN))


floor_z_everywhere = floor_z[tuple(distance_transform_edt(np.isnan(floor_z), return_distances=False,
                                                          return_indices=True))]
shell_start = time.time()
under_well = well_shell()
print('well shell: %.1f mm thick, %d triangles (%.0f s)'
      % (WELL_WALL, under_well.num_tri(), time.time() - shell_start))

# ---------------------------------------------------------------- the interior
cover_opening = case_outline.buffer(-BOTTOM_INSET, join_style=1)
# it slopes up to the wall at 45 degrees, to print without support
ledge_z = COVER_T + LEDGE_HEIGHT + np.maximum(BOTTOM_INSET - outline_dist, 0.0)
inside_walls = prism(cover_opening, COVER_T - 0.1, 300) + (
    prism(case_outline.buffer(-OUTER_WALL_T, join_style=1), COVER_T + LEDGE_HEIGHT, 300)
    - height_field_solid(np.minimum(ledge_z, 290.0), -2.0)
)
# Up to the skin past the well, and in the well up to its shell. The room for the shell stays WALL_EPSILON inside its
# edge, so that no two walls meet face to face.
open_interior = (
    height_field_solid(np.maximum(skin_underside, -0.5), -1.0)
    + prism(well_reach.buffer(-WALL_EPSILON), -0.9, 299)
    - under_well
) ^ inside_walls
inside_walls = under_well = None
# Its top on the grid: in the well, the highest that a line straight up at a grid corner gets
interior_top = np.where(in_reach, -1.0, skin_underside)
in_well = lattice_hits(mesh_from_solid(open_interior).triangles, 2, FINE_STEP, (fine_x[0], fine_y[0], 0.0))
row, column = (np.rint((in_well[:, k] - first[0]) / FINE_STEP).astype(int) for k, first in ((1, fine_y), (0, fine_x)))
in_well, row, column = (each[in_reach[row, column]] for each in (in_well, row, column))
np.maximum.at(interior_top, (row, column), in_well[:, 2])
interior_top_clamped = np.maximum(interior_top, 0.5)  # above the bottom of height_field_solid


# A holder's clip notches are in two of its sides. The other two only join those and keep the board down, and so do the
# ends of a longer key's holder: they are HOLDER_SIDE thick. A longer key's holder is turned a quarter (holders.py).
def thin_holder(key):
    """The room of a key's holder that is kept."""
    half = np.array([envelopes.HOLDER_HOLE + HOLDER_SIDE, envelopes.HALF_1U + WALL_EPSILON])
    half_x, half_y = half if key['u'] == 1 else half[::-1]
    block = m3.Manifold.cube([2 * half_x, 2 * half_y, 6.0]).translate([-half_x, -half_y, -5.0])
    return block.transform(key['M'][:3, :4])


# A key's own board lies flat, 0.3 mm below its holder, but what bends rises from it, under the holder's edge: there the
# holder keeps the boards' clearance as the rest of the case does.
all_holders = (
    m3.Manifold.batch_boolean(holders, m3.OpType.Add)
    ^ m3.Manifold.batch_boolean([thin_holder(key) for key in KEYS], m3.OpType.Add)
) - m3.Manifold.batch_boolean(
    [strip_halves(kid, SKIN_BOARD_GAP) for kid in BOARD_KEYS]
    + [loose_solid(part, SKIN_BOARD_GAP) for part in BOARDS.loose], m3.OpType.Add)


ears_and_rises = [ear(position) for _, position in corner_ears]
ear_rise = max(rise for _, rise in ears_and_rises)
ears = m3.Manifold.batch_boolean([solid for solid, _ in ears_and_rises], m3.OpType.Add)


def is_open_below(solid):
    """Is this part of the hollow big enough to keep, and open at the bottom?"""
    return solid.volume() > 20.0 and np.asarray(solid.bounding_box())[2] < COVER_T


def switch_hole(key):
    """The holder's hole for the key's switch (envelopes.cavity_boxes), in place. Its sides reach WALL_EPSILON into the
    holder, so that the two don't meet face to face.
    """
    low, high = np.asarray(envelopes.cavity_boxes(envelopes.HALF_1U * key['u'])[0], float)
    low[:2] -= WALL_EPSILON
    high[:2] += WALL_EPSILON
    return m3.Manifold.cube(list(high - low)).translate(list(low)).transform(key['M'][:3, :4])


# A holder's hole is the switch's (stage 09 leaves it empty): the hollow stays out of it, as out of the holder.
hollows = (
    open_interior
    - m3.Manifold.batch_boolean([all_holders, ears] + [switch_hole(key) for key in KEYS], m3.OpType.Add)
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


# Around the boards as they lie (stage 02) and the sockets: grown by SKIN_BOARD_GAP all round; and the bends' rooms, as
# they are. The holders make room for what bends too (all_holders above). The grid's interior top keeps that gap over
# them, but beside an edge its wall falls between the grid's corners, up to a grid square nearer. This room is exact:
# every edge keeps the gap. It stays SKIN_MIN below the visible surface, as that keeps BOARD_COVER (SKIN_MIN +
# SKIN_BOARD_GAP) to the boards and their sockets, and BEND_COVER (SKIN_MIN) to the bends' rooms (case_steps.rule, stage
# 20's check).
def socket_room(kid):
    island = Polygon(BOARD_KEYS[kid]['island']).buffer(SKIN_BOARD_GAP - case_steps.SOCKET_INSET, quad_segs=8)
    return board_slab(kid, island, -BOARD_HALF - case_steps.SOCKET_HEIGHT - SKIN_BOARD_GAP, -BOARD_HALF)


channel_cut, lip_pocket_cut = ribbon_channels(), lip_pockets()
board_rooms = m3.Manifold.batch_boolean(
    [boards_solid(grow=SKIN_BOARD_GAP, corners='round'), *map(socket_room, BOARD_KEYS),
     *(bend['m'] for bend in board_bends)], m3.OpType.Add)
below_walls = None
interior_cuts = (
    m3.Manifold.batch_boolean([hollow, lip_pocket_cut, channel_cut, board_rooms], m3.OpType.Add) - all_holders
)
print('interior: room around the boards (%.2f beside, below and over them) and their bends: %.1f mm3 more than the'
      ' hollow clears'
      % (SKIN_BOARD_GAP, (((board_rooms - all_holders) - hollow) ^ body).volume()))
board_rooms = None
recess = prism(case_outline.buffer(-COVER_INSET, join_style=1), -1.0, COVER_T)
body_volume_before = body.volume()
holder_bottoms = [round(np.asarray(holder.bounding_box())[2], 2) for holder in holders]
body = body - m3.Manifold.batch_boolean([recess, interior_cuts], m3.OpType.Add)
# The solids above are each as large as the fine grid: free them, so that the finest grids fit in memory.
open_interior = hollows = channel_cut = lip_pocket_cut = under_top = None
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
