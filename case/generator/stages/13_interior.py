"""Stage 13: hollow out the case.

What is left is the top, the "skin", and the outer wall. Also kept are the switch holders, a collar
around each keycap, the ears, and a ledge around the bottom for the cover.

The skin is TOP_T thick. Where a board is close below it, it is thinner, to leave a gap of SKIN_BOARD_GAP,
but never thinner than SKIN_MIN. A board closer than SKIN_MIN to the visible top stops the build here (the fit
check); stage 20 reports the rest of the boards that still don't fit. Between two thin
spots, a narrow ridge of thick skin is smoothed away (SKIN_BLEND).

Takes:    the top on the fine grid (07); the well floor, the holders and WALL_EPSILON (09); the board clearance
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

import case_steps
from edgeband import sample_line
from scipy.ndimage import distance_transform_edt, grey_dilation, grey_erosion, minimum_filter1d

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
    the wall between them. The shell's wall at the opening is where the opening's edge is, from the floor up to the
    top: points on it, not on the grid, where a coarse grid would put it up to half a square off.
    As (the points on the top, the points in the opening and on its wall).
    """
    seen = np.where(in_opening_fine, floor_z, top_z)
    on_top = in_outline_fine & ~in_opening_fine
    points = [np.zeros((0, 3))]
    in_opening = [np.zeros((0, 3))]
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


def ball_under(shift, extra, radius=SKIN_MIN, heights=None, flat=False):
    """The lowest that a ball of radius rolled under the visible surface reaches, at each grid corner moved by shift
    (x, y in squares): from the visible top on the grid (shift 0: grey_erosion's ball), or from heights in its place,
    and from the extra points. flat: a disc of radius held radius under the surface, as offset_down's."""
    reach = int(np.ceil(radius / FINE_STEP)) + 1
    rows, columns = visible_top.shape
    padded = np.pad(visible_top if heights is None else heights, reach, mode='edge')

    def depth(dist2):
        return np.full(np.shape(dist2), radius) if flat else np.sqrt(radius * radius - dist2)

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


# The skin is measured from two surfaces apart: the top (outside the outline at 0, so that the skin is measured from
# the outer walls too) and the opening's floor with its wall. The skin under a surface ends where its measure stops
# reaching: TOP_T from the opening for the full skin, SKIN_MIN for the thin skin. There the interior's top drops by
# the height of the opening's wall. That drop is a wall of the interior. The grid can't hold it, as it falls between
# grid corners: so each of the interior's zones gets its top from the surfaces that reach it, and the zones' plan
# outlines, offsets of the opening, are its walls (open_interior). The outer walls are inside_walls' own.
in_top_fine = in_outline_fine & ~in_opening_fine
floor_reach = joined_opening.buffer(TOP_T)  # the full skin's measure reaches the floor here
floor_thin_reach = joined_opening.buffer(SKIN_MIN)  # and the thin skin's
full_skin_top = offset_down(np.where(in_top_fine, visible_top, np.inf), TOP_T)
full_skin_floor = np.minimum(
    offset_down(np.where(in_opening_fine, visible_top, np.inf), TOP_T),
    ball_under((0, 0), opening_off_grid, TOP_T, np.full(visible_top.shape, np.inf), flat=True),
)


# The floor's steps (03, 09): the flat measure takes each step's face TOP_T toward the high column and TOP_T down. That
# face is steep, so on the grid it would be a wall falling between grid corners. Each step's section is exact (its
# step_profile), so the measure there is too: along each station's section, the lowest of the step within TOP_T, less
# TOP_T (step_keep). The rest of the skin rule is the grid's own, read on the grid's surface at the keep's points
# (on_grid): the top's measure and the thin skin, and the thinning for the parts. So the keep thins the skin wherever
# the grid does, and holds no case the grid would not. Over the step's band the keep alone owns the interior's top
# (open_interior): the grid can't hold the step's face between its corners, so none of its squares shows there.
def step_band(S):
    """Per valid station, the s along N from which the step's face reaches the flat measure to where it stops."""
    names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam')
    foot_s = section_geometry(*(S[name] for name in names))[2]
    return S['st'] - TOP_T, foot_s + TOP_T


def step_keep(S, index):
    """Over the step's band between the stations in index (consecutive): the solid above the interior's top there,
    and the interior under it. The two share only the top, so the band's sides have one owner each."""
    s_from, s_to = (end[index] for end in step_band(S))
    span = int(np.ceil((s_to - s_from).max() / EDGE_STEP))
    count, window = span + 1, int(round(TOP_T / EDGE_STEP))
    s = s_from[:, None] + np.linspace(0.0, 1.0, count)[None, :] * (s_to - s_from)[:, None]
    fine = s_from[:, None] + np.arange(-window, span + window + 1)[None, :] * EDGE_STEP
    fine_z = step_profile(S, fine.ravel(), np.repeat(index, fine.shape[1])).reshape(fine.shape)
    lowest = minimum_filter1d(fine_z, 2 * window + 1, axis=1, mode='nearest')
    under = np.array([np.interp(row_s, row_fine, row_low) for row_s, row_fine, row_low in zip(s, fine, lowest)])
    xy = S['P'][index][:, None, :] + s[:, :, None] * S['N'][index][:, None, :]
    full, thin, room = (on_grid(z, xy.reshape(-1, 2)).reshape(s.shape)
                        for z in (np.minimum(full_skin_top, thin_skin), thin_skin, parts_room))
    under = np.maximum(np.minimum(under - TOP_T, full), np.minimum(thin, room))
    return tube(xy, under, np.full(under.shape, 300.0)), tube(xy, np.full(under.shape, -1.0), under)


def tube(xy, low_z, high_z):
    """The solid over the stations' sections xy (station, point along the section), from low_z up to high_z."""
    stations, count = low_z.shape
    plan = xy.reshape(-1, 2)
    vertices = np.r_[np.c_[plan, low_z.ravel()], np.c_[plan, high_z.ravel()]]
    at = lambda i, k, upper: (upper * stations + i) * count + k
    triangles = []
    for i in range(stations - 1):
        for k in range(count - 1):
            for upper in (0, 1):
                a, b, c, d = at(i, k, upper), at(i, k + 1, upper), at(i + 1, k + 1, upper), at(i + 1, k, upper)
                triangles += [(a, b, c), (a, c, d)] if upper else [(a, c, b), (a, d, c)]
        for k in (0, count - 1):
            a, b, c, d = at(i, k, 0), at(i + 1, k, 0), at(i + 1, k, 1), at(i, k, 1)
            triangles += [(a, c, b), (a, d, c)] if k == 0 else [(a, b, c), (a, c, d)]
    for i in (0, stations - 1):
        for k in range(count - 1):
            a, b, c, d = at(i, k, 0), at(i, k + 1, 0), at(i, k + 1, 1), at(i, k, 1)
            triangles += [(a, b, c), (a, c, d)] if i == 0 else [(a, c, b), (a, d, c)]
    triangles = np.array(triangles)
    if trimesh.Trimesh(vertices, triangles, process=False).volume < 0:
        triangles = triangles[:, ::-1]
    return solid_from_mesh(vertices, triangles)


clear_of_walls = minimum_filter(in_outline_fine, footprint=disc(OUTER_WALL_T)[0], mode='nearest')
under_top = {
    name: ball_under(shift, top_off_grid, heights=np.where(in_opening_fine, np.inf, visible_top))
    for name, shift in UNDER_POINTS.items()
}
under_floor = {
    name: ball_under(shift, opening_off_grid, heights=np.where(in_opening_fine, visible_top, np.inf))
    for name, shift in UNDER_POINTS.items()
}
under_skin = {name: np.minimum(under_top[name], under_floor[name]) for name in UNDER_POINTS}
thin_skin = under_skin['corner']


def below_skin(z, what, under=None):
    """A surface on the grid (height_field_solid's), brought down where its straight triangles would come nearer to
    the visible surface than SKIN_MIN (sag_guard), measured by under (under_skin)."""
    guard = sag_guard(z, under_skin if under is None else under)
    print('thin skin: %s brought down for its straight triangles: most %.3f mm, %.0f mm2 by more than 0.01'
          % (what, guard.max(), (guard > 0.01).sum() * FINE_STEP * FINE_STEP))
    return z - guard


print('thin skin: %d points off the grid' % len(surface_off_grid))
parts_z, sample_count = height_field_of(board_parts())
# the gap, plus a bit because positions were rounded to grid squares
near_parts = disc(SKIN_BOARD_GAP + FINE_STEP * 0.75)[0]
parts_room = maximum_filter(parts_z, footprint=near_parts, mode='constant', cval=-1e3) + SKIN_BOARD_GAP
blend_ball = ball(SKIN_BLEND)


def on_grid(z, xy):
    """The height of the grid's surface z (height_field_solid's triangles) at the points xy."""
    u, v = (xy[:, 0] - fine_x[0]) / FINE_STEP, (xy[:, 1] - fine_y[0]) / FINE_STEP
    j, i = np.clip(np.floor(u).astype(int), 0, z.shape[1] - 2), np.clip(np.floor(v).astype(int), 0, z.shape[0] - 2)
    u, v = u - j, v - i
    a, b, c, d = z[i, j], z[i, j + 1], z[i + 1, j + 1], z[i + 1, j]
    return np.where(u >= v, a + u * (b - a) + v * (c - b), a + v * (d - a) + u * (c - d))


step_keeps = []
for S in STEPS:
    valid = np.nonzero(S['valid'])[0]
    step_keeps += [step_keep(S, run) for run in np.split(valid, np.nonzero(np.diff(valid) > 1)[0] + 1) if len(run) > 1]


def skin_underside(full_skin, thin_skin, under, what, in_zone):
    """The interior's top for a full skin and a thin skin: the full skin, thinned to the thin one near the parts.
    Between two thin spots, a narrow ridge of thick skin is smoothed away. On the grid corners just past the zone
    (in_zone) it is held to their lowest neighbours in it (held_to), before its straight triangles are brought below
    the skin: the squares across the zone's wall stay below the zone's top, and what is past the wall can't pull the
    zone's corners down. As (top, where the skin is thinner, near that, where the parts thin it)."""
    unblended = np.maximum(full_skin, np.minimum(thin_skin, parts_room))
    thinned = unblended > full_skin + 1e-6
    near_thinned = distance_transform_edt(~thinned) * FINE_STEP <= 2 * SKIN_BLEND
    closed = grey_erosion(grey_dilation(unblended, **blend_ball), **blend_ball)
    top = np.where(near_thinned, np.maximum(unblended, np.minimum(closed, thin_skin)), unblended)
    top = below_skin(held_to(top, in_zone), what, under)
    return top, top > full_skin + 0.01, near_thinned, thinned


def held_to(z, reached):
    """z where reached; on the grid corners around that, the lowest of their reached neighbours."""
    held = np.where(reached, z, np.inf)
    for _ in range(2):
        held = np.where(np.isinf(held), minimum_filter(held, size=3, mode='nearest'), held)
    return np.where(np.isinf(held), z, held)


def or_all(z, all_z):
    """A measure from the top alone; deep in the opening, where the top's measure doesn't reach, all surfaces'."""
    return np.where(np.isfinite(z), z, all_z)


full_skin = np.minimum(np.minimum(full_skin_top, full_skin_floor), thin_skin)
under_top = {name: or_all(under_top[name], under_skin[name]) for name in UNDER_POINTS}
thin_top = under_top['corner']
full_with_floor = np.minimum(full_skin_top, full_skin_floor)
# on the grid: each corner from its zone
zone_of_corner = shapely.contains_xy(floor_reach, fine_grid_x, fine_grid_y).astype(int) + shapely.contains_xy(
    floor_thin_reach, fine_grid_x, fine_grid_y)
zone_tops = [
    skin_underside(or_all(np.minimum(full_skin_top, thin_top), full_skin), thin_top, under_top,
                   'the interior top past the floor', np.full(zone_of_corner.shape, True)),
    skin_underside(np.minimum(full_with_floor, thin_top), thin_top, under_top, 'the interior top under the floor',
                   zone_of_corner >= 1),
    skin_underside(np.minimum(full_with_floor, thin_skin), thin_skin, under_skin, 'the interior top by the opening',
                   zone_of_corner == 2),
]
# Inside a reach, the zone past it is cut down to the zone's top (open_interior): there the outer zone's top is held
# up to the inner zone's, so that the inner zone's own top (thinned for the parts) is what is cut.
zone_tops[0] = (np.where(zone_of_corner >= 1, np.maximum(zone_tops[0][0], zone_tops[1][0]), zone_tops[0][0]),
                *zone_tops[0][1:])
zone_tops[1] = (np.where(zone_of_corner == 2, np.maximum(zone_tops[1][0], zone_tops[2][0]), zone_tops[1][0]),
                *zone_tops[1][1:])
# each zone's top is the lowest of its own and the zones' around it (open_interior)
interior_top = np.minimum.reduce([zone_tops[0][0], np.where(zone_of_corner >= 1, zone_tops[1][0], np.inf),
                                  np.where(zone_of_corner == 2, zone_tops[2][0], np.inf)])
is_skin_thinned, is_near_thinned, thinned = (
    np.choose(zone_of_corner, [zone[k] for zone in zone_tops]) for k in range(1, 4))
is_skin_thinned &= in_outline_fine
interior_top_clamped = np.maximum(interior_top, 0.5)  # above the bottom of height_field_solid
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
# The interior's zones (above): up to the top past the floor, less the skin over each reach of the floor, which has
# the plan outline of the reach for its wall. The reaches nest, so no two walls or tops meet face to face.
far_top, under_top_zone, by_opening_top = (np.maximum(zone[0], -0.5) for zone in zone_tops)
open_interior = m3.Manifold.batch_boolean([
    height_field_solid(far_top, -1.0),
    prism(floor_reach, -2.0, 300) - height_field_solid(under_top_zone, -3.0),
    prism(floor_thin_reach, -2.0, 300) - height_field_solid(by_opening_top, -3.0),
], m3.OpType.Subtract)
# Over each step's band, the keep alone owns the interior's top: what is above it is cut, what is under it is the
# band's own interior. Added and cut as one band from -1 to 300, the keep's sides would lie on the band's, and the cut
# would leave films there that close sealed crumbs; the keep and the interior under it share only the keep's bottom.
open_interior = (open_interior - m3.Manifold.batch_boolean([keep for keep, _ in step_keeps], m3.OpType.Add)
                 + m3.Manifold.batch_boolean([band for _, band in step_keeps], m3.OpType.Add)) ^ inside_walls
inside_walls = None
# A key's own board lies flat, 0.3 mm below its holder, but a strip rises from it as it bends, under the holder's edge:
# there the holder keeps the boards' clearance as the rest of the case does.
all_holders = m3.Manifold.batch_boolean(holders, m3.OpType.Add) - m3.Manifold.batch_boolean(
    [strip_halves(kid, SKIN_BOARD_GAP) for kid in flat_pieces], m3.OpType.Add)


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


def switch_hole(key):
    """The holder's hole for the key's switch (envelopes.cavity_boxes), in place. Its sides reach WALL_EPSILON into the
    holder, so that the two don't meet face to face.
    """
    low, high = np.asarray(envelopes.cavity_boxes(envelopes.HALF_1U * key['u'])[0], float)
    low[:2] -= WALL_EPSILON
    high[:2] += WALL_EPSILON
    return m3.Manifold.cube(list(high - low)).translate(list(low)).transform(key['M'][:3, :4])


# A holder's hole is the switch's (stage 09 leaves it empty): the hollow stays out of it, as out of the holder. Between
# the holder's bottom and the collar, it would otherwise lie on the hole's walls face to face, and the cut would leave
# films there.
hollows = (
    open_interior
    - m3.Manifold.batch_boolean([all_holders, collars, ears] + [switch_hole(key) for key in KEYS], m3.OpType.Add)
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


# Around the boards: each key's piece of board, with its halves of the strips as they bend, and its socket, grown by
# SKIN_BOARD_GAP all round. The holders make room for the strips too (all_holders above). The grid's interior top keeps
# that gap over the boards, but beside a board's edge its wall falls between the grid's corners, up to a grid square
# nearer. The room is exact: every edge keeps the gap. It stays SKIN_MIN below the visible surface, as that keeps
# BOARD_COVER (SKIN_MIN + SKIN_BOARD_GAP) to the boards and their sockets (case_steps.rule, stage 20's check).
def room_around(kid):
    region = piece_to_local(kid, flat_pieces[kid]).buffer(SKIN_BOARD_GAP, quad_segs=8)
    island = Polygon(BOARD_KEYS[kid]['island']).buffer(SKIN_BOARD_GAP - case_steps.SOCKET_INSET, quad_segs=8)
    return (board_slab(kid, region, -BOARD_HALF - SKIN_BOARD_GAP, BOARD_HALF + SKIN_BOARD_GAP)
            + strip_halves(kid, SKIN_BOARD_GAP)
            + board_slab(kid, island, -BOARD_HALF - case_steps.SOCKET_HEIGHT - SKIN_BOARD_GAP,
                         -BOARD_HALF))


channel_cut, lip_pocket_cut = ribbon_channels(), lip_pockets()
board_rooms = m3.Manifold.batch_boolean([room_around(kid) for kid in flat_pieces], m3.OpType.Add)
below_walls = None
interior_cuts = (
    m3.Manifold.batch_boolean([hollow, lip_pocket_cut, channel_cut, board_rooms], m3.OpType.Add) - all_holders
)
print('interior: room around the boards (%.2f beside, below and over them): %.1f mm3 more than the hollow clears'
      % (SKIN_BOARD_GAP, (((board_rooms - all_holders) - hollow) ^ body).volume()))
board_rooms = None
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
