"""Stage 07: the top surface of the case and palm rest, as a height at every point.

Think of a thin flexible sheet laid over the case: some parts of it are held at a given height (the
edges of the openings, the outline, the shelf, the palm rest), and the rest takes the smoothest
shape in between. Finding that shape is called the "solve" here. Where a part below would come
closer than its cover to it (BOARD_COVER, BEND_COVER), the sheet rests on that limit in the same
solve. A few small areas that need an exact shape are then set into the sheet, and the edges are
rounded.

Takes:    the outline, the heights along it and the radii of the rounds (04); the openings; the rim
          (06); the height rules shelf, palm_height and plate_z; the lip segments; the boards' parts
          (all_part_samples, 03).
Provides: top_spline                         the top before its edges are rounded: top_spline.ev(y, x)
          palm_owned(xy, z)                  the top with the palm rest's own height in front of the cut
          fine_x, fine_y, FINE_STEP          the fine grid: its axes and spacing
          EDGE_STEP                          spacing of the mesh points along the case's edges
          fine_grid_x, fine_grid_y, fine_xy  its x and y as meshes; its points
          top_z, in_outline_fine, outline_dist
                                             on that grid: finished top height; inside the outline?;
                                             distance to it
          rim_z                              the rim heights, with the c6 rim evened out
          outline_x0, _y0, _x1, _y1          the outline's bounds
          HAS_DISPLAY                        whether there is a display
          window_centre                      x and y of the middle of the display window
          window_wall_x                      x of the inner side wall beside it
          WINDOW_HALF_L, WINDOW_HALF_W       half the length and width of the glass's seat under the window
          WINDOW_CHAMFER, WINDOW_TO_EDGE     the flat top kept around the seat; its distance from where the wall's top
                                             edge starts to round
          WINDOW_FLAT                        how far off the shelf's plane that flat top may be
          rim_lip_share                      how much of the round fits on the lip at each rim point
          rim_lip_radius                     the radius of the lip's round at each rim point
          rest_on_limits                     the smoothest surface that rests on its limits (also stage 09's floor)
          The slope beside the B key, shared with stages 08 and 09:
          b_slope_deck, b_slope_top          the slope's surface; the top with the slope in it
          in_b_slope, beside_b_slope         is a point on the slope / beside it?
          rim_at_b_slope, rim_round_share    rim points beside it; how much of its round a lip keeps
          rim_wall_left                      the wall that the round leaves below the lip there
          slope_edge_offset                  distance from the slope's edge
          b_plate_z, u2_plate_z, plate_corners, u2_back_corner, LANDING_ROUND
                                             the plates it joins
          corner_x, corner_y, CORNER_R, corner_weight, corner_low_side, corner_guide, fair_corner
                                             the corner of B, c5r2 and c6r2
          c6_lip_ease                        what is added to the top beside c6's lip
          thumb_corner_blend                 what is added to the top outside the thumbs' front outer corner
          smootherstep, soft_max, grid_points
                                             helpers
"""

import thumb_slope  # the slope between the upper thumb keys and B, shared with odyssey.py
from edgeband import roll
from scipy.interpolate import CubicHermiteSpline, make_lsq_spline
from scipy.ndimage import maximum_filter, minimum_filter1d
from shapely.ops import substring

# ---------------------------------------------------------------- small helpers
def runs_of(mask):
    """The indices of each run of True values."""
    index = np.nonzero(mask)[0]
    # a run ends where the indices jump by more than 1
    return np.split(index, np.nonzero(np.diff(index) > 1)[0] + 1)


def smootherstep(t):
    """A very smooth curve from 0 to 1 for t from 0 to 1: at both ends, no slope and no bend."""
    t = np.clip(t, 0, 1)
    return t**3 * (t * (6 * t - 15) + 10)


def soft_max(a, b, width):
    """The larger of a and b, blended where they differ by less than width."""
    return -soft_min(-a, -b, width)


def row_dot(a, b):
    return np.einsum('ij,ij->i', a, b)


def unit_rows(v):
    return v / np.linalg.norm(v, axis=1, keepdims=True)


def right_of(tangents):
    """The direction to the right of each tangent, seen from above."""
    return np.c_[tangents[:, 1], -tangents[:, 0]]


def arc_lengths(points):
    """Length along a polyline up to each of its points."""
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


def key_point(key_id, local_x, local_y):
    """World position of a point on a key's plate, given in the key's own axes."""
    return key_to_world(KEY[key_id], np.array([[local_x, local_y, 0.0]]))[0]


# ---------------------------------------------------------------- the rim along c6's inner side
# The rim's height follows the keys one by one there, which would leave a dent beside c6r2. From
# c6r2's front corner to the middle of c6r1, one even curve replaces it. Without the inner column, the same along c5:
# from the front corner of c5r2 (G), the key behind B, to the middle of c5r1.
INNER_R2 = 'c%dr2' % INNER_COL
c6r2_front_inner = key_point(INNER_R2, 9.0, -9.0)


def even_out_c6_rim(ring_z):
    """The rim's heights with that curve."""
    corner_x = c6r2_front_inner[0]
    y_start = c6r2_front_inner[1] + setting('C6R0', -0.3)
    y_end = key_point('c%dr1' % INNER_COL, 9.0, 0.0)[1]
    beside_c6 = (rim_points[:, 0] > corner_x - 3) & (rim_points[:, 0] < corner_x + 8)
    rim = np.where(beside_c6 & (rim_points[:, 1] > y_start - 2) & (rim_points[:, 1] < y_end + 2))[0]
    rim = rim[np.argsort(rim_points[rim, 1])]

    def rim_z(y):
        return np.interp(y, rim_points[rim, 1], ring_z[rim])

    start_slope = 0.98 * (rim_z(y_end) - rim_z(y_start)) / (y_end - y_start)
    end_slope = (rim_z(y_end + 1) - rim_z(y_end - 1)) / 2
    curve = CubicHermiteSpline(
        [y_start, y_end], rim_z(np.array([y_start, y_end])), [start_slope, end_slope]
    )
    moved = rim[(rim_points[rim, 1] > y_start) & (rim_points[rim, 1] < y_end)]
    new_z = np.array(ring_z, float)
    new_z[moved] = curve(rim_points[moved, 1])
    return new_z


rim_z = even_out_c6_rim(rim_z)

# ---------------------------------------------------------------- the solve grid
# The top is solved on a coarse grid, with a spacing of COARSE_STEP. A grid point (a "node") is held at a
# height, or free, or free but pulled toward a height.
COARSE_STEP = setting('GRID', 0.75)
outline_x0, outline_y0, outline_x1, outline_y1 = case_outline.bounds
grid_x = world_axis(outline_x0 - 4, outline_x1 + 4, COARSE_STEP)
grid_y = world_axis(outline_y0 - 4, outline_y1 + 4, COARSE_STEP)
nodes = np.stack(np.meshgrid(grid_x, grid_y), -1).reshape(-1, 2)
node_points = shapely.points(nodes[:, 0], nodes[:, 1])
in_outline = shapely.contains_xy(case_outline, nodes[:, 0], nodes[:, 1])
in_opening = shapely.contains_xy(joined_opening, nodes[:, 0], nodes[:, 1])
on_top = in_outline & ~in_opening

# ---------------------------------------------------------------- the flat shelf behind the thumbs
# The shelf is held on its plane, except near the edges around it. Its outer corners are rounded, as
# a sharp corner of a held area makes a small bump in the surface beside it.
BEVEL_WIDTH = setting('SHBAND', 12)  # distance from c6's lip to the shelf
SHELF_CORNER_ROUND = setting('SHR', 3.0)
shelf_front_y = thumb_opening.bounds[3] + 3


def shelf_hold_region():
    behind_thumbs = shapely.box(c6_back_corner_x, shelf_front_y, 1e3, 1e3)
    region = case_outline.buffer(-2).intersection(behind_thumbs)
    region = region.difference(main_opening.buffer(BEVEL_WIDTH, quad_segs=32))
    shrunk = region.buffer(-SHELF_CORNER_ROUND, quad_segs=32)
    return shrunk.buffer(SHELF_CORNER_ROUND, quad_segs=32)


shelf_region = shelf_hold_region()
on_shelf = on_top & shapely.contains_xy(shelf_region, nodes[:, 0], nodes[:, 1])

# ---------------------------------------------------------------- the bevel between c6 and the shelf
# From c6's inner lip the top climbs in a straight slope, the bevel, and then rounds over onto the
# shelf: z = lip + (shelf - lip) * bevel_profile(distance / width)
BEVEL_ROUND_SHARE = setting('BEVROUND', 0.75)  # share of the width that the round takes up
BEVEL_LIP_SLOPE = 1.0 / (1.0 - 7.0 * BEVEL_ROUND_SHARE / 15.0)  # the straight slope's steepness, in climbs per width


def bevel_profile(s):
    """How much of the climb is done at s (0 at the lip, 1 at the shelf).

    A straight slope, then a round whose steepness falls as (1 - t^2)^2. Its bend grows from nothing where it leaves
    the slope and falls back to nothing on the shelf, and on the way changes as little as it can: one even arch over
    the crest. Its shape is the same all along the lip, only scaled to the bevel's width and climb.
    """
    s = np.clip(s, 0, 1)
    t = np.clip((s - (1 - BEVEL_ROUND_SHARE)) / BEVEL_ROUND_SHARE, 0, 1)
    straight = BEVEL_LIP_SLOPE * s
    rounded = BEVEL_LIP_SLOPE * ((1 - BEVEL_ROUND_SHARE) + BEVEL_ROUND_SHARE * (t - 2 * t**3 / 3 + t**5 / 5))
    return np.where(s <= 1 - BEVEL_ROUND_SHARE, straight, rounded)


def find_c6_lip():
    """c6's inner lip: its segments, and the part of the opening's edge that they cover."""
    segments = [s for s in main_segments if INNER_COL in s['own'] and s['normal'][0] > 0.3]
    if not INNER_COLUMN:  # c5's inner side goes on into the thumbs' opening, where it is no lip
        on_rim = joined_opening.exterior.buffer(1e-3)
        segments = [s for s in segments if on_rim.covers(LineString([s['start'], s['end']]).centroid)]
    well_edge = orient(main_opening, 1.0).exterior
    start = well_edge.project(Point(segments[0]['start']))
    end = well_edge.project(Point(segments[-1]['end']))
    if not start < end:
        sys.exit('c6 lip run wraps the ring start')
    return segments, substring(well_edge, start, end)


c6_segments, c6_lip = find_c6_lip()

# Where there is room the bevel is made wider, by at most BVEXT, so that its climb is gentler. It keeps clear of the
# display window, which needs a flat surface around it, and gets its normal width again at the ends of the lip.
# Without the inner column the display window stays out by the inner wall, where the thumb board holds it. That leaves
# about 17 mm of room beside T's lip, so the room rule would always give the full width and a slope much wider than
# beside the inner column. A short extension keeps it about as narrow (12.3 mm from T's lip to the crest).
MAX_EXTENSION = setting('BVEXT', 6.0 if INNER_COLUMN else 1.1)
WINDOW_CLEARANCE = setting('BVWIN', 3.8)
EXTENSION_TAPER = setting('BVTAPER', 10.0)


CORNER_BLEND = setting('BVEND', 1.0)  # mm of height over which the bevel's slope hands over to the thumbs' lip
# mm of wall that stays above U2's plate at the corner of its opening beside B. Just before it, where the floor climbs to
# the plate, the wall is lowest: about 0.7 less
CORNER_WALL = setting('BVWALL', 1.7)


def carry_bevel_to_thumbs(ring_z):
    """Without the inner column the lip goes on past G and B and turns the corner to the thumbs, whose lip is higher. It
    must not climb to them before the corner, or the top behind it rises there. So the rim turns the corner on the
    bevel, as it is beside B and carried straight on, until that meets the thumbs' own lip. Its height is the least
    that leaves CORNER_WALL at the corner of U2's opening, and from the middle of T the lip comes to it in one
    curve, with no dip beside B.
    """
    count = len(rim_points)
    first = rim_tree.query(key_point('c%dr1' % INNER_COL, 9.0, 0.0)[:2])[1]
    step = 1 if rim_points[(first + 1) % count, 1] < rim_points[first, 1] else -1
    to_thumbs = (first + step * np.arange(count)) % count
    run = to_thumbs[: int(np.argmax(thumb_share[to_thumbs] >= 1))]
    (x, y), rule = rim_points[run].T, ring_z[run]
    width = BEVEL_WIDTH + MAX_EXTENSION
    beside_b = int(np.argmin(rule))
    shelf_z = shelf(x[beside_b] + width, y[beside_b])
    out = (x - x[beside_b]) / width
    share = np.where(out > 0, bevel_profile(out), out * BEVEL_LIP_SLOPE)
    opening = np.array(CAP_OUTLINES['U2'].exterior.coords)
    local = np.linalg.inv(KEY['U2']['M']) @ np.c_[opening, plate_z(KEY['U2'], opening.T), np.ones(len(opening))].T
    u2_corner = opening[np.argmax(local[1] - local[0])]  # its corner beside B
    corner = int(np.argmin(np.hypot(*(rim_points[run] - u2_corner).T)))
    least = plate_z(KEY['U2'], u2_corner) + OPENING_ROUND + CORNER_WALL
    lip_z = max((least - shelf_z * share[corner]) / (1 - share[corner]), rule[beside_b])
    carried = lip_z + (shelf_z - lip_z) * share
    turn = beside_b + int(np.argmin(x[beside_b:]))  # where the lip leaves B's side for the corner
    over = turn + int(np.argmax(rule[turn:] - carried[turn:]))  # past it the thumbs' lip takes over
    along = np.arange(turn + 1) * rim_step
    slopes = np.gradient(rule, rim_step)[0], np.gradient(carried, rim_step)[turn]
    new_z = np.array(ring_z, float)
    new_z[run[: turn + 1]] = CubicHermiteSpline(along[[0, -1]], [rule[0], carried[turn]], slopes)(along)
    new_z[run[turn:over]] = carried[turn:over]
    new_z[run[over:]] = cubic_soft_min(carried[over:], rule[over:], CORNER_BLEND)
    return new_z


if not INNER_COLUMN:
    rim_z = carry_bevel_to_thumbs(rim_z)


# ---------------------------------------------------------------- where the display window goes
# Stage 16 makes the window. It lies along the inner side wall, where that is straight.
HAS_DISPLAY = setting('OLED', 1.0) > 0.5


def display_setting(name, default):
    """A setting of the display. Without a display it has no effect: the top is that of the default."""
    return setting(name, default) if HAS_DISPLAY else default


GLASS_CLEARANCE = display_setting('OLED_WC', 0.2)  # clearance around the glass
WINDOW_CHAMFER = display_setting('OLED_CH', 0.4)  # the top stays flat this far around the glass's seat too
# from the window to where the wall's top edge starts to round. The setting is from the wall's outer face:
# rounded to a micrometre, so that the sum does not differ in the last digit.
WINDOW_TO_EDGE = round(display_setting('OLED_WM', 12.6) - OUTER_ROUND, 6)
WINDOW_HALF_L = 30.0 / 2 + GLASS_CLEARANCE  # the glass's seat, under the lip of stage 16: the glass is 30.0 x 11.56
WINDOW_HALF_W = 11.56 / 2 + GLASS_CLEARANCE
WINDOW_FLAT = 0.1  # the top may be this far off the shelf's plane under the window and around it
window_half_y = WINDOW_HALF_L / np.hypot(1, SHELF_PLANE[2])  # half its length, seen from above
WALL_BEND = 0.05  # where the wall bends in by less than this, it counts as straight


def inner_wall_x(y):
    """x of the inner side wall at y."""
    across = LineString([(0, y), (300, y)]).intersection(case_outline.exterior)
    return float(max(p.x for p in getattr(across, 'geoms', [across])))


def wall_beside_window():
    """x of the wall beside the window, and the least and greatest y that the window's middle may have.

    If the straight part of the wall is too short, the window goes as far back as it can, and its
    distance is measured from where the wall is nearest.
    """
    shelf_back_y = shelf_level_y - SHELF_LEVEL_ROUND - 3  # flat for 3 mm behind the window too
    y = np.arange(shelf_front_y, shelf_back_y, 0.25)
    x = np.array([inner_wall_x(v) for v in y])
    straight = y[x > x.max() - WALL_BEND]
    last = straight[-1] - window_half_y
    first = min(straight[0] + window_half_y, last)
    nearest = x[np.abs(y - last) <= window_half_y].min()
    return float(min(x.max(), nearest + WALL_BEND)), first, last


window_wall_x, window_first_y, window_last_y = wall_beside_window()


def display_window_edge_x():
    """x of the display window's edge on the key side."""
    return window_wall_x - OUTER_ROUND - WINDOW_TO_EDGE - 2 * WINDOW_HALF_W - WINDOW_CHAMFER


# ---------------------------------------------------------------- the width of the bevel
def bevel_extension():
    """How much wider the bevel is along c6's lip: positions on the lip, and the extra width there."""
    along = np.linspace(0, c6_lip.length, int(c6_lip.length / 0.5) + 1)
    points = shapely.get_coordinates(shapely.line_interpolate_point(c6_lip, along))
    tangents = np.gradient(points, axis=0)
    tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)
    normals = right_of(tangents)
    window_x = display_window_edge_x()
    bevel_top_x = points[:, 0] + BEVEL_WIDTH * normals[:, 0]
    room = (window_x - WINDOW_CLEARANCE - bevel_top_x) / np.maximum(normals[:, 0], 0.3)
    extension = np.clip(room, 0, MAX_EXTENSION)
    extension = minimum_filter1d(extension, 33, mode='nearest')
    extension = gaussian_filter1d(extension, 8.0, mode='nearest')
    from_end = c6_lip.length - along
    if INNER_COLUMN:  # without it, the lip goes on around the corner behind the thumbs
        from_end = np.minimum(along, from_end)
    extension *= smoothstep(np.clip(from_end / EXTENSION_TAPER, 0, 1))
    return along, extension


extension_at, extension_mm = bevel_extension()
node_lip_pos = shapely.line_locate_point(c6_lip, node_points)  # position on the lip that is nearest to each node
node_lip_dist = shapely.distance(c6_lip, node_points)
node_extension = np.interp(node_lip_pos, extension_at, extension_mm)
on_bevel = (
    on_top
    & (node_lip_dist < BEVEL_WIDTH + node_extension)
    & (node_lip_pos > 1e-6)
    & (node_lip_pos < c6_lip.length - 1e-6)
    # no other lip is nearer
    & (node_lip_dist <= shapely.distance(main_opening, node_points) + 1e-6)
    & (shapely.distance(case_outline.exterior, node_points) > 2)
)
on_shelf &= ~on_bevel

# for each node on the bevel:
bevel_xy = nodes[on_bevel]
bevel_foot = shapely.get_coordinates(shapely.line_interpolate_point(c6_lip, node_lip_pos[on_bevel]))
bevel_dist = np.linalg.norm(bevel_xy - bevel_foot, axis=1)
bevel_width = BEVEL_WIDTH + node_extension[on_bevel]
bevel_shelf_z = shelf(bevel_xy[:, 0], bevel_xy[:, 1])

# The lip is a chain of straight pieces, one per key. Simply measuring each node from its nearest
# point on the lip would carry the corners between the pieces across the bevel as creases. So the
# bevel's height is worked out in two ways, and one blends into the other:
#   close to the lip, a weighted mean: every point on the lip is extended as a straight line, and
#   each node averages the heights that the lines near it give
#   farther out, the height measured from one smooth curve along the lip
TANGENT_BLEND = setting('BVSIG', 1.0)
CURVE_KNOT_SPACING = setting('BVKNOT', 20.0)
LIP_TO_SMOOTH = setting('BVBLEND', 2.5)


def lip_samples():
    """Points along the lip, continued straight past both ends.

    Returns (points, heights, tangents, slopes along the lip), with the two continuations last, and
    the order that sorts all of them from front to back.
    """
    ring_points = shapely.points(rim_points[:, 0], rim_points[:, 1])
    on_lip = np.nonzero(shapely.distance(c6_lip, ring_points) < 1e-3)[0]
    lip_points = shapely.points(rim_points[on_lip, 0], rim_points[on_lip, 1])
    on_lip = on_lip[np.argsort(shapely.line_locate_point(c6_lip, lip_points))]
    points, heights = rim_points[on_lip], rim_z[on_lip]
    along = arc_lengths(points)
    tangents = unit_rows(np.gradient(points, along, axis=0))
    groups = [(points, heights, tangents, np.gradient(heights, along))]
    count = int(1.5 * TANGENT_BLEND * BEVEL_WIDTH / rim_step) + 1
    for segment, direction in ((c6_segments[0], -1), (c6_segments[-1], 1)):
        a, b = np.asarray(segment['start'], float), np.asarray(segment['end'], float)
        tangent = (b - a) / np.linalg.norm(b - a)
        z_a, z_b = rim_z[rim_tree.query(a)[1]], rim_z[rim_tree.query(b)[1]]
        climb = (z_b - z_a) / np.linalg.norm(b - a)
        start, start_z = (a, z_a) if direction < 0 else (b, z_b)
        t = np.arange(1, count + 1) * rim_step * direction
        groups.append(
            (
                start + t[:, None] * tangent,
                start_z + climb * t,
                np.tile(tangent, (count, 1)),
                np.full(count, climb),
            )
        )
    samples = [np.concatenate(column) for column in zip(*groups)]
    first_front = len(points)
    first_back = first_front + count
    front_to_back = np.r_[
        np.arange(first_front, first_back)[::-1],
        np.arange(first_front),
        np.arange(first_back, first_back + count),
    ]
    return samples, front_to_back


def lip_sweep(samples):
    """Bevel heights as the weighted mean of the tangent sweeps."""
    points, heights, tangents, climbs = samples
    # the edge runs counter-clockwise, so the outside is on its right
    outward = right_of(tangents)
    offsets = bevel_xy[:, None, :] - points[None]
    # the mean is widest in the middle of the bevel and narrows to nothing at the lip and the shelf
    reach = np.maximum(TANGENT_BLEND * bevel_dist * (1 - bevel_dist / bevel_width), 1e-6)
    # weight of every lip sample (column) for every bevel node (row): a bell curve over the distance
    # by which the sample is farther away than the nearest one; each row adds up to 1
    exponent = -((offsets**2).sum(2) - bevel_dist[:, None] ** 2) / (2 * reach[:, None] ** 2)
    weights = np.exp(exponent - exponent.max(1, keepdims=True))
    weights /= weights.sum(1, keepdims=True)
    node, sample = np.nonzero(weights > 1e-9)
    weight = weights[node, sample]
    out = row_dot(offsets[node, sample], outward[sample])
    along = row_dot(offsets[node, sample], tangents[sample])
    lip_z = heights[sample] + climbs[sample] * along
    top_xy = bevel_xy[node] + (bevel_width[node] - out)[:, None] * outward[sample]
    share = bevel_profile(out / bevel_width[node])
    z = lip_z + (shelf(top_xy[:, 0], top_xy[:, 1]) - lip_z) * share
    count = len(bevel_xy)
    # bincount adds up, for every node, the weighted values of its samples
    return np.bincount(node, weight * z, count)


def fit_lip_curve(points, heights):
    """A smooth cubic through the lip (x, y, z over its length), and that length."""
    along = arc_lengths(points)
    distinct = np.r_[True, np.diff(along) > 1e-6]
    points, heights, along = points[distinct], heights[distinct], along[distinct]
    spans = max(int(round(along[-1] / CURVE_KNOT_SPACING)), 1)
    inner_knots = np.linspace(along[0], along[-1], spans + 1)[1:-1]
    knots = np.r_[[along[0]] * 4, inner_knots, [along[-1]] * 4]
    curve = make_lsq_spline(along, np.c_[points, heights], knots, k=3)
    return curve, along[-1]


def foot_on_curve(curve, length):
    """For each node on the bevel, the position on the curve nearest to it."""
    slope = curve.derivative()
    dense = np.linspace(0.0, length, int(length / 0.05) + 1)
    dense_xy = curve(dense)[:, :2]
    tangents = unit_rows(slope(dense)[:, :2])
    nearest_sample = cKDTree(dense_xy).query(bevel_xy)[1]
    s = dense[nearest_sample] + row_dot(
        bevel_xy - dense_xy[nearest_sample], tangents[nearest_sample]
    )
    for _ in range(3):  # Newton's method
        c, c_slope = curve(s), slope(s)
        step = row_dot(bevel_xy - c[:, :2], c_slope[:, :2]) / (c_slope[:, :2] ** 2).sum(1)
        s = np.clip(s + step, 0.0, length)
    return s


def smooth_sweep(curve, length):
    """Bevel heights swept from the smooth lip curve.

    The shelf's height is taken right at the node, so that the bevel ends with the shelf's own
    slope.
    """
    s = foot_on_curve(curve, length)
    c = curve(s)
    normals = right_of(unit_rows(curve.derivative()(s)[:, :2]))
    out = row_dot(bevel_xy - c[:, :2], normals)
    share = bevel_profile(out / bevel_width)
    return c[:, 2] + (bevel_shelf_z - c[:, 2]) * share


def bevel_heights():
    """Heights of the bevel beside c6's inner lip.

    At the lip they follow the lip exactly. Farther off they follow a smooth curve fitted to it, so
    that the lip's small corners do not show on the whole bevel.
    """
    samples, front_to_back = lip_samples()
    lip_z = lip_sweep(samples)
    smooth_z = smooth_sweep(*fit_lip_curve(samples[0][front_to_back], samples[1][front_to_back]))
    smooth_share = smoothstep(np.clip(bevel_dist / LIP_TO_SMOOTH, 0, 1))
    return lip_z + smooth_share * (smooth_z - lip_z)


bevel_z = bevel_heights()

# ---------------------------------------------------------------- the palm rest
# The palm rest is held at palm_height, in front of CREST_Y. Bands beside the openings and the
# outline are left free, so that the surface can blend into those edges. As with the shelf, the
# corners of the held area are rounded.
WELL_BAND = setting('PBAND', 4)
THUMB_BAND = setting('PBANDT', 3)
OUTLINE_BAND = setting('PEDGE', 4)
PALM_CORNER_ROUND = setting('PZR', 6.0)
# In the band beside the main well, the top climbs from the lip and turns over onto the palm. A
# higher climb would turn more sharply, so the band is wider there. That keeps the turn equally
# round everywhere. The climb is the palm's above the lip as the keys set it: the front's rise (stage 06) raises the
# lip within the band, as rim_thumb does beside the thumbs, and leaves the palm as it is.
CREST_RADIUS = setting('PCREST', 1.8)
MAX_WELL_BAND = setting('PCRMAX', 12.0)
# Climb and width are smoothed along the lip, so that the turn doesn't wobble from column to column.
CREST_SMOOTHING = setting('PCSIG', 9.0)


def palm_lip_runs(own_edge):
    """Runs of consecutive rim points of an edge (the main well's, or the thumbs') that face the palm."""
    return rim_runs(own_edge & (rim_points[:, 1] < FACING_Y))


def rim_runs(mask):
    """Runs of consecutive rim points where mask is True."""
    runs = runs_of(mask)
    # the rim is a closed loop: a run over its last point goes on at the first one
    wraps = len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == len(rim_points) - 1
    if wraps:
        runs = [np.r_[runs[-1], runs[0]]] + runs[1:-1]
    return runs


def smooth_along(points):
    """A function that smooths values along these points, but not the first and last one."""
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    sigma = CREST_SMOOTHING / max(np.mean(steps), 1e-6)
    t = np.r_[0, np.cumsum(steps)] / max(steps.sum(), 1e-6)

    def smooth(values):
        trend = np.outer(1 - t, values[0]) + np.outer(t, values[-1])
        trend = trend.reshape(values.shape)
        return trend + gaussian_filter1d(values - trend, sigma, axis=0, mode='constant')

    return smooth


def crest_band_width(run):
    """The free band's width at each point of a lip run."""
    points = rim_points[run]
    smooth = smooth_along(points)
    smooth_xy, smooth_z = smooth(points), smooth((rim_z - front_rise_z)[run])
    tangents = np.gradient(smooth_xy, axis=0)
    outward = right_of(tangents) / np.linalg.norm(tangents, axis=1)[:, None]
    outward[shapely.contains_xy(joined_opening, *(points + 0.3 * outward).T)] *= -1
    climb = np.maximum(palm_height(*(smooth_xy + WELL_BAND * outward).T) - smooth_z, 0)
    return smooth(np.clip(np.sqrt(6 * CREST_RADIUS * climb), WELL_BAND, MAX_WELL_BAND))


def palm_free_band():
    """The free band beside the main well."""
    discs = [main_opening.buffer(WELL_BAND)]
    for run in palm_lip_runs(on_main_edge):
        width = crest_band_width(run)
        every_other = np.r_[np.arange(0, len(run), 2), len(run) - 1]
        discs += [
            Point(p).buffer(w, quad_segs=32)
            for p, w in zip(rim_points[run][every_other], width[every_other])
        ]
    return unary_union(discs)


def palm_hold_region(well_band):
    """The area, in plan, where the top is held to the palm rest's shape."""
    in_front_of_crest = shapely.box(-1e3, -1e3, 1e3, CREST_Y)
    inside_outline = case_outline.buffer(-OUTLINE_BAND)
    thumb_band = thumb_opening.buffer(THUMB_BAND)
    region = inside_outline.intersection(in_front_of_crest)
    region = region.difference(well_band).difference(thumb_band)
    region = region.buffer(-PALM_CORNER_ROUND, quad_segs=32)
    region = region.buffer(PALM_CORNER_ROUND, quad_segs=32)
    # The inner front of the palm (stage 06's fill) is smooth already, so it is held right up to the
    # outline. Left free, it would bulge and sag there.
    return region.union(fill_region.intersection(inside_outline).difference(thumb_band))


palm_well_band = palm_free_band()
palm_region = palm_hold_region(palm_well_band)
on_palm = (
    on_top & shapely.contains_xy(palm_region, nodes[:, 0], nodes[:, 1]) & ~on_shelf & ~on_bevel
)

# ---------------------------------------------------------------- held heights
# Nodes in an opening are held at the nearest lip's height. Nodes outside the outline are held at
# the outline's height, interpolated: taking the nearest sample would make the edge ripple.
outline_length = case_outline.exterior.length
outline_pos = np.r_[
    np.arange(len(outline_points)) * outline_length / len(outline_points), outline_length
]
node_outline_pos = shapely.line_locate_point(case_outline.exterior, node_points)
held = ~in_outline | in_opening | on_shelf | on_bevel | on_palm
held_z = np.where(
    in_opening,
    rim_z[rim_tree.query(nodes)[1]],
    np.interp(node_outline_pos, outline_pos, np.r_[outline_z, outline_z[0]]),
)
held_z[on_shelf] = shelf(nodes[on_shelf, 0], nodes[on_shelf, 1])
held_z[on_bevel] = bevel_z
held_z[on_palm] = palm_height(nodes[on_palm, 0], nodes[on_palm, 1])


THUMB_LIP_LEVEL = setting('PFALLA', 2 / 3)  # how level the top leaves the thumbs' lip (thumb_fall)


def fall_to_thumbs():
    """How much the bevel and the shelf come down to the upper thumbs' lip, at each node of them, without the inner
    column. Carried straight on to that lip they end above it, and the free top had to make up for that within a few
    millimetres. So the shelf comes down to it over the bevel's whole width, in the curve of the fall in front of the
    thumbs (thumb_fall), and the bevel with it, by the shelf's share in its height: the inner lip keeps its own.
    """
    width = BEVEL_WIDTH + MAX_EXTENSION
    # the first row of nodes that lies on them all the way from the inner lip; from it they are carried straight on
    bevel_front_y = c6_lip.coords[0][1] + max(width * c6_segments[0]['normal'][1], 0)
    front = int(np.searchsorted(grid_y, max(shelf_front_y, bevel_front_y), side='right'))
    row_nodes = (on_bevel | on_shelf).reshape(len(grid_y), len(grid_x))
    columns = np.flatnonzero(row_nodes[front] & row_nodes[front + 1])
    first, second = held_z.reshape(row_nodes.shape)[front : front + 2][:, columns]
    shelf_share = np.ones(len(nodes))
    shelf_share[on_bevel] = bevel_profile(bevel_dist / bevel_width)
    lip = np.flatnonzero(on_thumb_edge)
    x, y = rim_points[lip].T
    ahead = (grid_y[front] - y) / COARSE_STEP
    carried_on = np.interp(x, grid_x[columns], first) - ahead * np.interp(x, grid_x[columns], second - first)
    lift = (rim_z[lip] - carried_on) / np.interp(x, grid_x[columns], shelf_share.reshape(row_nodes.shape)[front, columns])
    which = np.flatnonzero(on_bevel | on_shelf)
    out, nearest = cKDTree(rim_points[lip]).query(nodes[which])
    q, a = np.minimum(out / width, 1), 3 * THUMB_LIP_LEVEL
    return which, shelf_share[which] * lift[nearest] * (1 - q) ** 3 * (1 + a * q + (3 * a - 3) * q**2)


if not INNER_COLUMN:
    falling, fall = fall_to_thumbs()
    held_z[falling] += fall
if PINKY_BRIDGE is not None:  # the bridge's top is held at its height (stage 06), as its lips are
    on_bridge_top = on_top & shapely.contains_xy(PINKY_BRIDGE, nodes[:, 0], nodes[:, 1])
    held |= on_bridge_top
    held_z[on_bridge_top] = pinky_bridge_z(*nodes[on_bridge_top].T)

# ---------------------------------------------------------------- soft edges of the held regions
# The edge of a held area follows the grid, so a slanted edge is really a staircase, and each stair
# would make a bump in the free surface beside it. So nodes near such an edge are only pulled toward
# their height: not at all at the edge, and fully a little way in.
FULL_PULL = setting('PLAM', 40.0)
PALM_RAMP = setting('PRAMP', 3.0)  # at the palm's edges, the pull reaches its full strength over this width
pull = np.zeros(len(nodes))
pull_z = np.zeros(len(nodes))


def release(which, weight):
    """Let held nodes go, and pull them toward their height with this strength instead."""
    pull[which] = weight
    pull_z[which] = held_z[which]
    held[which] = False


# The case has THUMB_FALL in front of the thumbs: the closest distance from their opening to where the palm rest may be
# cut off (stage 04's nearest_seam_y; the cut is straight across, and stage 15 moves it only further forward). Never
# less than the band the palm leaves them (THUMB_BAND + PALM_RAMP): a nearer cut then crosses the fall's end.
THUMB_FALL = max(thumb_opening.bounds[1] - nearest_seam_y, THUMB_BAND + PALM_RAMP)


def palm_hold_share(points, on, outline_from=None):
    """How firmly the palm is held at plan points (those of them on the held palm; the rest 0): fully, a PALM_RAMP
    in from its edges toward the well, the thumbs and the outline, and less and less toward those edges. The fade
    toward the outline goes by the distance of outline_from (default: the points) from it."""
    outline_from = points if outline_from is None else outline_from
    from_well = shapely.distance(palm_well_band, points)
    from_thumbs = shapely.distance(thumb_opening, points) - THUMB_BAND
    from_outline = np.full(len(points), 9e9)
    from_outline[on] = shapely.distance(case_outline.exterior, outline_from[on]) - OUTLINE_BAND
    u = np.clip(np.minimum(np.minimum(from_well, from_thumbs), from_outline) / PALM_RAMP, 0, 1)
    return np.where(on, u * u * (3 - 2 * u), 0)


def soften_palm_edge():
    """The palm's edges toward the well, the thumbs and the outline."""
    share = palm_hold_share(node_points, on_palm)
    released = on_palm & (nodes[:, 1] < CREST_Y) & (share < 1)
    release(released, FULL_PULL * share[released])


# In front of the thumbs the top falls from their lip to the palm within THUMB_FALL, all the room the case has there:
# the same width all along the lip, so the fall has ended, on the palm, wherever the cut is. It is one curve along the
# way out from the lip, on top of the palm: the palm plus a lift that starts at the lip's height above the palm and
# dies away as (1 - q)^3 (1 + a q + (3 a - 3) q^2), q the share of THUMB_FALL. So the fall meets the palm with the
# palm's own height, slope and bend (no crease where they meet), never comes below it, and the palm beyond stays as it
# is. a sets how level the top leaves the lip: 3 level (the fall then spreads evenly over THUMB_FALL, steepest
# halfway), 1 the steepest start (below 1 the fall would dip under the palm). The q^2 term takes the bend out where
# the fall leaves the lip, so that the crest is no sharper than the lip's round makes it. THUMB_LIP_LEVEL is a / 3.
# The lip's round (below) then rounds the edge. The top is pulled to this fall as firmly as the palm is held where the
# fall ends, so that at the ends of the lip it passes into the free top.
PALM_LINE_STEP = 0.25  # the palm's slope at the palm line, over this step


def thumb_fall():
    """The top in front of the thumbs: pulled to the fall from their lip to the palm."""
    out = shapely.distance(thumb_opening, node_points)
    # Not cut at THUMB_FALL: around the thumbs' outer corner the fall reaches farther (below), so a cut there left the
    # fall's last part out, a ridge on its arc. The points past the fall's own reach drop out once that is known.
    near = on_top & ~in_opening & ~on_shelf & ~on_bevel
    facing = fall_lip()
    which = np.flatnonzero(near)
    lip_index = rim_tree.query(nodes[which])[1]
    on_lip = on_thumb_edge[lip_index]
    which, lip_index = which[on_lip], lip_index[on_lip]
    # the way out from the lip: from the nearest point of the opening's edge
    foot = shapely.get_coordinates(shapely.shortest_line(thumb_opening.exterior, node_points[which]))[0::2]
    way = way_out(nodes[which])
    end = foot + THUMB_FALL * way
    # The fall is the top wherever its way out from the lip faces the palm, or ends on the held palm: around the
    # thumbs' outer corner too, where the lip turns away from the palm but the way out still lands on it. Left to the
    # palm there, the palm's hold came up to THUMB_BAND, inside the fall's room: a hole beside the corner, the lip
    # going down into it and up again along the flank.
    lands = facing[lip_index] | shapely.contains_xy(palm_region, end[:, 0], end[:, 1])
    which, lip_index, foot, way = which[lands], lip_index[lands], foot[lands], way[lands]
    # Around the outer corner the way out turns from the palm to the outline, which is farther from the lip than
    # THUMB_FALL there. A fall that ended short of it would leave a flat strip along the edge, a second lip with a dent
    # between the two. So the fall's reach turns with the way out, from THUMB_FALL in front to the outline beside the
    # thumbs: a quarter ellipse, so it never comes closer to the cut than THUMB_FALL.
    reach, to_side = fall_reach(foot, way)
    inside = out[which] < reach
    which, lip_index, foot, way, to_side, reach = (v[inside] for v in (which, lip_index, foot, way, to_side, reach))
    end = foot + reach[:, None] * way
    end_points = shapely.points(end[:, 0], end[:, 1])
    # Beside the thumbs' outer ends the fall runs toward the outline and ends in its band, where the palm is not held.
    # There it is held as the palm is beside the outline: fully OUTLINE_BAND + PALM_RAMP in, fading out toward it. Left
    # free, the top there stayed up at the lip's height while the palm's corner in front of it was held down: a hole
    # that grew with the lip. That fade goes by the point's own distance from the outline, wherever the fall ends: by
    # the end's, the pull faded out where the ends near the outline's band and came back in full past it, a crease
    # fanning out from the opening's corner beside N.
    toward_outline = shapely.distance(case_outline.exterior, end_points) < OUTLINE_BAND
    ends_held = shapely.contains_xy(palm_region, end[:, 0], end[:, 1]) | toward_outline
    share = palm_hold_share(end_points, ends_held, node_points[which])
    # Beside the thumbs the fall runs on to the case's side and owns the top there too, up to the thumbs' back corner,
    # where it hands over to the free top behind them (fall_share). Faded out by the way out instead, the top beside N
    # was the free top, the fall in front of it and the lip's round on both: a bump at N's corner and one where the
    # ridge beside N ended.
    in_front = fall_share[lip_index]
    # The fall is swept from the rim to the palm line (its reach out), on its own base: the palm's height and slope at
    # the palm line, carried back to the lip along the way out. So it meets the palm as the palm is there (the palm's
    # bend there is slight, under 0.005 / mm), and doesn't take on the palm's own edge in front of the thumbs (its
    # raise to the rim, thumb_rim_excess), which bends where the palm's thumb plate passes from key to key.
    step = PALM_LINE_STEP
    ahead, behind = (palm_height(*(end + k * step * way).T) for k in (1, -1))
    slope = (ahead - behind) / (2 * step)
    base = palm_height(*end.T) + slope * (out[which] - reach)
    # The lip's height at the foot, along the rim between its points: the nearest point's height steps along a rim
    # that slopes, steps the pull holds the top to, a ripple along the crest with the grid's period.
    at = shapely.line_locate_point(joined_opening.exterior, shapely.points(foot[:, 0], foot[:, 1]))
    rim_length = joined_opening.exterior.length
    lip_z = np.interp(at, np.r_[np.arange(len(rim_points)) * rim_step, rim_length], np.r_[rim_z, rim_z[0]])
    lip = lip_z - (palm_height(*end.T) - slope * reach)
    a = fall_level(lip, slope, reach, lip_index, fall_round_reach(lip_index, reach))
    q = np.minimum(out[which] / reach, 1)
    fall_z = base + lip * (1 - q) ** 3 * (1 + a * q + (3 * a - 3) * q**2)
    # Where the palm there is held less, the palm's softened edge (or the free top) keeps the rest of its say. Within
    # the fall the palm is the fall, so its softened edge pulls to the fall too, not to the bare palm below it.
    edge_pull = np.where(held[which], 0.0, pull[which])
    pull[which] = in_front * ((1 - share) * edge_pull + share * FULL_PULL)
    pull_z[which] = fall_z
    held[which] = False


# At the shelf's front edge the pull must grow even more slowly. The surface follows even a weak
# pull at once, which would show as a line across the slope down to the thumbs. It also fades out
# toward the inner side.
SHELF_RAMP = setting('SRAMP', 12.0)
# Without the inner column the shelf comes down to the thumbs' lip by itself (fall_to_thumbs), and needs less of that.
SHELF_RAMP_POWER = setting('SRPOW', 4.0 if INNER_COLUMN else 2.0)


def distance_share(geometry, points, width, if_empty):
    """Distance to a shape, as a multiple of width."""
    if geometry.is_empty:
        share = np.full(len(points), if_empty)
    else:
        share = shapely.distance(geometry, points) / width
    return share


def soften_shelf_edge():
    """The shelf's front edge, toward the upper thumb keys."""
    edge = shelf_region.boundary.difference(case_outline.buffer(-2).exterior.buffer(0.1))
    front_edge = edge.intersection(shapely.box(-1e3, -1e3, 1e3, thumb_opening.bounds[3] + 3.05))
    side_edge = edge.difference(front_edge.buffer(0.01))
    ramp = distance_share(front_edge, node_points, SHELF_RAMP, 9.0)
    released = on_shelf & (ramp < 1)
    u = np.clip(ramp, 0, 1)[released]
    v = np.clip(distance_share(side_edge, node_points[released], PALM_RAMP, 1.0), 0, 1)
    release(released, FULL_PULL * smoothstep(u) ** SHELF_RAMP_POWER * v * v * (3 - 2 * v))


BEVEL_END_RAMP = setting('BVEND', 3.5)
BEVEL_END_POWER = setting('BVENDPOW', 2.0)


def soften_bevel_ends():
    """The two ends of the bevel, where the round would otherwise end in a small bump.

    Without the inner column its front end is the shelf's: the top in front of both comes down from the thumbs' lip.
    So the pull grows there as the shelf's does (soften_shelf_edge).
    """
    from_end = c6_lip.length - node_lip_pos
    if INNER_COLUMN:
        from_end = np.minimum(node_lip_pos, from_end)
        front_share = np.ones(len(nodes))
    else:
        front_share = smoothstep(np.clip((nodes[:, 1] - shelf_front_y) / SHELF_RAMP, 0, 1)) ** SHELF_RAMP_POWER
    ramp = np.clip(from_end / BEVEL_END_RAMP, 0, 1)
    released = on_bevel & ((ramp < 1) | (front_share < 1))
    release(released, FULL_PULL * smoothstep(ramp[released]) ** BEVEL_END_POWER * front_share[released])



# ---------------------------------------------------------------- how much of the lip's round fits
# A round deeper than the lip is high would end below the keys' plates, as a groove along the lip. So a lip keeps as
# much of its round as its height above the level of the keys around it (stage 06's key_plane, the level the rim
# between the openings dips to) allows.
def find_lip_share():
    """How much of the round fits on the lip at each rim point: 0 to 1."""
    lip = rim_z - key_plane(rim_points)
    return np.clip(lip / max(OPENING_ROUND, 1e-6), 0, 1)


rim_lip_share = find_lip_share()

# ---------------------------------------------------------------- the lip's round
# Each lip's round is OPENING_ROUND deep. Along the main well's lips it is a quarter round of that radius. The
# thumbs' lip is the one the thumb crosses, onto the palm in front of it and the flank outside it: its round is the
# wider THUMB_LIP_ROUND (by default as wide as the free top lets it: in front of the thumbs it reaches across the fall
# to the palm line), as deep, so that the edge under the thumb is soft and the fall gentle. It meets the opening's
# wall a little steeper than upright. Between the main well's lips and the thumbs' lip, the round passes from one to
# the other along the rim as the rim's heights do (stage 06's thumb_share). What passes is the round's bend (1 /
# radius): the depth it takes off beside the edge follows the bend about evenly. A round reaches no farther than the
# free top beside the rim, to the nearest held surface or the outline, so that the palm and the shelf don't move, nor
# past the top that another stretch of the rim owns (own_top_reach: behind the upper thumbs, halfway to the inner
# column's lip), where that lip's own round would cut it off as a step. In front of the thumbs the top is the fall's
# out to THUMB_FALL (thumb_fall: the palm there is pulled to the fall, not held), so there the round reaches across
# it.
THUMB_LIP_ROUND = setting('RLT', 100.0)
FALL_REACH_RAMP = setting('FRRAMP', 24.0)
FALL_REACH_RAMP_T3 = setting('FRRAMPT3', 36.0)


def rim_outward():
    """The direction out of the openings, across the rim, at each rim point."""
    normal = right_of(unit_rows(np.roll(rim_points, -1, 0) - np.roll(rim_points, 1, 0)))
    probe = rim_points + 0.05 * normal
    return np.where(shapely.contains_xy(joined_opening, probe[:, 0], probe[:, 1])[:, None], -normal, normal)


def fall_lip():
    """The rim points of the thumbs' lip that the fall (thumb_fall) leaves from: those that face the palm, and the
    thumbs' outer side, along which it runs out to the case's side."""
    facing = np.zeros(len(rim_points), bool)
    for run in palm_lip_runs(on_thumb_edge):
        facing[run] = True
    return facing | on_thumb_edge & (rim_points @ thumb_side_normal > outer_edge - 1.0)


# The thumbs' opening is their hull with its corners rounded (stage 03): this core grown by CONVEX_ROUND. The way out
# from the opening at a point is the way from the core's nearest point: square to the edge along its straight parts
# and fanning out evenly around its corners, where the nearest point on the rounded edge, sampled as a chain of short
# pieces, would turn the way in steps, a streak in the surface along each step.
thumb_core = thumb_hull_opening.buffer(-CONVEX_ROUND, quad_segs=32).exterior
# the thumbs' front edge and outer side, as lines: how far back along the side, and out across it, they are
thumb_front_at = (shapely.get_coordinates(thumb_opening.exterior) @ thumb_side_dir).min()
thumb_side_at = (shapely.get_coordinates(thumb_opening.exterior) @ thumb_side_normal).max()


def way_out(xy):
    """The way out of the thumbs' opening at plan points: a unit vector."""
    nearest = shapely.get_coordinates(shapely.shortest_line(thumb_core, shapely.points(xy[:, 0], xy[:, 1])))[0::2]
    way = xy - nearest
    return way / np.maximum(np.linalg.norm(way, axis=1), 1e-9)[:, None]


def fall_reach(foot, way):
    """How far the fall reaches from points on the lip, along these ways out: THUMB_FALL toward the palm, to the outline
    toward the case's side, and between the two around N's corner a quarter ellipse, so that it never comes closer to
    the cut than THUMB_FALL. Also how much each way faces the side."""
    to_side = np.clip(way @ thumb_side_normal, 0, 1)
    to_edge = shapely.distance(case_outline.exterior, shapely.points(foot[:, 0], foot[:, 1]))
    return 1 / np.hypot(to_side / to_edge, np.sqrt(1 - to_side**2) / THUMB_FALL), to_side


def own_top_reach():
    """How far out from each rim point the top is that point's own: up to where another stretch of the rim is nearer,
    as the rounds give each point of the top to its nearest rim point (stages 07 and 08). Where two lips face each
    other across the top, that is the line halfway between them. MAX_WELL_BAND where it is farther."""
    outward = rim_outward()
    reach = np.full(len(rim_points), MAX_WELL_BAND)
    for t in np.arange(rim_step, MAX_WELL_BAND, rim_step):
        # one rim step: how closely the sampled rim tells which stretch is nearer
        taken = rim_tree.query(rim_points + t * outward)[0] < t - rim_step
        reach[taken] = np.minimum(reach[taken], t - rim_step)
    return reach


def find_free_reach():
    """How far the free top beside each rim point reaches: no farther than the nearest held surface, the outline or
    another stretch of the rim's own top, smoothed along the rim without ever reaching farther."""
    points = shapely.points(rim_points)
    window = int(CREST_SMOOTHING / rim_step)

    def smooth_down(reach):
        lowest = minimum_filter1d(np.minimum.reduce([reach] + limits), 2 * window + 1, mode='wrap')
        return gaussian_filter1d(lowest, window / 4, mode='wrap', truncate=4.0)

    limits = [
        shapely.distance(shelf_region, points),
        shapely.distance(case_outline.exterior, points),
        own_top_reach(),
    ]
    palm_reach = shapely.distance(palm_region, points)
    # Where the fall owns the top (fall_lip: in front of the thumbs and beside them) the round may reach across it, as
    # far as the fall reaches (fall_reach: THUMB_FALL in front, to the case's side beside the thumbs). It grows into
    # that from each end of the fall's run over FALL_REACH_RAMP (smootherstep), so that the round widens along the rim
    # as slowly as the run allows: from T3's corner over FALL_REACH_RAMP_T3, where the round's end would otherwise cut
    # across the fall at a slant. It grows from the reach the rim has just past that end, not from the palm's distance
    # beside each point: where the palm comes close inside the run (N's corner) the round would narrow there and widen
    # again past the end. Cut at the old facing run's end beside N instead, the round widened from 7 to 11 mm there,
    # and the ridge beside N jumped out with it.
    free = np.minimum.reduce([palm_reach] + limits)
    runs = rim_runs(fall_lip())
    across_fall = np.full(len(rim_points), THUMB_FALL)
    for run in runs:
        across_fall[run] = fall_reach(rim_points[run], way_out(rim_points[run]))[0]
    grows = []
    for run in runs:
        along = np.arange(len(run)) * rim_step
        t3_first = rim_points[run[0], 0] < rim_points[run[-1], 0]
        to_t3, to_n = (along, along[::-1]) if t3_first else (along[::-1], along)
        grow = smootherstep(np.minimum(to_t3 / FALL_REACH_RAMP_T3, to_n / FALL_REACH_RAMP))
        past_ends = np.minimum(free[[run[0] - 1, (run[-1] + 1) % len(free)]], across_fall[run[[0, -1]]])
        at_t3, at_n = past_ends if t3_first else past_ends[::-1]
        start = np.maximum(palm_reach[run], np.where(to_t3 / FALL_REACH_RAMP_T3 < to_n / FALL_REACH_RAMP, at_t3, at_n))
        palm_reach[run] = start + grow * np.maximum(across_fall[run] - start, 0)
        grows.append(grow)
    reach = smooth_down(palm_reach)
    # The smoothing never reaches farther, so it shifts that growth CREST_SMOOTHING in from the run's ends: the growth
    # it took off is given back, up to the fall's own reach (fall_round_reach), as far as the other limits let it.
    base, grown = reach.copy(), np.zeros(len(rim_points))
    for run, grow in zip(runs, grows):
        grown[run] = grow
    # the fall's reach keeps clear of the outline already; own_top_reach's MAX_WELL_BAND is where no other stretch of
    # the rim is near
    other = np.minimum(limits[0], np.where(limits[2] < MAX_WELL_BAND, limits[2], np.inf))
    return base, grown, other


def round_radius(share, reach):
    """The radius of the lip's round, from the thumbs' share in it and how far the free top reaches."""
    depth = max(OPENING_ROUND, 1e-6)
    bend = 1 / depth + share * (1 / THUMB_LIP_ROUND - 1 / depth)
    widest = (reach**2 + depth**2) / (2 * depth)  # the round of this depth that reaches that far
    # the tighter of the two, as one smooth bend (a 4-norm of the two bends: never wider than either allows, and no
    # crease along the rim where the free reach takes over from the thumbs' round)
    bend = (bend**4 + widest**-4.0) ** 0.25
    return np.maximum(1 / bend, depth)


def fall_round_reach(nearest, fall):
    """How far the round reaches at points: their nearest rim points' base reach, grown into the fall's own reach at
    each point (fall: fall_reach along its way out) by the rim point's growth share. Taken at the point, as the fall's
    reach is: around N's corner the nearest rim points turn so fast that it would step along the corner's arc."""
    grown = fall_grown[nearest]
    return free_base[nearest] + grown * np.maximum(np.minimum(fall, free_other[nearest]) - free_base[nearest], 0)


def point_reach(xy, nearest):
    """How far the round reaches at plan points."""
    reach = free_base[nearest].copy()
    near = np.flatnonzero(fall_grown[nearest] > 0)
    if len(near):
        points = shapely.points(xy[near, 0], xy[near, 1])
        foot = shapely.get_coordinates(shapely.shortest_line(thumb_opening.exterior, points))[0::2]
        way = way_out(xy[near])
        reach[near] = fall_round_reach(nearest[near], fall_reach(foot, way)[0])
    return reach


free_base, fall_grown, free_other = find_free_reach()
rim_free_reach = point_reach(rim_points, np.arange(len(rim_points)))
rim_lip_radius = round_radius(thumb_share, rim_free_reach)


# ---------------------------------------------------------------- how the fall leaves the thumbs' lip
LIP_LEVEL_EASE = 0.05  # slope over which the rounded edge passes from level to falling (hinge)


def fall_level(lip, slope, reach, lip_index, round_reach):
    """a of the fall (thumb_fall) from each lip point. The round (below) takes its depth off the lip and less and less
    out to its reach, so the rounded edge falls from the lip where the fall, with a = 3 THUMB_LIP_LEVEL, leaves it more
    steeply than the round's own slope at the edge: a notch along the edge (around N's front outer corner, where the
    fall is high and the round wide). There the fall leaves the lip more level (a up to 3), just so that the rounded
    edge is level; elsewhere a stays. The two are joined by a rounded corner (hinge, LIP_LEVEL_EASE)."""
    step = 0.05
    radius, share = round_radius(thumb_share[lip_index], round_reach), rim_lip_share[lip_index]
    level = (roll(step, radius, OPENING_ROUND) - roll(0.0, radius, OPENING_ROUND)) / step * share
    a = 3 * THUMB_LIP_LEVEL
    edge = slope + (a - 3) * lip / reach - level  # the rounded edge's slope out from the lip, with that a
    return np.minimum(a + hinge(-edge, LIP_LEVEL_EASE) * reach / np.maximum(lip, 1e-9), 3)


def find_fall_share():
    """How firmly the fall holds the top, by the lip point it leaves from: fully, except over the last FALL_REACH_RAMP of
    the thumbs' outer side, where it hands over to the free top behind the thumbs (as the round does, find_free_reach)."""
    share = np.ones(len(rim_points))
    for run in rim_runs(fall_lip()):
        t3_first = rim_points[run[0], 0] < rim_points[run[-1], 0]
        to_end = np.arange(len(run))[:: 1 if not t3_first else -1] * rim_step
        share[run] = smootherstep(to_end / FALL_REACH_RAMP)
    return share


fall_share = find_fall_share()
soften_palm_edge()
thumb_fall()
soften_shelf_edge()
soften_bevel_ends()


def lip_radius(xy):
    """The radius of the lip's round near some points: the nearest rim point's. Without the inner column the rim turns
    the corner behind B while its round widens: around the corner's middle the nearest rim points change so fast that
    the round came out as a fan of ribs. There the thumbs' share is taken at the point itself.
    """
    nearest = rim_tree.query(xy)[1]
    reach = point_reach(xy, nearest)
    if INNER_COLUMN:
        radius = round_radius(thumb_share[nearest], reach)
    else:
        points = shapely.points(xy)
        nearer = shapely.distance(main_opening, points) - shapely.distance(thumb_hull_opening, points)
        share = smoothstep(np.clip(0.5 + nearer / (2 * JOIN_FADE), 0, 1))
        radius = round_radius(share, reach)
    return radius


# ---------------------------------------------------------------- over the boards
# Outside the openings, the top keeps its cover above every board, socket, connector and bend's room (BOARD_COVER,
# BEND_COVER: all_part_samples), as stage 20's check measures them; inside, the floor does (stage 09). That is a lower
# limit in the solve itself: a node stays above every ball of the cover + PART_COVER around their points, grown by one
# square of the grid so that the top between the nodes does too, plus the depth that the rounds of the edges take off
# there. Where the smoothest top would come lower, it
# rests on that limit and bends as little as it can around it (the active set: nodes come to rest on the limit where
# they would pass below it, and are let go where the limit holds them down).
CLEARANCE_REACH = PART_COVER + COARSE_STEP
board_points, board_covers = all_part_samples()


def part_clearance(xy, extra):
    """The height that keeps each part's cover + extra from it, at plan points (-inf: no part near)."""
    least = np.full(len(xy), -np.inf)
    for k, found in enumerate(cKDTree(board_points[:, :2]).query_ball_point(xy, board_covers.max() + extra)):
        if found:
            p, reach = board_points[found], board_covers[found] + extra
            room = reach**2 - ((p[:, :2] - xy[k]) ** 2).sum(1)
            if (room >= 0).any():
                least[k] = np.max((p[:, 2] + np.sqrt(np.maximum(room, 0.0)))[room >= 0])
    return least


def node_rounds(xy):
    """How deep the rounds of the outline's edge and of the lips are at plan points: what the top loses there."""
    points = shapely.points(xy[:, 0], xy[:, 1])
    nearest = rim_tree.query(xy)[1]
    radius = round_radius(thumb_share[nearest], point_reach(xy, nearest))
    lip = roll(shapely.distance(joined_opening, points), radius, OPENING_ROUND)
    return roll(shapely.distance(case_outline.exterior, points), OUTER_ROUND) + lip * rim_lip_share[nearest]


def node_clearance(extra):
    """The least height of each node that keeps each part's cover + extra from it after the rounds (-inf where no part
    limits it)."""
    least = np.full(len(nodes), -np.inf)
    bounded = np.nonzero(on_top & ~held)[0]
    need = part_clearance(nodes[bounded], extra)
    near = np.isfinite(need)
    least[bounded[near]] = need[near] + node_rounds(nodes[bounded[near]])
    return least


least_z = node_clearance(CLEARANCE_REACH)
skin_z = node_clearance(PART_COVER)  # as stage 20 measures the cover, at the nodes


# ---------------------------------------------------------------- the solve
REST_ROUNDS = 60  # rest_on_limits: the most rounds its resting set may take to settle
ROUND_OFF = 1e-9  # mm: a height solved this close to its limit is on it, not below it


def rest_on_limits(matrix, given, least, what):
    """The heights z of the smoothest surface, matrix z = given (matrix: symmetric, positive definite), that is
    nowhere below least (-inf: no limit): it rests on least where it would pass below. The nodes it rests on are found
    by turns (the active set): a node rests where it came below its limit, and is let go where its limit holds it down
    instead of up. If the set has not settled after REST_ROUNDS rounds, the build stops: what names the surface.
    """
    matrix = sparse.csr_matrix(matrix)
    z = spsolve(matrix.tocsc(), given)
    resting = np.zeros(len(z), bool)
    for _ in range(REST_ROUNDS):
        held_up = resting & (matrix @ z - given > 0)  # > 0: the limit holds the node up
        now = held_up | (~resting & (z < least - ROUND_OFF))
        if (now == resting).all():
            break
        resting, loose = now, ~now
        z = np.where(resting, least, 0.0)
        z[loose] = spsolve(matrix[loose][:, loose].tocsc(), given[loose] - matrix[loose][:, resting] @ least[resting])
    else:
        sys.exit('%s: the nodes that rest on their limits did not settle in %d rounds' % (what, REST_ROUNDS))
    return z


def bending_matrix():
    """The equations for the least bending."""
    ny, nx = len(grid_y), len(grid_x)
    index = np.arange(nx * ny).reshape(ny, nx)
    rows, cols, vals = [], [], []
    for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        here = index[max(0, -dy) : ny - max(0, dy), max(0, -dx) : nx - max(0, dx)].ravel()
        there = index[
            max(0, dy) : ny - max(0, -dy) or None, max(0, dx) : nx - max(0, -dx) or None
        ].ravel()
        rows += [here, here]
        cols += [there, here]
        vals += [np.ones(len(here)), -np.ones(len(here))]
    laplacian = sparse.csr_matrix(
        (np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
        shape=(nx * ny, nx * ny),
    )
    return (laplacian @ laplacian).tocsr()


def make_top_solver():
    """Returns a function that takes the held heights and gives the solved top, resting on least_z where it would
    come lower."""
    free = ~held
    bending = bending_matrix()
    factor = (bending[free][:, free] + sparse.diags(pull[free])).tocsc()
    coupling = -bending[free][:, held]
    skin = skin_z[free]

    def solve(heights):
        z = heights.copy()
        given = coupling @ heights[held] + pull[free] * pull_z[free]
        top = spsolve(factor, given)
        through = skin - top
        if through.max() > setting('SKIN', 3.0):  # more than the top's thickness short: the board stands up through it
            worst_xy = nodes[free][np.argmax(through)]
            worst_key = min(KEYS, key=lambda key: np.linalg.norm(key['M'][:2, 3] - worst_xy))['id']
            sys.exit(
                'the board under %s comes up through the case\'s top beside it, %.1f mm more than case.skin_min allows'
                ' (settings that move it: %s)' % (worst_key, through.max(), part_movers([worst_key]))
            )
        z[free] = rest_on_limits(factor, given, least_z[free], 'the top over the boards (stage 07)')
        return z.reshape(len(grid_y), len(grid_x))

    return solve


# Outside the outline the held heights are level, but the top inside it may slope down steeply, and
# the change from one to the other would make the edge ripple. So the top is solved again, with the
# heights outside continuing the slope inside. This is done for the palm rest only.
# In the openings the held heights are the rim's, level across it, and the top beside the rim may slope and bend up
# or down toward the palm or the shelf: the same ripple. There the heights continue the top's slope and bend, measured
# across the lip's round (half and all of OPENING_ROUND out of the openings, where the main well's quarter round
# meets the top), for CONTINUE_REACH into the openings, as at the outline. Continuing the bend alone (level at the rim)
# left a kink at the rim wherever the top leaves it sloping, as the fall in front of the thumbs does; the coarse grid
# rounded that kink by where the slanted rim crossed it, a ripple along the crest.
SLOPE_BASE = setting('OCD', 2.0)  # the slope is measured over this distance in from the outline
SLOPE_SMOOTHING = setting('OCSIG', 3.0)
CONTINUE_REACH = setting('OCEXT', 3.0)  # and continued for this distance past the held edge
CONTINUE_FADE = setting('OCF', 8.0)
CONTINUE_PASSES = int(setting('OCIT', 4))


def solve_top():
    """Solve the top on the coarse grid."""
    solve = make_top_solver()
    z = solve(held_z)
    tangents = np.roll(outline_points, -1, 0) - np.roll(outline_points, 1, 0)
    tangents /= np.linalg.norm(tangents, axis=1)[:, None]
    # the outline runs counter-clockwise, so the inside is on its left
    inner = outline_points + SLOPE_BASE * np.c_[-tangents[:, 1], tangents[:, 0]]
    split_y = joined_opening.bounds[1] - setting('SPL_OFF', 7.0)
    fade = smoothstep(np.clip((split_y - outline_points[:, 1]) / CONTINUE_FADE, 0, 1))
    outside = ~in_outline & ~in_opening
    how_far = np.minimum(
        shapely.distance(case_outline.exterior, node_points[outside]), CONTINUE_REACH
    )
    sigma = SLOPE_SMOOTHING * len(outline_points) / outline_length
    depth, nearest_rim = rim_tree.query(nodes[in_opening])
    depth = np.minimum(depth, CONTINUE_REACH)
    for _ in range(CONTINUE_PASSES):
        top = RectBivariateSpline(grid_y, grid_x, z, kx=3, ky=3)
        rise = top.ev(inner[:, 1], inner[:, 0]) - top.ev(outline_points[:, 1], outline_points[:, 0])
        slope = fade * gaussian_filter1d(rise / SLOPE_BASE, sigma, mode='wrap')
        node_slope = np.interp(node_outline_pos[outside], outline_pos, np.r_[slope, slope[0]])
        heights = held_z.copy()
        heights[outside] = held_z[outside] - node_slope * how_far
        slope, bend = rim_slope_bend(top)
        heights[in_opening] = held_z[in_opening] + (bend[nearest_rim] * depth - slope[nearest_rim]) * depth
        z = solve(heights)
    return z


def rim_slope_bend(top):
    """The slope and bend with which a top leaves each rim point out of the openings: the parabola through its heights
    at the rim and half and all of OPENING_ROUND out, smoothed along the rim over SLOPE_SMOOTHING (as the slope at the
    outline is)."""
    half = OPENING_ROUND / 2
    outward = rim_outward()
    at_rim = top.ev(rim_points[:, 1], rim_points[:, 0])
    rises = [top.ev(p[:, 1], p[:, 0]) - at_rim for p in (rim_points + half * outward, rim_points + 2 * half * outward)]
    slope = (4 * rises[0] - rises[1]) / (2 * half)
    bend = (rises[1] - 2 * rises[0]) / (2 * half**2)
    sigma = SLOPE_SMOOTHING / rim_step
    return gaussian_filter1d(slope, sigma, mode='wrap'), gaussian_filter1d(bend, sigma, mode='wrap')


top_spline = RectBivariateSpline(grid_y, grid_x, solve_top(), kx=3, ky=3)


# In front of the cut (nearest_seam_y: the palm rest's piece) the top is the palm's own height. The solve holds the
# palm's nodes there at palm_height, but the spline between them would carry the fall's tail across the cut onto the
# palm. So the palm owns its top there outright, as firmly as it is held (palm_hold_share: fading toward its free
# edges, where the free top blends in).
def palm_owned(xy, z):
    """The top's heights z at plan points, with the palm rest's own height in front of the cut."""
    ahead = np.flatnonzero((xy[:, 1] < nearest_seam_y) & shapely.contains_xy(palm_region, xy[:, 0], xy[:, 1]))
    share = palm_hold_share(shapely.points(xy[ahead]), np.ones(len(ahead), bool))
    z = np.array(z, float)
    z[ahead] += share * (palm_height(*xy[ahead].T) - z[ahead])
    return z


# ---------------------------------------------------------------- the fine grid
FINE_STEP = setting('RES', 0.3)
if not 0.05 <= FINE_STEP <= 2:
    sys.exit('surface_resolution must be between 0.05 and 2 (it is %.2f)' % FINE_STEP)
EDGE_STEP = min(FINE_STEP * 0.5, 0.15)  # a coarse grid must not cut the edges' small corners
fine_x = world_axis(outline_x0 - 1, outline_x1 + 1, FINE_STEP)
fine_y = world_axis(outline_y0 - 1, outline_y1 + 1, FINE_STEP)
fine_grid_x, fine_grid_y = np.meshgrid(fine_x, fine_y)
fine_xy = np.c_[fine_grid_x.ravel(), fine_grid_y.ravel()]
top_z = palm_owned(fine_xy, top_spline(fine_y, fine_x).ravel()).reshape(fine_grid_x.shape)
fine_points = shapely.points(fine_xy[:, 0], fine_xy[:, 1])
outline_dist = shapely.distance(case_outline.exterior, fine_points).reshape(fine_grid_x.shape)
opening_dist = shapely.distance(joined_opening, fine_points).reshape(fine_grid_x.shape)


# ---------------------------------------------------------------- the slope beside B
# The area between the B key (c5r3), c6r2 and the thumb key U2 has a shape of its own. The case's
# top (stages 07 and 08) and the floor under the keys (stage 09) both use it, so they meet without a
# step. From the thumbs toward B:
#   flat     level with the top behind it
#   edge     a straight line beside U2, where the flat turns down
#   slope    straight down to the plate of B
#   corner   between B, c5r2 and c6r2, where the end of column c6 slopes down
# The "edge offset" of a point is its distance in x from the edge, positive toward the thumbs.
PLATE_HALF = 9.0  # half of an 18 mm key plate


def plate_corners(key_id):
    """The corners of a key's plate seen from above, counter-clockwise from front left."""
    h = PLATE_HALF
    return key_to_world(KEY[key_id], np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]]))[
        :, :2
    ]


def b_plate_z(Q):
    """Height of B's plate, extended as a plane, at the points Q."""
    return plate_z(KEY['c5r3'], Q.T)


def u2_plate_z(Q):
    """Height of U2's plate, extended as a plane, at the points Q."""
    return plate_z(SLOPE_U2, Q.T)


u2_back_corner = key_to_world(SLOPE_U2, np.array([[-9.0, -9.0, 0.0], [-9.0, 9.0, 0.0]]))[1]
u2_back_inner = key_to_world(SLOPE_U2, np.array([[9.0, 9.0, 0.0]]))[0]
c6r2_front_y = float(key_point(INNER_R2, -9.0, -9.0)[1])

# the edge: x and z as functions of y (thumb_slope.slope_edge)
SLOPE_EDGE = thumb_slope.slope_edge(SLOPE_U2['M'], setting('BSKO', 1.0), setting('BSZO', 0.0885), setting('BSZY', 0.036))
SLOPE_EDGE_DX, SLOPE_EDGE_X0, SLOPE_EDGE_DZ, SLOPE_EDGE_Z0 = SLOPE_EDGE
EDGE_ROUND = setting('BSR', 1.2)
LANDING_ROUND = setting('BSL', 0.3)  # round where the slope meets B's plate


def slope_edge_x(y):
    return SLOPE_EDGE_DX * y + SLOPE_EDGE_X0


def slope_edge_offset(Q):
    return Q[:, 0] - slope_edge_x(Q[:, 1])


# x, as a function of y, of the line where the slope meets B's plate: along the side of B's opening (thumb_slope)
landing_line = thumb_slope.landing_line(KEY['c5r3']['M'], CAP_OUTLINES['c5r3'], setting('BSF', 0.3))


def slope_plane(Q):
    """The slope's height, and how steep it is along x."""
    y = Q[:, 1]
    gradient = thumb_slope.gradient(y, SLOPE_EDGE, landing_line, KEY['c5r3']['M'])
    edge_x = slope_edge_x(y)
    return SLOPE_EDGE_DZ * y + SLOPE_EDGE_Z0 + gradient * (Q[:, 0] - edge_x), gradient


if thumb_slope.rise_at_u2(SLOPE_EDGE, landing_line, KEY['c5r3']['M'], SLOPE_U2['M'])[1] < 0:  # odyssey.py: check_slope
    sys.exit(
        'the upper thumb keys are too low beside the key well: raise layout.upper_thumb_height or'
        ' upper_thumb_tilt, or lower roll_c5'
    )

# ---- the flat behind the edge
# Near the edge, the flat is straight along x. Toward c6r2 it begins to climb, to meet the rim
# there.
flat_fit_y = np.linspace(u2_back_corner[1] + 2.0, u2_back_corner[1] + 12.0, 11)
FLAT_DZ, FLAT_Z0 = np.polyfit(
    flat_fit_y, top_spline.ev(flat_fit_y, slope_edge_x(flat_fit_y) + setting('BSTE', 7.0)), 1
)
FLAT_Z0 += setting('BSTO', 0.08)
FLAT_REACH = setting('BSEF', 15.0)  # the flat replaces the solved top up to this edge offset
RISE_CHORD = setting('BSTJ', 11.0)  # how steep the climb is: it aims at the solved top this far behind the edge,
RISE_SHARE = setting('BSLK', 0.9)  # takes this share of that slope,
RISE_START = setting('BSLW', 4.5)  # and starts over this length along y
STRAIGHT_END = setting('BSLE', 5.0)  # the flat is straight up to this edge offset
SOLVED_FROM = setting('BSLJ', 15.5)  # and from this one on, it is the solved top,
SOLVED_FROM_RIM = setting('BSLR', 26.0)  # or from this one on near the rim of the thumbs
RIM_ZONE = setting('BSLD', 12.0)
THUMB_RIM_DY = (u2_back_inner[1] - u2_back_corner[1]) / (u2_back_inner[0] - u2_back_corner[0])
rise_full_y = c6r2_front_y - 2.3


def flat_z(y):
    return FLAT_DZ * y + FLAT_Z0


def flat_start_offset(y):
    """Edge offset where the slope would reach the flat's height."""
    gradient = slope_plane(np.c_[np.zeros(len(y)), y])[1]
    return (FLAT_DZ * y + FLAT_Z0 - SLOPE_EDGE_DZ * y - SLOPE_EDGE_Z0) / np.maximum(gradient, 0.2)


def flat_rise(y):
    """How steep the flat is along x."""
    v = np.clip(y, flat_fit_y[0], rise_full_y)
    chord = (top_spline.ev(v, slope_edge_x(v) + RISE_CHORD) - flat_z(v)) / (
        RISE_CHORD - flat_start_offset(v)
    )
    along_rim = -THUMB_RIM_DY * FLAT_DZ
    extra = np.maximum(RISE_SHARE * chord - along_rim, 0)
    return along_rim + extra * smootherstep((y - flat_fit_y[0] - 1.0) / RISE_START)


# ---- sheets: the smoothest surface on a small grid
# Smooth sheets. A sheet is a table of heights on a grid, and I holds the number of each grid point.
# How much the sheet bends at a point can be read from neighbouring heights: left - 2 * middle + right
# is 0 on a straight line. Each such sum is one row of a matrix, so matrix @ heights gives all the
# bends at once. The smoothest sheet has the least sum of their squares; setting the derivative of
# that sum to 0 gives linear equations, which spsolve solves.
def stencil(terms, size):
    """A matrix with one row for each place where the sum is taken. terms: for each of the sum's terms,
    the numbers of its grid points at all those places, and its weight. size: number of grid points.
    """
    return sum(
        sparse.csr_matrix(
            (np.full(i.size, float(weight)), (np.arange(i.size), i.ravel())), shape=(i.size, size)
        )
        for i, weight in terms
    )


def second_difference_x(I, weight=1.0):
    """Bends along x."""
    return stencil([(I[:, :-2], weight), (I[:, 1:-1], -2 * weight), (I[:, 2:], weight)], I.size)


def second_difference_y(I, weight=1.0):
    """Bends along y."""
    return stencil([(I[:-2], weight), (I[1:-1], -2 * weight), (I[2:], weight)], I.size)


def twist_difference(I):
    """Twists: whether the slope along x changes along y."""
    twist = [(I[:-1, :-1], 1), (I[1:, 1:], 1), (I[:-1, 1:], -1), (I[1:, :-1], -1)]
    return stencil(twist, I.size) * np.sqrt(2)


def grid_points(axis_x, axis_y):
    X, Y = np.meshgrid(axis_x, axis_y)
    return np.c_[X.ravel(), Y.ravel()]


def thin_plate(axis_x, axis_y, guide_z, guide_weight, pinned, pinned_z):
    """The smoothest sheet that is pulled toward guide_z and, where pinned, is exactly pinned_z."""
    I = np.arange(len(guide_z)).reshape(len(axis_y), len(axis_x))
    bending = sparse.vstack([second_difference_x(I), second_difference_y(I), twist_difference(I)])
    matrix = (bending.T @ bending + sparse.diags(guide_weight)).tocsr()
    z = np.where(pinned, pinned_z, 0.0)
    free = ~pinned
    # the pinned heights are known: their terms move to the right side of the equations
    pull_to_guide = (guide_weight * guide_z)[free]
    z[free] = spsolve(
        matrix[free][:, free].tocsc(), pull_to_guide - matrix[free][:, pinned] @ pinned_z[pinned]
    )
    return RectBivariateSpline(axis_y, axis_x, z.reshape(I.shape))


# How fast a sheet's bend changes: left - 3 * middle + 3 * right - next, four points in a row, is 0 where the bend stays
# the same. Along x, along y, and the bend along one changing as one goes along the other (3 times as many of those).
def bend_change(I):
    """Changes of the bend, along x and y and across."""
    across = [
        [(I[1:, :-2], 1), (I[1:, 1:-1], -2), (I[1:, 2:], 1), (I[:-1, :-2], -1), (I[:-1, 1:-1], 2), (I[:-1, 2:], -1)],
        [(I[:-2, 1:], 1), (I[1:-1, 1:], -2), (I[2:, 1:], 1), (I[:-2, :-1], -1), (I[1:-1, :-1], 2), (I[2:, :-1], -1)],
    ]
    return sparse.vstack([
        stencil([(I[:, :-3], -1), (I[:, 1:-2], 3), (I[:, 2:-1], -3), (I[:, 3:], 1)], I.size),
        stencil([(I[:-3], -1), (I[1:-2], 3), (I[2:-1], -3), (I[3:], 1)], I.size),
        *(stencil(terms, I.size) * np.sqrt(3) for terms in across),
    ])


def steady_sheet(axis_x, axis_y, pinned, pinned_z):
    """The sheet whose bend changes least and, where pinned, is exactly pinned_z. Pinned all around, it takes on the
    height, slope and bend that it finds there: unlike thin_plate, which bends least, it starts with the same bend as
    what is around it, so it meets it without a line in the reflections."""
    I = np.arange(len(pinned_z)).reshape(len(axis_y), len(axis_x))
    change = bend_change(I)
    matrix = (change.T @ change).tocsr()
    z = np.where(pinned, pinned_z, 0.0)
    free = ~pinned
    z[free] = spsolve(matrix[free][:, free].tocsc(), -(matrix[free][:, pinned] @ pinned_z[pinned]))
    return RectBivariateSpline(axis_y, axis_x, z.reshape(I.shape))


def build_flat_sheet(step=0.2):
    """The flat as a sheet: straight near the edge, and the solved top farther behind it."""
    corner_x, corner_y = slope_edge_x(u2_back_corner[1]), u2_back_corner[1]
    axis_x = np.arange(corner_x - 5, corner_x + SOLVED_FROM_RIM + 10, step)
    axis_y = np.arange(corner_y - 8.9, corner_y + 20, step)
    Q = grid_points(axis_x, axis_y)
    x, y = Q.T
    offset = slope_edge_offset(Q)
    # the straight surface that the sheet is pulled toward, near the edge
    straight = flat_z(y) + flat_rise(y) * (offset - flat_start_offset(y))
    front_y = rise_full_y + 2.3
    behind_rim = y - corner_y - THUMB_RIM_DY * (x - u2_back_corner[0])
    over_c6r2 = (y > front_y - 0.8) & (offset > 10.5) & ~shapely.contains_xy(joined_opening, x, y)
    pinned = (
        (offset > SOLVED_FROM_RIM) | (offset > SOLVED_FROM) & (behind_rim > RIM_ZONE) | over_c6r2
    )
    # how hard it is pulled: less and less with the distance from the edge
    fade = 1 - smootherstep((offset - STRAIGHT_END + 2.5) / 5.0)
    weight = (step / 0.8) ** 4 * fade**2 + 1e-9
    weight[(y > front_y - 0.2) | (y < corner_y - 0.9)] = 1e-9
    return thin_plate(axis_x, axis_y, straight, weight, pinned, top_spline.ev(y, x))


flat_sheet = build_flat_sheet()


def build_thumb_edge_sheet(step=0.2):
    """What brings the flat onto the edge behind the thumbs. Past its straight part nothing holds the flat there, and it
    bulges above the edge. This is the smoothest correction that puts it on the edge and goes back to 0 behind it, over
    about THUMB_BAND.
    """
    corner_x, corner_y = slope_edge_x(u2_back_corner[1]), u2_back_corner[1]
    axis_x = np.arange(corner_x - 5, corner_x + SOLVED_FROM_RIM + 10, step)
    axis_y = np.arange(corner_y - 8.9, corner_y + 20, step)
    Q = grid_points(axis_x, axis_y)
    x, y = Q.T
    offset = slope_edge_offset(Q)
    on_edge = shapely.contains_xy(joined_opening, x, y) & (y < corner_y) & (offset > STRAIGHT_END + 2.5)
    on_edge &= shapely.distance(joined_opening.exterior, shapely.points(x, y)) < 1.5 * step
    missing = np.where(on_edge, top_spline.ev(y, x) - flat_sheet.ev(y, x), 0.0)
    weight = np.full(len(x), (step / THUMB_BAND) ** 4)
    return thin_plate(axis_x, axis_y, np.zeros(len(x)), weight, on_edge | (offset > SOLVED_FROM_RIM), missing)


thumb_edge_sheet = build_thumb_edge_sheet()


def slope_flat(Q, z):
    """Height of the flat at the points Q. z is the top's height there."""
    x, y = Q.T
    offset = slope_edge_offset(Q)
    keep = smootherstep((offset - RISE_CHORD + 1.0) / (FLAT_REACH + 2.0 - RISE_CHORD))
    keep = np.maximum(keep, smootherstep((y - rise_full_y - 1.1) / 1.4) * (offset > 5))
    return flat_sheet.ev(y, x) + thumb_edge_sheet.ev(y, x) + (z - top_spline.ev(y, x)) * keep


# ---- the corner between B, c5r2 and c6r2
# past c6r2's front edge, the plate's plane falls by slope * t + curve * t^2. Without the inner column there is no
# such corner: B and c5r2 are then the well's inner side, with a wall beside them (see "without the inner column").
COLUMN_END_CURVE = setting('BSC2', 0.16)
COLUMN_END_SLOPE = setting('BSC1', 0.0)
COLUMN_MELT = setting('BSCK', 1.3)  # round between the column's end and the slope
CORNER_RADIUS = setting('BSHR', 3.4)
if INNER_COLUMN:
    corner_x, corner_y = (plate_corners('c5r3')[2] + plate_corners('c6r2')[0]) / 2


def corner_weight(Q):
    """1 in the middle of the corner, falling to 0 at CORNER_RADIUS (0 everywhere without the inner column)."""
    weight = np.zeros(len(Q))
    if INNER_COLUMN:
        distance = np.hypot(Q[:, 0] - corner_x, Q[:, 1] - corner_y)
        weight = 1 - smootherstep((distance - CORNER_RADIUS * 0.5) / (CORNER_RADIUS * 0.5))
    return weight


def column_end(Q):
    """The plate of c6r2, continued past its front edge and curving down."""
    t = np.maximum(c6r2_front_y - Q[:, 1], 0)
    return plate_z(KEY['c6r2'], Q.T) - COLUMN_END_SLOPE * t - COLUMN_END_CURVE * t * t


def corner_low_side(Q):
    """The low side of the corner: B's plate, changing gradually into c5r2's."""
    x, y = Q.T
    b_back_y, c5r2_front_y = plate_corners('c5r3')[2][1], plate_corners('c5r2')[1][1]
    b_edge_z = b_plate_z(np.c_[x, np.full(len(x), b_back_y)])
    c5r2_edge_z = plate_z(KEY['c5r2'], np.c_[x, np.full(len(x), c5r2_front_y)].T)
    across = smoothstep(np.clip((y - b_back_y) / (c5r2_front_y - b_back_y), 0, 1))
    gap_z = b_edge_z + (c5r2_edge_z - b_edge_z) * across
    c5r2_z = plate_z(KEY['c5r2'], Q.T)
    return np.where(y <= b_back_y, b_plate_z(Q), np.where(y >= c5r2_front_y, c5r2_z, gap_z))


def slope_landing(Q, slope):
    """The slope landing on the low side (B's plate, changing into c5r2's), rounded by LANDING_ROUND."""
    return soft_max(slope, np.minimum(corner_low_side(Q), slope + 1.0), LANDING_ROUND)


def slope_with_nose(Q, slope):
    """The slope, the low side and the end of column c6, as one surface."""
    low, column = corner_low_side(Q), column_end(Q)
    melt = np.maximum(COLUMN_MELT * smootherstep((column - low + 1.2) / 1.6), 0.02)
    return soft_max(slope_landing(Q, slope), column, melt)


# The corner itself is a sheet, pulled toward a rough shape. In that shape the step between c5 and
# c6 goes on past the end of the column and gets lower and lower.
END_FALL = setting('BSEG', 0.62)
END_FALL_ROUND = setting('BSER', 0.3)
END_FALL_WIDTH = setting('BSEW', 3.0)
GUIDE_MELT = setting('BSEK', 0.9)
FAIR_LENGTH = setting('BSFL', 0.2)  # the larger, the more the sheet smooths its rough shape


def find_c6r2_lip_y():
    """y of the opening's edge in front of c6r2. Column c6 is level up to there."""
    from_corner = rim_points - c6r2_front_left
    beside = (np.abs(rim_points[:, 0] - c6r2_front_left[0] - 2.5) < 0.8) & (
        np.abs(from_corner[:, 1]) < 2.5
    )
    if not beside.any():
        nearest = np.min(np.linalg.norm(from_corner[:, :2], axis=1))
        # Between this edge and the thumb keys' opening the top is a strip that ends in a round beside B. When the
        # strip is narrow, its round end reaches past the place where this edge is looked for.
        sys.exit(
            "the opening's edge in front of c6r2 is not found beside its corner: the top between it and the thumb "
            "keys' opening is narrow there and ends in a round %.1f mm from the corner. Set a larger "
            'layout.well_column_gap or a smaller layout.thumb_key_size' % nearest
        )
    return np.median(rim_points[beside, 1])


if INNER_COLUMN:
    c6r2_front_left = plate_corners('c6r2')[0]
    c6r2_lip_y = find_c6r2_lip_y()


def falling_column(Q):
    t = np.maximum(c6r2_lip_y - Q[:, 1], 0)
    w = 1 - smootherstep((Q[:, 0] - c6r2_front_left[0]) / END_FALL_WIDTH)
    fall = w * END_FALL * t * t / (t + END_FALL_ROUND)
    return plate_z(KEY['c6r2'], Q.T) - fall - (1 - w) * COLUMN_END_CURVE * t * t


def step_share(Q):
    """Where a point is between column c5 (0) and c6 (1), in x."""
    middle_x = (plate_corners('c5r2')[1][0] + plate_corners('c6r2')[0][0]) / 2
    return smootherstep((Q[:, 0] - middle_x) / 0.7 + 0.65)


def corner_guide(Q, step_height_share, low=None):
    """The corner's rough shape. The share says where each point is between c5 and c6."""
    low = corner_low_side(Q) if low is None else low
    slope = slope_plane(Q)[0]
    column = soft_max(falling_column(Q), low, 0.25)
    melt = np.maximum(
        GUIDE_MELT * step_height_share * smootherstep((slope - low + 0.6) / 0.9), 0.02
    )
    return soft_max(
        soft_max(slope, low, LANDING_ROUND), low + (column - low) * step_height_share, melt
    )


def fair_corner(guide, given, step=0.07, length_share=None):
    """The corner as a sheet.

    guide(Q)          the rough shape that it is pulled toward
    given(Q)          (mask, z): points where it must have a given height
    length_share(Q)   a factor for FAIR_LENGTH
    """
    reach = CORNER_RADIUS
    axis_x = np.arange(corner_x - reach - 0.5, corner_x + reach + 0.5, step)
    axis_y = np.arange(corner_y - reach - 0.5, corner_y + reach + 0.5, step)
    Q = grid_points(axis_x, axis_y)
    guide_z = guide(Q)
    pinned, pinned_z = given(Q)
    share = np.ones(len(Q)) if length_share is None else np.maximum(length_share(Q), 0.15)
    weight = (step / (FAIR_LENGTH * share)) ** 4
    return thin_plate(axis_x, axis_y, guide_z, weight, pinned, pinned_z)


def corner_plates(Q):
    """Which points are on the plates around the corner, and their heights."""
    on_plate, z = np.zeros(len(Q), bool), np.zeros(len(Q))
    for key_id in ('c5r3', 'c5r2', 'c6r2'):
        inside = shapely.contains_xy(Polygon(plate_corners(key_id)), Q[:, 0], Q[:, 1])
        on_plate |= inside
        z[inside] = plate_z(KEY[key_id], Q[inside].T)
    return on_plate, z


if INNER_COLUMN:
    corner_sheet = fair_corner(lambda Q: corner_guide(Q, step_share(Q)), corner_plates)


# ---- the surface as a whole
def b_slope_deck(Q):
    """The shape for the floor: the slope turns over onto U2's plate."""
    slope, gradient = slope_plane(Q)
    return soft_min(slope, u2_plate_z(Q), np.maximum(gradient + 0.07, 0.05) * EDGE_ROUND / 2)


def slope_and_flat(Q, z):
    slope, gradient = slope_plane(Q)
    offset = slope_edge_offset(Q)
    low = np.where(offset < 0, slope_with_nose(Q, slope), slope)
    flat = slope_flat(Q, z)
    edge = soft_min(low, flat, np.maximum(gradient, 0.05) * EDGE_ROUND / 2)
    return np.where(offset < 11.0, edge, flat)


def b_slope_floor(Q):
    """The floor under the slope's lips: on B's side of the edge the slope landing on B's plate, as the top does there;
    beside U2 the slope turning over onto U2's plate (b_slope_deck)."""
    deck = b_slope_deck(Q)
    return np.where(slope_edge_offset(Q) < 0, slope_landing(Q, deck), deck)


def b_slope_top(Q, z):
    """The top near B, at the points Q, before its edges are rounded. z is the solved top there."""
    top = np.array(slope_and_flat(Q, z), float)
    weight = corner_weight(Q) * (slope_edge_offset(Q) < 0)
    near = weight > 0
    if near.any():
        top[near] += weight[near] * (corner_sheet.ev(Q[near, 1], Q[near, 0]) - top[near])
    return top


# ---- without the inner column
# Then no plate stands between B and the thumbs that the top would have to come down to: the lip runs as one line beside
# T, G and B, around the corner and on behind the thumbs, and the solved top fills the surface from that line.
if not INNER_COLUMN:

    def b_slope_top(Q, z):
        """The top near B, at the points Q: the solved top."""
        return np.array(z, float)


# a little smaller, so that points exactly on the opening's edge count as outside
opening_inside = joined_opening.buffer(-0.02)
shapely.prepare(opening_inside)


def in_b_slope(Q):
    """Which points are in the area near B, outside the opening."""
    offset = slope_edge_offset(Q)
    return (
        (Q[:, 0] > 43)
        & (offset < SOLVED_FROM_RIM + 1)
        & (Q[:, 1] > np.where(offset < FLAT_REACH, 3, 0))
        & (Q[:, 1] < 21)
        & ~shapely.contains_xy(opening_inside, Q[:, 0], Q[:, 1])
    )


# ---------------------------------------------------------------- the lip in front of c6r2
# A small correction that lets the lip in front of c6r2 and the top behind it run into each other
# evenly. Without the inner column there is no such lip, and no correction.
EASE_BACK = setting('C6EB', 8.6)
EASE_STIFFNESS = setting('C6EL', 5.0)
EASE_EDGE = setting('C6ES', 5.0)
EASE_REACH_X = setting('C6EX', 20.0)


def build_c6_ease(step=0.25):
    """Work out the correction. Returns it as a spline, with the box (x0, x1, y0, y1) that it
    covers.

    The correction is a table of heights to add to the surface. Two things are asked of it, each as
    a list of numbers (matrix times heights) that should all be near 0: that surface + correction
    keeps an even curvature along y ("steady"), and that the correction itself hardly bends
    ("bending"). The least sum of squares of all those numbers is one system of linear equations,
    which spsolve solves; where the surface must stay, the correction is pinned at 0.
    """
    c6_x, c6_y = c6r2_front_inner[:2]
    back_y = c6_y + EASE_BACK
    axis_x = np.arange(u2_back_corner[0] - 2, c6_x + EASE_REACH_X + 3, step)
    axis_y = np.arange(u2_back_corner[1] - 3, back_y + 5, step)
    Q = grid_points(axis_x, axis_y)
    x, y = Q.T
    offset = slope_edge_offset(Q)
    on_flat = (y < 21) & (offset < SOLVED_FROM_RIM + 1)
    z = np.where(on_flat, flat_sheet.ev(y, x), top_spline.ev(y, x))
    pinned = (
        (y > back_y)
        | (offset < EASE_EDGE) & (y < c6_y - 1)
        | (x > c6_x + EASE_REACH_X)
        | (y < u2_back_corner[1] + 1.1)
        | (x < c6_x - 6) & (y > c6_y)
    )
    I = np.arange(len(Q)).reshape(len(axis_y), len(axis_x))  # number of each grid point
    outside = ~shapely.contains_xy(joined_opening, x, y)[I]
    # third difference: how much the curvature changes over four points in a row along y
    all_four = outside[:-3] & outside[1:-2] & outside[2:-1] & outside[3:]
    third = stencil([(I[:-3], -1), (I[1:-2], 3), (I[2:-1], -3), (I[3:], 1)], len(Q))
    steady = sparse.diags(all_four.ravel() * EASE_STIFFNESS / step) @ third
    bending = sparse.vstack(
        [second_difference_x(I), twist_difference(I), second_difference_y(I, 0.3)]
    )
    matrix = (steady.T @ steady + bending.T @ bending + sparse.eye(len(Q)) * 1e-10).tocsr()
    free = ~pinned
    correction = np.zeros(len(Q))
    correction[free] = spsolve(matrix[free][:, free].tocsc(), -(steady.T @ (steady @ z))[free])
    box = (axis_x[0], axis_x[-1], axis_y[0], axis_y[-1])
    return RectBivariateSpline(axis_y, axis_x, correction.reshape(I.shape)), box


if INNER_COLUMN:
    c6_ease_sheet, c6_ease_box = build_c6_ease()


def c6_lip_ease(Q):
    """The correction at the points Q. It is 0 inside the opening."""
    correction = np.zeros(len(Q))
    if INNER_COLUMN:
        left, right, front, back = c6_ease_box
        covered = (Q[:, 0] > left) & (Q[:, 0] < right) & (Q[:, 1] > front) & (Q[:, 1] < back)
        covered[covered] = ~shapely.contains_xy(opening_inside, *Q[covered].T)
        correction[covered] = c6_ease_sheet.ev(Q[covered, 1], Q[covered, 0])
    return correction


# ---------------------------------------------------------------- the corner outside N
# Outside the thumbs' front outer corner (N's), between the lip in front of the thumbs, the strip beside N, the case's
# side and the palm rest's cut, the top comes from two ways at once: across from the top in front of the thumbs and
# forward from the strip beside N. The fall, the lip's round and the solve each turn around the corner on their own
# (the round from 7 mm wide in front to 13 beside N), and where they met they left a bump and a fan of streaks. So the
# corner is one sheet of its own, pinned to the top all around it: the one whose bend changes least (steady_sheet), so
# it takes on the top's height, slope and bend at its edges and passes evenly from one to the other. It keeps
# CORNER_BLEND_FROM clear of the opening, where the lip's round is its own, and clear of the outline's round.
# The corner falls farther than the top in front of the thumbs (the palm lies lower toward the case's side), so where
# the sheet ended at the cut it came down steeper and met the palm rest where the palm is at its flattest: a flat spot
# just in front of the cut, steeper all around it, that looked like a dip. So on its two open sides, toward the palm,
# it reaches on by the room the fall in front of the thumbs has (THUMB_FALL): past the cut onto the palm rest, and in
# front of N toward the other thumbs. There the fall carries on into the palm rest's slope, with no flat spot.
CORNER_BLEND_BAND = THUMB_BAND  # how far around the corner, behind the thumbs' front and in from their side, it begins
CORNER_BLEND_FROM = 1.0  # how far it keeps clear of the opening
CORNER_BLEND_ON = THUMB_FALL  # how much farther it reaches past the cut and in front of N


def rounded_top(xy):
    """The top with its edges rounded, at plan points: as the fine grid's (below)."""
    points = shapely.points(xy[:, 0], xy[:, 1])
    z = palm_owned(xy, top_spline.ev(xy[:, 1], xy[:, 0]))
    lip = roll(shapely.distance(joined_opening, points), lip_radius(xy), OPENING_ROUND)
    return z - roll(shapely.distance(case_outline.exterior, points), OUTER_ROUND) - lip * rim_lip_share[
        rim_tree.query(xy)[1]
    ]


def into_thumb_corner(xy):
    """How far plan points are inside the corner's sheet, from its nearest edge (below 0: outside it)."""
    points = shapely.points(xy[:, 0], xy[:, 1])
    inside = np.minimum.reduce([
        thumb_front_at - xy @ thumb_side_dir + CORNER_BLEND_BAND,  # in front of the thumbs' front edge
        xy @ thumb_side_normal - thumb_side_at + CORNER_BLEND_BAND + CORNER_BLEND_ON,  # out from their outer side
        xy[:, 1] - nearest_seam_y + CORNER_BLEND_ON,  # past the cut, on the palm rest
        shapely.distance(joined_opening, points) - CORNER_BLEND_FROM,
        shapely.distance(case_outline.exterior, points) - OUTER_ROUND,
    ])
    return np.where(shapely.contains_xy(case_outline, xy[:, 0], xy[:, 1]), inside, -1.0)


def build_thumb_corner(step=0.1):
    """The corner's sheet. Returns it as a spline, with the box (x0, x1, y0, y1) that it covers."""
    corner = thumb_front_at * thumb_side_dir + thumb_side_at * thumb_side_normal
    # all of it, and CORNER_BLEND_BAND of the top around it; its front inner corner is on the palm rest, in front of N
    reach = 2 * CORNER_BLEND_BAND
    front = nearest_seam_y - CORNER_BLEND_ON
    inner = thumb_side_at - CORNER_BLEND_BAND - CORNER_BLEND_ON
    left = (inner - front * thumb_side_normal[1]) / thumb_side_normal[0]
    box = shapely.box(left - reach, front - reach, corner[0] + 40, corner[1] + reach).intersection(
        case_outline.buffer(reach)
    ).bounds
    axis_x, axis_y = np.arange(box[0], box[2], step), np.arange(box[1], box[3], step)
    Q = grid_points(axis_x, axis_y)
    inside = into_thumb_corner(Q)
    owned = inside > 0
    z = rounded_top(Q)
    return steady_sheet(axis_x, axis_y, ~owned, z), (axis_x[0], axis_x[-1], axis_y[0], axis_y[-1])


thumb_corner_sheet, thumb_corner_box = build_thumb_corner()


def thumb_corner_blend(xy):
    """What the corner's sheet adds to the top at plan points (0 outside it). It is taken at the points themselves, not
    from a table: at the cut, which the sheet runs across, the top steps to the palm rest's height, and a table of the
    difference would carry that step into a ridge along the cut."""
    left, right, front, back = thumb_corner_box
    added = np.zeros(len(xy))
    covered = np.flatnonzero((xy[:, 0] > left) & (xy[:, 0] < right) & (xy[:, 1] > front) & (xy[:, 1] < back))
    covered = covered[into_thumb_corner(xy[covered]) > 0]
    added[covered] = thumb_corner_sheet.ev(xy[covered, 1], xy[covered, 0]) - rounded_top(xy[covered])
    return added


# ---------------------------------------------------------------- rounded edges
# Near B, the lip is rounded only as far as the wall below it is high enough, and not at all where
# it is level with the floor. Beside U2 the wall grows as the slope climbs from the floor, where it lands at U2's back
# corner, to the flat: there the lip keeps the share of its round that the slope has climbed of that whole height (or
# of the round's depth, where the flat is lower than that). So the round grows evenly along the rim with the slope,
# from nothing at the corner to the whole round where the flat begins, and leaves the same share of the wall below it.
SLOPE_RING_REACH = setting('BSE', 9.0)  # rim points up to this edge offset belong to the area near B


def beside_b_slope(Q):
    """Points near B, on both sides of the opening's edge."""
    return (
        (Q[:, 0] > 43)
        & (slope_edge_offset(Q) < SLOPE_RING_REACH + 1)
        & (Q[:, 1] > 3)
        & (Q[:, 1] < 21)
    )


rim_at_b_slope = beside_b_slope(rim_points)


def find_ring_roll_share():
    """How much of its round the lip keeps at each rim point: 0 to 1."""
    offset = slope_edge_offset(rim_points)
    solved = top_spline.ev(rim_points[:, 1], rim_points[:, 0])
    top = b_slope_top(rim_points, solved)
    floor = b_slope_floor(rim_points)
    wall_by_u2 = np.maximum(top - floor, 0)
    full_by_u2 = np.maximum(slope_flat(rim_points, solved) - floor, max(OPENING_ROUND, 1e-6))
    if INNER_COLUMN:
        floor_by_b = np.maximum(column_end(rim_points), b_plate_z(rim_points))
        wall_by_c6 = smootherstep((rim_points[:, 1] - 16.5) / 2.0) * (top - floor_by_b - 0.2)
        full_wall = 9.0  # high enough for any round
        by_u2 = rim_points[:, 1] < 12
        wall = np.where(by_u2, wall_by_u2, np.where(offset > 0, full_wall, wall_by_c6))
        full = np.where(by_u2, full_by_u2, max(OPENING_ROUND, 1e-6))
    else:
        # the wall below the lip is high enough for the whole round all along
        by_u2 = np.full(len(rim_points), True)
        wall, full = wall_by_u2, max(OPENING_ROUND, 1e-6)
    share = np.where(rim_at_b_slope, np.clip(wall / full, 0, 1), 1.0)
    fade = smootherstep((SLOPE_RING_REACH + 1 - offset) / 2.0)
    share = 1 - (1 - share) * np.where(rim_at_b_slope, fade, 0)
    share = share * (1 - corner_weight(rim_points))
    # the wall that the round leaves below it beside U2, where it doesn't take all of it (stage 09: the floor meets the
    # shell's rounded edge only where it takes all of it)
    wall_left = np.where(rim_at_b_slope & by_u2, np.maximum(wall_by_u2 - share * OPENING_ROUND, 0), 0)
    return share, wall_left


rim_round_share, rim_wall_left = find_ring_roll_share()

slope_cells = in_b_slope(fine_xy).reshape(fine_grid_x.shape)
slope_cell_xy = fine_xy[slope_cells.ravel()]
top_z[slope_cells] = b_slope_top(slope_cell_xy, top_z[slope_cells])
top_z += c6_lip_ease(fine_xy).reshape(fine_grid_x.shape)
top_z += thumb_corner_blend(fine_xy).reshape(fine_grid_x.shape)
cell_roll_share = rim_lip_share[rim_tree.query(fine_xy)[1]].reshape(fine_grid_x.shape)
cell_roll_share[slope_cells] = np.minimum(
    cell_roll_share[slope_cells], rim_round_share[rim_tree.query(slope_cell_xy)[1]]
)
cell_lip_radius = lip_radius(fine_xy).reshape(fine_grid_x.shape)
top_z = np.maximum(
    top_z - roll(outline_dist, OUTER_ROUND) - roll(opening_dist, cell_lip_radius, OPENING_ROUND) * cell_roll_share,
    1.0,
)
in_outline_fine = shapely.contains_xy(case_outline, fine_xy[:, 0], fine_xy[:, 1]).reshape(
    fine_grid_x.shape
)


# The top's cells are measured as stage 13 measures them. Any shortfall left is where the top's height is held by its
# own rule (a lip, the palm, the shelf, the bridge), which the solve does not raise.
def part_top(extra):
    """The height that the top keeps above to stay each part's cover + extra from it, on the fine grid (-1000: no
    part near or not on the top)."""
    row = np.clip(np.rint((board_points[:, 1] - fine_y[0]) / FINE_STEP), 0, len(fine_y) - 1).astype(int)
    column = np.clip(np.rint((board_points[:, 0] - fine_x[0]) / FINE_STEP), 0, len(fine_x) - 1).astype(int)
    highest = np.full(top_z.shape, -1e3)
    np.maximum.at(highest, (row, column), board_points[:, 2] + board_covers)
    # only the squares that a part may come near enough are measured exactly
    spread = 2 * int(np.ceil((board_covers.max() + extra) / FINE_STEP)) + 3
    near = (maximum_filter(highest, size=spread) + extra > top_z) & in_outline_fine & (opening_dist > 0)
    least = np.full(top_z.shape, -1e3)
    least[near] = np.maximum(part_clearance(np.c_[fine_grid_x[near], fine_grid_y[near]], extra), -1e3)
    return least


top_short_by = part_top(PART_COVER) - top_z
if top_short_by.max() > 0:
    worst = np.unravel_index(np.argmax(top_short_by), top_short_by.shape)
    worst_xy = np.array([fine_grid_x[worst], fine_grid_y[worst]])
    worst_key = min(KEYS, key=lambda key: np.linalg.norm(key['M'][:2, 3] - worst_xy))['id']
    sys.exit(
        'the board under %s comes %.2f mm closer to the case\'s top than case.skin_min and its clearance allow, at'
        ' (%.1f, %.1f), where the top\'s height is set by a lip, the palm, the shelf or the bridge (settings that move'
        ' it: %s)'
        % (worst_key, top_short_by.max(), *worst_xy, part_movers([worst_key]))
    )


# ---------------------------------------------------------------- is there room for the display window?
def off_shelf(column_x):
    """How far the top is from the shelf's plane, along y at the column of the fine grid nearest to x."""
    column = int(np.argmin(np.abs(fine_x - column_x)))
    plane = SHELF_PLANE[0] + SHELF_PLANE[1] * fine_x[column] + SHELF_PLANE[2] * fine_y
    return np.where(in_outline_fine[:, column], np.abs(top_z[:, column] - plane), np.inf)


def window_middle(margin):
    """x and y of the window's middle, at this distance from the wall's rounded edge: in y, the middle of
    the flat shelf, but beside the straight wall.
    """
    x = window_wall_x - OUTER_ROUND - margin - WINDOW_HALF_W
    is_flat = (off_shelf(x) < 0.02) & (fine_y > 0) & (fine_y < shelf_level_y + SHELF_LEVEL_ROUND)
    y = 0.5 * (window_first_y + window_last_y)
    if is_flat.any():
        flat_y = fine_y[is_flat]
        y = 0.5 * ((float(flat_y.min()) - FINE_STEP / 2) + (float(flat_y.max()) + FINE_STEP / 2))
        y = float(np.clip(y, window_first_y, window_last_y))
    return x, y


def window_fits(margin):
    """Is the top flat under all of the window and its chamfer and 2 mm beside it, toward the keys? And is
    the display's board, 12 mm wide, clear of the wall inside?
    """
    x, y = window_middle(margin)
    beside = np.abs(fine_y - y) <= window_half_y + WINDOW_CHAMFER
    half = WINDOW_HALF_W + WINDOW_CHAMFER
    columns = np.linspace(x - half - 2, x + half, int((2 * half + 2) / FINE_STEP) + 2)
    is_flat = all((off_shelf(column)[beside] < WINDOW_FLAT).all() for column in columns)
    board_edge = OUTER_ROUND + margin + WINDOW_HALF_W - 12.0 / 2 - setting('OLED_PC', 0.3)
    return is_flat and board_edge >= OUTER_WALL_T


if HAS_DISPLAY and not window_fits(WINDOW_TO_EDGE):
    fitting = [m for m in np.arange(0, 400) / 10 if window_fits(m)]
    if not fitting:
        fix = 'display_window must be false'
    elif WINDOW_TO_EDGE < fitting[0]:
        fix = 'it must be at least %.1f' % (fitting[0] + OUTER_ROUND)
    else:
        fix = 'it must be at most %.1f' % (fitting[-1] + OUTER_ROUND)
    sys.exit(
        'case.display_wall_margin is %g: no room for the display window there; %s'
        % (WINDOW_TO_EDGE + OUTER_ROUND, fix)
    )
window_centre = window_middle(WINDOW_TO_EDGE)
