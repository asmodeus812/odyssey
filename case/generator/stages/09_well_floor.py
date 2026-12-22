"""Stage 09: the floor that the keys sit on, and the holes for the switches.

The floor is a mesh of triangles:
  1. Each key has a flat plate around its switch. Where two plates come too close, the higher one is
     cut back.
  2. Where two columns differ in height, a step stands between them (stage 03). Its rounds are made
     to fit the space here.
  3. The rest is the "free floor": the smoothest surface between plates and steps that stays below
     the keycaps and its cover above the parts (BOARD_COVER, BEND_COVER).
  4. Near the B key, it continues the slope of stage 07, so that the floor and the case's top meet
     without an edge.
The body is then the shell with this floor, minus the holes for the switches, plus their holders.

A step S is a dict of arrays with a value per station, a point along the step. At a station, s is
the distance across the step, from the high column toward the low one:
  P, N, D            the station's position, the direction across the step, and the one along it
  hi, lo, kh, kl     the high and low column, and their keys
  valid, band, ext   is the station used; is it behind the number row; was it added to extend the
                     step
  zH0, gH            the high plate: its height at s = 0, and its slope
  zLw, gL            the low plate: its height at s = w, and its slope
  st, w              s of the face's top, and of the low plate's edge
  lam                how much the face leans: mm out per mm down
  rT, rB             radius of the round at the face's top and at its foot
  a1, s0, e          s where the top round starts, where the mesh points start, and of the high
                     plate's edge

Takes:    the openings, the rim and the keys; STEPS and its helpers (03); shell, prism, top_height
          (08); the B slope surface and rest_on_limits (07).
Provides: floor_xy, floor_triangles, floor_heights
                                    the floor mesh: plan vertices, triangles, heights
          plate_footprints          plan outlines of the plates
          FLOOR_REACH               how far the floor reaches past the openings
          shell, body               the shell with the floor; the case body
          switch_cavities, holders  the cavities cut from the body; the switch holders
"""

import pickle
import tempfile

import build123d as bd
import matplotlib.tri as mtri
from edgeband import constrained_delaunay, keep_inside, sample_ring
from scipy.interpolate import PchipInterpolator
import envelopes  # the keys' solids (case/source/layout, on the path case_keys sets): what the case removes for a key

FLOOR_REACH = setting('FLB', 1.5)  # the floor goes on this far past the edge of the openings
MIN_PLATE_GAP = setting('WMIN', 0.1)
CAP_MARGIN = setting('CAPMARG', 0.05)  # floor and plates stay this far below a keycap's space
MESH_STEP = setting('SRES', 0.2)
# between two plates closer than WALL_GAP, a slope steeper than WALL_DEGREES becomes a wall
WALL_GAP = setting('WALLGAP', 2.5)
WALL_DEGREES = setting('WALLDEG', 60)
WALL_SLOPE = np.tan(np.radians(WALL_DEGREES))
FILLET_WIDTH = setting('WF', 1.5)  # the floor bends into the plates over this width,
FILLET_GAP_SHARE = setting('FK', 0.45)  # or over this share of the gap between them, if that is less
# Surfaces that end at the opening's wall reach this far into it. "The shell with the floor in it",
# below, says why.
WALL_EPSILON = setting('EPSW', 0.05)
SWITCH_ROOM_WALL = setting('SWRW', 1.3)  # see switch_rooms
REST_INSET = 0.1  # mm: the board's rests (with_rests) stay this far off the switch's hole,
REST_FAR, REST_HALF = 8.6, 7.3  # reach this far sideways from the key's middle, and this far to the front and back
HOLDER_IDS = [kid for kid in holders_meta['ids'] if kid in KEY]  # the keys of the holders, in their order
PLATE_CUT = 0.01  # mm: a switch's cavity goes on this far above its plate, through it

floor_domain = unary_union([main_opening, joined_opening]).buffer(FLOOR_REACH, join_style=1)
if floor_domain.geom_type != 'Polygon':
    sys.exit('well floor domain is not one polygon')
# fill its holes: the floor is cut to the openings later anyway
floor_domain = Polygon(floor_domain.exterior)


# ---------------------------------------------------------------- helpers
def in_region(region, xy):
    return shapely.contains_xy(region, xy[:, 0], xy[:, 1])


def xy_points(xy):
    return shapely.points(xy[:, 0], xy[:, 1])


def thinned(points, min_gap):
    """A mask that keeps points at least min_gap apart; of a close pair, the first."""
    keep = np.ones(len(points), bool)
    for i, j in sorted(cKDTree(points).query_pairs(min_gap)):
        if keep[i] and keep[j]:
            keep[j] = False
    return keep


def half_plane(g, h):
    """The side of a line where g . p <= h, as a big polygon."""
    big = 1e3
    g = np.asarray(g, float)
    length = np.linalg.norm(g)
    out = g / length
    along = np.array([-out[1], out[0]])
    p0 = h / length * out
    return Polygon(
        [
            p0 + big * along,
            p0 + big * along - big * out,
            p0 - big * along - big * out,
            p0 - big * along,
        ]
    )


# ---------------------------------------------------------------- plates
key_ids = [k['id'] for k in KEYS]


def plane_coefficients(key):
    """c0, c1, c2 of a key's plate plane z = c0 + c1 x + c2 y."""
    n = key['M'][:3, 2]
    c = key['M'][:3, 3]
    return np.array([c[2] + (n[0] * c[0] + n[1] * c[1]) / n[2], -n[0] / n[2], -n[1] / n[2]])


plate_planes = np.array([plane_coefficients(k) for k in KEYS])


def plane_z(key_index, xy):
    """Height of a key's plate, extended as a plane, at some points. One key, or one per point."""
    c = plate_planes[key_index]
    return c[..., 0] + c[..., 1] * xy[..., 0] + c[..., 2] * xy[..., 1]


def plate_footprint(key):
    """The outline of a key's whole plate, seen from above."""
    hy = 9.0 * key['u']
    left = -9 - U2_EXTENSION if key['id'] == 'U2' else -9
    corners = np.array([[left, -hy, 0], [9, -hy, 0], [9, hy, 0], [left, hy, 0]])
    return orient(Polygon((np.c_[corners, np.ones(4)] @ key['M'].T)[:, :2]), 1.0)


plate_footprints = [plate_footprint(k) for k in KEYS]


def below_plate(low, high):
    """The side of a line on which plate `low` is below plate `high`."""
    d = plate_planes[low] - plate_planes[high]
    if np.linalg.norm(d[1:]) >= 1e-9:
        region = half_plane(d[1:], -d[0])
    elif d[0] < 0:
        region = shapely.box(-1e3, -1e3, 1e3, 1e3)
    else:
        region = Polygon()
    return region


def plane_inside_cap(cap, plate, margin):
    """Where the plane of one key's plate passes through another key's cap, seen from above."""
    key = KEYS[cap]
    to_key = key['M'][:3, :3].T
    gradient = to_key @ np.array([[1, 0], [0, 1], [plate_planes[plate, 1], plate_planes[plate, 2]]])
    base = to_key @ (np.array([0, 0, plate_planes[plate, 0]]) - key['M'][:3, 3])
    region = plate_footprints[plate].buffer(30)
    for normal, offset in zip(*cap_planes(key, margin)):
        g, b = normal @ gradient, normal @ base + offset
        if np.linalg.norm(g) >= 1e-12:
            region = region.intersection(half_plane(g, -b))
        elif b > 0:
            region = Polygon()
    return region


def clip_plate(index):
    """A key's plate, less what it loses to lower neighbours.

    Where two plates are too close, the higher one is cut back, so that one straight wall fits
    between them. It is also cut where it would be in the way of a lower key's tilted cap.
    """
    region = plate_footprints[index].intersection(floor_domain)

    def cut(loss):
        nonlocal region
        if region.intersects(loss) and region.intersection(loss).area > 1e-9:
            region = region.difference(loss)

    for other in range(len(KEYS)):
        distance = (
            plate_footprints[other].distance(plate_footprints[index]) if other != index else np.inf
        )
        if distance < MIN_PLATE_GAP:
            grown = plate_footprints[other].buffer(MIN_PLATE_GAP, join_style=2)
            cut(grown.intersection(below_plate(other, index)))
        if distance < 3.0:
            cut(plane_inside_cap(other, index, CAP_MARGIN))
    return orient(largest_polygon(region), 1.0)


plate_regions = [clip_plate(i) for i in range(len(KEYS))]


def plate_distances(xy):
    """Distance from each plate to each point (inf if over 6 mm)."""
    distances = np.full((len(KEYS), len(xy)), np.inf)
    points = xy_points(xy)
    for i, region in enumerate(plate_regions):
        left, front, right, back = region.bounds
        near = (xy[:, 0] > left - 6) & (xy[:, 0] < right + 6)
        near &= (xy[:, 1] > front - 6) & (xy[:, 1] < back + 6)
        distances[i, near] = shapely.distance(region, points[near])
    return distances


def two_nearest(distances):
    """The nearest and second nearest plate to each point, and the distances."""
    first, second = np.argsort(distances, 0)[:2]
    column = np.arange(distances.shape[1])
    return first, second, distances[first, column], distances[second, column]


# ---------------------------------------------------------------- keycap space
def cap_box_crossing(key, xy, margin, low=1.0):
    """Where a vertical line through each point crosses the space of a key's cap (cap_planes: margin, low).

    Returns the z where it enters, the z where it leaves (lower if it misses), and the entry z through its
    sides across the key, along it, and its bottom: the sides whose normals point most along the key's x, y and z.
    """
    axes = key['M'][:3, :3]
    start = (np.c_[xy, np.zeros(len(xy))] - key['M'][:3, 3]) @ axes
    enters, leaves = np.full(len(xy), -np.inf), np.full(len(xy), np.inf)
    side_entries = [np.full(len(xy), -np.inf) for _ in range(3)]
    for normal, offset in zip(*cap_planes(key, margin, low)):
        climb, level = normal @ axes[2], start @ normal + offset  # inside where level + z * climb <= 0
        if abs(climb) < 1e-9:
            enters[level > 0] = np.inf
        elif climb < 0:
            axis = int(np.argmax(np.abs(normal)))
            side_entries[axis] = np.maximum(side_entries[axis], -level / climb)
            enters = np.maximum(enters, side_entries[axis])
        else:
            leaves = np.minimum(leaves, -level / climb)
    side_entries = [entry for entry in side_entries if np.isfinite(entry).all()]
    return enters, leaves, side_entries


def cap_bottom(xy, margin, low=1.0):
    """The lowest z at which a cap is above each point (inf: none)."""
    bottom = np.full(len(xy), np.inf)
    for key in KEYS:
        enters, leaves, _ = cap_box_crossing(key, xy, margin, low)
        hit = enters <= leaves
        bottom[hit] = np.minimum(bottom[hit], enters[hit])
    return bottom


# The space of a tilted cap has a sharp lower edge, and a floor right below it would have the same
# sharp line. So the edge is rounded off.
CAP_EDGE_ROUND = setting('CAPRB', 6.0)


def soft_cap_bottom(xy):
    """The same with rounded edges and some margin."""
    bottom = np.full(len(xy), np.inf)
    for key in KEYS:
        enters, leaves, side_entries = cap_box_crossing(key, xy, MESH_STEP)
        rounded = side_entries[0]
        for entry in side_entries[1:]:
            rounded = entry + hinge(rounded - entry, CAP_EDGE_ROUND / 2) - CAP_EDGE_ROUND / 8
        hit = enters <= leaves
        bottom[hit] = np.minimum(bottom[hit], np.minimum(rounded[hit], enters[hit]) - CAP_MARGIN)
    return bottom


# ---------------------------------------------------------------- steps: fitting the profile
def step_section(S):
    """section_geometry for all stations of a step."""
    return section_geometry(S['zH0'], S['gH'], S['zLw'], S['gL'], S['w'], S['st'], S['lam'])


def section_points(S, s):
    """The point at s across the step, for every station."""
    return S['P'] + s[:, None] * S['N']


def step_profile_points(S):
    """Points on the step's surface: position, height and station."""
    xy, z, station = [np.zeros((0, 2))], [np.zeros(0)], [np.zeros(0, int)]
    for i in np.nonzero(S['valid'])[0]:
        s = step_samples(S, i)
        if len(s):
            xy.append(S['P'][i] + s[:, None] * S['N'][i])
            z.append(step_profile(S, s, np.full(len(s), i)))
            station.append(np.full(len(s), i))
    return np.vstack(xy), np.concatenate(z), np.concatenate(station)


def find_high_plate_edge(S):
    """s of the high plate's edge at each station (nan: no plate there)."""
    high_plates = unary_union([plate_regions[key_ids.index(k)] for k in S['kh']])
    sections = shapely.linestrings(np.stack([S['P'] - 4.0 * S['N'], S['P'] + 1.5 * S['N']], 1))
    hits, station = shapely.get_coordinates(
        shapely.intersection(sections, high_plates), return_index=True
    )
    edge = np.full(len(S['P']), np.nan)
    if len(station):
        np.fmax.at(edge, station, ((hits - S['P'][station]) * S['N'][station]).sum(1))
    return np.where(S['band'] | (edge < -3.9), np.nan, edge)


def lower_band_to_case_top(S):
    """Behind the number row, keep the step below the case's top: lower it where it would stick out. Its top stays on
    its line in plan, which is the opening's edge there (stage 03, add_step_wall): the face hangs from the lip.
    """
    band = S['band']
    fit = np.nonzero(band & S['valid'] & ~S['ext'])[0]
    if len(fit) > 3:
        face_top = section_points(S, S['st'])
        origin, direction = face_top[fit[0]], S['D'][fit[0]]
        wall_top = rim_z[rim_tree.query(face_top[fit])[1]] - OPENING_ROUND
        along = (face_top[fit] - origin) @ direction
        line = np.polyfit(along, wall_top, 1)
        line[-1] -= max(np.max(np.polyval(line, along) - wall_top), 0.0) + 2 * STEP_EPSILON
        line_z = np.polyval(line, (face_top[band] - origin) @ direction)
        plane_top = S['zH0'][band] + S['gH'][band] * S['st'][band]
        drop = hinge(plane_top - line_z, BAND_DROP_ROUND)
        S['zH0'][band] -= drop
        S['dnb'] = np.zeros(len(S['st']))
        S['dnb'][band] = drop
        # how far the plate's top would stand above the line: it is lowered (drop > 0) above -BAND_DROP_ROUND
        S['lip_rise'] = np.full(len(S['st']), -np.inf)
        S['lip_rise'][band] = plane_top - line_z


def fit_step_rounds(S):
    """The radii of a step's two rounds, as stage 03 chose them (case_steps.shape_face, its top_round and foot_round),
    and where its mesh points start. Only what this stage knows changes them, and only toward more case: behind the
    number row, where the step was lowered to the case's top, its edge is the case's lip, which has a round already
    (no top round), and from where it leaves the lip its top round grows in (grown_from_lip); the foot round stays out
    of the caps' space (keep_step_below_caps); and a top round that starts just past the high plate's edge grows to
    start on it (snap_round_to_plate_edge).
    """
    top_z, foot_z, _, top_turn, foot_turn, top_run, _ = step_section(S)
    face_length = (top_z - foot_z) * np.sqrt(1 + S['lam'] ** 2)
    top_tan, foot_tan = np.tan(top_turn / 2), np.tan(foot_turn / 2)

    # > 0 where the step's edge is the case's lip: behind the number row, where the step was lowered (lip_rise) and
    # the plate half a mm beside its top is not 0.3 mm into the open well
    beside_top = xy_points(section_points(S, S['st'] - 0.5))
    into_well = shapely.distance(beside_top, joined_opening.boundary) * np.where(
        shapely.contains(joined_opening, beside_top), 1.0, -1.0
    )
    lip_rise = S.get('lip_rise', np.full(len(S['st']), -np.inf))
    on_lip = np.where(S['band'], np.minimum(0.3 - into_well, lip_rise + BAND_DROP_ROUND), -1.0)
    S['rT'] = grown_from_lip(S, np.clip(on_lip, -1.0, 1.0), S['top_round'], top_run)
    S['rB'] = np.minimum(S['foot_round'], case_steps.smooth_radius(STEP_RULE, S['rBcap'], S['valid']))
    max_top_r = np.minimum(
        np.maximum((face_length - S['rB'] * foot_tan) / np.maximum(top_tan, 1e-9), 0.0), S['top_room']
    )
    snap_round_to_plate_edge(S, top_run, max_top_r)
    S['a1'] = S['st'] - S['rT'] * top_run

    # The mesh points start just past the high plate's edge, which has points of its own. Without a
    # plate they start half a mm before the round.
    no_plate = S['band'] | ~np.isfinite(S['e'])
    start = np.where(no_plate, np.minimum(0.0, S['a1'] - 0.5), np.minimum(S['a1'], 0.0))
    S['s0'] = start + 0.5 * STATION_SPACING


def grown_from_lip(S, on_lip, top_round, top_run):
    """The top round's radius at each station: none where the step's edge is the case's lip (on_lip > 0), and from
    exactly where it leaves the lip (on_lip is 0 there, linear between two stations) it grows to top_round along the
    step, over the round's own length across it (top_round * top_run). It grows as t - sin(2 pi t) / 2 pi does: its
    bend grows from nothing and back, so the line where the round starts leaves the lip's line without a corner.

    Switched on at once, between two stations, the rounded and the sharp edge would meet the lip's wall a few
    microns apart and leave slivers in the solid.
    """
    edge = section_points(S, S['st'])
    along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(edge, axis=0), axis=1))]
    on = on_lip > 0
    i = np.nonzero(on[:-1] != on[1:])[0]  # the edge leaves the lip between stations i and i + 1
    leaves = along[i] + on_lip[i] / (on_lip[i] - on_lip[i + 1]) * (along[i + 1] - along[i])
    past = np.min(np.abs(along[:, None] - leaves[None, :]), axis=1, initial=np.inf)
    t = np.clip(past / np.maximum(top_round * top_run, 1e-9), 0.0, 1.0)
    share = np.where(t < 1.0, t - np.sin(2 * np.pi * t) / (2 * np.pi), 1.0)
    return np.where(on, 0.0, share * top_round)


def snap_round_to_plate_edge(S, top_run, max_top_r):
    """If the top round starts just past the high plate's edge, make it start exactly there: it grows, never shrinks
    (case_steps measured the face with the radius it chose). Where it starts just inside, cut_high_plates cuts the plate
    back to it.

    Otherwise several lines a few microns apart would leave slivers in the solid.
    """
    past_edge = S['st'] - S['rT'] * top_run - S['e']
    distance = np.maximum(past_edge, 0.0)
    target = np.clip(2.0 * (distance - STEP_EPSILON), 0.0, distance)
    change = np.where(
        np.isfinite(past_edge), (distance - target) / np.maximum(top_run, 1e-6), np.nan
    )
    in_rows = S['valid'] & ~S['band']
    at_plate = in_rows & np.isfinite(change)
    if at_plate.any():
        station = np.arange(len(S['st']))
        # between two keys, use the change of the stations around
        change = np.where(in_rows, np.interp(station, station[at_plate], change[at_plate]), 0.0)
        snapped = np.clip(S['rT'] + change, 0.0, np.maximum(max_top_r, S['rT']))
        S['rT'] = np.where(in_rows, snapped, S['rT'])


def keep_step_below_caps(S):
    """Shrink the foot round until no sample of the profile enters a cap space: the face itself keeps its gap to the
    caps (stage 03's cap_gap), but the foot round fills the corner below it.
    """
    S['rBcap'] = np.full(len(S['st']), STEP_ROUND)
    fit_step_rounds(S)
    half_mm = int(round(0.5 / STATION_SPACING))
    for _ in range(12):
        xy, z, station = step_profile_points(S)
        entering = np.zeros(len(S['st']), bool)
        if len(xy):
            bottom = cap_bottom(xy, S['cap_gap'][station])
            entering[station[z > bottom - CAP_MARGIN + 1e-6]] = True
        if not entering.any():
            break
        entering = np.convolve(entering.astype(float), np.ones(2 * half_mm + 1), 'same') > 0
        S['rBcap'] = np.where(entering & (S['rB'] > 0.05), S['rB'] * 0.6, S['rBcap'])
        fit_step_rounds(S)
    if entering.any():
        count = entering.sum()
        print('STEPS c%d|c%d: in a cap space at %d stations' % (S['hi'], S['lo'], count))


for S in STEPS:
    S['e'] = find_high_plate_edge(S)
for S in STEPS:
    if S['band'].any():
        lower_band_to_case_top(S)
    keep_step_below_caps(S)


# ---------------------------------------------------------------- steps: cutting the high plates
# If a step's top round starts within the high plate, the plate is cut back to there.
def section_quad(S, i, j):
    """The area to cut between two stations, from the round's start to just past the plate's edge.
    """
    return Polygon(
        [
            S['P'][i] + S['a1'][i] * S['N'][i],
            S['P'][j] + S['a1'][j] * S['N'][j],
            S['P'][j] + 0.5 * S['N'][j],
            S['P'][i] + 0.5 * S['N'][i],
        ]
    ).buffer(0)


def end_quad(S, i, direction):
    """The same past the last station, so that no corner of the plate is left over the round."""
    shift = STEP_ROUND * S['D'][i]
    inner = S['P'][i] + S['a1'][i] * S['N'][i]
    outer = S['P'][i] + 0.5 * S['N'][i]
    if direction < 0:
        corners = [inner, outer, outer - shift, inner - shift]
    else:
        corners = [inner, outer, outer + shift, inner + shift]
    return Polygon(corners).buffer(0)


def cut_high_plates(S):
    """Cut the high column's plates back where the step's top round starts inside them.

    The part cut off is the area between the sections of neighbouring stations.
    """
    plate_edge = np.where(np.isfinite(S['e']), S['e'], 0.0)
    inside = S['valid'] & ~S['band'] & (S['a1'] < plate_edge)
    if inside.any():
        station = np.nonzero(inside)[0]
        gap_after = np.diff(station) > 1  # where the numbers jump, a run of stations ends
        areas = [section_quad(S, i, j) for i, j in zip(station[:-1], station[1:]) if j == i + 1]
        areas += [end_quad(S, i, -1) for i in station[np.r_[True, gap_after]]]
        areas += [end_quad(S, i, 1) for i in station[np.r_[gap_after, True]]]
        cut = unary_union([a for a in areas if a.area > 1e-9])
        for key_id in S['kh']:
            i = key_ids.index(key_id)
            plate_regions[i] = orient(largest_polygon(plate_regions[i].difference(cut)), 1.0)


for S in STEPS:
    cut_high_plates(S)
all_plates = unary_union(plate_regions)

# ---------------------------------------------------------------- each key's own plate
# The hole for a switch and its holder must also keep out of what was cut from the plate, or they
# would stick out of the wall there.


def cleaned(region):
    """A region without its thinnest slivers."""
    return region.buffer(-1e-4, join_style=2).buffer(1e-4, join_style=2)


lost_strips = [
    cleaned(whole.difference(kept)) for whole, kept in zip(plate_footprints, plate_regions)
]


def own_plate(index, grow=0.0):
    """A key's plate, without what was cut from it, grown by `grow`.

    The cut reaches WALL_EPSILON into the plate. The plate then grows on every side, that one too, so
    that a holder (grown by WALL_EPSILON) reaches past the hole for its switch all round, and up to the
    cut but not into it. Were both to end at one edge, they would meet face to face and leave a film.
    Beside the plate, the cut reaches out through the grown edge. Grown only as far as the plate, it
    could leave a film of float noise along that edge, which would close the cut into a hole, and
    prism() fills holes.
    """
    footprint = plate_footprints[index]
    lost = lost_strips[index]
    plate = footprint
    if lost.area > 1e-6:
        plate = plate.difference(lost.buffer(WALL_EPSILON, join_style=2))
    if grow:
        plate = plate.buffer(grow, join_style=2)
    if grow and lost.area > 1e-6:
        beside = lost.buffer(WALL_EPSILON + grow, join_style=2).difference(footprint)
        plate = plate.difference(beside)
    return plate


# ---------------------------------------------------------------- rails behind the last row
# Behind the number row, the floor between two columns of equal height has nothing to hold its
# shape, and would sag into a notch. So the side edges of their plates are continued straight back.
# These lines are called rails here. Where the two edges run together, each rail stops short of the
# other, as it does at a plate or the floor's edge: past there they would cross.
rails = []  # (key index, points)
rail_strips = []  # areas between two rails that are a wall


def facing_corner(key_id, other_id):
    """For a rail: the key's index, where the rail starts, and its direction."""
    key = KEY[key_id]
    side = np.sign((KEY[other_id]['M'][:2, 3] - key['M'][:2, 3]) @ key['M'][:2, 0])
    hy = 9.0 * key['u']
    edge = key_to_world(key, np.array([[side * 9, hy, 0], [side * 9, -hy, 0]]))[:, :2]
    back, front = (edge[1], edge[0]) if edge[0, 1] < edge[1, 1] else (edge[0], edge[1])
    index = key_ids.index(key_id)
    corner = shapely.ops.nearest_points(plate_regions[index].exterior, Point(back))[0].coords[0]
    return index, np.asarray(corner), (back - front) / np.linalg.norm(back - front)


def rail_points(corner, direction):
    """Points from a corner straight back, as far as the free floor goes."""
    points = corner + np.arange(MESH_STEP, 8.0, MESH_STEP)[:, None] * direction
    free = in_region(floor_domain.buffer(-0.5 * MESH_STEP), points)
    free &= ~in_region(all_plates.buffer(0.5 * MESH_STEP), points)
    return points[np.cumprod(free).astype(bool)]


def short_of(rail, corner, other):
    """The rail up to where it comes within half a mesh step of the other one."""
    if len(other):
        line = LineString(np.r_[[corner], other])
        clear = shapely.distance(line, xy_points(rail)) > 0.5 * MESH_STEP
        rail = rail[np.cumprod(clear).astype(bool)]
    return rail


def add_rails(column):
    """The rails between a column and the next one, if they end at the same place."""
    a, b = 'c%dr0' % column, 'c%dr0' % (column + 1)
    key_a, corner_a, back_a = facing_corner(a, b)
    key_b, corner_b, back_b = facing_corner(b, a)
    gap = np.linalg.norm(corner_a - corner_b)
    if gap <= WALL_GAP and abs((corner_a - corner_b) @ back_a) <= 1.0:
        rail_a, rail_b = rail_points(corner_a, back_a), rail_points(corner_b, back_b)
        rail_a, rail_b = (
            short_of(rail_a, corner_b, rail_b),
            short_of(rail_b, corner_a, rail_a),
        )
        rails.extend(
            (key, rail) for key, rail in ((key_a, rail_a), (key_b, rail_b)) if len(rail) > 1
        )
        rise = abs(
            float(plane_z(np.array([key_a]), corner_a[None])[0])
            - float(plane_z(np.array([key_b]), corner_b[None])[0])
        )
        slope = rise / max(gap, 1e-6)
        if slope > WALL_SLOPE and min(len(rail_a), len(rail_b)) > 1:
            outline = np.r_[[corner_a], rail_a, rail_b[::-1], [corner_b]]
            rail_strips.append(Polygon(outline).buffer(0))


for column in range(6):
    has_step = any({S['hi'], S['lo']} == {column, column + 1} for S in STEPS)
    if not has_step and 'c%dr0' % column in KEY and 'c%dr0' % (column + 1) in KEY:
        add_rails(column)


# ---------------------------------------------------------------- free mesh points
# Near a plate, the free floor's mesh points lie in rows along the plate's edge. Elsewhere they are
# a triangular grid. A grid right up to a slanted edge would look like teeth.
EDGE_ROW_WIDTH = setting('EBW', FILLET_WIDTH)
EDGE_ROWS = int(round(EDGE_ROW_WIDTH / MESH_STEP))


def in_free_floor(xy):
    return in_region(floor_domain, xy) & ~in_region(all_plates, xy)


def lattice_points():
    """Mesh points all over the free floor, away from the plates: rows of points, every second one shifted
    by half a step, so that they make even triangles.
    """
    left, front, right, back = floor_domain.bounds
    x = np.arange(left, right, MESH_STEP)
    y = np.arange(front, back, MESH_STEP * np.sqrt(3) / 2)
    X, Y = np.meshgrid(x, y)
    X = X + (np.arange(len(y)) % 2)[:, None] * MESH_STEP / 2
    xy = np.c_[X.ravel(), Y.ravel()]
    xy = xy[in_free_floor(xy)]
    xy = xy[shapely.distance(floor_domain.boundary, xy_points(xy)) > 0.5 * MESH_STEP]
    return xy[plate_distances(xy).min(0) > EDGE_ROW_WIDTH + 0.5 * MESH_STEP]


def edge_row_points():
    """Rows of points along the edges of all plates."""
    xy, offset = [], []
    for region in plate_regions:
        for row in range(1, EDGE_ROWS + 1):
            line = region.buffer(row * MESH_STEP, join_style=1, quad_segs=32).exterior
            n = max(int(np.ceil(line.length / MESH_STEP)), 8)
            along = np.arange(n) * line.length / n
            xy.append(shapely.get_coordinates(shapely.line_interpolate_point(line, along)))
            offset.append(np.full(n, row * MESH_STEP))
    xy, offset = np.vstack(xy), np.concatenate(offset)
    keep = in_free_floor(xy)
    xy, offset = xy[keep], offset[keep]
    keep = shapely.distance(floor_domain.boundary, xy_points(xy)) > 0.5 * MESH_STEP
    xy, offset = xy[keep], offset[keep]
    return xy[plate_distances(xy).min(0) > offset - 0.25 * MESH_STEP]


def nearest_on_plates(xy, plate):
    """The point on each given plate that is nearest to each point."""
    nearest_xy = np.zeros((len(xy), 2))
    for i in np.unique(plate):
        of_plate = plate == i
        lines = shapely.shortest_line(plate_regions[i], xy_points(xy[of_plate]))
        nearest_xy[of_plate] = shapely.get_coordinates(shapely.get_point(lines, 0))
    return nearest_xy


def drop_wall_points(xy):
    """Remove points between two close plates of very different heights, so that one clean wall
    spans the gap.
    """
    first, second, d1, d2 = two_nearest(plate_distances(xy))
    slope = np.abs(plane_z(first, xy) - plane_z(second, xy)) / np.maximum(d1 + d2, 1e-6)
    in_wall = (d1 + d2 < WALL_GAP) & (slope > WALL_SLOPE)
    index = np.nonzero(in_wall)[0]
    # strictly between two edges: the directions to them are opposite (cosine near -1)
    to_first = nearest_on_plates(xy[index], first[index]) - xy[index]
    to_second = nearest_on_plates(xy[index], second[index]) - xy[index]
    lengths = np.linalg.norm(to_first, axis=1) * np.linalg.norm(to_second, axis=1)
    cosine = (to_first * to_second).sum(1) / np.maximum(lengths, 1e-12)
    in_wall[index[cosine > -0.95]] = False
    return xy[(d1 > 0.5 * MESH_STEP) & ~in_wall]


def free_floor_points():
    rows = edge_row_points()
    xy = np.r_[rows, lattice_points()]
    keep = thinned(xy, 0.6 * MESH_STEP)  # the rows come first, so they are kept before the grid
    return drop_wall_points(xy[keep])


# ---- each step's area gets the points of its sections, and no others
# The shell's points along the opening's edge: its wall. Where it runs through a step's zone, the floor uses them
# (wall_edge_chains), as near B (find_shared_ring).
shell_wall_xy = sample_ring(joined_opening, EDGE_STEP)
shell_wall = Polygon(shell_wall_xy).exterior


def zone_of_step(S):
    """The area of one step: between each two neighbouring stations, from its first points to the zone's end."""
    index = np.nonzero(S['valid'])[0]
    start = section_points(S, S['s0'] - 0.6 * STATION_SPACING)
    end = section_points(S, zone_end(S))
    quads = [
        Polygon([start[i], start[j], end[j], end[i]]).buffer(0)
        for i, j in zip(index[:-1], index[1:])
        if j == i + 1
    ]
    return unary_union([q for q in quads if q.area > 1e-9])


def step_zone_points():
    """The area of all steps, and the points in it, with heights."""
    zones, xy, z, keep_off = [], [], [], []
    for S in STEPS:
        points, heights, station = step_profile_points(S)
        zones.append(zone_of_step(S))
        xy.append(points)
        z.append(heights)
        # On a steep face the rows are very close together when seen from above. So must be the
        # first row and the plate's edge, or the shell's wall, which has points of its own (wall_edge_chains).
        keep_off.append(face_keep_off(S['lam'][station]))
    zone = unary_union(zones).buffer(0.03)
    xy, z, keep_off = np.vstack(xy), np.concatenate(z), np.concatenate(keep_off)
    keep = in_free_floor(xy)
    xy, z, keep_off = xy[keep], z[keep], keep_off[keep]
    points = xy_points(xy)
    keep = shapely.distance(floor_domain.boundary, points) > 0.03
    keep &= shapely.distance(all_plates.boundary, points) > keep_off
    keep &= shapely.distance(shell_wall, points) > keep_off
    xy, z = xy[keep], z[keep]
    keep = thinned(xy, MERGE_DISTANCE)
    return zone, xy[keep], z[keep]


def drop_rail_points(xy):
    """Remove points on a rail, or between two rails that are a wall."""
    lines = unary_union([LineString(points) for _, points in rails])
    clear = shapely.distance(lines, xy_points(xy)) > 0.5 * MESH_STEP
    return xy[clear & ~in_region(unary_union(rail_strips), xy)]


# ---- near B, the floor uses the same points along the opening's edge as the shell, so that they
# meet
CORNER_GRID = setting('BSHG', 0.06)


def find_shared_ring():
    """The shell's points along the opening's edge, and which of them the floor uses too."""
    ring_xy = shell_wall_xy
    nearest_ring = rim_tree.query(ring_xy)[1]
    # where the round takes all of the wall below the lip: wall less than the floor reaches into the opening's wall
    shared = rim_at_b_slope[nearest_ring] & (rim_round_share[nearest_ring] < 0.98)
    shared &= rim_wall_left[nearest_ring] < WALL_EPSILON
    shared &= (slope_edge_offset(ring_xy) < 7.0) & (ring_xy[:, 1] < 20.2)
    shared &= ~in_region(step_zone.buffer(0.12), ring_xy)
    shared &= shapely.distance(all_plates, shapely.points(ring_xy)) > 0.12
    return ring_xy, shared


def refine_b_corner(xy):
    """Make room for those points, and add a finer grid in the corner between B, c5r2 and c6r2 (none without the inner
    column)."""
    ring_tree = cKDTree(shared_xy)
    xy = xy[ring_tree.query(xy)[0] > 0.1]
    if INNER_COLUMN:
        fine = grid_points(
            np.arange(corner_x - CORNER_RADIUS, corner_x + CORNER_RADIUS, CORNER_GRID),
            np.arange(corner_y - CORNER_RADIUS, corner_y + CORNER_RADIUS, CORNER_GRID),
        )
        fine = fine[
            (corner_weight(fine) > 0)
            & in_region(floor_domain.buffer(-0.12), fine)
            & (shapely.distance(all_plates, shapely.points(fine)) > 0.08)
            & ~in_region(step_zone.buffer(0.08), fine)
            & (ring_tree.query(fine)[0] > 0.1)
        ]
        xy = np.r_[xy[(corner_weight(xy) == 0) & (cKDTree(fine).query(xy)[0] > 0.1)], fine]
    return xy


# ---- where the shell's wall runs through a step's zone, the floor uses the shell's own points along it, so that
# the wall cuts no triangle of the step. A row of points that ran nearly along the wall would leave faces a micron wide.
# Between two of the ring's points the wall also gets a point wherever it crosses one of the sections' rows of points
# (step_samples), as a plate's edge does where a section crosses it (plate_ring): else, where the wall runs across a
# face, the floor's edge on it would cut straight from the face's foot to its top, while the rows just beside the wall
# follow the face.
def stations_around(S, valid, xy):
    """For each point: the index in valid of the station just before it, and its share of the next one."""
    offset = xy[:, None] - S['P'][valid]
    along = (offset * S['D'][valid]).sum(2)
    between = (np.sign(along[:, :-1]) != np.sign(along[:, 1:])) & (np.diff(valid) == 1)
    k = np.argmax(between, axis=1)
    rows = np.arange(len(xy))
    t = along[rows, k] / (along[rows, k] - along[rows, k + 1])
    return k, t, between.any(1)


def wall_row_crossings(S, valid, xy):
    """The wall's points with, between each two, those where it crosses the rows of the two stations around them."""
    k, _, found = stations_around(S, valid, (xy[:-1] + xy[1:]) / 2)
    points = [xy[:1]]
    for p, q, i, ok in zip(xy[:-1], xy[1:], k, found):
        at = []
        for station in valid[i : i + 2] if ok else []:
            s_p, s_q = (np.array([p, q]) - S['P'][station]) @ S['N'][station]
            if abs(s_q - s_p) > 1e-9:
                u = (step_samples(S, station) - s_p) / (s_q - s_p)
                at.append(u[(u > 0) & (u < 1)])
        u = np.sort(np.concatenate([np.zeros(0)] + at))
        crossings = p + u[:, None] * (q - p)
        # none nearer than MERGE_DISTANCE to the ring's points or to each other, as the sections' own points
        keep = (np.linalg.norm(crossings - p, axis=1) > MERGE_DISTANCE) & (
            np.linalg.norm(crossings - q, axis=1) > MERGE_DISTANCE
        )
        crossings = crossings[keep]
        crossings = crossings[thinned(crossings, MERGE_DISTANCE)] if len(crossings) else crossings
        points += [crossings, q[None]]
    return np.vstack(points)


def wall_edge_chains():
    """The shell's points along the wall in each step's zone, as chains, with the step's height at each: between two
    stations, those of the two sections, weighed by how near each is."""
    chains = []
    taken = np.zeros(len(shell_wall_xy), bool)
    for S in STEPS:
        inside = in_region(zone_of_step(S), shell_wall_xy) & ~taken
        taken |= inside
        # the ring's points in order, starting outside the zone, so that no run is split at the ring's start
        order = np.roll(np.arange(len(inside)), -int(np.argmin(inside)))
        valid = np.nonzero(S['valid'])[0]
        for run in runs_of(inside[order]):
            if len(run) < 2:
                continue
            xy = wall_row_crossings(S, valid, shell_wall_xy[order[run]])
            s = ((xy[:, None] - S['P'][valid]) * S['N'][valid]).sum(2)
            # the two neighbouring stations on either side of each point
            k, t, _ = stations_around(S, valid, xy)
            rows = np.arange(len(xy))
            z = (1 - t) * step_profile(S, s[rows, k], valid[k]) + t * step_profile(S, s[rows, k + 1], valid[k + 1])
            chains.append((xy, z))
    return chains


free_xy = free_floor_points()
step_zone, step_xy, step_z = step_zone_points()
wall_edges = wall_edge_chains()
if rails:
    free_xy = drop_rail_points(free_xy)
shell_ring, is_shared = find_shared_ring()
shared_xy = shell_ring[is_shared]
free_xy = refine_b_corner(free_xy)
free_xy = free_xy[~in_region(step_zone, free_xy)]


# ---- a pressed cap's skirt (skirt_corners, as the fit check of stage 19 tests it): the free floor stays below the cap's
# space from SKIRT_CLEAR on, and the skirt's outline is a line of the mesh, as the opening's wall is in a step's zone,
# so that no triangle reaches across it from a point outside, that the limit does not hold, to one inside. It stops
# short of the plates, the steps, the rails and the floor's edge, as a rail does.
def skirt_lines():
    """The outline of all skirts, seen from above, where it runs over the free floor: as closed or open lines of points
    at most MESH_STEP apart."""
    outline = unary_union([MultiPoint(key_to_world(key, skirt_corners(key))[:, :2]).convex_hull for key in KEYS])
    others = [LineString(points) for _, points in rails] + [
        LineString(shell_ring[run]) for run in runs_of(is_shared) if len(run) > 1
    ]
    keep_off = unary_union([all_plates, step_zone.buffer(0.12), *rail_strips, *others]).buffer(0.5 * MESH_STEP)
    lines = outline.boundary.intersection(floor_domain.buffer(-0.5 * MESH_STEP)).difference(keep_off)
    pieces, used = [], np.zeros((0, 2))
    for line in shapely.get_parts(shapely.line_merge(lines)):
        if line.length > MESH_STEP:
            points = np.asarray(shapely.segmentize(line, MESH_STEP).coords)
            kind = 'ring' if line.is_closed else 'chain'
            points = points[:-1] if line.is_closed else points
            points = points[np.linalg.norm(points - np.roll(points, 1, 0), axis=1) > MERGE_DISTANCE]  # as sampled_ring
            if kind == 'chain' and len(used):
                # where outlines meet, two pieces share an end: it is the first one's
                points = points[cKDTree(used).query(points)[0] > MERGE_DISTANCE]
            pieces.append((kind, points))
            used = np.r_[used, points]
    return [(kind, points) for kind, points in pieces if len(points) > 1]


skirt_pieces = skirt_lines()
if skirt_pieces:
    near_skirt = shapely.distance(
        unary_union([LineString(points) for _, points in skirt_pieces]), xy_points(free_xy)
    )
    free_xy = free_xy[near_skirt > 0.5 * MESH_STEP]

# the holes for the switches and their holders keep out of the steps too
lost_strips = [
    cleaned(unary_union([lost, whole.intersection(step_zone)]))
    for lost, whole in zip(lost_strips, plate_footprints)
]
if SETTINGS.get('STEPDUMP'):
    with open(SETTINGS['STEPDUMP'], 'wb') as f:  # for case/checks/gates.py
        step_data = dict(
            steps=[dict(S) for S in STEPS], zpoly=step_zone, walls=step_walls, openM=joined_opening
        )
        pickle.dump(step_data, f)


# ---------------------------------------------------------------- the mesh
# All points are joined into triangles that keep the given edges: those of the floor, the plates and
# the rails. A plate has no points inside, so its triangles are exactly flat.
def sampled_ring(line):
    """Points along a closed line, at most MESH_STEP apart."""
    points = np.asarray(shapely.segmentize(line, MESH_STEP).coords)[:-1]
    return points[np.linalg.norm(points - np.roll(points, 1, 0), axis=1) > 0.01]


def step_sections():
    """Each section of each step, as a line across its zone and 0.3 mm on (plate_ring's reach near a step)."""
    lines = []
    for S in STEPS:
        valid = S['valid']
        start = section_points(S, S['s0'] - 0.6 * STATION_SPACING - 0.3)[valid]
        end = section_points(S, zone_end(S) + 0.3)[valid]
        lines.append(np.stack([start, end], 1))
    return shapely.linestrings(np.concatenate(lines))


def plate_ring(region):
    """Points along a plate's edge, at most MESH_STEP apart, and STATION_SPACING near a step. Where a step's section
    crosses the edge, it has a point, and between two sections the edge has points only where they are further apart
    than STATION_SPACING: the section's own points end on it (the face's foot on the low plate, the start on the high
    one), so the triangles between two sections join their points. A point between them would join the plate's edge to
    the face's points high above it, as long thin triangles.
    """
    near_steps = step_zone.buffer(0.3)
    corners = np.asarray(region.exterior.coords)
    crossings = shapely.get_coordinates(shapely.intersection(sections, region.exterior))
    points = []
    for a, b in zip(corners[:-1], corners[1:]):
        edge = b - a
        length = np.linalg.norm(edge)
        at = (crossings - a) @ edge / length**2
        off = np.abs((crossings - a) @ np.r_[edge[1], -edge[0]]) / length
        at = np.sort(at[(off < 1e-6) & (at > 0) & (at < 1)])
        for start, end in zip(np.r_[0.0, at], np.r_[at, 1.0]):
            p, q = a + start * edge, a + end * edge
            if 0 < start and end < 1:  # between two sections: as near STATION_SPACING apart as whole pieces make them
                n = max(int(np.round(np.linalg.norm(q - p) / STATION_SPACING)), 1)
                points += list(p + (q - p) * (np.arange(n) / n)[:, None])
            else:
                pieces = max(int(np.ceil(np.linalg.norm(q - p) / MESH_STEP)), 1)
                for k in range(pieces):
                    u, v = p + (q - p) * k / pieces, p + (q - p) * (k + 1) / pieces
                    near = near_steps.intersects(LineString([u, v]))
                    n = int(np.ceil(np.linalg.norm(v - u) / STATION_SPACING)) if near else 1
                    points += list(u + (v - u) * (np.arange(n) / n)[:, None])
    points = np.asarray(points)
    return points[np.linalg.norm(points - np.roll(points, 1, 0), axis=1) > 0.01]


sections = step_sections()


EDGE_SLIVER = 0.01  # mm
domain_rings = [sampled_ring(floor_domain.exterior)]
mesh_input = []  # groups of points
mesh_edges = []  # edges between them
plate_of_input = []  # for each point: the plate whose edge it is on, or -1
rail_of_input = []  # for each point: the plate whose rail it is on, or -1


def add_to_mesh(points, kind, plate=-1, rail=-1):
    """Add points to the mesh: 'loose', or joined by edges into a closed 'ring' or an open 'chain'.
    """
    index = np.arange(len(points)) + sum(len(group) for group in mesh_input)
    mesh_input.append(points)
    if kind == 'ring':
        mesh_edges.append(np.c_[index, np.roll(index, -1)])
    elif kind == 'chain':
        mesh_edges.append(np.c_[index[:-1], index[1:]])
    plate_of_input.append(np.full(len(points), plate))
    rail_of_input.append(np.full(len(points), rail))


add_to_mesh(np.r_[free_xy, step_xy], 'loose')
for points in domain_rings:
    add_to_mesh(points, 'ring')
for i, region in enumerate(plate_regions):
    add_to_mesh(plate_ring(region), 'ring', plate=i)
for i, points in rails:
    add_to_mesh(points, 'chain', rail=i)
for run in runs_of(is_shared):
    if len(run) > 1:
        add_to_mesh(shell_ring[run], 'chain')
wall_edge_start = sum(len(group) for group in mesh_input)
for points, _ in wall_edges:
    add_to_mesh(points, 'chain')
wall_edge_z = np.concatenate([np.zeros(0)] + [z for _, z in wall_edges])
for kind, points in skirt_pieces:
    add_to_mesh(points, kind)
loose_count = len(mesh_input[0])
mesh_input = np.vstack(mesh_input)
plate_of_input = np.concatenate(plate_of_input)
rail_of_input = np.concatenate(rail_of_input)

floor_xy, floor_triangles, input_of, merged = constrained_delaunay(
    mesh_input, np.vstack(mesh_edges)
)
if (input_of < 0).any() or merged:
    inserted = floor_xy[input_of < 0]
    print('  inserted at', inserted.round(3).tolist())
    sys.exit('well floor cdt: %d inserted / %d merged vertices' % (len(inserted), merged))
floor_triangles = keep_inside(floor_xy, floor_triangles, input_of, loose_count, domain_rings)
used = np.unique(floor_triangles)
new_index = np.full(len(floor_xy), -1)
new_index[used] = np.arange(len(used))
floor_triangles = new_index[floor_triangles]
floor_xy = floor_xy[used]
input_of = input_of[used]
vertex_count = len(floor_xy)
vertex_points = xy_points(floor_xy)

# which plate each point and triangle belongs to
plate_of_vertex = plate_of_input[input_of]
rail_of_vertex = rail_of_input[input_of]
on_plate = plate_of_vertex >= 0
on_rail = rail_of_vertex >= 0
in_step_zone = (input_of >= len(free_xy)) & (input_of < loose_count)
on_wall_edge = (input_of >= wall_edge_start) & (input_of < wall_edge_start + len(wall_edge_z))
on_step = in_step_zone | on_wall_edge
fixed = on_plate | on_step | on_rail
free = ~fixed
plate_of_triangle = np.full(len(floor_triangles), -1)
centres = floor_xy[floor_triangles].mean(1)
for i, region in enumerate(plate_regions):
    plate_of_triangle[in_region(region, centres)] = i
all_on_plate = (plate_of_vertex[floor_triangles] == plate_of_triangle[:, None]).all(1)
# the points along a plate's edge cut its corners a little: a sliver there is beside the plate, not on it
for k in np.nonzero((plate_of_triangle >= 0) & ~all_on_plate)[0]:
    if plate_regions[plate_of_triangle[k]].exterior.distance(Point(centres[k])) < EDGE_SLIVER:
        plate_of_triangle[k] = -1
if not ((plate_of_triangle < 0) | all_on_plate).all():
    sys.exit('plate triangle with a vertex off its plate')

fixed_z = np.where(on_plate, plane_z(np.maximum(plate_of_vertex, 0), floor_xy), 0.0)
fixed_z[in_step_zone] = step_z[input_of[in_step_zone] - len(free_xy)]
fixed_z[on_wall_edge] = wall_edge_z[input_of[on_wall_edge] - wall_edge_start]
fixed_z[on_rail] = plane_z(rail_of_vertex[on_rail], floor_xy[on_rail])


# ---------------------------------------------------------------- floor heights
def corner_cotangent(a, b, c):
    """Cotangent of each triangle's angle at corner a."""
    u, v = floor_xy[b] - floor_xy[a], floor_xy[c] - floor_xy[a]
    cross = np.abs(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0])
    return np.clip((u * v).sum(1) / np.maximum(cross, 1e-12), -50, 50)


def cotangent_laplacian():
    """The equations for the smoothest surface (the mesh's Laplace matrix)."""
    a, b, c = floor_triangles.T
    at_a, at_b, at_c = (
        corner_cotangent(a, b, c),
        corner_cotangent(b, c, a),
        corner_cotangent(c, a, b),
    )
    rows = np.r_[b, c, c, a, a, b]
    cols = np.r_[c, b, a, c, b, a]
    values = 0.5 * np.r_[at_a, at_a, at_b, at_b, at_c, at_c]
    weights = sparse.csr_matrix((values, (rows, cols)), shape=(vertex_count, vertex_count))
    return (sparse.diags(np.asarray(weights.sum(1)).ravel()) - weights).tocsr()


laplacian = cotangent_laplacian()
cap_z = np.full(vertex_count, np.inf)  # the floor stays below this
# the space of the caps, with rounded edges; and a pressed cap's skirt, from its outline on (points on it count as
# under it)
cap_z[free] = np.minimum(
    soft_cap_bottom(floor_xy[free]), cap_bottom(floor_xy[free], 1e-6, SKIRT_CLEAR) - CAP_MARGIN
)
free_index = np.nonzero(free)[0]


# ---- bending into the plates
# Near a plate, the floor bends into the plate's plane. A step that goes on behind a plate, or in front
# of it, continues that plane, so there the floor bends into the step instead.
def carried_plane_edges():
    """The edges of those steps, as (key index, points)."""
    edges = []
    for S in STEPS:
        # past the back edge of the first keys, and past the front edge of the last ones
        for end, side in ((0, 1.0), (-1, -1.0)):
            low, high = S['kl'][end], S['kh'][end]
            for key_id, s, is_high in (
                (low, zone_end(S), False),
                (high, S['s0'] - 0.6 * STATION_SPACING, True),
            ):
                i = key_ids.index(key_id)
                key = KEYS[i]
                points = section_points(S, s)
                hy = side * 9.0 * key['u']
                left, right = key_to_world(key, np.array([[-9.0, hy, 0.0], [9.0, hy, 0.0]]))[:, :2]
                edge_middle = np.stack([left, right]).mean(0)
                outward = np.array([right[1] - left[1], left[0] - right[0]])
                outward *= np.sign(outward @ (edge_middle - key['M'][:2, 3])) / np.linalg.norm(outward)
                beyond = S['valid'] & np.isfinite(s) & ((points - edge_middle) @ outward > 1e-3)
                if is_high:  # not where it was lowered to the case's top
                    beyond &= np.abs(S['zH0'] - plane_z(np.full(len(points), i), S['P'])) < 1e-6
                edges += [(i, points[run]) for run in runs_of(beyond) if len(run) > 1]
    return edges


def plate_ease():
    """For each free point: the plane that it eases into, and how much of the ramp it keeps (0 at the plate, 1 from
    the fillet's width on)."""
    xy = floor_xy[free_index]
    distances = plate_distances(xy)
    for i, points in rails + carried_plane_edges():
        distances[i] = np.minimum(distances[i], shapely.distance(LineString(points), xy_points(xy)))
    plate, _, d1, d2 = two_nearest(distances)
    width = np.minimum(FILLET_WIDTH, FILLET_GAP_SHARE * (d1 + d2))
    t = np.clip(d1 / np.maximum(width, 1e-9), 0, 1)
    return plane_z(plate, xy), 1 - (1 - t) ** 2


ease_plane, ease_share = plate_ease()

# ---- keycaps
# Keep the floor below the keycaps' space. Simply cutting it off at that height would leave a ragged
# line, so the two heights are blended (soft_minimum, over CAP_ROUND).
CAP_ROUND = setting('CAPR', 1.0)


# ---- boards
# The free floor keeps its cover above every board, socket, connector and bend's room (BOARD_COVER, BEND_COVER:
# all_part_samples), as stage 20's check measures them: a ball of the cover + PART_COVER around each of their points
# stays under the floor's points, and the flat triangles between the points keep that too, as a point that is above the
# balls grown by its longest edge does. That is a lower limit in
# the free floor's own solve. The floor is the ramp eased into the plates and blended under the keycaps, each a rising
# function of the ramp at each point, so the limit is the ramp that gives the needed floor through both. Under a
# keycap the floor can rise no higher than the keycap's space: the limit is that height there. Where the smoothest
# ramp would come lower, it rests on its limit and is as smooth as it can be around it (the active set: points come
# to rest on the limit where they would pass below it, and are let go where the limit holds them down). The slope and
# the corner near B are set into the floor after, as their own shapes (below).
def part_floor(extra):
    """The height that the free floor keeps above to stay each part's cover + extra from it, at each point (-1000:
    no part near). extra: one for all points, or one for each."""
    points, covers = all_part_samples()
    least = np.full(vertex_count, -1e3)
    xy = floor_xy[free_index]
    extra = np.broadcast_to(extra, vertex_count)[free_index]
    tree = cKDTree(points[:, :2])
    for start in range(0, len(xy), 10000):  # in chunks: the lists of near points for all at once take gigabytes
        chunk = slice(start, start + 10000)
        for k, near in enumerate(tree.query_ball_point(xy[chunk], covers.max() + extra[chunk]), start):
            if near:
                p, reach = points[near], covers[near] + extra[k]
                room = reach**2 - ((p[:, :2] - xy[k]) ** 2).sum(1)
                if (room >= 0).any():
                    least[free_index[k]] = np.max((p[:, 2] + np.sqrt(np.maximum(room, 0.0)))[room >= 0])
    return least


def longest_edges():
    """The longest mesh edge at each point."""
    edges = np.r_[floor_triangles[:, [0, 1]], floor_triangles[:, [1, 2]], floor_triangles[:, [2, 0]]]
    longest = np.zeros(vertex_count)
    for end in (0, 1):
        np.maximum.at(longest, edges[:, end], np.linalg.norm(np.diff(floor_xy[edges], axis=1)[:, 0], axis=1))
    return longest


def least_ramp():
    """The least ramp at each point (-inf: no limit)."""
    need = part_floor(PART_COVER + longest_edges())[free_index]
    cap, half = cap_z[free_index], CAP_ROUND / 2
    # the floor that soft_minimum gives: the ramp eased as it is below cap - half, the cap itself from cap + half on
    into_round = np.clip((need - cap + half) / half, 0, 1)
    eased = np.where(need < cap - half, need, cap - half + 2 * half * (1 - np.sqrt(1 - into_round)))
    eased = np.where(need < cap, eased, cap + half)
    limited = (need > -1e3) & (ease_share > 0)
    least = np.full(vertex_count, -np.inf)
    least[free_index[limited]] = (ease_plane + (eased - ease_plane) / np.where(limited, ease_share, 1))[limited]
    return least


def solve_ramp():
    """The free floor's ramp: the smoothest heights between the fixed ones, resting on least_ramp where it would come
    lower."""
    matrix, given = laplacian[free][:, free], -laplacian[free][:, fixed] @ fixed_z[fixed]
    smoothest, ramp = fixed_z.copy(), fixed_z.copy()
    smoothest[free] = spsolve(matrix.tocsc(), given)
    least = least_ramp()
    ramp[free] = rest_on_limits(matrix, given, least[free], "the floor's ramp over the boards (stage 09)")
    if (ramp > smoothest + 1e-6).any():
        print(
            '  floor rests on its clearance over the boards at %d points, raised by up to %.2f mm'
            % ((ramp[free] == least[free]).sum(), (ramp - smoothest).max())
        )
    return ramp


ramp_z = solve_ramp()
floor_heights = ramp_z.copy()
floor_heights[free_index] = ease_plane + (ramp_z[free_index] - ease_plane) * ease_share
below_cap = free & np.isfinite(cap_z)
floor_heights[below_cap] = soft_minimum(floor_heights[below_cap], cap_z[below_cap], CAP_ROUND)
floor_heights = np.maximum(np.minimum(floor_heights, cap_z), 0.5)


# ---------------------------------------------------------------- the B slope on the floor
# The floor near B takes the slope's shape (stage 07). First the slope itself, then the corner
# between B, c5r2 and c6r2. Then the points shared with the shell get exactly the shell's height.
x_v, y_v = floor_xy.T
edge_offset = slope_edge_offset(floor_xy)  # distance in x from the slope's edge, positive toward the thumbs
by_opening = shapely.distance(joined_opening, vertex_points) < 1.6
inside_opening = in_region(joined_opening, floor_xy)
plain_z = floor_heights.copy()
mesh = mtri.Triangulation(floor_xy[:, 0], floor_xy[:, 1], floor_triangles)


def mesh_interpolator(z):
    """The floor's height at x, y (nan outside it)."""
    interpolate = mtri.LinearTriInterpolator(mesh, z)
    return lambda x, y: np.ma.filled(interpolate(x, y), np.nan)


# ---- the slope
# In front of the slope, the side edge of U2's plate is moved over to line up with the slope's edge.
EDGE_SHIFT_FROM_Y = setting('BSY0', -8.0)
SLOPE_FULL_Y = setting('BSY1', 6.5)
EDGE_SHIFT = setting('BSSH', 0.65)


def lay_slope():
    """Lay the slope beside the B key into the floor.

    It shall appear and end without an edge, so every change is multiplied by a "share" between 0
    and 1 that rises or falls smoothly (smootherstep) with y and with the distance to the slope's
    edge (offset). The numbers below are where those changes start and over how many mm they run.
    """
    area = free & by_opening & (edge_offset < 8.0) & (edge_offset > -7.0)
    area &= (x_v > 42) & (y_v > EDGE_SHIFT_FROM_Y) & (y_v < 20.5)
    xy, offset, y = floor_xy[area], edge_offset[area], y_v[area]

    # U2's side edge, moved
    shift = EDGE_SHIFT * smootherstep((y - EDGE_SHIFT_FROM_Y) / (6.0 - EDGE_SHIFT_FROM_Y))
    shift = shift * (1 - smootherstep((-offset - 0.8) / 4.0))
    shift = shift * (1 - smootherstep((offset - 1.0) / 1.0)) * (y < 9)
    over_u2 = mesh_interpolator(floor_heights - u2_plate_z(floor_xy))
    shifted = over_u2(xy[:, 0] + shift, xy[:, 1]) + u2_plate_z(xy)
    floor = np.where(
        np.isnan(shifted), floor_heights[area], np.maximum(shifted, floor_heights[area])
    )

    # along B: B's plate, extended to the opening's edge
    along_b = smootherstep((y - 8.0) / 2.5) * (1 - smootherstep((y - 16.0) / 2.5)) * (offset < 0)
    floor = floor + along_b * (b_plate_z(xy) - floor)

    # the slope on top of that
    lowered_floor = floor - 0.4 * smootherstep((offset + 2.4) / 1.4) * (offset < 0.6)
    slope = soft_max(b_slope_deck(xy), lowered_floor, LANDING_ROUND)
    slope = np.where(offset > -1.0, np.minimum(slope, np.maximum(u2_plate_z(xy), floor)), slope)
    share = smootherstep((y - SLOPE_FULL_Y + 6.5) / 6.5)
    share = share * (1 - smootherstep((y - 16.0) / 2.5)) * (1 - smootherstep(offset / 7.0))
    floor_heights[area] = floor + share * (slope - floor)


lay_slope()

# ---- the corner of B, c5r2 and c6r2
# The step between c5 and c6 ends here. It runs on under the rounded end of column c6, and the whole
# corner is smoothed as one sheet (fair_corner, stage 07). Without the inner column there is no such corner.
CORNER_SOFTNESS = setting('BSFS', 0.35)
STEP_SOFTENS = setting('BSTP', 1.7)  # the step gets softer from this far before its end
# next to the shell the corner is softer, so that no crease shows there
JOIN_WIDTH = setting('BSJW', 1.2)
JOIN_SOFTNESS = setting('BSJL', 0.6)



def step_cross_section():
    """Where a point is between the step's foot (0) and top (1), in x."""
    front = floor_xy[step_end & (y_v < step_end_y + 0.3)]
    front_z = floor_heights[step_end & (y_v < step_end_y + 0.3)]
    low, high = plate_z(KEY['c5r2'], front.T), plate_z(KEY['c6r2'], front.T)
    table = np.c_[front[:, 0], (front_z - low) / (high - low)]
    table = table[np.argsort(table[:, 0])]
    bins = np.unique((table[:, 0] / 0.05).round()) * 0.05
    near_bin = [np.abs(table[:, 0] - x) < 0.05 for x in bins]
    table = np.array([table[near].mean(0) for near in near_bin if near.any()])
    table = np.r_[[[table[0, 0] - 0.15, 0.0]], table, [[table[-1, 0] + 0.15, 1.0]]]
    table = table[np.r_[True, np.diff(table[:, 0]) > 1e-3]]
    share = PchipInterpolator(table[:, 0], table[:, 1])
    return lambda x: share(np.clip(x, table[0, 0], table[-1, 0]))




def carried_step(Q):
    """The corner's rough shape, with the step running on."""
    x, y = Q.T
    gap_x = c5_edge_x - 0.12
    gap_floor = plain_floor(np.minimum(x, gap_x), np.clip(y, corner_y - 4, step_end_y))
    plate_side = corner_low_side(Q)
    carried_gap = gap_floor + 0.65 * np.maximum(x - gap_x, 0)
    low = np.where(np.isnan(gap_floor) | (y > step_end_y), plate_side, carried_gap)
    return corner_guide(Q, step_share_at(x), low)


def on_built_step(Q, from_y):
    """Which points are on the step behind from_y, and the floor's height at all points."""
    z = sloped_floor(Q[:, 0], Q[:, 1])
    return in_region(step_zone, Q) & (Q[:, 1] > from_y) & ~np.isnan(z), z


def floor_corner_guide(Q):
    z = carried_step(Q)
    built, built_z = on_built_step(Q, step_end_y)
    z[built] = built_z[built]
    return z


def floor_corner_given(Q):
    """The heights that the corner must meet: those of the plates, the step and the shell."""
    given, z = np.zeros(len(Q), bool), np.zeros(len(Q))
    for key_id in ('c5r3', 'c5r2', 'c6r2'):
        inside = in_region(plate_regions[key_ids.index(key_id)], Q)
        given |= inside
        z[inside] = plate_z(KEY[key_id], Q[inside].T)
    built, built_z = on_built_step(Q, step_end_y + STEP_SOFTENS)
    z[built] = built_z[built]
    given |= built
    on_shell = ~given & ~in_region(joined_opening, Q) & (corner_weight(Q) > 0.02)
    z[on_shell] = b_slope_top(Q[on_shell], top_spline.ev(Q[on_shell, 1], Q[on_shell, 0]))
    return given | on_shell, z


def floor_corner_softness(Q):
    """How soft the corner is at each point."""
    from_wall = shapely.distance(joined_opening.exterior, xy_points(Q))
    at_join = (1 - smootherstep(from_wall / JOIN_WIDTH)) * smootherstep(
        (step_end_y + 0.5 - Q[:, 1]) / 1.0
    )
    base = CORNER_SOFTNESS * smootherstep(
        (step_end_y + STEP_SOFTENS - Q[:, 1]) / (STEP_SOFTENS + 2.0)
    )
    return base + at_join * np.maximum(JOIN_SOFTNESS - base, 0)


def lay_corner():
    """Blend the floor around the corner into one smooth sheet.

    share says how much of the sheet is taken at each floor vertex: 0 leaves the floor as it is.
    """
    sheet = fair_corner(floor_corner_guide, floor_corner_given, 0.05, floor_corner_softness)
    weight = corner_weight(floor_xy)
    in_corner = free & (weight > 0) & ~in_region(step_zone, floor_xy) & (edge_offset < 0)
    near_step = shapely.distance(step_zone, vertex_points) < 1.0
    softened_step = (on_step | free) & in_region(step_zone.buffer(0.02), floor_xy)
    softened_step &= (corner_distance < CORNER_RADIUS + 1.0) & (y_v < step_end_y + STEP_SOFTENS)
    area = in_corner | softened_step
    near_step |= softened_step
    # the gap between B and c5r2 keeps the floor it had
    past_plates = smootherstep((x_v - c5_edge_x + 0.1) / 0.35)
    fade_in = smootherstep((step_end_y + STEP_SOFTENS - y_v) / STEP_SOFTENS)
    along_step = softened_step | (near_step & (y_v > step_end_y))
    share = np.maximum(weight, 1.0 * near_step) * np.maximum(past_plates, 1.0 * softened_step)
    share = share * np.where(along_step, fade_in, 1.0)
    floor_heights[area] += share[area] * (sheet.ev(y_v[area], x_v[area]) - floor_heights[area])


if INNER_COLUMN:
    corner_distance = np.hypot(x_v - corner_x, y_v - corner_y)
    step_end = on_step & (corner_distance < CORNER_RADIUS + 1.0)
    if not step_end.any():
        sys.exit(
            'there is no step left between c5r2 and c6r2, which the case needs: use a larger c6_counter_roll in'
            ' [layout]'
        )
    step_end_y = y_v[step_end].min()
    c5_edge_x = plate_corners('c5r2')[1][0]
    step_share_at = step_cross_section()
    plain_floor = mesh_interpolator(plain_z)
    sloped_floor = mesh_interpolator(floor_heights)
    lay_corner()

# ---- meeting the shell
# the change that makes the floor meet the shell fades out over this width
MATCH_WIDTH = setting('BSM', 1.2)
# x distances from c6r2's corner
STRIP_FROM, STRIP_FULL = setting('BSW0', 0.5), setting('BSW1', 2.5)
WALL_START = setting('BSWS', 0.25)
ring_vertex = cKDTree(floor_xy).query(shared_xy)[1]
near_shell = free & by_opening & (edge_offset < 8.5) & (y_v > 4) & (y_v < 21)


def shell_above_floor():
    """How much higher the shell is than the floor at the shared points."""
    return top_height(shared_xy) - OPENING_ROUND - floor_heights[ring_vertex]


def match_ring():
    """Move the floor onto the shell at the shared ring points."""
    before = floor_heights.copy()
    difference = shell_above_floor()
    from_ring, nearest_ring = cKDTree(shared_xy).query(floor_xy[near_shell])
    from_plates = shapely.distance(all_plates, vertex_points[near_shell])
    fade = 1 - smootherstep(from_ring / MATCH_WIDTH)
    fade = fade * np.clip(from_plates / np.maximum(from_plates + from_ring, 1e-6), 0, 1)
    fade = np.where(from_ring < 1e-3, 1.0, fade)
    floor_heights[near_shell] += fade * difference[nearest_ring]

    # in the corner, spread the change smoothly up to the plates
    at_ring = np.zeros(vertex_count, bool)
    at_ring[ring_vertex] = True
    spread = free & ~at_ring & inside_opening & (edge_offset < -0.5)
    spread &= (x_v > 43.5) & (y_v > 15.5) & (y_v < 21.4)
    change = np.zeros(vertex_count)
    change[at_ring] = (floor_heights - before)[at_ring]
    change[spread] = spsolve(
        laplacian[spread][:, spread].tocsc(), -laplacian[spread][:, ~spread] @ change[~spread]
    )
    floor_heights[spread] = before[spread] + change[spread]


def flatten_c6r2_strip():
    """Make the strip in front of c6r2 as flat as its plate, right up to the opening's wall."""
    front_left, front_right = plate_corners('c6r2')[:2]
    dx = x_v - front_left[0]
    share = smootherstep((dx - STRIP_FROM) / (STRIP_FULL - STRIP_FROM))
    share = share * (1 - smootherstep((dx - 8.0) / 5.0))
    strip = free & ~on_step & (share > 0)
    strip &= (y_v < front_right[1]) & (y_v > front_left[1] - 1.6)
    strip &= inside_opening | (shapely.distance(joined_opening, vertex_points) < 0.1)
    floor_heights[strip] += share[strip] * (
        plate_z(KEY['c6r2'], floor_xy[strip].T) - floor_heights[strip]
    )


def meet_wall_start():
    """Where the wall in front of c6r2 begins, let the floor gradually part from the shell."""
    at_start = (shared_xy[:, 0] > corner_x) & (shared_xy[:, 0] < corner_x + 5)
    at_start &= shared_xy[:, 1] > corner_y - 2.5
    wall = shell_above_floor()[at_start]
    move = wall * (1 - smootherstep(wall / WALL_START))
    wall_x = shared_xy[at_start, 0]
    order = np.argsort(wall_x)
    area = free & ~on_step & (corner_distance < 6.0) & (y_v > corner_y - 2.5) & (x_v > corner_x)
    from_wall = shapely.distance(joined_opening.exterior, vertex_points[area])
    floor_heights[area] += (1 - smootherstep(from_wall / 0.9)) * np.interp(
        x_v[area], wall_x[order], move[order], 0, 0
    )


if is_shared.any():  # else some wall is left below the lip all around (the wall beside B without the inner column)
    match_ring()
if INNER_COLUMN:
    flatten_c6r2_strip()
    meet_wall_start()


# ---------------------------------------------------------------- the floor as a solid
def build_floor_solid():
    """Close the floor into a solid, with walls at its edge and a flat bottom."""
    edges = np.r_[
        floor_triangles[:, [0, 1]], floor_triangles[:, [1, 2]], floor_triangles[:, [2, 0]]
    ]
    _, edge_id, uses = np.unique(np.sort(edges, 1), axis=0, return_inverse=True, return_counts=True)
    a, b = edges[uses[edge_id.ravel()] == 1].T  # edges with a triangle on one side only
    if (uses > 2).any() or len(a) != sum(len(r) for r in domain_rings):
        sys.exit('well floor mesh is not a clean disc with holes')
    n = vertex_count
    vertices = np.r_[np.c_[floor_xy, floor_heights], np.c_[floor_xy, np.zeros(n)]]
    walls = np.r_[np.c_[b, a, a + n], np.c_[b, a + n, b + n]]
    return solid_from_mesh(vertices, np.r_[floor_triangles, floor_triangles[:, ::-1] + n, walls])


floor_solid = build_floor_solid()
# ---------------------------------------------------------------- the shell with the floor in it
# The shell's wall follows the opening's edge only to within a few microns. Anything that ends
# exactly at the edge would leave paper-thin films. So what is added reaches WALL_EPSILON into the
# wall, and what is cut reaches WALL_EPSILON into the opening.
wall_deviation = Polygon(shell_wall_xy).hausdorff_distance(joined_opening)
print(
    '  shell wall vs openM: max deviation %.4f mm, faces kept EPSW %.2f mm off it'
    % (wall_deviation, WALL_EPSILON)
)
if wall_deviation > WALL_EPSILON / 2:
    sys.exit('shell wall deviates %.3f mm from openM: raise EPSW' % wall_deviation)
grown_opening = joined_opening.buffer(WALL_EPSILON, join_style=1)
shell = shell + (prism(grown_opening, -1, 300) ^ floor_solid)


# ---------------------------------------------------------------- switch cavities and holders
# The hole for a switch is the room below its holder (envelopes.cavity_boxes), on up through the plate, tilted with
# the plate; the holder, with its hole for the switch, then goes back in. It must not cut into the floor of the next
# key, so only the part straight below its own plate counts.
def switch_cavity(index):
    """The space to cut out below a key's plate for its switch."""
    key = KEYS[index]
    low, high = envelopes.cavity_boxes(envelopes.HALF_1U * key['u'])[1]
    box = m3.Manifold.cube([high[0] - low[0], high[1] - low[1], PLATE_CUT - low[2]]).translate(list(low))
    return box.transform(key['M'][:3, :4]) ^ prism(own_plate(index), -50, 300)


def load_holders():
    """Read the switch holders of the keys from the CAD file: each under its key's plate. It has one for every key of
    the layout; without the inner column, those of c6 are left out."""
    holders = []
    for solid in bd.import_step(data_path('holders_L.step')).solids():
        # the solid's own bounding_box() would change how it is cut into triangles: the mesh's bounds instead
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'h.stl')
            bd.export_stl(solid, path, tolerance=0.01, angular_tolerance=0.2)
            holder = trimesh.load(path)
        if any(plate.contains(Point(holder.bounds[:, :2].mean(0))) for plate in plate_footprints):
            holder.merge_vertices()
            holders.append(solid_from_mesh(holder.vertices, holder.faces))
    if len(holders) != len(KEYS):
        sys.exit('%d switch holders under the %d keys: run python tools/assets.py inputs' % (len(holders), len(KEYS)))
    return holders


def with_rests(kid, holder):
    """The holder of a key-well key with the board's rests: a strip on both sides of the switch, down to the board.

    A holder ends above the board. The strips go on down to where the board is held (board_mid_z). They stand on the
    island, the flat part of the key's board, on the left and on the right board.
    """
    if kid not in well_layout['keys']:
        return holder
    foot = board_mid_z(kid) + BOARD_HALF
    strips = []
    for side in (-1, 1):
        low, high = sorted((side * (envelopes.HOLDER_HOLE + REST_INSET), side * REST_FAR))
        block = m3.Manifold.cube([high - low, 2 * REST_HALF, 1.0 - envelopes.HOLDER_DEPTH - foot])
        strips.append(block.translate([low, -REST_HALF, foot]).transform(KEY[kid]['M'][:3, :4]))
    return m3.Manifold.batch_boolean([holder] + strips, m3.OpType.Add)


def clip_holder(holder, open_well):
    """A holder without the parts that would stand out of the floor beside its own plate.

    A holder reaches 4.7 mm below its plate. Under a steep plate that would come out of the floor
    beside it.
    """
    centre = np.asarray(holder.bounding_box()).reshape(2, 3).mean(0)
    index = int(np.argmin([plate.distance(Point(centre[:2])) for plate in plate_footprints]))
    clipped = holder - (open_well - prism(own_plate(index, WALL_EPSILON), -50, 300))
    pieces = [piece for piece in clipped.decompose() if piece.volume() > 0.01]
    return m3.Manifold.batch_boolean(pieces or [m3.Manifold()], m3.OpType.Add)


def switch_rooms(open_well):
    """The space for the switches themselves, inside their holders.

    The cavities stop straight below the edge of the plate. Under a steep plate, that leaves a wedge of
    the case in the way of the switch. This clears it, but leaves SWITCH_ROOM_WALL to every visible face.
    """
    rooms = []
    for key in KEYS:
        room = m3.Manifold.cube([14.1, 14.1, 5.0]).translate([-7.05, -7.05, -5.0])
        rooms.append(room.transform(key['M'][:3, :4]))
    rooms = m3.Manifold.batch_boolean(rooms, m3.OpType.Add)
    for direction in np.ndindex(3, 3, 3):
        shift = np.array(direction) - 1.0
        if shift.any():
            rooms = rooms - open_well.translate(list(SWITCH_ROOM_WALL * shift / np.linalg.norm(shift)))
    return rooms


switch_cavities = [switch_cavity(i) for i in range(len(KEYS))]
open_well = prism(grown_opening, -50, 300) - floor_solid.translate([0, 0, -WALL_EPSILON])
body = shell - m3.Manifold.batch_boolean(switch_cavities + [switch_rooms(open_well)], m3.OpType.Add)
holders = [with_rests(kid, holder) for kid, holder in zip(HOLDER_IDS, load_holders())]
clipped_holders = [clip_holder(holder, open_well) for holder in holders]
body = m3.Manifold.batch_boolean([body] + clipped_holders, m3.OpType.Add)
floor_solid = open_well = None  # each as large as the fine grid
