"""The steps between the key columns, as the case makes them: where a step stands, what limits its face, and where
the face goes. Stage 03 builds the steps with these functions; the layout (case/source/layout/shape.py) and odyssey.py's
checks before a build measure with the same functions how much room a step has, so all three see the same steps.

Neighbouring key columns sit at different heights. Where they differ by MIN_STEP_HEIGHT or more there is a step: a
wall, the "face", that drops from the high column to the low one.

  chain      a line along the side of the high column's plates, from back to front. It also goes on straight back
             behind the number row: the band.
  stations   points along the chain, STATION_SPACING apart
  section    the step cut open at a station, seen from the side: s, the distance across it toward the low column,
             and z. Its formulas are in step_profile.py.

The face leans: it goes lam mm out for every mm down. Its top is at s = st. What limits st, in each section:
  the low column's keycaps   the face stays out of their space grown by STEP_CAP_GAP, or by STEP_EPSILON where the
                             high column needs the room, and CAP_MARGIN lower, as stage 09 keeps the floor out of it
  the high column's switches the case keeps MIN_WALL around what it removes for them (envelopes.cavity_boxes: the
                             holder's hole and the room below the holder), PART_COVER more for its mesh
  the high column's boards   the case keeps BOARD_COVER over them and their sockets (PART_COVER more for the floor's
                             mesh): the thinnest skin and the boards' clearance, as the top (stage 07), the floor
                             (stage 09) and stage 20's check keep it
The face's top is one smooth line along the step: it bends no more than FACE_BEND, and behind the number row (in the
band) it is straight, tilted at most BAND_TILT. place_face finds it, once, by one linear program (solve_face): the
needs and every turn of the face (turn_model, as case/checks/gates.py measures it) are its rows, and it stands as far
out as it may. Where no line meets them the face is refused, and the refusal names the need. rooms() measures how much
room the placed face leaves, and how far it turns.

A step is a dict of arrays, one value per station (stage 09 explains most of them). Obstacles are convex solids, cut
exactly by each section (Convex): the layout and stage 03 measure the same solids the same way.

The rule's numbers are the generator's settings (rule()): stage 03 and odyssey.py pass the case's, the layout none
(the defaults).
"""

import warnings
from types import SimpleNamespace

import case_keys
import envelopes  # noqa: E402  the keys' solids (case/source/layout, on the path case_keys sets): what the case removes
import numpy as np
import shapely
from scipy import sparse
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, minimum_filter1d
from scipy.optimize import OptimizeWarning, linprog
from scipy.spatial import ConvexHull, cKDTree
from shapely.geometry import LineString
from shapely.geometry.polygon import orient
from step_profile import section_geometry

NO_LIMIT = 9.0  # mm; stands for "unlimited"
MIN_WALL = 1.0  # mm: the thinnest wall the case may have (case/checks/gates.py tests it)
SOCKET_INSET, SOCKET_HEIGHT = 0.3, 1.85  # mm: a key's socket, below its board: inside its island's edge, its height
SECTION_REACH = (6.0, 10.0)  # mm: a section reaches this far toward the high column and toward the low one
MAX_TURN = 3.0  # degrees: the most a step's face may turn every TURN_LENGTH along it (case/checks/gates.py)
TURN_LENGTH = 0.5  # mm
TURN_REACH = 0.25  # mm: the gate takes the face's mean normal over this far around each place it measures


def rule(settings):
    """The numbers of the rule, from the generator's settings (missing ones: their defaults)."""

    def setting(name, default):
        return float(settings.get(name, default))

    spacing = setting('STEPRES', 0.1)
    skin_min, flex_clearance = setting('SKIN_MIN', 1.2), setting('FX_M', 0.5)
    return SimpleNamespace(
        MIN_STEP_HEIGHT=setting('STEPDZ', 1.0),  # the least difference in height that makes a step
        STEP_ROUND=setting('STEPR', 1.0),  # radius of the rounds at the face's top and foot
        HOLE_CLEARANCE=setting('STEPHCL', 0.1),  # the top round starts this far past the high column's switch holes
        # the rounds' radii are smoothed along the step over half of STEPWIN: stations
        ROUND_WINDOW=max(int(round(0.5 * setting('STEPWIN', 2.0) / spacing)), 1),
        STATION_SPACING=spacing,
        CHAIN_SMOOTHING=setting('STEPSMO', 1.5),  # mm: the chain is smoothed over this length
        FACE_BEND=setting('STEPKAP', 0.08),  # the most the face's top bends along the step: 1/mm
        MIN_FACE_LEAN=setting('STEPLEAN', 0.035),  # the least a face leans: mm out per mm down
        STEP_CAP_GAP=setting('STEPCAPM', 0.3),  # gap to the low column's keycaps
        STEP_EPSILON=setting('EPSW', 0.05),  # the same, where the high column's switch or board needs the room
        CAP_MARGIN=setting('CAPMARG', 0.05),  # and below a cap's space, the case stays this far
        # where a need is this near along the step, the face may come STEP_EPSILON from the caps
        NEED_REACH=2 * max(int(round(setting('STEPWIN', 2.0) / spacing)), 1),
        WINDOW=max(int(round(setting('STEPWIN', 2.0) / spacing)), 1),  # a part holds the face this far along
        # The cover: the least the case's top keeps over a part, the thinnest skin over the part's room. A board, the
        # parts under a key and a connector's room keep BOARD_COVER: the skin and the board's clearance. A bend's room
        # is its flex room (FLEX_CLEARANCE around it, stage 03's): it keeps BEND_COVER, the skin. Stages 07 and 09 build
        # the top and the floor to them (all_part_samples), the steps' faces stand out to BOARD_COVER over the boards
        # and their sockets, the layout's rooms measure that, and stage 20 checks both
        BOARD_COVER=skin_min + setting('SKIN_CLR', 0.2),
        FLEX_CLEARANCE=flex_clearance,
        BEND_COVER=skin_min,
        PART_COVER=setting('STEPPCOV', 0.05),  # more than BOARD_COVER and MIN_WALL where the case is built: its mesh
        BAND_COVER=setting('STEPBCOV', 0.08),  # more than BOARD_COVER that the band keeps over the boards
        BAND_TILT=setting('STEPBTILT', 0.15),  # the most the band's line turns: mm of s per mm along it
        # the openings, as stages 00 and 01 make them (layout_rooms)
        CAP_TOP=setting('CAPZ', 16),  # how high a thumb key's cap reaches above its plate
        CAP_CLEARANCE=setting('CLR', 1.0),  # around a key's cap, its opening
        MERGE_TOLERANCE=setting('DPTOL', 0.5),  # a column's opening: runs this straight are made straight
    )


# the [hand] and [layout] options that move a column's keys and their part of the board (case/source/layout/row5.py):
# stage 03's and odyssey.py's refusals name them
PART_MOVERS = {
    'c0': 'tightness, pinky_stagger, pinky_number_row_back',
    'c1': 'tightness, pinky_stagger, pinky_number_row_back',
    'c2': 'tightness',
    'c3': 'tightness',
    'c4': 'tightness, roll_c4',
    'c5': 'tightness, roll_c5, roll_c4',
    'c6': 'tightness, roll_c5, c6_counter_roll',
}


# ---------------------------------------------------------------- keys and chains
plane_gradient, plane_height = case_keys.plane_gradient, case_keys.plane_height


def facing_side(key, toward):
    """Which side of a key faces a plan point: +1 or -1 in the key's x."""
    return np.sign((toward - key['M'][:2, 3]) @ key['M'][:2, 0])


def centre(keys):
    return np.mean([key['M'][:2, 3] for key in keys], 0)


class Chain:
    """The line along the side of a column's plates that faces a plan point, from back to front. Knows the plate's
    height and slope at each point. keys: the column's keys. over_bridge: c0 and c1 with the pinky bridge between r0 and
    r1 (curve_over_bridge), with points this far apart (mm).
    """

    def __init__(self, keys, toward, over_bridge=False, spacing=0.1):
        self.keys = sorted(keys, key=lambda key: -key['M'][1, 3])
        points, heights, gradients = [], [], []
        for key in self.keys:
            side, half_y = facing_side(key, toward), 9.0 * key['u']
            edge = case_keys.key_to_world(key, np.array([[side * 9, half_y, 0], [side * 9, -half_y, 0]]))
            if edge[0, 1] < edge[1, 1]:
                edge = edge[::-1]
            points += [edge[0, :2], edge[1, :2]]
            heights += [edge[0, 2], edge[1, 2]]
            gradients += [plane_gradient(key)] * 2
        self.points, self.z = np.array(points), np.array(heights)
        self.gradient = np.array(gradients)
        if over_bridge:
            self.curve_over_bridge(spacing)

    def curve_over_bridge(self, spacing=0.1):
        """Between r0 and r1, where the pinky bridge is, the height goes from one plate's slope to the other's
        without a corner (a cubic, as the bridge's top is a curve), not straight from one plate's edge to the other's.
        """
        ids = [key['id'][2:] for key in self.keys]
        back = 2 * ids.index('r0') + 1  # r0's front corner; r1's back corner is the next point
        a, b = self.points[back], self.points[back + 1]
        length = np.linalg.norm(b - a)
        direction = (b - a) / length
        u = np.linspace(0, 1, max(int(np.ceil(length / spacing)), 2) + 1)[1:-1]
        slope_a, slope_b = self.gradient[back] @ direction * length, self.gradient[back + 1] @ direction * length
        z = (
            self.z[back] * (2 * u**3 - 3 * u**2 + 1)
            + slope_a * (u**3 - 2 * u**2 + u)
            + self.z[back + 1] * (-2 * u**3 + 3 * u**2)
            + slope_b * (u**3 - u**2)
        )
        gradient = self.gradient[back] + u[:, None] * (self.gradient[back + 1] - self.gradient[back])
        self.points = np.r_[self.points[: back + 1], a + u[:, None] * (b - a), self.points[back + 1 :]]
        self.z = np.r_[self.z[: back + 1], z, self.z[back + 1 :]]
        self.gradient = np.r_[self.gradient[: back + 1], gradient, self.gradient[back + 1 :]]

    @property
    def backward(self):
        """Direction of its first edge, toward the back."""
        d = self.points[0] - self.points[1]
        return d / np.linalg.norm(d)

    def extend_back(self, length):
        self.points = np.r_[[self.points[0] + length * self.backward], self.points]
        self.z = np.r_[plane_height(self.keys[0], self.points[:1]), self.z]
        self.gradient = np.r_[[plane_gradient(self.keys[0])], self.gradient]

    def extend_front(self, length):
        """The same at the front: its last edge goes on straight, in the plane of its last key."""
        forward = self.points[-1] - self.points[-2]
        self.points = np.r_[self.points, [self.points[-1] + length * forward / np.linalg.norm(forward)]]
        self.z = np.r_[self.z, plane_height(self.keys[-1], self.points[-1:])]
        self.gradient = np.r_[self.gradient, [plane_gradient(self.keys[-1])]]

    def lengths(self):
        return np.r_[0, np.cumsum(np.linalg.norm(np.diff(self.points, axis=0), axis=1))]

    def resampled(self, spacing):
        """Evenly spaced points, with heights and slopes."""
        at = self.lengths()
        t = np.linspace(0, at[-1], max(int(np.ceil(at[-1] / spacing)), 1) + 1)
        j = np.clip(np.searchsorted(at, t, side='right') - 1, 0, len(self.points) - 2)
        f = ((t - at[j]) / np.maximum(at[j + 1] - at[j], 1e-12))[:, None]
        return (
            self.points[j] + f * (self.points[j + 1] - self.points[j]),
            self.z[j] + f[:, 0] * (self.z[j + 1] - self.z[j]),
            self.gradient[j] + f * (self.gradient[j + 1] - self.gradient[j]),
        )

    def at(self, points, found):
        """Height and slope at points on the chain. It interpolates: just taking the nearest sample would make ribs
        in the floor.
        """
        points = np.where(found[:, None], points, self.points[:1])
        xy = shapely.points(points[:, 0], points[:, 1])
        t = shapely.line_locate_point(LineString(self.points), xy)
        at, g = self.lengths(), self.gradient
        return np.interp(t, at, self.z), np.c_[np.interp(t, at, g[:, 0]), np.interp(t, at, g[:, 1])]


def cross_chain(points, normals, chain):
    """Where each section crosses a chain: s (nan if it doesn't), the point, and whether it does."""
    back, out = SECTION_REACH
    sections = shapely.linestrings(np.stack([points - back * normals, points + out * normals], 1))
    crossings = shapely.intersection(sections, LineString(chain.points))
    coords, stations = shapely.get_coordinates(crossings, return_index=True)
    s = np.full(len(points), np.nan)
    hits = np.full((len(points), 2), np.nan)
    for i, xy in zip(stations, coords):
        distance = (xy - points[i]) @ normals[i]
        if np.isnan(s[i]) or distance < s[i]:
            s[i] = distance
            hits[i] = xy
    return s, hits, ~np.isnan(s)


def back_edge(region, side=1.0):
    """The edge of an opening that faces the back (side -1: the front): a point on it, its direction, its normal."""
    corners = np.asarray(orient(region, 1.0).exterior.coords)
    edges = np.diff(corners, axis=0)
    # an edge's direction turned right by 90 degrees points out of the opening
    normals = np.c_[edges[:, 1], -edges[:, 0]] / np.linalg.norm(edges, axis=1)[:, None]
    j = int(np.argmax(side * normals[:, 1]))
    return corners[j], edges[j] / np.linalg.norm(edges[j]), normals[j]


cross2 = case_keys.cross2


def column_lean(R, high, low):
    """The face's lean: as the high column leans toward the low one, at least MIN_FACE_LEAN. Also that column lean,
    and the side of the high column's keys that faces the low column.
    """
    mean_x = np.mean([key['M'][:2, 0] for key in high.keys], 0)
    side = np.sign((centre(low.keys) - centre(high.keys)) @ mean_x)
    outward = side * np.mean([key['M'][:3, 0] for key in high.keys], 0)
    lean = outward[2] / np.linalg.norm(outward[:2])
    return max(lean, R.MIN_FACE_LEAN), lean, side


def make_stations(R, high, low, high_column, low_column, low_opening):
    """A step's dict, with its stations and the plates on both sides. low_opening: the low column's opening (plan),
    whose back edge the band reaches.
    """
    low_centre = centre(low.keys)
    lean, lean_of_column, side = column_lean(R, high, low)

    # the band, up to the low column's back edge
    edge_point, edge_dir, _ = back_edge(low_opening)
    to_edge = cross2(edge_point - high.points[0], edge_dir) / cross2(high.backward, edge_dir)
    n_band = int(np.ceil(max(to_edge, 0) / R.STATION_SPACING)) if to_edge > 0 else 0
    # the band goes on past its end as far as the smoothing reaches, and those stations are dropped after it: so every
    # station of the band lies where it lies however long the band is (the opening's back edge moves with the caps'
    # clearance), and the boards cut beside the step (board_trims) hold at the stations the case checks
    sigma = R.CHAIN_SMOOTHING / R.STATION_SPACING
    past = int(4.0 * sigma + 0.5)  # gaussian_filter1d's reach (truncate 4)
    band_points = high.points[0] + (np.arange(n_band + past, 0, -1) * R.STATION_SPACING)[:, None] * high.backward

    back_key = high.keys[0]
    chain_points, chain_z, chain_gradient = high.resampled(R.STATION_SPACING)
    points = np.r_[band_points, chain_points]
    z = np.r_[plane_height(back_key, band_points), chain_z]
    gradient = np.r_[np.tile(plane_gradient(back_key), (n_band + past, 1)), chain_gradient]
    # smoothed, as the chain turns a few degrees between one key and the next
    smooth = gaussian_filter1d(points, sigma, axis=0, mode='nearest')
    z = (z + ((smooth - points) * gradient).sum(1))[past:]
    points, gradient = smooth[past:], gradient[past:]
    along = np.gradient(points, axis=0)
    along /= np.maximum(np.linalg.norm(along, axis=1), 1e-12)[:, None]
    normal = np.c_[along[:, 1], -along[:, 0]]
    normal *= np.sign(((low_centre - points) * normal).sum(1))[:, None]

    w, hits, found = cross_chain(points, normal, low)
    low_z, low_gradient = low.at(hits, found)
    return dict(
        P=points,
        N=normal,
        D=along,
        band=np.r_[np.ones(n_band, bool), np.zeros(len(chain_points), bool)],
        zH0=z,
        gH=(gradient * normal).sum(1),
        zLw=np.where(found, low_z, np.nan),
        gL=np.where(found, (low_gradient * normal).sum(1), 0.0),
        w=np.where(found, w, 0.0),
        ok=found,
        lam=np.full(len(points), lean),
        lam0=lean,
        hi=high_column,
        lo=low_column,
        kh=[key['id'] for key in high.keys],
        kl=[key['id'] for key in low.keys],
        sgx=side,
        lamc=lean_of_column,
        nband=n_band,
    )


# ---------------------------------------------------------------- obstacles
class Convex:
    """Convex solids, each cut exactly by every section that crosses it: a solid into a polygon, a flat wall into a
    line. solids: the corners (world) of each.
    """

    def __init__(self, S, solids):
        self.count = len(S['P'])
        cuts = []  # (stations, s, z): the corners of each solid's cut, padded with nan
        for corners in solids:
            corners = np.asarray(corners, float)
            a, b = edges_of(corners).T
            middle = corners.mean(0)
            reach = np.linalg.norm(corners - middle, axis=1).max()
            near = np.nonzero(np.abs(((middle[:2] - S['P']) * S['D']).sum(1)) <= reach)[0]
            if not len(near):  # no section reaches it
                continue
            offset = corners[None, :, :2] - S['P'][near, None]
            d = (offset * S['D'][near, None]).sum(2)  # each corner's distance in front of the section
            da, db = d[:, a], d[:, b]
            crosses = (da * db <= 0) & (da != db)
            t = np.where(crosses, da / np.where(crosses, da - db, 1.0), np.nan)
            points = corners[a][None] + t[:, :, None] * (corners[b] - corners[a])[None]
            s = ((points[:, :, :2] - S['P'][near, None]) * S['N'][near, None]).sum(2)
            keep = np.isfinite(s).any(1)
            # each cut's points first, then nan (an edge that the section doesn't cross)
            order = np.argsort(~np.isfinite(s[keep]), axis=1, kind='stable')[:, : max(np.isfinite(s).sum(1).max(), 1)]
            s, z = np.take_along_axis(s[keep], order, 1), np.take_along_axis(points[keep, :, 2], order, 1)
            cuts.append((near[keep], s, z))
        # the cuts' rows in one, padded with nan to the widest: extreme takes them all at once
        width = max([s.shape[1] for _, s, _ in cuts], default=1)

        def rows(k):
            return np.vstack([np.pad(cut[k], ((0, 0), (0, width - cut[k].shape[1])), constant_values=np.nan)
                              for cut in cuts] or [np.zeros((0, width))])

        self.station = np.concatenate([cut[0] for cut in cuts] or [np.zeros(0, int)])
        self.s, self.z = rows(1), rows(2)

    def extreme(self, kind, lean, bounds, where=None):
        """Per station, the most ('max') or least ('min') of s + lean z over the cuts, where a s + b z <= c for each
        (a, b, c) of bounds: an array with a value per station (-inf / inf where none). lean, a, b, c: a number, or one
        per station. where: only at these stations (a mask), -inf / inf at the others.
        """
        found = np.full(self.count, -np.inf if kind == 'max' else np.inf)
        rows = slice(None) if where is None else where[self.station]
        station = self.station[rows]
        if len(station):

            def at(value):
                return np.asarray(value)[station, None] if np.ndim(value) else value

            here = [tuple(at(value) for value in bound) for bound in bounds]
            (np.maximum if kind == 'max' else np.minimum).at(found, station,
                                                             cut_extreme(kind, self.s[rows], self.z[rows], at(lean),
                                                                         here))
        return found


def above(z):
    """extreme's bound: z > z (one per station)."""
    return (0.0, -1.0, -z)


def edges_of(corners):
    """Pairs of corners whose lines span a convex solid: the edges of its hull; of a flat wall, all pairs."""
    try:
        simplices = ConvexHull(corners).simplices
        pairs = np.r_[simplices[:, [0, 1]], simplices[:, [1, 2]], simplices[:, [0, 2]]]
    except Exception:  # flat: scipy finds no volume
        pairs = np.array([(i, j) for i in range(len(corners)) for j in range(i + 1, len(corners))])
    return np.unique(np.sort(pairs, axis=1), axis=0)


def cut_extreme(kind, s, z, lean, bounds):
    """The most or least of s + lean z over a convex cut (the hull of each row's points, nan: none), where
    a s + b z <= c for each (a, b, c) of bounds (each a number or a column). A linear value is extreme at a corner of the part of the
    hull within the bounds: one of its points, or where a line between two of them crosses a bound.
    """
    i, j = np.triu_indices(s.shape[1], 1)

    def per_row(value, rows):
        """A bound's or lean's value at some rows (None: all, as a column)."""
        return value if rows is None or not np.ndim(value) else value[rows, 0]

    def within(rows, ps, pz):
        inside = np.isfinite(ps)
        for a, b, c in bounds:
            a, b, c = (per_row(v, rows) for v in (a, b, c))
            inside &= a * ps + b * pz <= c + 1e-9
        return inside

    inside = within(None, s, z)
    value = np.where(inside, s + lean * z, np.nan)
    empty = np.isnan(value).all(1)
    found = np.where(empty[:, None], 0.0, value)
    found = np.where(empty, -np.inf if kind == 'max' else np.inf,
                     np.nanmax(found, 1) if kind == 'max' else np.nanmin(found, 1))
    for a, b, c in bounds:  # where a line between two points crosses a bound: only those lines
        level = a * s + b * z - c
        li, lj = level[:, i], level[:, j]
        rows, pairs = np.nonzero((li * lj <= 0) & (li != lj))
        li, lj = li[rows, pairs], lj[rows, pairs]
        t = li / (li - lj)
        si, sj, zi, zj = s[rows, i[pairs]], s[rows, j[pairs]], z[rows, i[pairs]], z[rows, j[pairs]]
        ps, pz = si + t * (sj - si), zi + t * (zj - zi)
        inside = within(rows, ps, pz)
        rows = rows[inside]
        values = ps[inside] + per_row(lean, rows) * pz[inside]
        (np.maximum if kind == 'max' else np.minimum).at(found, rows, values)
    return found


def cavities(keys):
    """What the case removes for the high column's keys, the corners of each solid in the world: the holders' holes for
    the switches, and the rooms below the holders (envelopes.cavity_boxes), each only where it is straight below the
    key's plate (its HALF_1U square), as stage 09 cuts them (it cuts them below what is left of the plate).
    """
    holes, rooms = [], []
    for key in keys:
        half_y = envelopes.HALF_1U * key['u']
        plate = case_keys.key_to_world(key, np.array([[x, y, 0.0] for x, y in (
            (-envelopes.HALF_1U, -half_y), (envelopes.HALF_1U, -half_y), (envelopes.HALF_1U, half_y),
            (-envelopes.HALF_1U, half_y))]))[:, :2]
        boxes = [case_keys.key_to_world(key, np.array([[x, y, z] for x in (low[0], high[0]) for y in (low[1], high[1])
                                                        for z in (low[2], high[2])], float))
                 for low, high in envelopes.cavity_boxes(half_y)]
        hole, room = (below_plan(corners, plate) for corners in boxes)
        holes.append(hole)
        rooms.append(room)
    return holes, rooms


def below_plan(corners, outline):
    """The corners of a convex solid's part straight below (or above) a convex outline in plan: cut by the vertical
    plane of each of its edges."""
    middle = outline.mean(0)
    for a, b in zip(outline, np.roll(outline, -1, 0)):
        normal = np.array([b[1] - a[1], a[0] - b[0]])
        normal *= np.sign(normal @ (a - middle))  # out of the outline
        out = (corners[:, :2] - a) @ normal
        i, j = edges_of(corners).T
        crosses = out[i] * out[j] < 0
        t = out[i][crosses] / (out[i][crosses] - out[j][crosses])
        cut = corners[i][crosses] + t[:, None] * (corners[j][crosses] - corners[i][crosses])
        corners = np.unique(np.round(np.r_[corners[out <= 0], cut], 12), axis=0)
    return corners


def step_obstacles(R, S, high, low, profile, cap_top, board, parts):
    """What limits where the face may stand: the space of the low column's caps (case_keys.cap_corners), grown by
    STEP_CAP_GAP ('caps') and by STEP_EPSILON ('near caps') and CAP_MARGIN lower, as stage 09 keeps the case out of
    them; what the case removes for the high column's switches (cavities: 'holes', 'rooms'), cut exactly (Convex);
    board, parts: the high column's boards, and its boards and sockets, as Convex.
    """

    def caps(gap):
        lower = np.array([0.0, 0.0, R.CAP_MARGIN])
        return Convex(S, [case_keys.key_to_world(key, case_keys.cap_corners(key, profile, cap_top, gap)) - lower
                          for key in low.keys])

    holes, rooms = cavities(high.keys)
    return {'caps': caps(R.STEP_CAP_GAP), 'near caps': caps(R.STEP_EPSILON), 'holes': Convex(S, holes),
            'rooms': Convex(S, rooms), 'board': board, 'parts': parts}


# ---------------------------------------------------------------- the face as it is built
def smoothstep(t):
    """A smooth curve from 0 to 1 for t from 0 to 1, flat at both ends."""
    return t * t * (3 - 2 * t)


def running_envelope(values, n, kind, sigma=None):
    """Highest ('max') or lowest ('min') of each value and its n neighbours on both sides, smoothed."""
    run = maximum_filter1d if kind == 'max' else minimum_filter1d
    envelope = run(values, size=2 * n + 1, mode='nearest')
    return gaussian_filter1d(envelope, max(n / 3.0 if sigma is None else sigma, 0.5), mode='nearest')


def shape_face(R, S, st, holes, least_lean=0.0):
    """The face as it is built from its top (st), stage 09 builds it so:
      lam         its lean: where the step is low (under 1.5 MIN_STEP_HEIGHT) it leans more, until it is a ramp to
                  the low plate's edge; and nowhere less than least_lean
      top_round   radius of the round at its top: at most STEP_ROUND and top_room
      foot_round  radius of the round at its foot: at most STEP_ROUND, and it ends on the low plate, at w or before
      top_room    the largest top round that the high column's switch holes (holes, a Convex) leave room for: the
                  round's normals all meet in its centre, and the holes beside the round (above where it ends on the
                  face) stay HOLE_CLEARANCE behind where it starts on the high plate, along the plate. So the round
                  keeps the holes behind its centre, where case/checks/gates.py measures no wall through it.
    Both rounds are shrunk alike where they would not fit on the face, and along the step neither is more than the
    least within ROUND_WINDOW stations, smoothed.
    """
    lam0 = np.maximum(np.full(len(st), S['lam0']), least_lean)
    top_z, foot_z = section_geometry(S['zH0'], S['gH'], S['zLw'], S['gL'], S['w'], st, lam0)[:2]
    height = top_z - foot_z
    with np.errstate(invalid='ignore'):  # no height where the section misses the low column
        ease = smoothstep(np.clip(np.nan_to_num((1.5 * R.MIN_STEP_HEIGHT - height) / R.MIN_STEP_HEIGHT), 0, 1))
        ramp = (S['w'] - np.maximum(st, 0)) / np.maximum(height, 1e-3)
        lam = np.where(ease > 0, lam0 + (np.maximum(lam0, ramp) - lam0) * ease, lam0)
    top_z, foot_z, foot_s, top_turn, foot_turn, top_run, foot_run = section_geometry(
        S['zH0'], S['gH'], S['zLw'], S['gL'], S['w'], st, lam)
    top_room = round_room(R, S, st, lam, top_z, np.tan(top_turn / 2), holes)
    no_plate = np.asarray(least_lean) > 0  # there the foot's round has no low plate's edge to end at
    past_foot = np.maximum(S['w'] - foot_s, np.where(no_plate, R.STEP_ROUND, 0.0))
    foot_room = past_foot / np.maximum(foot_run, 1e-6)
    top_r, foot_r = np.minimum(R.STEP_ROUND, top_room), np.minimum(R.STEP_ROUND, foot_room)
    face_length = (top_z - foot_z) * np.sqrt(1 + lam**2)
    shrink = np.minimum(1.0, face_length / np.maximum(top_r * np.tan(top_turn / 2) + foot_r * np.tan(foot_turn / 2),
                                                      1e-9))
    in_use = S['ok'] & (top_z - foot_z >= 0.5 * R.MIN_STEP_HEIGHT)
    return dict(lam=lam, top_round=smooth_radius(R, top_r * shrink, in_use),
                foot_round=smooth_radius(R, foot_r * shrink, in_use), top_room=top_room)


def segment_distance(points, start, end):
    """The distance of points (s, z) to a line from start to end."""
    along = end - start
    t = np.clip((points - start) @ along / max(along @ along, 1e-12), 0, 1)
    return np.linalg.norm(points - (start + t[:, None] * along), axis=1)


def bend_shortfall(R, S, i, lift, lean, s, z, cover):
    """How much nearer than their cover the points (s, z) in a station's section lie to the face, and to the low plane
    past its foot, with the low plane raised by lift and the face leaning lean."""
    gL = S['gL'][i]
    names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st')
    section = [np.array([S[name][i] + lift * (name == 'zLw')]) for name in names]
    top_z, foot_z, foot_s = (float(part[0]) for part in section_geometry(*section, np.array([lean]))[:3])
    points, top, foot = np.c_[s, z], np.array([S['st'][i], top_z]), np.array([foot_s, foot_z])
    end = foot + R.STEP_ROUND * np.array([1.0, gL]) / np.hypot(1.0, gL)
    above_low = z > foot_z + gL * (s - foot_s)
    outside = above_low & (s > S['st'][i] + lean * (top_z - z))  # in the open: past the face and above the low plane
    side = np.where(outside, -1.0, 1.0)
    face = cover - side * segment_distance(points, top, foot)
    low = cover - side * segment_distance(points, foot, end)
    near = s < end[0] + R.STEP_ROUND
    nearest = np.maximum(face, low) if len(points) else np.zeros(0)
    return float(nearest[near].max(initial=0.0))


BEND_LEAN_MOST = 0.3  # mm out per mm down: the most that cover_bends leans the face
BEND_LIFT_MOST = 4.0  # mm: the most that it raises the low plane
BEND_LEAN_STEP, BEND_LIFT_STEP = 0.01, 0.02
BEND_START = 8  # stations: over so many the lift begins
# mm out per mm down, per mm along the step: the most that the lean grows. The face turns by itself too, and both
# together stay under MAX_TURN
BEND_LEAN_RATE = np.radians(0.8 * MAX_TURN) / TURN_LENGTH


def cover_bends(R, S, past, points):
    """Past the low column's front the face and the low plane go on where no cap and no plate is. The strips that join
    the bottom keys' boards cross the step there, from the high plane down to the low one, and can come up through
    both. There the face leans, up to BEND_LEAN_MOST, and the low plane rises by what that leaves, the least that keeps
    BEND_COVER (and PART_COVER) over them. Both begin at the low column's last plate, and grow from nothing there: the
    lean by BEND_LEAN_RATE at most.
    points: on the strips' rooms (world); past: the stations. Returns the lean and the lift of every station (0: as it
    is).
    """
    count, cover, lam0 = len(S['P']), R.BEND_COVER + R.PART_COVER, S['lam0']
    lean, lift = np.full(count, lam0), np.zeros(count)
    along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(S['P'], axis=0), axis=1))]
    widen = BEND_START // 2  # stations: what a station needs, running_envelope gives so many before it too
    lifts = np.arange(0.0, BEND_LIFT_MOST + BEND_LIFT_STEP, BEND_LIFT_STEP)
    for i in past:
        ahead = (points[:, :2] - S['P'][i]) @ S['D'][i]
        near = np.abs(ahead) < cover
        s = (points[near, :2] - S['P'][i]) @ S['N'][i]
        here = (s > -SECTION_REACH[0]) & (s < SECTION_REACH[1])
        if here.any():  # a ball of the cover around each point, where this section cuts it
            section = s[here], points[near, 2][here], np.sqrt(cover**2 - ahead[near][here] ** 2)
            grown = BEND_LEAN_RATE * (along[max(i - widen, past[0])] - along[past[0]])
            most = min(BEND_LEAN_MOST, lam0 + grown)
            leans = np.append(np.arange(lam0, most, BEND_LEAN_STEP), most)
            fits = ((up, out) for up in lifts for out in leans if bend_shortfall(R, S, i, up, out, *section) <= 0)
            lift[i], lean[i] = next(fits, (BEND_LIFT_MOST, most))
    begin = smoothstep(np.clip((np.arange(count) - past[0]) / BEND_START, 0, 1)) if len(past) else 0.0
    if lift.any():
        lift = running_envelope(lift, widen, 'max') * begin
    if (lean > lam0).any():
        lean = lam0 + running_envelope(lean - lam0, widen, 'max')
    return np.where(lean > lam0, lean, 0.0), lift


ROOM_HALVINGS = 24  # round_room finds the radius to STEP_ROUND / 2**24


def round_room(R, S, st, lam, top_z, tangent, holes):
    """shape_face's top_room: the largest radius, up to STEP_ROUND, at which no point of the holes above where the
    round ends on the face (z - lam s more than there) is less than HOLE_CLEARANCE behind where it starts on the high
    plate, along the plate (u = (s + gH z) / high_len). A larger round reaches further back and lower, so the radii
    that fit are those up to one: STEP_ROUND where it fits, else found by halving, at those stations only.
    """
    gH = S['gH']
    high_len, slant = np.sqrt(1 + gH**2), np.sqrt(1 + lam**2)
    corner = (st + gH * top_z) / high_len  # u of the face's top

    def fits(radius, where=None):
        reach = radius * tangent  # from the corner to where the round starts and ends
        beside = holes.extreme('max', gH, [(lam, -1.0, lam * st + reach * slant - top_z)], where) / high_len
        return beside + R.HOLE_CLEARANCE <= corner - reach

    low, high = np.zeros(len(st)), np.full(len(st), R.STEP_ROUND)
    with np.errstate(invalid='ignore'):
        halved = ~fits(high)
        for _ in range(ROOM_HALVINGS):
            middle = 0.5 * (low + high)
            fit = fits(middle, halved)
            low, high = np.where(fit, middle, low), np.where(fit, high, middle)
        return np.where(halved, np.where(fits(high, halved), high, low), high)


def smooth_radius(R, radius, in_use):
    """A round's radius along the step: no more than the least within ROUND_WINDOW stations where the step is in use,
    smoothed, and at most STEP_ROUND."""
    envelope = running_envelope(np.where(in_use, radius, R.STEP_ROUND), R.ROUND_WINDOW, 'min')
    return np.clip(np.minimum(radius, envelope), 0, R.STEP_ROUND)


# ---------------------------------------------------------------- what limits the face
def or_unlimited(limit, value):
    return np.where(np.isfinite(limit), limit, value)


def limits(R, S, obstacles, st):
    """What limits the face's top, given where it is now (st; the limits lean with the face) and as it is built there
    (shape_face: S's lam and top_round), as arrays with a value per station:
      rim, board   the least s that leaves MIN_WALL (and PART_COVER) around what the case removes for the high
                   column's switches, BOARD_COVER over its boards; need: the larger (-inf: none near)
      parts        the least s that keeps BOARD_COVER (and PART_COVER) over its boards and sockets (-NO_LIMIT: none
                   near). A part holds the face out WINDOW stations along too: past the end of a part, a face that came
                   in at once would pass closer to its corner than its own section shows.
      cap          the greatest s that keeps out of the low column's caps' space (inf: none near). Behind the
                   number row the wall goes on up from the face's top, straight up (the opening's wall, to the case's
                   top): there the caps above the face's top count too.
      upper        cap, or STEP_EPSILON from the caps where a need or a part is within NEED_REACH stations; never
                   past where the face's foot would be at the low plate's edge
      reach        STEP_EPSILON from the caps everywhere, the same: as far as the low column's caps allow
      needed       the most that a need or a part asks within NEED_REACH stations
      round        the least s that leaves room for the top round
      in_use       the stations that make the step: it meets the low column there, and drops enough
    and section_geometry's results (geometry).
    The needs are measured as case/checks/gates.py measures a wall: along the face's normals, from the face below its
    top round. The round's own normals all meet in its centre, and the switch holes beside it stay behind that
    (shape_face's top_room); the rest (the rooms below the holders, the boards, the sockets) lies deeper below the
    plate than any top round.
    """
    lam = S['lam']
    geometry = section_geometry(S['zH0'], S['gH'], S['zLw'], S['gL'], S['w'], st, lam)
    top_z, foot_z, _, top_turn, _, top_run, foot_run = geometry
    slant = np.sqrt(1 + lam**2)
    # z - lam s where the top round ends on the face: a point's normal meets the face below its round where its own
    # z - lam s is no more
    round_end = top_z - lam * st - S['top_round'] * np.tan(top_turn / 2) * slant

    def least(name, margin):
        found = obstacles[name].extreme('max', lam, [above(foot_z - margin), (-lam, 1.0, round_end)])
        return found - lam * top_z + margin * slant

    cavity = np.maximum(least('holes', MIN_WALL), least('rooms', MIN_WALL))
    board, rim = least('board', R.BOARD_COVER), cavity + R.PART_COVER * slant
    parts = or_unlimited(least('parts', R.BOARD_COVER) + R.PART_COVER * slant, -NO_LIMIT)
    parts = maximum_filter1d(parts, size=2 * R.WINDOW + 1, mode='nearest')
    def cap_limit(caps):
        beside = obstacles[caps].extreme('min', lam, [above(foot_z), (0.0, 1.0, top_z)]) - lam * top_z
        return np.minimum(beside, np.where(S['band'], obstacles[caps].extreme('min', 0.0, [above(top_z)]), np.inf))

    cap = cap_limit('caps')

    need = np.maximum(rim, board)
    height = top_z - foot_z
    gap = S['w'] - lam * height  # here the face's foot would be at the low plate's edge
    near_cap = cap_limit('near caps')
    needs = np.maximum(or_unlimited(need, -NO_LIMIT), parts)
    needed = maximum_filter1d(needs, size=2 * R.NEED_REACH + 1, mode='nearest')
    upper_far = np.minimum(or_unlimited(cap, NO_LIMIT), gap)
    reach = np.minimum(or_unlimited(near_cap, NO_LIMIT), gap)
    upper = np.maximum(upper_far, np.minimum(needed, reach))
    round_room = np.maximum(gap, 0) * top_run / (top_run + foot_run)
    return dict(
        rim=rim, board=board, need=need, parts=parts, needed=needed, cap=cap, upper=np.where(S['ok'], upper, NO_LIMIT),
        upper_far=upper_far, reach=np.where(S['ok'], reach, NO_LIMIT),
        round=np.minimum(R.STEP_ROUND * top_run, round_room), height=height,
        in_use=S['ok'] & (height >= 0.5 * R.MIN_STEP_HEIGHT), geometry=geometry,
    )


# ---------------------------------------------------------------- the face's top: one smooth line
def along_step(S):
    """Each station's distance along the step."""
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(S['P'], axis=0), axis=1))]


def line_basis(R, S):
    """The face's top as one smooth line: a cubic spline along the step, its knots TURN_LENGTH apart (the length the
    gate measures a turn over), one of them where the band ends: st = B c for its coefficients c. Returns B and the rows
    on c that keep it smooth, lower <= A c <= upper: its second derivative within +-FACE_BEND at every knot, so
    everywhere, as it is straight between knots; in the band 0 (straight, up to the first station of the well), its
    slope within +-BAND_TILT. And the band's slope (a row).
    """
    along, n_band = along_step(S), S['nband']
    start = along[n_band] if n_band < len(along) else along[-1]
    first, last = np.floor((along[0] - start) / TURN_LENGTH), np.ceil((along[-1] - start) / TURN_LENGTH)
    knots = start + TURN_LENGTH * np.arange(first - 3, last + 4)
    count = len(knots) - 4
    spline = BSpline(knots, np.eye(count), 3)
    B = sparse.csr_matrix(np.where(np.abs(values := spline(along)) > 1e-12, values, 0.0))
    inner = knots[3:-3]
    second = spline.derivative(2)(inner)
    second[np.abs(second) < 1e-12] = 0.0
    slope = spline.derivative(1)(start)[None]
    band = 1 if n_band else 0
    bend = np.where(inner <= start + 1e-9, 0.0, R.FACE_BEND) if n_band else np.full(len(inner), R.FACE_BEND)
    bound = np.r_[bend, np.full(band, R.BAND_TILT)]
    A = sparse.csr_matrix(np.vstack([second] + [slope] * band))
    return B, A, -bound, bound, sparse.csr_matrix(slope)


# A turn's |d| (turn_model) is held as |across . d| + |up . d|, its parts across the face and up it (its normal turns
# within its plane): never less than |d|, and more only by about |up|, which the face's one lean keeps below a fortieth
# of TURN_UNIT. Four rows a pair, for every pair the gate measures.
TURN_UNIT = 2 * np.sin(np.radians(MAX_TURN) / 2)  # |d| of MAX_TURN
# The face's program is solved by HiGHS's dual simplex, as scipy's linprog runs it; its presolve finds some of these
# programs infeasible that are not. Every row is scaled to its largest coefficient (mm of st), and the solver meets a
# row to within MET_TOLERANCE: a need the face rests on is met within that, and the rooms count it so. The objective
# is in mm of st too: the sum of st, each coefficient the shares of its stations. Not the mean: its coefficients are so
# small that the solvers stop short of the farthest line. The dual simplex can still end without an answer at its first
# step (HiGHS's 'Not Set'). Those programs the primal simplex solves (FALLBACK), which stalls on others ('Unknown'), so
# it is only the fallback. What both stall on, the interior point method solves (LAST).
MET_TOLERANCE = 1e-7
SOLVER = dict(method='highs-ds', options={'presolve': False, 'primal_feasibility_tolerance': MET_TOLERANCE})
FALLBACK = dict(method='highs-ds', options={**SOLVER['options'], 'simplex_strategy': 4})  # HiGHS's primal simplex
LAST = dict(method='highs-ipm', options=SOLVER['options'])
STALLED = 4  # linprog's status where HiGHS's simplex ends without an answer
NEEDS = ('parts', 'rim')  # what the face must stand out past (limits)


def scaled(A, upper):
    """The rows A x <= upper with a finite upper, each scaled to its largest coefficient."""
    A, upper = sparse.csr_matrix(A), np.asarray(upper, float)
    keep = np.isfinite(upper)
    A, upper = A[keep], upper[keep]
    size = abs(A).max(1).toarray().ravel()
    scale = 1.0 / np.where(size > 0, size, 1.0)
    return sparse.diags(scale) @ A, scale * upper


def turn_rows(B, model):
    """The rows over c that hold every turn of turn_model within MAX_TURN: +-across . d +- up . d <= TURN_UNIT, in the
    plane across the pair's first normal, d = J B c - offset."""
    first = model['first']
    across = np.cross(first, [0.0, 0.0, 1.0])
    across /= np.linalg.norm(across, axis=1)[:, None]
    up = np.cross(across, first)
    count = len(first)
    J = (model['J'] @ B).tocsr()
    rows, upper = [], []
    for unit in (across + up, across - up, -across + up, -across - up):
        dot = sparse.csr_matrix((unit.ravel(), (np.repeat(np.arange(count), 3), np.arange(3 * count))),
                                shape=(count, 3 * count))
        rows.append(dot @ J)
        upper.append(TURN_UNIT + (unit * model['offset']).sum(1))
    return sparse.vstack(rows), np.concatenate(upper)


def solve_face(R, S, least, top, reach, model):
    """The face's top, st = B c (line_basis), by one linear program. Hard: the line's own rows (line_basis); at each
    station at most reach (as near the caps as it may come) and at least least (its needs); every turn within MAX_TURN
    (turn_rows). It stays within top (where place_face would have it stand) wherever a line can: where none can, it
    goes past top by the least it must, all stations together (e, how far past top at each, summed), and no further
    there. Its objective: as far out as it may stand, the sum of st the greatest. That line is one: no other line has
    its sum. Where the hard rows have no line, the face is refused: then it is placed the same way with every need short
    by the least amount that lets a line meet them all alike (t, one more variable), so a face that falls short by a
    little stands where it would have, not elsewhere; where no line keeps its turns at all, the face stays where the
    model measured it. Returns st and what refuses it: None, 'needs' or 'turn'.
    """
    B, A_line, line_lower, line_upper, _ = line_basis(R, S)
    m = B.shape[1]
    equal = line_lower == line_upper
    hard = [scaled(A_line[~equal], line_upper[~equal]), scaled(-A_line[~equal], -line_lower[~equal]),
            scaled(B, np.where(reach < NO_LIMIT, reach, np.inf))]
    if model is not None and len(model['a']):
        hard.append(scaled(*turn_rows(B, model)))
    A_hard = sparse.vstack([rows for rows, _ in hard]).tocsr()
    b_hard = np.concatenate([upper for _, upper in hard])
    needed = least > -NO_LIMIT
    within = top < np.minimum(reach, NO_LIMIT)  # where top holds the face in more than reach
    bounds = (-SECTION_REACH[0], SECTION_REACH[1])

    def solve(objective, A_ub, b_ub, extra=0):
        """The program over c and `extra` more variables, at least 0; where the dual simplex stalls, by the primal,
        and where that stalls too, by the interior point method."""
        A_eq = sparse.hstack([A_line[equal], sparse.csr_matrix((int(equal.sum()), extra))]) if equal.any() else None
        program = dict(A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=np.zeros(int(equal.sum())) if equal.any() else None,
                       bounds=[bounds] * m + [(0.0, None)] * extra)
        fit = linprog(objective, **program, **SOLVER)
        if fit.status == STALLED:
            with warnings.catch_warnings():  # scipy hands HiGHS's simplex_strategy on as it is, and says so
                warnings.filterwarnings('ignore', 'Unrecognized options detected', OptimizeWarning)
                fit = linprog(objective, **program, **FALLBACK)
        if fit.status == STALLED:
            fit = linprog(objective, **program, **LAST)
        return fit

    def farthest(top, A_need, b_need):
        """The line as far out as it may stand within top: the sum of st the greatest."""
        A_top, b_top = scaled(B[within], top[within])
        return solve(-np.asarray(B.sum(0)).ravel(), sparse.vstack([A_hard, A_top, A_need]),
                     np.r_[b_hard, b_top, b_need])

    def standing(least):
        """The line as far out as it may stand meeting least: within top, or past it by the least it must."""
        A_need, b_need = scaled(-B[needed], -least[needed])
        fit = farthest(top, A_need, b_need)
        if fit.status == 2:  # no line within top: past it by the least it must
            count = int(within.sum())
            A_past, b_past = scaled(sparse.hstack([B[within], -sparse.eye(count)]), top[within])
            A_ub = sparse.vstack([sparse.hstack([A_hard, sparse.csr_matrix((A_hard.shape[0], count))]), A_past,
                                  sparse.hstack([A_need, sparse.csr_matrix((A_need.shape[0], count))])])
            past = solve(np.r_[np.zeros(m), np.ones(count)], A_ub, np.r_[b_hard, b_past, b_need], count)
            if past.status == 0:  # as far out as it may stand past top by that much (met within MET_TOLERANCE)
                beyond = top.copy()
                beyond[within] += past.x[m:] + MET_TOLERANCE
                fit = farthest(beyond, A_need, b_need)
            else:
                fit = past
        return fit

    fit = standing(least)
    refused = None
    if fit.status == 2:
        refused = 'needs'
        short, b_short = scaled(sparse.hstack([-B[needed], -sparse.csr_matrix(np.ones((needed.sum(), 1)))]),
                                -least[needed])
        fit = solve(np.r_[np.zeros(m), 1.0], sparse.vstack([sparse.hstack([A_hard, sparse.csr_matrix(
            (A_hard.shape[0], 1))]), short]), np.r_[b_hard, b_short], 1)
        if fit.status == 0:  # the line as it stands with every need short by that least amount, all alike
            closest = standing(np.where(needed, least - fit.x[m] - MET_TOLERANCE, least))
            fit = closest if closest.status == 0 else fit
    if fit.status == 2:  # no line keeps its turns, whatever the needs
        st, refused = model['st'], 'turn'
    elif fit.status == 0:
        st = B @ fit.x[:m]
    else:
        raise RuntimeError('step c%d|c%d: no line for the face: %s' % (S['hi'], S['lo'], fit.message))
    return st, refused


FACE_ROUNDS = (3, 16)  # place_face: at least, at most so many rounds


def place_face(R, S, obstacles, needs=NEEDS, start=None):
    """Choose st, the s of the face's top, once (solve_face): below the caps (upper), above what the high column's
    parts, switch holes and boards need (needs), and as far out as the needs of the well ask, all along the step: the
    greatest of them over the well's stations; in the band as far out as its boards ask, if more. With no needs: the
    face as far out as the low column's caps allow (reach), which board_trims cuts the boards back to.
    The limits lean with the face and depend on its top round, whose radius depends on where the face stands
    (shape_face). So it takes rounds, each the same program, its limits and turns measured at the face before, with
    that face's lean and a top round no larger than any face the program has placed gets (none placed: STEP_ROUND). The
    rounds start from start, or from the face as far out as the caps allow (the face can't stand further out than
    that). A larger round leaves more wall below it (limits), so after FACE_ROUNDS[0] rounds they stop where the face,
    measured where it stands, meets its needs and gets rounds at least as large as it was measured with; or where it is
    refused; or after FACE_ROUNDS[1]. Then the face is shaped where it stands (S gets shape_face's arrays) and measured
    there once more: those are the limits it returns (limits), with what refuses the face ('refused'): None where it
    meets every need and turn; else the need it falls short of the most, or 'turn'.
    """

    def shortest(found):
        """The least room of each need where the face stands (rooms)."""
        return {name: np.min(room) for name, room in rooms(R, S, st, found, needs).items() if name in needs}

    if start is None:
        start = place_face(R, S, obstacles, ())[0] if needs else np.zeros(len(S['P']))
    st = start.copy()
    radius = np.full(len(st), R.STEP_ROUND)
    refused, smaller = None, np.ones(len(st), bool)
    shaped = shape_face(R, S, st, obstacles['holes'])  # the face as built from st, kept until st moves
    for count in range(1, FACE_ROUNDS[1] + 1):
        S.update(shaped, top_round=radius)
        found = limits(R, S, obstacles, st)
        if count > FACE_ROUNDS[0] and not smaller.any() and min(shortest(found).values(), default=0.0) >= 0:
            break  # it stands where it meets its needs
        lower = np.maximum(or_unlimited(found['need'], -NO_LIMIT), found['round'])
        in_well = S['ok'] & ~S['band'] & (found['height'] >= R.MIN_STEP_HEIGHT)
        if not in_well.any():  # a low step, nowhere as tall at its face as between its plates: wherever it is in use
            in_well = found['in_use'] & ~S['band']
        level = float(np.max(np.where(in_well, lower, -NO_LIMIT)))
        slant = np.sqrt(1 + S['lam'] ** 2)
        band_need = or_unlimited(found['board'], -NO_LIMIT) + R.BAND_COVER * slant
        target = np.where(S['band'], np.maximum(level, band_need), level)
        least = np.max([np.full(len(st), -NO_LIMIT)] + [
            np.where(found['in_use'], or_unlimited(found[name], -NO_LIMIT), -NO_LIMIT) for name in needs], axis=0)
        # or as far as a need within NEED_REACH asks, where that is more: as near the caps as upper lets it come
        top = np.minimum(found['upper'], np.maximum(target, found['needed'])) if needs else found['reach']
        st, refused = solve_face(R, S, least, top, found['reach'], turn_model(R, S, st, found))
        shaped = shape_face(R, S, st, obstacles['holes'])
        placed = shaped['top_round']
        smaller = found['in_use'] & (placed < radius)
        if refused is None:
            radius = np.where(smaller, placed, radius)
        elif count >= FACE_ROUNDS[0]:
            break
    S.update(shaped)
    found = limits(R, S, obstacles, st)
    # measured where it stands, as it is built there: the need it falls short of the most, or a turn too large
    room = rooms(R, S, st, found, needs)
    short = {name: np.min(room[name]) for name in needs}
    refused = None
    if short and min(short.values()) < 0:
        refused = min(short, key=short.get)
    elif np.min(room['turn']) < 0:
        refused = 'turn'
    found['level'], found['refused'], found['rounds'] = level, refused, count
    return st, found


# ---------------------------------------------------------------- how the face turns
def turn_weights(R, point):
    """How case/checks/gates.py weighs the face around each station's point (at half the face's height) when it takes
    the face's mean normal there: its faces within TURN_REACH of the point, by their area. The face is flat between two
    stations' sections (a piece), so piece j's weight is its area in the disc of radius TURN_REACH around the point:
    between its ends u0 and u1 along the step, as far from the point, the disc's width 2 sqrt(TURN_REACH^2 - u^2)
    integrated (area). A matrix: one row a station, one column a piece.
    """
    n, r = len(point), TURN_REACH

    def area(u):
        u = np.clip(u, -r, r)
        return u * np.sqrt(r * r - u * u) + r * r * np.arcsin(u / r)

    step = np.linalg.norm(np.diff(point, axis=0), axis=1)
    step = np.where(np.isfinite(step), step, R.STATION_SPACING)  # where the face isn't (no section): its spacing
    at = np.r_[0.0, np.cumsum(step)]
    station, piece = [], []
    for offset in range(-int(np.ceil(r / R.STATION_SPACING)) - 1, int(np.ceil(r / R.STATION_SPACING)) + 1):
        i = np.arange(max(0, -offset), min(n, n - 1 - offset))
        station.append(i)
        piece.append(i + offset)
    station, piece = np.concatenate(station), np.concatenate(piece)
    weight = area(at[piece + 1] - at[station]) - area(at[piece] - at[station])
    keep = weight > 0
    return sparse.csr_matrix((weight[keep], (station[keep], piece[keep])), shape=(n, max(n - 1, 0)))


def turn_model(R, S, st, found, derivative=True):
    """How the face turns every TURN_LENGTH along the step, wherever it may show between its rounds, as
    case/checks/gates.py measures it (turn_weights): the mean normal of the face within TURN_REACH of the point at half
    its height (at st), each piece of the face between two stations (as stage 09 builds it, flat between sections)
    weighed by its area within that reach; and between every two stations that far apart (a, b) the difference d of
    those means: |d| = 2 sin(turn / 2). With derivative, also J: how d changes with st (three rows a pair), so that near
    st d = d + J (st' - st). first: the mean normal at a.
    """
    n = len(st)
    every = max(int(round(TURN_LENGTH / R.STATION_SPACING)), 1)
    top_z, foot_z = found['geometry'][:2]
    middle = 0.5 * (top_z + foot_z)
    s = st + S['lam'] * (top_z - middle)
    point = np.c_[S['P'] + s[:, None] * S['N'], middle]
    along = np.diff(point, axis=0)  # piece j: from station j to j + 1
    down = np.c_[S['lam'][:, None] * S['N'], -np.ones(n)]
    piece_down = 0.5 * (down[:-1] + down[1:])
    raw = np.cross(piece_down, along)
    sign = np.sign((raw[:, :2] * (S['N'][:-1] + S['N'][1:])).sum(1))
    raw *= sign[:, None]
    length = np.maximum(np.linalg.norm(raw, axis=1), 1e-12)
    normal = raw / length[:, None]
    with np.errstate(invalid='ignore', divide='ignore'):
        # the gate measures where the face shows 0.6 mm between its rounds, and leans as the column (not eased,
        # shape_face): every such station where the face is (in use), and the pieces between two of them
        tall = found['in_use'] & (np.abs(S['lam'] - S['lam0']) < 1e-6)
        shown = tall[:-1] & tall[1:] & np.isfinite(normal).all(1)
        window = turn_weights(R, point) @ sparse.diags(shown.astype(float))
        window.eliminate_zeros()
        mean = window @ np.nan_to_num(normal)
        size = np.linalg.norm(mean, axis=1)
        unit = mean / size[:, None]
    a = np.arange(n - every)
    b = a + every
    keep = tall[a] & tall[b] & np.isfinite(unit[a]).all(1) & np.isfinite(unit[b]).all(1)
    a, b = a[keep], b[keep]
    model = dict(a=a, b=b, d=unit[b] - unit[a], first=unit[a], st=st)
    if derivative:
        # each point moves along its N with st, and so each piece's ends
        j = np.arange(n - 1)
        rows, cols = np.r_[j, j], np.r_[j + 1, j]
        coefficient = np.r_[np.ones(n - 1), -np.ones(n - 1)]
        moved = np.c_[S['N'][cols], np.zeros(len(cols))] * coefficient[:, None]
        changed = np.cross(piece_down[rows], moved) * sign[rows, None]
        # of a piece's normal: the change of its raw normal across it, over its length
        changed -= normal[rows] * (normal[rows] * changed).sum(1)[:, None]
        changed /= length[rows, None]
        changed[~np.isfinite(changed)] = 0.0  # where the face isn't (no section): no weight in the mean
        three = np.arange(3)
        J_normal = sparse.csr_matrix(
            (changed.ravel(), ((3 * rows[:, None] + three).ravel(), np.repeat(cols, 3))), shape=(3 * (n - 1), n)
        )
        J_mean = sparse.kron(window, sparse.eye(3)) @ J_normal
        # of the unit mean: the same, across it
        station = np.flatnonzero(np.isfinite(unit).all(1))
        across = (np.eye(3)[None] - unit[station, :, None] * unit[station, None, :]) / size[station, None, None]
        to_unit = sparse.csr_matrix(
            (across.ravel(), ((3 * station[:, None, None] + three[None, :, None] + 0 * three).ravel(),
                              (3 * station[:, None, None] + 0 * three[:, None] + three).ravel())),
            shape=(3 * n, 3 * n),
        )
        pairs = np.arange(len(a))
        difference = sparse.csr_matrix(
            (np.r_[np.ones(3 * len(a)), -np.ones(3 * len(a))],
             (np.r_[(3 * pairs[:, None] + three).ravel(), (3 * pairs[:, None] + three).ravel()],
              np.r_[(3 * b[:, None] + three).ravel(), (3 * a[:, None] + three).ravel()])),
            shape=(3 * len(a), 3 * n),
        )
        model['J'] = (difference @ to_unit @ J_mean).tocsr()
        model['offset'] = (model['J'] @ st).reshape(-1, 3) - model['d']  # d = J st' - offset near st
    return model


def face_turns(R, S, st, found):
    """How far the face turns every TURN_LENGTH along the step (degrees), as the gate measures it (turn_model), but
    between every two stations that far apart, not only those it samples; and at which station.
    """
    model = turn_model(R, S, st, found, derivative=False)
    turn = np.degrees(2 * np.arcsin(np.clip(np.linalg.norm(model['d'], axis=1) / 2, 0, 1)))
    return turn, model['b']


# ---------------------------------------------------------------- the rooms of a step
def rooms(R, S, st, found, needs=NEEDS):
    """How much room the step has at each station, below 0 too little: {what: array}. Each need (NEEDS): how far the
    face stands out past it, 0 where it rests on it (within MET_TOLERANCE, as the solver meets it); 'turn': how much
    less than MAX_TURN (degrees) the face turns over the TURN_LENGTH before the station. inf where nothing limits it.
    """
    use = found['in_use']
    result = {}
    for name in needs:
        need = found[name]
        room = np.where(use & np.isfinite(need) & (need > -NO_LIMIT), st - need, np.inf)
        result[name] = np.where(room < -MET_TOLERANCE, room, np.maximum(room, 0.0))
    turns, at = face_turns(R, S, st, found)
    result['turn'] = np.full(len(st), np.inf)
    result['turn'][at] = np.where(turns > 0, MAX_TURN - turns, np.inf)
    return result


def has_step(R, left, right):
    """Does the case have a step between two columns (their keys)? case_keys.plane_difference at least
    MIN_STEP_HEIGHT. Returns the high and the low column's keys, or None.
    """
    difference = case_keys.plane_difference(left, right)
    found = None
    if abs(difference) >= R.MIN_STEP_HEIGHT:
        found = (right, left) if difference > 0 else (left, right)
    return found


# ---------------------------------------------------------------- the layout's view of a step
def solid_corners(key, rectangles, z0, z1):
    """The corners of boxes under a key, each a rectangle (x0, y0, x1, y1) in its axes from z0 to z1, in the world."""
    return [
        case_keys.key_to_world(key, np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float))
        for x0, y0, x1, y1 in rectangles
    ]


# ---------------------------------------------------------------- the boards beside a step
# A key's board under the high column comes in from its edge that faces a step, where the face that the low column's
# caps allow (place_face with no needs) would not keep BOARD_COVER over it: each rectangle of it (an island, an ear) cut
# back along the key's x, as far as board_trims finds. The cut keeps the boards' least gap from their copper
# (trim_rooms).
CUT_HALVINGS = 20  # board_trims finds a cut to HALF_1U / 2**20


def cut_rectangle(rectangle, side, cut):
    """A rectangle (x0, y0, x1, y1) in a key's axes, its edge on the side (+1: x1, -1: x0) moved in by cut."""
    x0, y0, x1, y1 = rectangle
    return (x0, y0, x1 - cut, y1) if side > 0 else (x0 + cut, y0, x1, y1)


def board_solids(key, rectangles, z_mid, half):
    """The board and the board with its sockets under a key, each rectangle a board slab and its socket below,
    SOCKET_INSET inside: corners in the world (solid_corners)."""
    sockets = [(x0 + SOCKET_INSET, y0 + SOCKET_INSET, x1 - SOCKET_INSET, y1 - SOCKET_INSET)
               for x0, y0, x1, y1 in rectangles]
    return (solid_corners(key, rectangles, z_mid - half, z_mid + half)
            + solid_corners(key, sockets, z_mid - half - SOCKET_HEIGHT, z_mid - half))


def high_boards(S, keys, boards, side=None, cuts=None):
    """The boards under the high column's keys, as the step measures them (step_obstacles' board and parts): the
    rectangles of each key's boards (boards(key), as layout_step takes it), each cut back by cuts on the side (None: as
    they are). The layout, stage 03 and odyssey.py's check measure these same boards: the left board's, and both boards
    with their sockets (board_solids), as Convex.
    """
    board, parts = [], []
    for i, key in enumerate(keys):
        (left, right), z_mid, half, _ = boards(key)
        if cuts is not None:
            left, right = ([cut_rectangle(r, side[i], c) for r, c in zip(rectangles, board_cuts)]
                           for rectangles, board_cuts in zip((left, right), cuts[key['id']]))
        board += solid_corners(key, left, z_mid - half, z_mid + half)
        parts += board_solids(key, list(left) + list(right), z_mid, half)
    return Convex(S, board), Convex(S, parts)


def board_trims(R, S, st, keys, boards, side):
    """How far each rectangle of the boards under the high column's keys (boards(key), as layout_rooms takes it) comes
    in from its edge on the side (+1 / -1 in each key's x, toward the low column) so that it and its socket keep
    BOARD_COVER + PART_COVER inside the face st, as limits measures the parts (along the face's normals; a part holds
    WINDOW stations along), but up to the face's top: the face that the program places with the needs gets its own top
    round (shape_face), and a smaller one leaves more of the parts below it, so the cut holds whatever the round:
    {key id: (cuts of the left board's rectangles, of the right's)}, mm. The cut moves a plane of the key's x, so the
    least cut that is enough is found by halving.
    """
    lam = S['lam']  # the face as place_face shaped it at st
    top_z, foot_z = section_geometry(S['zH0'], S['gH'], S['zLw'], S['gL'], S['w'], st, lam)[:2]
    in_use = S['ok'] & (top_z - foot_z >= 0.5 * R.MIN_STEP_HEIGHT)
    slant = np.sqrt(1 + lam**2)
    top_end = top_z - lam * st
    # a need at a station holds the face WINDOW stations along: it must stay within the least face there
    face = minimum_filter1d(np.where(in_use, st, np.inf), size=2 * R.WINDOW + 1, mode='nearest')
    cuts = {}
    for key, s in zip(keys, side):
        (left, right), z_mid, half, _ = boards(key)
        X, origin = key['M'][:3, 0], key['M'][:3, 3]
        # the key's x at s, z across each station: a s + b z + offset
        a, b = s * (S['N'] @ X[:2]), s * X[2]
        offset = s * (S['P'] @ X[:2] - origin @ X)
        here = []
        for rectangles in (left, right):
            board_cut = []
            for rectangle in rectangles:
                edge = s * cut_rectangle(rectangle, 1, 0)[2 if s > 0 else 0]
                solids = [Convex(S, [corners]) for corners in board_solids(key, [rectangle], z_mid, half)]
                insets = (0.0, SOCKET_INSET)

                def enough(cut):
                    need = np.max([solid.extreme('max', lam, [above(foot_z - R.BOARD_COVER), (-lam, 1.0, top_end),
                                                              (a, b, edge - inset - cut - offset)])
                                   for solid, inset in zip(solids, insets)], axis=0)
                    need = need - lam * top_z + (R.BOARD_COVER + R.PART_COVER) * slant
                    return np.all(~np.isfinite(need) | (need <= face + MET_TOLERANCE))

                low, high = 0.0, envelopes.HALF_1U
                if not enough(low):
                    for _ in range(CUT_HALVINGS):
                        middle = 0.5 * (low + high)
                        low, high = (low, middle) if enough(middle) else (middle, high)
                    low = high
                board_cut.append(low)
            here.append(board_cut)
        cuts[key['id']] = tuple(here)
    return cuts


def trim_rooms(cuts, keys, boards, side):
    """How much nearer to the copper than the boards allow each key's cut edges could still come: {key id: mm} (inf:
    not cut). boards(key)'s last item: the copper under the key on the left and the right board, shapely geometry in
    its axes, and the least gap from an edge to it. Only the part of a cut edge that is the board's edge counts (not
    where another rectangle goes on past it).
    """
    found = {}
    for key, s in zip(keys, side):
        (left, right), _, _, (*copper, least_gap) = boards(key)
        room = np.inf
        for rectangles, board_cuts, metal in zip((left, right), cuts[key['id']], copper):
            pieces = [cut_rectangle(r, s, c) for r, c in zip(rectangles, board_cuts)]
            outline = shapely.union_all([shapely.box(*r) for r in pieces]).boundary
            for piece, c in zip(pieces, board_cuts):
                if c > 0:
                    x = piece[2] if s > 0 else piece[0]
                    edge = shapely.intersection(LineString([(x, piece[1]), (x, piece[3])]), outline)
                    if not edge.is_empty:
                        room = min(room, shapely.distance(edge, metal) - least_gap)
        found[key['id']] = room
    return found


def layout_step(R, left, right, profile, boards, cut=True):
    """The step between two neighbouring columns, from their keys, as stage 03 would make it with the boards
    board_trims cuts back: (the step, its high and low column (Chain), obstacles, the side of the high keys that faces
    the low column, the cuts, and the face as far out as the caps allow), or None where there is no step. The low
    column's opening (its back edge ends the band) is case_keys.column_opening, as stage 01 makes it. boards(key): the
    rectangles of a key's board as the left and as the right board lie under it, (left, right), each a list (x0, y0,
    x1, y1) in the key's axes, its board's middle at z_mid, its half thickness, and the copper on them (trim_rooms); its
    sockets SOCKET_INSET inside. cut: False where the boards are already cut back (as made).
    """
    pair = has_step(R, left, right)
    found = None
    if pair is not None:
        high_keys, low_keys = pair
        high, low = Chain(high_keys, centre(low_keys)), Chain(low_keys, centre(high_keys))
        columns = int(high.keys[0]['id'][1]), int(low.keys[0]['id'][1])
        outlines = [case_keys.cap_outline(key, profile, R.CAP_TOP, R.CAP_CLEARANCE) for key in low.keys]
        S = make_stations(R, high, low, *columns, case_keys.column_opening(outlines, R.MERGE_TOLERANCE))
        side = [facing_side(key, centre(low.keys)) for key in high.keys]

        def obstacles(cuts):
            return step_obstacles(R, S, high, low, profile, R.CAP_TOP, *high_boards(S, high.keys, boards, side, cuts))

        cuts = {key['id']: tuple([0.0] * len(rectangles) for rectangles in boards(key)[0]) for key in high.keys}
        reach, _ = place_face(R, S, obstacles(cuts), needs=())
        if cut:
            cuts = board_trims(R, S, reach, high.keys, boards, side)
        found = S, high, low, obstacles(cuts), side, cuts, reach
    return found


def layout_rooms(R, left, right, profile, boards, cut=True):
    """The rooms (rooms()) of the step between two neighbouring columns (layout_step), by the two keys whose section
    they are in: ({(high key, low key): {what: least room}}, the step, its st and its limits), or None where there is no
    step. 'board cut': trim_rooms, by the high key and the low key nearest to it.
    """
    step = layout_step(R, left, right, profile, boards, cut)
    found = None
    if step is not None:
        S, high, low, obstacles, side, cuts, reach = step
        st, limited = place_face(R, S, obstacles, start=reach)
        # each station belongs to the high key nearest to it, and the low key nearest to the face's top there
        high_of = cKDTree([key['M'][:2, 3] for key in high.keys]).query(S['P'])[1]
        low_tree = cKDTree([key['M'][:2, 3] for key in low.keys])
        low_of = low_tree.query(S['P'] + st[:, None] * S['N'])[1]
        result = {}
        for what, room in rooms(R, S, st, limited).items():
            for station in np.nonzero(np.isfinite(room))[0]:
                pair = high.keys[high_of[station]]['id'], low.keys[low_of[station]]['id']
                result.setdefault(pair, {})
                result[pair][what] = min(result[pair].get(what, np.inf), float(room[station]))
        trimmed = trim_rooms(cuts, high.keys, boards, side)
        for key in high.keys:
            room = trimmed[key['id']]
            if np.isfinite(room):
                pair = key['id'], low.keys[low_tree.query(key['M'][:2, 3])[1]]['id']
                result.setdefault(pair, {})['board cut'] = room
        found = result, S, st, limited
    return found
