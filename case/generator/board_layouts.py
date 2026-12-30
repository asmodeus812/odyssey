"""The boards' layouts (pcb/well and pcb/thumbs layout_<side>.json): a right board's mirrored into the left half's
frame, a key's points on the flat board and on its own piece, and the strips of board that bend between two keys as they
lie in the case, and how a whole board does (BentBoard). Shared by the case (stage 02), thumb_way_in and the 3D model of
the bent boards (place_pcb.py).
"""

import os
import sys
from dataclasses import dataclass

import numpy as np
import scipy.sparse as sparse
import shapely
from scipy.sparse.linalg import spsolve

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'pcb', 'lib'))
from flex_layout import elastica_run  # noqa: E402


def mirror_x(points):
    """Points mirrored in x."""
    points = np.asarray(points, float)
    return (points * [-1.0, 1.0, 1.0][: points.shape[-1]]).tolist()


MIRROR_X = np.diag([-1.0, 1.0, 1.0])


def key_mirror(key, left_key):
    """From the axes of a right board's key to those of the left board's (left_key), mirrored: they are the mirror image
    of the right key's in x, or, where the right key's are turned a quarter as the left key's are (a 1u lower thumb key,
    pcb/thumbs/geom.py ROW_TURN), in y.
    """
    left_axes, right_axes = (np.asarray(k['M'], float)[:3, :3] for k in (left_key, key))
    return (left_axes.T @ MIRROR_X @ right_axes)[:2, :2].round()


def mirror_key(key, left_key):
    """A right board's key, mirrored into the left board, in the axes of the left board's key (left_key)."""
    angle, tx, ty = key['pose']
    mirror = key_mirror(key, left_key)
    if mirror[0, 0] < 0:  # in x: exactly
        pose = [-angle, -tx, ty]
    else:
        c, s = np.cos(angle), np.sin(angle)
        flat = MIRROR_X[:2, :2] @ np.array([[c, -s], [s, c]]) @ mirror.T  # the left key's axes to the flat board
        pose = [float(np.arctan2(flat[1, 0], flat[0, 0])), -tx, ty]
    mirrored = dict(key, pose=pose)
    if 'island' in key:
        mirrored['island'] = (np.asarray(key['island'], float) @ mirror.T).tolist()
    return mirrored


def mirror_joint(joint, layout, left):
    """A right board's joint, with the strip that it bends along mirrored into the left board's (left)."""
    mirrored = dict(joint)
    if 'strip' in joint:
        strip = joint['strip']
        k = strip['key']
        mirror = key_mirror(layout['keys'][k], left['keys'][k]) if k in layout['keys'] else np.diag([-1.0, 1.0])
        start, along = (np.asarray(strip[part], float) @ mirror.T for part in ('start', 'along'))
        mirrored['strip'] = dict(strip, start=start.tolist(), along=along.tolist(), twist=-strip['twist'])
    return mirrored


def mirror_layout(layout, left):
    """A right board's layout, mirrored into the left board's (left)."""
    mirrored = dict(layout)
    mirrored['outline'] = [mirror_x(ring) for ring in layout['outline']]
    mirrored['keys'] = {kid: mirror_key(key, left['keys'][kid]) for kid, key in layout['keys'].items()}
    mirrored['joints'] = [mirror_joint(joint, layout, left) for joint in layout['joints']]
    if 'island' in layout:
        mirrored['island'] = mirror_x(layout['island'])
    if 'strip' in layout:
        strip = layout['strip']
        poly, spine = mirror_x(strip['poly']), mirror_x(strip['spine']) if strip.get('spine') else []
        flip = np.diag([-1.0, 1.0, 1.0, 1.0])
        turn = (flip @ np.asarray(strip['turn'], float) @ flip).tolist()
        mirrored_strip = dict(strip, poly=poly, spine=spine, turn=turn)
        if 'pose' in strip:
            angle, tx, ty = strip['pose']
            mirrored_strip['pose'] = [-angle, -tx, ty]
        if 'parts' in strip:
            mirrored_strip['parts'] = {k: [-pt[0], pt[1]] for k, pt in strip['parts'].items()}
        mirrored['strip'] = mirrored_strip
    for extra in ('qtab', 'rtab'):
        if extra in layout:
            tab = layout[extra]
            flip = np.diag([-1.0, 1.0, 1.0, 1.0])
            angle, tx, ty = tab['pose']
            mirrored[extra] = dict(
                tab,
                poly=mirror_x(tab['poly']),
                turn=(flip @ np.asarray(tab['turn'], float) @ flip).tolist(),
                pose=[-angle, -tx, ty],
            )
    if 'zone' in layout:
        mirrored['zone'] = dict(layout['zone'], poly=mirror_x(layout['zone']['poly']))
    if 'owner' in layout:
        mirrored['owner'] = [
            (owner, [[mirror_x(ring) for ring in polygon] for polygon in polygons])
            for owner, polygons in layout['owner']
        ]
    mirrored['lips'] = [
        dict(lip, flat=mirror_x(lip['flat']), out=mirror_x(lip['out'])) for lip in layout['lips']
    ]
    return mirrored


def flat_to_local(pose, points):
    angle, tx, ty = pose
    c, s = np.cos(angle), np.sin(angle)
    return (np.asarray(points, float) - [tx, ty]) @ np.array([[c, -s], [s, c]])


def local_to_flat(pose, points):
    angle, tx, ty = pose
    c, s = np.cos(angle), np.sin(angle)
    return np.asarray(points, float) @ np.array([[c, s], [-s, c]]) + [tx, ty]


# ---------------------------------------------------------------- strips that bend
@dataclass
class Strip:
    """A strip of board that bends between two keys (a joint's `strip` in the layout): it leaves `key`'s island at
    `start` and runs `along` (in that key's axes) for `length` to `other`'s, bending and twisting as the layout
    measured it (pcb/lib/flex_layout.py strip_record)."""

    key: str
    other: str
    start: np.ndarray
    along: np.ndarray
    length: float
    width: float
    bend_start: np.ndarray
    twist: float

    @property
    def side(self):
        return np.array([-self.along[1], self.along[0]])

    def flat(self, pose):
        """Its outline on the flat board."""
        half = self.width / 2
        corners = [(0, -half), (self.length, -half), (self.length, half), (0, half)]
        local = [self.start + u * self.along + w * self.side for u, w in corners]
        return shapely.Polygon(local_to_flat(pose, local))

    def beyond_end(self, kid, keys):
        """The flat board from the strip's end in a key's island on, across the whole island, in that key's axes."""
        far = 100.0
        near, off = (0.0, far) if kid == self.key else (self.length, self.length - far)
        corners = [(near, -far), (off, -far), (off, far), (near, far)]
        flat = local_to_flat(keys[self.key]['pose'], [self.start + u * self.along + w * self.side for u, w in corners])
        return shapely.Polygon(flat_to_local(keys[kid]['pose'], flat))

    def bend(self, u, w, z):
        """Points of it, u along it, w across and z up from the middle of the board, where they are once it bends, in
        its key's axes: along its curve (flex_layout's elastica), twisted about it evenly along its length."""
        curve, _, _ = elastica_run(u, np.repeat(self.bend_start[None, :], len(u), axis=0))
        along3, side3, up = np.r_[self.along, 0.0], np.r_[self.side, 0.0], np.array([0.0, 0.0, 1.0])
        heading, twist = curve[:, 2:3], (self.twist * u / self.length)[:, None]
        normal = -np.sin(heading) * along3 + np.cos(heading) * up
        side = np.cos(twist) * side3 + np.sin(twist) * normal
        normal = np.cos(twist) * normal - np.sin(twist) * side3
        middle = np.r_[self.start, 0.0] + curve[:, :1] * along3 + curve[:, 1:2] * up
        return middle + w[:, None] * side + z[:, None] * normal

    def place(self, local, keys):
        """Points of it in its key's axes as they lie flat (x, y, z from the middle of the board), in the case (keys:
        their T and pose, as BOARD_KEYS). The layout measures the strip as if it ran straight ahead, so its far end
        may miss the other key's piece by a few tenths of a mm: that is spread along it, so that it meets both
        pieces."""
        flat = local[:, :2] - self.start
        u, w, z = flat @ self.along, flat @ self.side, local[:, 2]
        key, other = keys[self.key], keys[self.other]
        bent = to_world(key, self.bend(u, w, z))
        far = self.start + self.length * self.along + w[:, None] * self.side
        far_flat = local_to_flat(key['pose'], far)
        meets = to_world(other, np.c_[flat_to_local(other['pose'], far_flat), z])
        misses = meets - to_world(key, self.bend(np.full(len(u), self.length), w, z))
        share = np.clip(u / self.length, 0.0, 1.0)
        share = share * share * (3 - 2 * share)  # 0 at its start, 1 at its end, level at both
        return bent + share[:, None] * misses, np.linalg.norm(misses, axis=1).max(initial=0.0)


def to_world(key, local):
    """Points in a key's axes (z from the middle of the board), in the case. key: its T, as BOARD_KEYS has it."""
    return (np.c_[local, np.ones(len(local))] @ key['T'].T)[:, :3]


def read_strips(layout):
    """The strips that bend, as a board's layout measured them."""
    strips = []
    for joint in (j for j in layout['joints'] if 'strip' in j):
        record = joint['strip']
        strips.append(
            Strip(
                record['key'],
                joint['B'] if record['key'] == joint['A'] else joint['A'],
                np.array(record['start']),
                np.array(record['along']),
                record['length'],
                record['width'],
                np.array(record['bend_start']),
                record['twist'],
            )
        )
    return strips


# ---------------------------------------------------------------- a whole board, bent
STRIP = 'strip'  # the area with the well board's connectors: a piece of its own, held flat as a key's is
ON_AREA = 1e-4  # mm: a point this close to an area of the flat board is on it, as the board's edge along its side is
GRID = 0.1  # mm between the points at which the shape of the loose board is worked out
BEND_SPAN = 1.0  # mm over which BentBoard.bends measures the turn of the board's normal


def strip_piece(layout, frames):
    """The area with the connectors (and optional Q-curve landing tab) as rigid pieces like a key's: T from parent
    frame and `turn`, and own `pose` (or parent's pose for legacy layouts)."""
    piece = {}
    if 'strip' in layout:
        strip = layout['strip']
        parent = strip['parent']
        piece[STRIP] = dict(
            T=frames[parent] @ np.asarray(strip['turn'], float),
            pose=strip.get('pose', layout['keys'][parent]['pose']),
        )
    for extra in ('qtab', 'rtab'):
        if extra in layout:
            tab = layout[extra]
            parent = tab['parent']
            piece[extra] = dict(
                T=frames[parent] @ np.asarray(tab['turn'], float),
                pose=tab['pose'],
            )
    return piece


def held_areas(layout):
    """The parts of a flat board that the case holds flat: (key, area) of every key's island, of the clips' lips, and of
    the area with the connectors (STRIP), which their bodies keep flat. Of an island that a bridge's root
    reaches into, only what is behind the root: in front of it, the island's side bends along.
    """
    keys = dict(layout['keys'])
    if 'strip' in layout and 'pose' in layout['strip']:
        keys[STRIP] = {'pose': layout['strip']['pose']}
    for extra in ('qtab', 'rtab'):
        if extra in layout:
            keys[extra] = {'pose': layout[extra]['pose']}
    areas = []
    for kid, key in layout['keys'].items():
        island = shapely.Polygon(key.get('island', layout.get('island')))
        for strip in read_strips(layout):
            if kid in (strip.key, strip.other):
                root = strip.flat(keys[strip.key]['pose']).intersection(on_flat(key['pose'], island))
                if root.area > 0.1:
                    island = island.difference(strip.beyond_end(kid, keys))
        areas.append((kid, on_flat(key['pose'], island)))
    areas += [(lip['key'], shapely.Polygon(lip['flat'])) for lip in layout['lips']]
    if 'strip' in layout:
        strip = layout['strip']
        pose = strip.get('pose', layout['keys'][strip['parent']]['pose'])
        areas.append((STRIP, on_flat(pose, shapely.Polygon(strip['poly']))))
    for extra in ('qtab', 'rtab'):
        if extra in layout:
            areas.append((extra, on_flat(layout[extra]['pose'], shapely.Polygon(layout[extra]['poly']))))
    if 'zone' in layout:
        areas.append(('U2', on_flat(layout['keys']['U2']['pose'], shapely.Polygon(layout['zone']['poly']))))
    return areas


def on_flat(pose, area):
    """An area in a key's axes, on the flat board."""
    return shapely.transform(area, lambda points: local_to_flat(pose, points))


class BentBoard:
    """A board as it lies in the case: where each point of the flat board is. What the case holds is flat (held_areas),
    and a strip whose curve the layout has bends along it (Strip). The rest is loose: the U-shaped joints with the piece
    from the E column to the connectors, which are one plate, the inner column's arm, and the board beside the strips'
    ends. The layout has no curve for it. It takes the shape that bends it the least between the parts that it hangs on,
    as a strip does: worked out on a grid, with the squares of its bends and its twist added up over it the least.
    The board is one piece, so all of it stays one.
    """

    def __init__(self, layout, frames, grid=GRID):
        """layout: a board's, in the frame of the left half. frames: each key's T (local to world). grid: mm between
        the points at which the shape of the loose board is worked out."""
        self.grid = grid
        self.keys = {kid: dict(T=frames[kid], pose=key['pose']) for kid, key in layout['keys'].items()}
        self.keys |= strip_piece(layout, frames)
        self.outline = shapely.Polygon(layout['outline'][0], layout['outline'][1:]).buffer(0)
        self.strips = read_strips(layout)
        self.strip_areas = shapely.STRtree([strip.flat(self.keys[strip.key]['pose']) for strip in self.strips])
        self.held = held_areas(layout)
        self.held_areas = shapely.STRtree([area for _, area in self.held])
        self.solve_loose()

    def bending(self):
        """The part of the flat board that is not held flat."""
        held = shapely.union_all(self.held_areas.geometries).difference(shapely.union_all(self.strip_areas.geometries))
        return self.outline.difference(held)

    def loose_parts(self):
        """The parts of the flat board that are loose: (keys, area) of each. A joint between keys that no strips join,
        as the plate to the connectors, has those keys; a part beside a strip or at one key has the key nearest to it.
        """
        parts = []
        for area in shapely.get_parts(self.bending().difference(shapely.union_all(self.strip_areas.geometries))):
            if area.area > 1e-3:
                touched = self.held_areas.query(area, predicate='dwithin', distance=0.01)
                keys = sorted({self.held[i][0] for i in touched})
                if self.joined_by_strips(keys):
                    keys = list(self.held_key(np.array(area.representative_point().coords)))
                parts.append((keys, area))
        return parts

    def joined_by_strips(self, keys):
        """Whether strips between these keys join them all (or there is only one)."""
        joined = set(keys[:1])
        for _ in keys:
            for strip in self.strips:
                pair = {strip.key, strip.other}
                if pair & joined and pair <= set(keys):
                    joined |= pair
        return joined == set(keys)

    def held_key(self, points):
        """The key in whose plane the held part nearest to each point (x, y on the flat board) is."""
        nearest = self.held_areas.nearest(shapely.points(points[:, :2]))
        return np.array([key for key, _ in self.held], object)[nearest]

    def in_plane(self, kid, points):
        """Points of the flat board (x, y, z from the middle of the board) carried in a key's plane, in the case."""
        key = self.keys[kid]
        return to_world(key, np.c_[flat_to_local(key['pose'], points[:, :2]), points[:, 2]])

    def place_known(self, points):
        """Points of the flat board that is held or on a strip, in the case, and which of the points these are."""
        placed, known = np.zeros((len(points), 3)), np.zeros(len(points), bool)
        flat = shapely.points(points[:, :2])
        for areas in (self.held_areas, self.strip_areas):  # a strip bends up to its ends, also where they are held
            found, area = areas.query(flat, predicate='dwithin', distance=ON_AREA)
            for i in np.unique(area):
                own = found[area == i]
                if areas is self.held_areas:
                    placed[own] = self.in_plane(self.held[i][0], points[own])
                else:
                    pose = self.keys[self.strips[i].key]['pose']
                    local = np.c_[flat_to_local(pose, points[own, :2]), points[own, 2]]
                    placed[own] = self.strips[i].place(local, self.keys)[0]
                known[own] = True
        return placed, known

    def solve_loose(self):
        """Work out where the middle of the board is at the points of a grid, and its normal there."""
        x0, y0, x1, y1 = self.outline.bounds
        self.corner = np.array([x0, y0]) - 3 * self.grid
        columns, rows = (np.ceil(([x1, y1] - self.corner) / self.grid) + 4).astype(int)
        y, x = np.mgrid[:rows, :columns]
        self.nodes = grid = np.stack([x, y], -1) * self.grid + self.corner
        # up to the corners of every square of the grid that the board is on
        on_board = shapely.contains_xy(self.outline.buffer(1.5 * self.grid), grid[..., 0], grid[..., 1])
        number = np.full(on_board.shape, -1)
        number[on_board] = np.arange(on_board.sum())
        placed, known = self.place_known(np.c_[grid[on_board], np.zeros(on_board.sum())])

        # one row for each bend along x, along y and each twist, between neighbouring points that are all on the board
        def differences(nodes, weights):
            nodes = np.stack([n.ravel() for n in nodes], 1)
            nodes = nodes[(nodes >= 0).all(1)]
            nodes = nodes[~known[nodes].all(1)]
            each = np.repeat(np.arange(len(nodes)), nodes.shape[1])
            values = np.tile(np.asarray(weights, float), len(nodes))
            return sparse.csr_matrix((values, (each, nodes.ravel())), shape=(len(nodes), len(placed)))

        n, bend, twist, slight = number, (1, -2, 1), np.sqrt(2) * np.array([1, -1, -1, 1]), 1e-5 * np.array([1, -1])
        equations = sparse.vstack([
            differences((n[:, :-2], n[:, 1:-1], n[:, 2:]), bend),
            differences((n[:-2], n[1:-1], n[2:]), bend),
            differences((n[:-1, :-1], n[:-1, 1:], n[1:, :-1], n[1:, 1:]), twist),
            differences((n[:, :-1], n[:, 1:]), slight),  # so that a lone point beside the board has a place too
            differences((n[:-1], n[1:]), slight),
        ]).tocsc()
        loose, fixed = equations[:, ~known], equations[:, known]
        self.on_board, self.known = on_board, known
        if loose.shape[1]:
            # what is loose follows what is held, in proportion: strip_place.py moves the strip with it
            self.follow = lambda held: spsolve((loose.T @ loose).tocsc(), -loose.T @ (fixed @ held))
            placed[~known] = self.follow(placed[known])
        self.placed = placed
        self.shape_from(placed)

    def shape_from(self, placed):
        """Take the grid's points on the board, where they lie in the case, as the board's shape."""
        on_board = self.on_board
        self.middle = np.full((*on_board.shape, 3), np.nan)
        self.middle[on_board] = placed
        self.along_y, self.along_x = (slopes(self.middle, axis) / self.grid for axis in (0, 1))
        normal = np.cross(self.along_x, self.along_y)
        self.normal = normal / np.linalg.norm(normal, axis=-1, keepdims=True)

    def loose_nodes(self):
        """Which of the grid's points are on the loose board, clear of its sides, where the grid is coarse."""
        inside = self.bending().difference(shapely.union_all(self.strip_areas.geometries)).buffer(-0.3)
        return shapely.contains_xy(inside, self.nodes[..., 0], self.nodes[..., 1])

    def bends(self):
        """How tightly the board bends at the grid's points, along x or y, rad/mm: the turn of its normal over
        BEND_SPAN."""
        half = int(round(BEND_SPAN / 2 / self.grid))
        bends = np.zeros(self.on_board.shape)
        for axis in (0, 1):
            before, after = np.roll(self.normal, half, axis), np.roll(self.normal, -half, axis)
            turn = np.arccos(np.clip((before * after).sum(-1), -1, 1))
            bends = np.fmax(bends, turn / (2 * half * self.grid))
        return bends

    def place(self, points):
        """Points of the flat board (x, y, z from the middle of the board), in the case."""
        placed, known = self.place_known(points)
        normal = self.on_grid(self.normal, points[~known])
        placed[~known] = self.on_grid(self.middle, points[~known]) + points[~known, 2:] * (
            normal / np.linalg.norm(normal, axis=1, keepdims=True)
        )
        if not np.isfinite(placed).all():
            raise ValueError('points beside the board: a bent board has no place for them')
        return placed

    def place_beside(self, points, area):
        """Points of a loose part of the flat board (area), as place, and points beside it: those go straight on from
        its edge, the way it runs there."""
        nearest = shapely.get_coordinates(shapely.shortest_line(area, shapely.points(points[:, :2])))[::2]
        beside = points[:, :2] - nearest
        along_x, along_y = (self.on_grid(along, nearest) for along in (self.along_x, self.along_y))
        return self.place(np.c_[nearest, points[:, 2]]) + beside[:, :1] * along_x + beside[:, 1:] * along_y

    def on_grid(self, values, points):
        """The grid's values at points of the flat board, between the grid's points."""
        at = (points[:, :2] - self.corner) / self.grid
        cell = np.clip(np.floor(at).astype(int), 0, np.array(self.middle.shape[1::-1]) - 2)
        (u, v), (i, j) = (at - cell).T[:, :, None], cell.T
        front, back = (values[row, i] * (1 - u) + values[row, i + 1] * u for row in (j, j + 1))
        return front * (1 - v) + back * v


def slopes(grid, axis):
    """How the points of a grid change along an axis: from both neighbours, or from the one that there is."""
    grid = np.moveaxis(grid, axis, 0)
    step = np.diff(grid, axis=0)
    gap = np.full((1, *grid.shape[1:]), np.nan)
    before, after = np.concatenate([gap, step]), np.concatenate([step, gap])
    both = np.where(np.isnan(before), after, np.where(np.isnan(after), before, (before + after) / 2))
    return np.moveaxis(both, 0, axis)
