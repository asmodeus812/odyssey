"""The inside of a wall: everything that is farther behind a visible surface than the wall is thick.

A sheet is one smooth piece of a visible surface, as triangles. behind() makes the solid that starts one wall's
thickness behind it, measured square to the surface, however steep it is. A wall made so is as thick everywhere, and as
smooth on the inside as it is outside. Where two sheets meet, the solids are cut with each other (stage 13): the edge
between them is their exact cut, straight and sharp. One sheet with a corner in it couldn't have that: its inside is
found on a lattice, which has no points on a corner.
"""

import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import shapely
from scipy.spatial import cKDTree

SAMPLE_STEP = 0.2  # mm between the points that find a sheet's nearest triangle
NEAREST = 10  # how many of them are looked at
NEAR = 6.0  # mm: farther from a sheet, one of a few points on it will do (FEW_STEP apart): only the side counts there
FEW_STEP = 2.0
BLOCK = 4  # lattice steps in a block: only the blocks that the surface can pass through are worked out
LEAST_ROUND = 0.8  # mm: the least radius that is met round an edge, which is the least thickness of a wall
CUBE = np.array([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])
TETRAHEDRA = np.array([(0, 1, 2, 6), (0, 2, 3, 6), (0, 3, 7, 6), (0, 7, 4, 6), (0, 4, 5, 6), (0, 5, 1, 6)])
threads = ThreadPoolExecutor(min(16, os.cpu_count() or 1))


# ---------------------------------------------------------------- triangles
def normals(corners):
    """The normals of triangles (n, 3 corners, xyz), each as long as twice the triangle's area."""
    return np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])


def turned(vertices, triangles, way):
    """The triangles, each turned so that its normal points the way (n, xyz) given for it."""
    against = (normals(vertices[triangles]) * way).sum(1) < 0
    return np.where(against[:, None], triangles[:, ::-1], triangles)


def joined(*meshes):
    """Meshes (vertices, triangles, values at the vertices) as one, without the vertices that no triangle uses."""
    first = np.cumsum([0] + [len(vertices) for vertices, *_ in meshes[:-1]])
    triangles = np.vstack([mesh[1] + start for mesh, start in zip(meshes, first)])
    used, triangles = np.unique(triangles, return_inverse=True)
    vertices, values = (np.concatenate([mesh[k] for mesh in meshes])[used] for k in (0, 2))
    return vertices, triangles.reshape(-1, 3), values


def split(vertices, triangles, longest):
    """The mesh with its triangles cut in two at their longest edge until none is longer than longest: (vertices,
    triangles)."""
    while True:
        corners = vertices[triangles]
        length = np.linalg.norm(np.roll(corners, -1, axis=1) - corners, axis=2)
        long = length.max(axis=1) > longest
        if not long.any():
            return vertices, triangles
        k, row, cut = length[long].argmax(axis=1), np.arange(long.sum()), triangles[long]
        a, b, c = cut[row, k], cut[row, (k + 1) % 3], cut[row, (k + 2) % 3]
        edge, middle = np.unique(np.sort(np.c_[a, b], axis=1), axis=0, return_inverse=True)
        middle = len(vertices) + middle.ravel()
        vertices = np.r_[vertices, vertices[edge].mean(axis=1)]
        triangles = np.r_[triangles[~long], np.c_[a, middle, c], np.c_[middle, b, c]]


def ribbon(points, values):
    """A mesh through rows of points (station, column, xyz), with the stations' values."""
    stations, columns = points.shape[:2]
    at = np.arange(stations * columns).reshape(stations, columns)
    a, b, c, d = (corner.ravel() for corner in (at[:-1, :-1], at[1:, :-1], at[1:, 1:], at[:-1, 1:]))
    return points.reshape(-1, 3), np.r_[np.c_[a, b, c], np.c_[a, c, d]], np.repeat(values, columns)


def points_on(vertices, triangles, step):
    """Points on triangles, at their corners, edges and insides, about a step apart, and a triangle of each."""
    first = np.unique(triangles, return_index=True)
    points, owners = [vertices[first[0]]], [first[1] // 3]
    edges = np.sort(np.c_[triangles.ravel(), np.roll(triangles, -1, axis=1).ravel()], axis=1)
    edges, first = np.unique(edges, axis=0, return_index=True)
    a, b = vertices[edges[:, 0]], vertices[edges[:, 1]]
    edge, k, count = numbered((np.linalg.norm(b - a, axis=1) / step).astype(int))
    points.append(a[edge] + ((k + 1) / (count + 1))[:, None] * (b - a)[edge])
    owners.append(first[edge] // 3)
    # a triangle's inside: an even spread that depends on nothing but the triangle
    corners = vertices[triangles]
    owner, k, count = numbered(np.round(np.linalg.norm(normals(corners), axis=1) / 2 / step**2 * 1.5).astype(int))
    u, v = np.sqrt((k + 0.5) / count), (k * 0.6180339887) % 1.0
    weights = np.c_[1 - u, u * (1 - v), u * v]
    points.append((corners[owner] * weights[..., None]).sum(1))
    owners.append(owner)
    return np.vstack(points), np.concatenate(owners)


def numbered(count):
    """Each index i as often as count[i] says: (the indices, their number among the same, how many of the same)."""
    index = np.repeat(np.arange(len(count)), count)
    return index, np.arange(len(index)) - np.repeat(np.cumsum(count) - count, count), count[index]


def nearest_weights(points, corners):
    """The point of each triangle (n, 3, xyz) that is nearest to its point, as weights of the triangle's corners: the
    nearest on the three edges, or straight under the point where that is inside. Holds for needles too."""
    least = np.full(len(points), np.inf)
    weights = np.zeros((len(points), 3))
    for k in range(3):
        a, edge = corners[:, k], corners[:, (k + 1) % 3] - corners[:, k]
        along = np.clip(((points - a) * edge).sum(1) / np.maximum((edge * edge).sum(1), 1e-30), 0, 1)
        distance = ((points - a - along[:, None] * edge) ** 2).sum(1)
        better = distance < least
        least[better] = distance[better]
        on_edge = np.zeros((len(points), 3))
        on_edge[:, k], on_edge[:, (k + 1) % 3] = 1 - along, along
        weights[better] = on_edge[better]
    p, q, r = corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0], points - corners[:, 0]
    pp, pq, qq, rp, rq = ((x * y).sum(1) for x, y in ((p, p), (p, q), (q, q), (r, p), (r, q)))
    size = pp * qq - pq * pq
    with np.errstate(all='ignore'):
        u, v = (qq * rp - pq * rq) / size, (pp * rq - pq * rp) / size
        inside = (size > 1e-10 * np.maximum(pp, qq) ** 2) & (u >= 0) & (v >= 0) & (u + v <= 1)
    weights[inside] = np.c_[1 - u - v, u, v][inside]
    return weights


class Sheet:
    """A mesh (vertices, triangles, values): how far points are behind it, and the value at the nearest place on it.

    Its normals point out of the case. is_outside(points), if given, tells which points are on the outer side; else the
    normals do.
    """

    def __init__(self, mesh, is_outside=None):
        vertices, triangles, values = mesh
        self.corners, self.values, self.is_outside = vertices[triangles], values[triangles], is_outside
        points, self.owners = points_on(vertices, triangles, SAMPLE_STEP)
        self.tree = cKDTree(points)
        self.few = np.unique(np.floor(points / FEW_STEP), axis=0, return_index=True)[1]
        self.few_tree = cKDTree(points[self.few])
        # At an edge or a corner, a side is told by all the triangles there (their mean normal), not by the nearest one.
        _, corner = np.unique(np.round(self.corners.reshape(-1, 3), 5), axis=0, return_inverse=True)
        corner = corner.reshape(-1, 3)
        mean = np.zeros((corner.max() + 1, 3))
        for k in range(3):
            np.add.at(mean, corner[:, k], normals(self.corners))
        self.normals = (mean / np.maximum(np.linalg.norm(mean, axis=1), 1e-15)[:, None])[corner]

    def _behind(self, points):
        near = self.tree.query(points, k=NEAREST, distance_upper_bound=NEAR)[1]
        missing = near == len(self.owners)
        far = missing[:, 0]
        near[far] = self.few[self.few_tree.query(points[far])[1]][:, None]
        near = np.where(missing & ~far[:, None], near[:, :1], near)
        least, value, height = np.full(len(points), np.inf), np.zeros(len(points)), np.zeros(len(points))
        for k in range(NEAREST):
            triangle = self.owners[near[:, k]]
            weights = nearest_weights(points, self.corners[triangle])
            away = points - (self.corners[triangle] * weights[..., None]).sum(1)
            distance = np.linalg.norm(away, axis=1)
            better = distance < least
            least[better] = distance[better]
            value[better] = (self.values[triangle] * weights).sum(1)[better]
            height[better] = (away * (self.normals[triangle] * weights[..., None]).sum(1)).sum(1)[better]
        outside = height > 0 if self.is_outside is None else self.is_outside(points)
        return np.where(outside, -least, least), value

    def behind(self, points):
        """(how far the points are behind the sheet, less than 0 in front of it; the values)"""
        parts = list(threads.map(self._behind, np.array_split(points, max(len(points) // 8000, 1))))
        return tuple(np.concatenate([part[k] for part in parts]) for k in (0, 1))


# ---------------------------------------------------------------- solids
def solid_where(function, low, high, step, plan=None, rate=1.0, hollow=True):
    """The closed mesh (vertices, triangles) around the points between the corners low and high where function(points)
    is more than 0; past the box, and past plan if given (it goes a little over its edge), nothing is.

    It is found on a lattice, step apart, with the surface straight between its points. rate: how much function can
    change in 1 mm. hollow: is the solid cut out of a wall, or is it the wall? The wall gets no thinner than asked for.
    """
    blocks = np.ceil((np.asarray(high, float) - low) / step / BLOCK).astype(int)
    # A block is worked out unless function is so far from 0, on one side of it, at all of the block's corners that it
    # can't get there in between. All corners, and not the block's middle: a side can also change at once (Sheet's
    # is_outside, where the floor has a step that isn't in the sheet), and that is only seen on both sides of it.
    corners = np.moveaxis(np.indices(blocks + 1), 0, -1).reshape(-1, 3)
    at = low + corners * BLOCK * step
    known = np.ones(len(at), bool)
    if plan is not None:
        known = shapely.contains_xy(plan.buffer(2 * BLOCK * step), at[:, 0], at[:, 1])
    coarse = np.full(len(at), np.nan)
    coarse[known] = function(at[known])
    coarse = coarse.reshape(blocks + 1)
    around = np.stack([coarse[x:, y:, z:][: blocks[0], : blocks[1], : blocks[2]] for x, y, z in CUBE])
    reach = BLOCK * step * np.sqrt(3) / 2 * rate  # from any point in a block to the nearest of its corners
    inside, outside = (around > reach).all(axis=0), (around < -reach).all(axis=0)
    values = np.where(inside, reach, -reach).astype(np.float32)
    for axis in range(3):
        values = np.repeat(values, BLOCK, axis)
    open_blocks = np.argwhere(~inside & ~outside & np.isfinite(around).all(axis=0))
    fine = (open_blocks[:, None] * BLOCK + np.moveaxis(np.indices((BLOCK,) * 3), 0, -1).reshape(-1, 3)).reshape(-1, 3)
    values[tuple(fine.T)] = function(low + fine * step)
    # The surface is flat between the points where it crosses the lattice. Round an edge, its flat pieces would come up
    # to 3 step² / 8 r nearer to the edge than those points. A distance's second differences add up to step² / r.
    away = 1 if hollow else -1
    flat = values.reshape(-1)
    near = np.flatnonzero(np.abs(flat) < 1.5 * step)
    around = [near + way * row for row in (values[0].size, values.shape[2], 1) for way in (-1, 1)]
    bend = sum(flat[at % len(flat)] for at in around) - 6 * flat[near]
    flat[near] -= away * 0.375 * np.clip(away * bend, 0.0, step ** 2 / LEAST_ROUND)
    vertices, triangles = zero_surface(values)
    return low + vertices * step, triangles


def zero_surface(values):
    """The closed mesh around the lattice points with values over 0, out of the points under 0, in lattice steps: each
    cube of the lattice is cut into six tetrahedra, and each of those by a plane."""
    for axis in range(3):
        side = np.moveaxis(values, axis, 0)
        side[[0, -1]] = np.minimum(side[[0, -1]], -1.0)
    values[np.abs(values) < 1e-5] = 1e-5
    inside = values > 0
    first = inside[:-1, :-1, :-1]
    crossed = np.zeros(first.shape, bool)
    for x, y, z in CUBE[1:]:
        crossed |= inside[x:, y:, z:][: first.shape[0], : first.shape[1], : first.shape[2]] != first
    cubes = np.ravel_multi_index(np.moveaxis(np.argwhere(crossed)[:, None] + CUBE[None], -1, 0), values.shape)
    flat = values.ravel()
    cuts = []  # triangles, each corner as the lattice edge that it is on: (n, 3 corners, 2 lattice points)
    for tetrahedron in TETRAHEDRA:
        points = cubes[:, tetrahedron]
        order = np.argsort(flat[points] <= 0, axis=1, kind='stable')  # the points inside first
        points, count = np.take_along_axis(points, order, 1), (flat[points] > 0).sum(1)
        for n, corners in (
            (1, [((0, 1), (0, 2), (0, 3))]),
            (2, [((0, 2), (0, 3), (1, 3)), ((0, 2), (1, 3), (1, 2))]),
            (3, [((0, 3), (1, 3), (2, 3))]),
        ):
            cuts += [points[count == n][:, list(corner)] for corner in corners]
    cuts = np.concatenate(cuts)  # from the point inside to the one outside
    code = cuts[..., 0].astype(np.int64) * values.size + cuts[..., 1]
    _, first, triangles = np.unique(code.ravel(), return_index=True, return_inverse=True)
    a, b = cuts.reshape(-1, 2)[first].T
    place = lambda i: np.stack(np.unravel_index(i, values.shape), -1).astype(float)
    along = np.clip(flat[a].astype(float) / (flat[a].astype(float) - flat[b]), 1e-3, 1 - 1e-3)
    vertices = place(a) + along[:, None] * (place(b) - place(a))
    triangles = triangles.reshape(-1, 3)
    outward = sum(place(cuts[:, k, 1]) - place(cuts[:, k, 0]) for k in range(3))
    return vertices, turned(vertices, triangles, outward)
