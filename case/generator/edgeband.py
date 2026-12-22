"""Turn the case's top surface into a mesh, with its edges rounded. Used by stage 08.

On a plain grid of points, a rounded edge would come out jagged like a saw. So along each edge (the
outline and the openings) the mesh points lie in rows that follow the edge. The grid fills the rest.
Blender then connects all the points into triangles (edgeband_cdt.py).
"""

import os
import subprocess
import tempfile
import time

import numpy as np
import shapely
from scipy.integrate import cumulative_trapezoid
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from shapely.geometry import Polygon
from shapely.ops import unary_union

SIMPLIFY = 0.001  # mm: removes points that are almost exactly on a straight line
HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- the rounds' profile
# A round turns from level, where it starts on the top, down to the edge. How fast it turns (its bend) grows from
# nothing and back as a sine along it, as the crest's round does (stage 07's bevel_profile): so no line shows where it
# starts on the top, however tight it is. A quarter round turns all the way to upright at the edge; a round that is
# wider than deep (a lip's wider round) turns as far as its width and depth need. Its profile for each turn is worked
# out once here: the share of its depth at even shares of its width, and the ratio of its depth to its width.
ROUND_TURNS = np.linspace(1e-4, np.pi / 2, 181)  # radians, from level to upright
ROUND_SHARES = 2001  # even shares of the width, from where the round starts on the top (0) to the edge (1)
# The mesh has a row along each round at every ROW_TURN degrees of its turn. As its bend starts from nothing at its
# ends, the facets there turn by up to 1.15 times that between rows: no more than 10 degrees, as the arc's did.
ROW_TURN = 7.5


def round_profiles():
    """For each of ROUND_TURNS: the depth / width of that round, and the share of its depth at each share of its
    width. Also the share of the quarter round's width at each share of its length."""
    along = np.linspace(0, 1, 8001)
    turned = ROUND_TURNS[:, None] * (1 - np.cos(np.pi * along)) / 2
    across = cumulative_trapezoid(np.cos(turned), along, axis=1, initial=0)
    down = cumulative_trapezoid(np.sin(turned), along, axis=1, initial=0)
    shares = np.linspace(0, 1, ROUND_SHARES)
    depth = np.array([np.interp(shares, a / a[-1], d / d[-1]) for a, d in zip(across, down)])
    return down[:, -1] / across[:, -1], depth, (along, across[-1] / across[-1, -1])


ROUND_RATIOS, ROUND_DEPTHS, QUARTER_ACROSS = round_profiles()


def roll(distance, radius, depth=None):
    """How far a rounded edge is below the flat surface, at a distance in from the edge.

    The round is as wide and as deep as a quarter circle of this radius and, like it, upright at the edge, but it bends
    as the crest does (the rounds' profile, above). With a depth, it is as wide and as deep as an arc of this radius
    that goes only depth down at the edge (arc_reach), and turns as far as that width and depth need: it meets the
    edge a little steeper than upright, as that arc does.
    """
    depth = np.asarray(radius if depth is None else depth, float)
    radius = np.maximum(radius, depth)
    reach = arc_reach(radius, depth)
    with np.errstate(divide='ignore', invalid='ignore'):
        share = np.where(reach > 0, np.clip(1 - np.asarray(distance, float) / reach, 0, 1), 0.0)
        ratio = np.where(reach > 0, depth / reach, 0.0)
    # the profile for that ratio and share, between the nearest worked out ones
    turn = np.interp(ratio, ROUND_RATIOS, np.arange(len(ROUND_RATIOS)))
    step = share * (ROUND_SHARES - 1)
    i, j = np.minimum(turn.astype(int), len(ROUND_RATIOS) - 2), np.minimum(step.astype(int), ROUND_SHARES - 2)
    a, b = turn - i, step - j
    below = (1 - a) * ((1 - b) * ROUND_DEPTHS[i, j] + b * ROUND_DEPTHS[i, j + 1]) + a * (
        (1 - b) * ROUND_DEPTHS[i + 1, j] + b * ROUND_DEPTHS[i + 1, j + 1]
    )
    return depth * below


def arc_reach(radius, depth):
    """How far in from the edge a round of this radius and depth reaches."""
    radius = np.maximum(radius, depth)
    return np.sqrt(radius * radius - (radius - depth) ** 2)


def sample_line(line, spacing):
    """Evenly spaced points along a closed line, at most `spacing` apart."""
    n = max(16, int(np.ceil(line.length / spacing)))
    along = np.arange(n) * line.length / n
    return np.array(shapely.get_coordinates(shapely.line_interpolate_point(line, along)))


def sample_ring(polygon, spacing):
    """Evenly spaced points along a polygon's outer edge."""
    return sample_line(polygon.exterior, spacing)


def row_distances(radius, step_degrees):
    """Distances of the rows from the edge, where a quarter round of this radius (roll) has turned by each step from
    upright at the edge to level where it starts. They are closer together where the round is steeper.

    A sharp edge (radius 0) has none.
    """
    upright = np.arange(step_degrees, 90 + 1e-9, step_degrees) / 90  # the share of the turn left, from the edge
    along = np.arccos(np.clip(2 * upright - 1, -1, 1)) / np.pi  # where the quarter round has that much left to turn
    return radius * (1 - np.interp(along, *QUARTER_ACROSS)) if radius > 0 else np.array([])


def to_chains(lines, spacing):
    """Lines as a list of (points, is_closed). Short leftovers are dropped."""
    merged = lines if lines.geom_type == 'LineString' else shapely.line_merge(lines)
    chains = []
    for line in getattr(merged, 'geoms', [merged]):
        if line.geom_type == 'LineString' and line.length >= 2 * spacing:
            points = np.asarray(shapely.segmentize(line.simplify(SIMPLIFY), spacing).coords)
            chains.append((points[:-1] if line.is_closed else points, line.is_closed))
    return chains


def constrained_delaunay(points, edges, timeout=600):
    """Connect points into triangles, keeping the given edges.

    Returns (points, triangles, input index of each point or -1 if new, number of merged points).
    """
    cache = os.path.expanduser('~/.cache')  # not /tmp: the Blender flatpak has its own
    os.makedirs(cache, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache) as folder:
        in_path, out_path = folder + '/in.npz', folder + '/out.npz'
        np.savez(in_path, V=points, E=edges)
        blender = ['flatpak', 'run', 'org.blender.Blender', '-b', '--factory-startup', '--python']
        script = os.path.join(HERE, 'edgeband_cdt.py')
        result = subprocess.run(
            blender + [script, '--', in_path, out_path],
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        if not os.path.exists(out_path):
            tail = result.stdout[-2000:] + result.stderr[-2000:]
            raise RuntimeError('blender cdt failed:\n' + tail)
        data = np.load(out_path)
        return data['V'], data['F'].astype(np.int64), data['orig'], int(data['nmerge'][0])


def signed_double_area(vertices, triangles):
    a, b, c = (vertices[triangles[:, i]] for i in range(3))
    u, v = b - a, c - a
    return u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]


def triangle_edges(triangles):
    return np.r_[triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]]


def directed_ring_edges(vertices_of_input, first_input, rings):
    """The edges of the outline and openings as pairs of mesh points, with the case's top on their left.

    rings: the outline, then the openings. first_input: index of the first ring's first point.
    """
    edges = []
    for number, ring in enumerate(rings):
        index = vertices_of_input[np.arange(len(ring)) + first_input]
        first_input += len(ring)
        if (index < 0).any():
            raise RuntimeError('cdt dropped ring vertices')
        x, y = ring[:, 0], ring[:, 1]
        is_ccw = np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y) > 0
        is_outer = number == 0
        edge = np.c_[index, np.roll(index, -1)]
        edges.append(edge if is_ccw == is_outer else edge[:, ::-1])
    return np.vstack(edges)


def keep_inside(vertices, triangles, input_of, first_ring_input, rings):
    """The triangles inside the first ring and outside all others.

    Judging each triangle by its centre would keep slivers beside straight edges. Instead, triangles
    that connect without crossing a ring stay or go together.
    """
    area = signed_double_area(vertices, triangles)
    if (area < -1e-12).sum() > (area > 1e-12).sum() * 1e-3:
        raise RuntimeError('cdt faces are not CCW (%d cw)' % (area < -1e-12).sum())
    vertices_of_input = np.full(int(input_of.max()) + 1, -1)
    vertices_of_input[input_of[input_of >= 0]] = np.nonzero(input_of >= 0)[0]
    ring_edges = directed_ring_edges(vertices_of_input, first_ring_input, rings)

    n = len(vertices)  # used below to make a single number out of an edge from a to b: a * n + b
    edges = triangle_edges(triangles)
    edge_triangle = np.tile(np.arange(len(triangles)), 3)
    edge_key = edges[:, 0] * n + edges[:, 1]
    order = np.argsort(edge_key)
    sorted_keys = edge_key[order]

    def triangle_left_of(key):
        """The triangle on the left of a directed edge, -1 if there is none."""
        i = np.minimum(np.searchsorted(sorted_keys, key), len(sorted_keys) - 1)
        return np.where(sorted_keys[i] == key, edge_triangle[order[i]], -1)

    inner = triangle_left_of(ring_edges[:, 0] * n + ring_edges[:, 1])
    outer = triangle_left_of(ring_edges[:, 1] * n + ring_edges[:, 0])
    if (inner < 0).any():
        raise RuntimeError('%d ring edges missing from the cdt' % (inner < 0).sum())

    def undirected(e):
        return e.min(1) * n + e.max(1)

    # pairs of triangles that share an edge which is not a ring edge
    shared_key = undirected(edges)
    order = np.argsort(shared_key, kind='stable')
    sorted_keys_u = shared_key[order]
    pair = np.nonzero(sorted_keys_u[1:] == sorted_keys_u[:-1])[0]
    pair = pair[~np.isin(sorted_keys_u[pair], undirected(ring_edges))]
    a, b = edge_triangle[order[pair]], edge_triangle[order[pair + 1]]
    count, component = connected_components(
        coo_matrix((np.ones(len(a)), (a, b)), shape=(len(triangles), len(triangles))),
        directed=False,
    )
    is_inside, is_outside = np.zeros(count, bool), np.zeros(count, bool)
    is_inside[component[inner]] = True
    is_outside[component[outer[outer >= 0]]] = True
    if (is_inside & is_outside).any():
        raise RuntimeError('a triangle component lies on both sides of a ring')
    return triangles[is_inside[component]]


def near_distance(line, points, cutoff):
    """Exact distance from each point to a line where it is below cutoff, inf elsewhere."""
    rough, _ = cKDTree(sample_line(line, 0.05)).query(points, distance_upper_bound=cutoff + 0.05)
    distance = np.full(len(points), np.inf)
    near = np.isfinite(rough)
    distance[near] = shapely.distance(line, shapely.points(points[near, 0], points[near, 1]))
    return distance


def edge_rows(polygons, distances, gap, spacing):
    """The rows along all edges, at the given distances from each, as (points, is_closed, edge number, distance from
    the edge).

    A row stops where it comes closer to another edge, so rows never cross.
    """
    rows = []
    for number, polygon in enumerate(polygons):
        for d in distances[number]:
            is_outline = number == 0
            line = polygon.buffer(-d if is_outline else d, quad_segs=32).boundary
            if not is_outline:
                line = line.intersection(polygons[0].buffer(-(d + gap), quad_segs=32))
            others = [
                other.buffer(d + gap, quad_segs=32)
                for i, other in enumerate(polygons)
                if i not in (0, number)
            ]
            if others:
                line = line.difference(unary_union(others))
            rows += [(points, closed, number, d) for points, closed in to_chains(line, spacing)]
    return rows


def reached_parts(row, reach, least):
    """The stretches of a row where reach(points) is at least least, each as an open row."""
    points, closed, number, d = row
    reached = reach(points) >= least
    if reached.all():
        parts = [row]
    else:
        start = int(np.argmin(reached)) if closed else 0
        order = np.roll(np.arange(len(points)), -start)
        cut = np.split(order, np.nonzero(np.diff(reached[order].astype(int)))[0] + 1)
        parts = [(points[part], False, number, d) for part in cut if reached[part[0]] and len(part) >= 3]
    return parts


def build_top(
    outline, openings, height_fn, outer_round, lip_round, grid_points, spacing, edge_spacing, lip_radius=None
):
    """The solid under a top surface with rounded edges. Its walls are vertical, its bottom flat at z 0.

    outline, openings        polygons
    height_fn(xy) -> z       the top surface, before the edges are rounded
    outer_round, lip_round   radius of the round at the outline / at the openings
    grid_points, spacing     the grid of mesh points, and the distance between them
    edge_spacing             distance between the mesh points along the edges
    lip_radius(xy) -> r      where a lip's round is wider: its radius near each point, still lip_round deep (roll)
    Returns (vertices, faces).

    Where a lip's round is wider, it gets more rows, from the edge as far in as it reaches, no farther apart than the
    points along them: it bends most across its middle (roll), and the top there still curves across the lip, and on
    to its crest. The grid starts beyond them, half its own spacing beyond the last row: where it has extra points (as
    where the top curves), closer. So the triangles between are no larger than the grid's own.
    """
    min_z = 1.0
    gap = spacing * 0.6
    rings = [sample_ring(polygon, edge_spacing) for polygon in [outline] + list(openings)]
    polygons = [Polygon(r) for r in rings]
    radii = [outer_round] + [lip_round] * len(openings)
    domain = Polygon(rings[0], rings[1:])
    if not domain.is_valid:
        reason = shapely.is_valid_reason(domain)
        raise ValueError('outline / openings overlap or touch: ' + reason)

    def lip_reach(xy):
        """How far in the lips' round reaches, near each point."""
        if lip_radius is None:
            reach = np.full(len(xy), float(lip_round))
        else:
            reach = arc_reach(lip_radius(xy), lip_round)
        return reach

    widest = max([lip_round] + [float(lip_reach(ring).max()) for ring in rings[1:]])
    count = int(np.ceil(widest / edge_spacing - 1e-9))
    quarter = row_distances(lip_round, ROW_TURN)
    even = widest * np.arange(1, count + 1) / max(count, 1)
    wider = even[np.abs(even[:, None] - np.r_[quarter, 0.0][None]).min(1) > 0.3 * edge_spacing]
    lip_rows = np.r_[quarter, wider]
    rows = edge_rows(polygons, [row_distances(outer_round, ROW_TURN)] + [lip_rows] * len(openings), gap, edge_spacing)
    rows = [
        part
        for row in rows
        for part in (
            reached_parts(row, lip_reach, max(row[3], lip_round + edge_spacing))
            if row[2] > 0 and not np.isclose(quarter, row[3]).any()
            else [row]
        )
    ]

    # keep the grid points that are on the top and not on a round's rows: a lip's rows stop where another edge is
    # nearer (edge_rows), and there the grid goes on to that edge's own round
    grid = np.asarray(grid_points, float)
    keep = shapely.contains_xy(domain, grid[:, 0], grid[:, 1])
    own_spacing = np.clip(cKDTree(grid).query(grid, k=2)[0][:, 1], edge_spacing, spacing)
    distances = [near_distance(polygon.exterior, grid, widest + gap + spacing) for polygon in polygons]
    for number, distance in enumerate(distances):
        near = np.isfinite(distance)
        reach = np.full(len(grid), float(radii[0] if number == 0 else lip_round))
        if number > 0:
            reach[near] = lip_reach(grid[near])
            rowed = np.minimum.reduce([d for i, d in enumerate(distances) if i != number]) >= distance + gap
            keep &= ~rowed | (distance > reach + 0.5 * own_spacing)
        else:
            keep &= distance > reach + 0.5 * own_spacing
    grid = grid[keep]

    # all mesh points, and the edges the mesh must have
    ring_chains = [(points, True, number, 0.0) for number, points in enumerate(rings)]
    points, edges = [grid], []
    own_edge, own_distance = [np.full(len(grid), -1)], [np.full(len(grid), np.nan)]
    count = len(grid)
    for chain, closed, number, d in ring_chains + rows:
        index = np.arange(len(chain)) + count
        points.append(chain)
        edges.append(np.c_[index, np.roll(index, -1)] if closed else np.c_[index[:-1], index[1:]])
        own_edge.append(np.full(len(chain), number))
        own_distance.append(np.full(len(chain), d))
        count += len(chain)
    own_edge, own_distance = np.concatenate(own_edge), np.concatenate(own_distance)
    start = time.time()
    xy, triangles, input_of, merged = constrained_delaunay(np.vstack(points), np.vstack(edges))
    cdt_seconds = time.time() - start

    # heights: the top, lowered at the rounds
    distance = np.array([near_distance(p.exterior, xy, max(radii + [widest]) + spacing) for p in polygons])
    for number in range(len(polygons)):
        on_row = np.nonzero(input_of >= 0)[0]
        on_row = on_row[own_edge[input_of[on_row]] == number]
        distance[number, on_row] = own_distance[input_of[on_row]]
    lip_distance = distance[1:].min(0) if len(openings) else np.full(len(xy), np.inf)
    if lip_radius is None:
        lip_rolled = roll(lip_distance, lip_round)
    else:
        lip_rolled = roll(lip_distance, lip_radius(xy), lip_round)
    rounds = height_fn(xy) - roll(distance[0], outer_round) - lip_rolled
    z = np.maximum(rounds, min_z)

    triangles = keep_inside(xy, triangles, input_of, len(grid), rings)
    ring_count = sum(len(r) for r in rings)
    is_ring = (input_of >= len(grid)) & (input_of < len(grid) + ring_count)
    boundary, stats = check_top(xy, triangles, is_ring)
    stats = dict(
        verts=len(xy),
        tris=len(triangles),
        grid=len(grid),
        ring=ring_count,
        chains=len(rows),
        chain_pts=sum(len(row[0]) for row in rows),
        cdt_new_verts=int((input_of < 0).sum()),
        cdt_merged=merged,
        **stats,
        cdt_s=round(cdt_seconds, 1),
    )
    print('edgeband top:', stats)
    if stats['cdt_new_verts']:
        print('  cdt-inserted (crossing) verts at', xy[input_of < 0][:10].round(3).tolist())
    broken = (
        stats['edges_gt2'] or stats['bnd_off_ring'] or stats['ring_not_bnd'] or stats['slivers']
    )
    if broken or len(boundary) != ring_count:
        raise RuntimeError('edgeband: top surface not a clean disc-with-holes: %s' % stats)
    return extrude_down(xy, z, triangles, boundary)


def check_top(xy, triangles, is_ring):
    """The mesh's outer edges, and numbers that show whether they are exactly the rings."""
    edges = triangle_edges(triangles)
    _, edge_id, uses = np.unique(np.sort(edges, 1), axis=0, return_inverse=True, return_counts=True)
    boundary = edges[uses[edge_id.ravel()] == 1]
    degree = np.bincount(boundary.ravel(), minlength=len(xy))
    if (degree > 3).any():
        print('  pinch verts at', xy[degree == 4][:10].round(3).tolist())
    return boundary, dict(
        slivers=int((np.abs(signed_double_area(xy, triangles)) < 1e-10).sum()),
        edges_gt2=int((uses > 2).sum()),
        bnd_edges=len(boundary),
        bnd_deg_hist=np.bincount(degree).tolist()[:6],
        bnd_off_ring=int((degree[~is_ring] > 0).sum()),
        ring_not_bnd=int((degree[is_ring] != 2).sum()),
    )


def extrude_down(xy, z, triangles, boundary):
    """Close a surface into a solid, with walls down from its edges and a bottom at z = 0."""
    used = np.unique(triangles)
    new_index = np.full(len(xy), -1)
    new_index[used] = np.arange(len(used))
    triangles = new_index[triangles]
    a, b = new_index[boundary].T
    n = len(used)
    vertices = np.r_[np.c_[xy[used], z[used]], np.c_[xy[used], np.zeros(n)]]
    walls = np.r_[np.c_[b, a, a + n], np.c_[b, a + n, b + n]]
    return vertices, np.r_[triangles, triangles[:, ::-1] + n, walls]
