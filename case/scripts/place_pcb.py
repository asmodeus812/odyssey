"""place_pcb.py FOLD.pkl BOARDS CONTROLLER.stl OUTPREFIX CASE.stl [PALM.stl ...]: bend the boards'
3D models into the case.

Writes OUTPREFIX_{well,thumbs,ctrl}.glb and lists where a board touches the case or almost does. Stops if a flat model
was made for another layout than the case's boards.

FOLD.pkl says where each key's plane is. The case generator writes it if FLEXDUMP is set. The
flat models are in the folder BOARDS, made by pcb/render3d/render.sh. CONTROLLER.stl is the case's
model of the controller board (mocks/controller_L.stl of the case parts), which says where it sits.

The board under each key moves with it, and the rest bends between them: along the curves that the board's layout has
for its strips, and in the shape that bends it the least where it has none (board_layouts.BentBoard). The parts on the
boards stay as they are.
"""

import json
import os
import pickle
import random
import re
import sys
from dataclasses import dataclass

import numpy as np
import shapely
import trimesh
from scipy.spatial import cKDTree
from trimesh.visual.material import PBRMaterial

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(REPO, 'tools', 'render'))
sys.path.insert(0, os.path.join(REPO, 'case', 'generator'))
from board_layouts import BentBoard  # noqa: E402
from ctrl_pose import ctrl_pose  # noqa: E402

BOARD_MID_Z = 0.255  # height of the middle of the board in its model
PAGE_MARGIN = 20  # distance from a board to the corner of its KiCad page
GREY = (150, 150, 150, 255)
NEAR = 0.5  # mm: a part this close to the case is listed
SMALL = 0.5  # mm: a side of a triangle this small is not split where the board bends
AT_BEND = 0.01  # mm: a side this close to where the board bends is there, as the board's edges beside it are
PART_NAME = re.compile('[A-Z]+[0-9]+')  # of a part's node in a board's model
OUTLINE_OFF = 0.05  # mm: a flat model whose outline is off its layout's by more is of another layout (its own: 0.01)


@dataclass
class Part:
    """The triangles of one colour on a board, and the key whose piece of board each is on."""

    triangles: np.ndarray
    keys: np.ndarray


# ---------------------------------------------------------------- models
def colour_of(mesh):
    material = getattr(mesh.visual, 'material', None)
    colour = getattr(material, 'baseColorFactor', None)
    if colour is None:
        colour = GREY
    return tuple(int(value) for value in np.asarray(colour).ravel()[:4])


def read_model(path):
    """A model's triangles by (part, colour), in mm with z up (in the file: metres with y up). part: the part's name on
    the board (SW1, J1, ...), None for the board itself with its tracks, pads, mask and print."""
    # trimesh gives some parts random names; if two were the same, one part would be lost
    random.seed(0)
    scene = trimesh.load(path)
    groups = {}
    for node in scene.graph.nodes_geometry:
        matrix, name = scene.graph[node]
        part = part_of(scene.graph.transforms.parents, node)
        mesh = scene.geometry[name]
        x, y, z = (trimesh.transform_points(mesh.vertices, matrix) * 1000.0).T
        groups.setdefault((part, colour_of(mesh)), []).append(np.c_[x, -z, y][mesh.faces])
    return {key: np.concatenate(triangles) for key, triangles in groups.items()}


def part_of(parents, node):
    """The name of the part that a node of a model belongs to, or None."""
    part = None
    while node is not None and part is None:
        part = node if PART_NAME.fullmatch(node) else None
        node = parents.get(node)
    return part


def save_glb(path, parts):
    scene = trimesh.Scene()
    for i, (colour, part) in enumerate(parts.items()):
        x, y, z = part.triangles.reshape(-1, 3).T
        faces = np.arange(len(part.triangles) * 3).reshape(-1, 3)
        mesh = trimesh.Trimesh(np.c_[x, z, -y], faces, process=False)
        mesh.merge_vertices()
        material = PBRMaterial(
            baseColorFactor=list(colour), metallicFactor=0.1, roughnessFactor=0.7
        )
        mesh.visual = trimesh.visual.TextureVisuals(material=material)
        scene.add_geometry(mesh, geom_name='%s_%d' % (os.path.basename(path)[:-4], i))
    scene.export(path)
    bounds = np.round(scene.bounds, 1).tolist()
    print('wrote', path, 'colours', len(parts), 'bounds', bounds)


# ---------------------------------------------------------------- folding
def page_offset(layout_path):
    """The shift in x and y from a board's model to the flat board's coordinates."""
    with open(layout_path) as f:
        outline = [point for ring in json.load(f)['outline'] for point in ring]
    left, back = min(x for x, _ in outline), max(y for _, y in outline)
    return PAGE_MARGIN - left, PAGE_MARGIN + back


def split_at_bends(triangles, bending):
    """Halve the sides of triangles that are where the board bends, until they are small. A side is halved for what it
    is, whichever triangle it is in: so the two triangles beside it still share it, and the surface stays whole.
    """
    areas = shapely.STRtree(shapely.get_parts(bending))
    done = []
    while len(triangles):
        ends = np.stack([triangles, np.roll(triangles, -1, axis=1)], 2)  # of the sides ab, bc and ca
        sides = np.linalg.norm(ends[:, :, 1] - ends[:, :, 0], axis=2)
        long = np.argwhere(sides > SMALL)
        lines = shapely.linestrings(ends[long[:, 0], long[:, 1], :, :2])
        halve = np.zeros(sides.shape, bool)
        halve[tuple(long[np.unique(areas.query(lines, predicate='dwithin', distance=AT_BEND)[0])].T)] = True
        split = halve.any(1)
        done.append(triangles[~split])
        # corners a, b, c with the longest of those sides from a to b, which is halved
        order = (np.where(halve, sides, 0)[split].argmax(1)[:, None] + np.arange(3)) % 3
        a, b, c = np.take_along_axis(triangles[split], order[:, :, None], axis=1).transpose(1, 0, 2)
        middle = (a + b) / 2
        triangles = np.concatenate([np.stack([a, middle, c], 1), np.stack([middle, b, c], 1)])
    return np.concatenate(done)


def fold_board(name, glb, layout_path, fold):
    """Bend a flat model into the case (board_layouts.BentBoard). The parts on the board don't bend: each lies in the
    plane of the key, or of the area with the connectors, that it is on."""
    with open(layout_path) as f:
        board = BentBoard(json.load(f), {kid: key['T'] for kid, key in fold['FXK'].items()})
    offset = np.array([*page_offset(layout_path), BOARD_MID_Z]) * [-1, 1, -1]
    models = {key: triangles + offset for key, triangles in read_model(glb).items()}
    corners = {}
    for (part, _), flat in models.items():
        corners.setdefault(part, []).append(flat.reshape(-1, 3))
    middles = {part: np.concatenate(points)[:, :2] for part, points in corners.items() if part}
    middles = {part: (points.min(0) + points.max(0)) / 2 for part, points in middles.items()}
    bending = board.bending()
    folded = {}
    for (part, colour), flat in models.items():
        if part:
            key = board.held_key(middles[part][None])[0]
            placed, keys = board.in_plane(key, flat.reshape(-1, 3)), np.full(len(flat), key, object)
        else:
            flat = split_at_bends(flat, bending)
            placed, keys = board.place(flat.reshape(-1, 3)), board.held_key(flat.mean(1))
        folded.setdefault(colour, []).append(Part(placed.reshape(-1, 3, 3), keys))
    parts = {
        colour: Part(np.concatenate([p.triangles for p in own]), np.concatenate([p.keys for p in own]))
        for colour, own in folded.items()
    }
    faces = sum(len(p.triangles) for p in parts.values())
    print('  %s: %d faces, %d parts, %d strips bend, %.0f mm2 of the board is not held flat'
          % (name, faces, len(middles), len(board.strips), bending.area))
    return parts


def place_controller(glb, mock):
    """The controller board, moved to its place in the case."""
    pose = ctrl_pose(mock)
    parts = {}
    for (_, colour), triangles in read_model(glb).items():
        # a 4 x 4 matrix moves points too if they have a 1 as their fourth number
        points = np.c_[triangles.reshape(-1, 3), np.ones(3 * len(triangles))]
        placed = (points @ pose.T)[:, :3].reshape(-1, 3, 3)
        parts.setdefault(colour, []).append(placed)
    parts = {colour: np.concatenate(own) for colour, own in parts.items()}
    return {colour: Part(own, np.full(len(own), 'ctrl', object)) for colour, own in parts.items()}


# ---------------------------------------------------------------- clearance to the case
class CaseSurface:
    """Points spread over a part of the case."""

    def __init__(self, mesh):
        count = int(min(mesh.area / 0.02, 6e6))
        self.points, faces = trimesh.sample.sample_surface_even(mesh, count, seed=3)
        self.normals = mesh.face_normals[faces]
        self.tree = cKDTree(self.points)

    def distances(self, points):
        """For each point: its distance, whether it is near, and whether it is inside the case."""
        # only points nearer than NEAR are used, and the bound keeps their nearest point and distance as they are
        distance, nearest = self.tree.query(points, distance_upper_bound=NEAR)
        near = distance < NEAR
        j = nearest[near]
        inside = np.zeros(len(points), bool)
        # a surface's normal points out of it: against the normal is inside
        inside[near] = ((points[near] - self.points[j]) * self.normals[j]).sum(1) < 0
        return distance, inside


def sample_part(part):
    """Points spread over a part's triangles, and the key of each."""
    triangles = part.triangles
    counts = np.clip((trimesh.triangles.area(triangles) / 0.1).astype(int), 0, 30)
    # a random point of a triangle is corner a plus random shares r1, r2 of its two sides from a;
    # where r1 + r2 > 1 it falls into the mirrored triangle, so it is mirrored back
    r1, r2 = np.random.default_rng(1).random((2, counts.sum()))
    outside = r1 + r2 > 1
    r1[outside], r2[outside] = 1 - r1[outside], 1 - r2[outside]
    face = np.repeat(np.arange(len(triangles)), counts)
    a, b, c = (triangles[face, corner] for corner in range(3))
    inner = a + r1[:, None] * (b - a) + r2[:, None] * (c - a)
    points = np.r_[inner, triangles.reshape(-1, 3)]
    return points, np.r_[part.keys[face], np.repeat(part.keys, 3)]


def find_conflicts(surface, boards):
    """The parts near the case, by colour and key."""
    conflicts = []
    for board, parts in boards.items():
        for colour, part in parts.items():
            points, keys = sample_part(part)
            distance, inside = surface.distances(points)
            near = distance < NEAR
            for key in sorted(set(keys[near])):
                own = near & (keys == key)
                closest = np.argmin(distance[own])
                conflicts.append(
                    dict(
                        board=board,
                        colour=colour,
                        key=key,
                        distance=float(distance[own].min()),
                        inside=int((inside & own).sum()),
                        place=points[own][closest],
                    )
                )
    return conflicts


def check_clearance(path, boards):
    mesh = trimesh.load(path)
    surface = CaseSurface(mesh)
    print(
        '== vs %s (watertight %s, %d surface samples)'
        % (os.path.basename(path), mesh.is_watertight, len(surface.points))
    )
    conflicts = find_conflicts(surface, boards)
    print(
        'violations (board / part within 0.5 mm of the case or inside it): %d' % len(conflicts)
    )
    for c in sorted(conflicts, key=lambda c: (-c['inside'], c['distance'])):
        print(
            '  %-6s key %-5s colour %-22s min clearance %.2f mm, %5d samples INSIDE, at (%.1f, %.1f, %.1f)'
            % (
                c['board'],
                c['key'],
                str(c['colour']),
                c['distance'],
                c['inside'],
                *c['place'],
            )
        )


# ---------------------------------------------------------------- are they the models of these boards?
def check_model(glb, layout_path):
    """Stop if a flat model is not of the board that the layout describes: each corner of the layout's outline is on an
    edge of the model's board."""
    with open(layout_path) as f:
        outline = np.array([point for ring in json.load(f)['outline'] for point in ring])
    triangles = np.concatenate(list(read_model(glb).values()))
    in_board = (np.abs(triangles[..., 2] - BOARD_MID_Z) < BOARD_MID_Z + 0.01).all(axis=1)
    sides = triangles[in_board & (np.ptp(triangles[..., 2], axis=1) > BOARD_MID_Z)][..., :2]
    offset_x, offset_y = page_offset(layout_path)
    edges = shapely.MultiLineString([side[:2] for side in sides] + [side[1:] for side in sides])
    off = shapely.distance(shapely.points(outline + [offset_x, -offset_y]), edges).max()
    if off > OUTLINE_OFF:
        sys.exit(
            'the flat board model %s was made for another key layout than %s: its outline is up to %.1f mm off.'
            ' First run: python -m odyssey build pcb' % (os.path.relpath(glb), os.path.relpath(layout_path), off)
        )


# ---------------------------------------------------------------- main
def main():
    fold_path, boards_dir, mock, prefix, *case_parts = sys.argv[1:]
    with open(fold_path, 'rb') as f:
        fold = pickle.load(f)

    def glb(name):
        return os.path.join(boards_dir, name + '.glb')

    def layout(name):
        return os.path.join(REPO, 'pcb', name, 'layout_L.json')

    for name in ('well', 'thumbs'):
        check_model(glb(name + '_L'), layout(name))
    boards = {
        'well': fold_board('well', glb('well_L'), layout('well'), fold),
        'thumbs': fold_board('thumb', glb('thumbs_L'), layout('thumbs'), fold),
        'ctrl': place_controller(glb('controller_L'), mock),
    }
    for board, parts in boards.items():
        save_glb('%s_%s.glb' % (prefix, board), parts)
    for path in case_parts:
        check_clearance(path, boards)


if __name__ == '__main__':
    main()
