"""place_pcb.py FOLD.pkl BOARDS CONTROLLER.stl OUTPREFIX CASE.stl [PALM.stl ...]: bend the boards'
3D models into the case.

Writes OUTPREFIX_{well,thumbs,ctrl}.glb and lists where a board touches the case or almost does.

FOLD.pkl says where each piece of board goes. The case generator writes it if FLEXDUMP is set. The
flat models are in the folder BOARDS, made by pcb/render3d/render.sh. CONTROLLER.stl is the case's
model of the controller board (mocks/controller_L.stl of the case parts), which says where it sits.

Each piece moves with its key. A strip between two keys that the board's layout says how it bends
(its joints' `strip`: pcb/lib/flex_layout.py strip_record) bends along that curve, the one that bends it the
least (flex_layout's strip_bend), from one key's piece to the other's: on both boards, the thumb board's arm too.
"""

import json
import os
import pickle
import random
import sys
from dataclasses import dataclass

import numpy as np
import shapely
import trimesh
from scipy.spatial import cKDTree
from trimesh.visual.material import PBRMaterial

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(REPO, 'tools', 'render'))
sys.path.insert(0, os.path.join(REPO, 'pcb', 'lib'))
from ctrl_pose import ctrl_pose  # noqa: E402
from flex_layout import elastica_run  # noqa: E402

BOARD_MID_Z = 0.255  # height of the middle of the board in its model
PAGE_MARGIN = 20  # distance from a board to the corner of its KiCad page
GREY = (150, 150, 150, 255)
NEAR = 0.5  # mm: a part this close to the case is listed
SMALL = 0.5  # mm: a triangle this small is not split at a bend
ON_SIDE = 1e-4  # mm: a triangle this close to a strip's outline is on the strip, as the board's edge along its sides is
# (the models keep metres as 32-bit numbers, to about 1e-5 mm)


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


def triangles_by_colour(path):
    """A model's triangles by colour, in mm with z up (in the file: metres with y up)."""
    # trimesh gives some parts random names; if two were the same, one part would be lost
    random.seed(0)
    groups = {}
    for mesh in trimesh.load(path).dump():
        x, y, z = (mesh.vertices * 1000.0).T
        groups.setdefault(colour_of(mesh), []).append(np.c_[x, -z, y][mesh.faces])
    return {colour: np.concatenate(triangles) for colour, triangles in groups.items()}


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
def to_key(pose, points):
    """Points on the flat board, in the axes of a key."""
    angle, x, y = pose
    c, s = np.cos(angle), np.sin(angle)
    return (np.asarray(points, float) - [x, y]) @ np.array([[c, -s], [s, c]])


def from_key(pose, points):
    """Points in the axes of a key, on the flat board."""
    angle, x, y = pose
    c, s = np.cos(angle), np.sin(angle)
    return np.asarray(points, float) @ np.array([[c, s], [-s, c]]) + [x, y]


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
        return shapely.Polygon(from_key(pose, local))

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
        FXK). The layout measures the strip as if it ran straight ahead, and the case holds some pieces a little lower
        (stage 02), so its far end misses the other key's piece by a few tenths of a mm: that is spread along it, so
        that it meets both pieces."""
        flat = local[:, :2] - self.start
        u, w, z = flat @ self.along, flat @ self.side, local[:, 2]
        key, other = keys[self.key], keys[self.other]
        bent = to_world(key, self.bend(u, w, z))
        far = self.start + self.length * self.along + w[:, None] * self.side
        far_flat = from_key(key['pose'], far)
        meets = to_world(other, np.c_[to_key(other['pose'], far_flat), z])
        misses = meets - to_world(key, self.bend(np.full(len(u), self.length), w, z))
        share = np.clip(u / self.length, 0.0, 1.0)
        share = share * share * (3 - 2 * share)  # 0 at its start, 1 at its end, level at both
        return bent + share[:, None] * misses, np.linalg.norm(misses, axis=1).max(initial=0.0)


def to_world(key, local):
    """Points in a key's axes (z from the middle of the board), in the case. key: its FXK entry."""
    return (np.c_[local, np.ones(len(local))] @ key['T'].T)[:, :3]


def read_strips(layout_path):
    """The strips that bend, as the layout measured them."""
    with open(layout_path) as f:
        joints = json.load(f)['joints']
    strips = []
    for joint in (j for j in joints if 'strip' in j):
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


def nearest_piece(points, pieces):
    """For each point on the flat board, the nearest piece and its distance."""
    points = shapely.points(points[:, 0], points[:, 1])
    nearest, distance = np.full(len(points), -1), np.full(len(points), np.inf)
    for i, piece in enumerate(pieces):
        d = shapely.distance(piece, points)
        closer = d < distance
        nearest[closer], distance[closer] = i, d[closer]
    return nearest, distance


def page_offset(layout_path):
    """The shift in x and y from a board's model to the flat board's coordinates."""
    with open(layout_path) as f:
        outline = [point for ring in json.load(f)['outline'] for point in ring]
    left, back = min(x for x, _ in outline), max(y for _, y in outline)
    return PAGE_MARGIN - left, PAGE_MARGIN + back


def on_many_pieces(triangles, pieces):
    """Which triangles on the flat board lie on more than one piece. A long one can have its corners on one piece and
    cross another between them.
    """
    owner = nearest_piece(triangles.reshape(-1, 2), pieces)[0].reshape(-1, 3)
    touching, _ = shapely.STRtree(pieces).query(shapely.polygons(triangles), predicate='intersects')
    return (owner != owner[:, :1]).any(1) | (np.bincount(touching, minlength=len(triangles)) > 1)


def split_at_bends(triangles, to_flat, pieces, strips):
    """Halve the triangles that lie on more than one piece of board, or on a strip that bends, until they are small.
    The board bends between its pieces and along its strips, and a long track has triangles that go over several of
    them.
    """
    strip_tree = shapely.STRtree(strips)
    done = []
    while len(triangles):
        sides = np.linalg.norm(np.roll(triangles, -1, axis=1) - triangles, axis=2)
        split = sides.max(1) > SMALL
        flat = to_flat(triangles[split].reshape(-1, 3)).reshape(-1, 3, 2)
        on_strip = np.zeros(len(flat), bool)
        on_strip[strip_tree.query(shapely.polygons(flat), predicate='intersects')[0]] = True
        split[split] = on_many_pieces(flat, pieces) | on_strip
        done.append(triangles[~split])
        # corners a, b, c with the longest side from a to b, which is halved
        order = (sides[split].argmax(1)[:, None] + np.arange(3)) % 3
        a, b, c = np.take_along_axis(triangles[split], order[:, :, None], axis=1).transpose(1, 0, 2)
        middle = (a + b) / 2
        triangles = np.concatenate([np.stack([a, middle, c], 1), np.stack([middle, b, c], 1)])
    return np.concatenate(done)


def fold_board(board, glb, layout_path, fold):
    """Bend a flat model: each triangle moves with the nearest piece of board."""
    keys = fold['FXK']
    offset_x, offset_y = page_offset(layout_path)
    ids = [key for key in fold['FLATP'] if keys[key]['board'] == board]
    pieces = [fold['FLATP'][key] for key in ids]
    strips = read_strips(layout_path)
    strip_outlines = [strip.flat(keys[strip.key]['pose']) for strip in strips]

    def to_flat(points):
        return np.c_[points[:, 0] - offset_x, offset_y + points[:, 1]]

    def to_local(key, points):
        return np.c_[to_key(keys[key]['pose'], to_flat(points)), points[:, 2] - BOARD_MID_Z]

    parts = {}
    most_missed = 0.0
    for colour, flat in triangles_by_colour(glb).items():
        flat = split_at_bends(flat, to_flat, pieces, strip_outlines)
        middles = to_flat(flat.mean(1))
        owner, distance = nearest_piece(middles, pieces)
        on_strip = np.full(len(flat), -1)
        found, strip = shapely.STRtree(strip_outlines).query(
            shapely.points(middles), predicate='dwithin', distance=ON_SIDE
        )
        on_strip[found] = strip
        folded, owners = np.zeros_like(flat), np.empty(len(flat), object)
        for i in np.unique(owner):
            own = (owner == i) & (on_strip < 0)
            folded[own] = to_world(keys[ids[i]], to_local(ids[i], flat[own].reshape(-1, 3))).reshape(-1, 3, 3)
            owners[own] = ids[i]
        for i in np.unique(on_strip[on_strip >= 0]):
            own, key = on_strip == i, strips[i].key
            placed, missed = strips[i].place(to_local(key, flat[own].reshape(-1, 3)), keys)
            folded[own] = placed.reshape(-1, 3, 3)
            owners[own] = key
            most_missed = max(most_missed, missed)
        parts[colour] = Part(folded, owners)
        z = flat[:, :, 2]
        print(
            '  %s colour %s: %d faces, kicad z %.2f..%.2f, max distance to its piece %.2f mm'
            % (board, colour, len(flat), z.min(), z.max(), distance.max())
        )
    if strips:
        print('  %s: %d strips bend; their far ends met the next piece within %.2f mm' % (board, len(strips), most_missed))
    return parts


def place_controller(glb, mock):
    """The controller board, moved to its place in the case."""
    pose = ctrl_pose(mock)
    parts = {}
    for colour, triangles in triangles_by_colour(glb).items():
        # a 4 x 4 matrix moves points too if they have a 1 as their fourth number
        points = np.c_[triangles.reshape(-1, 3), np.ones(3 * len(triangles))]
        placed = (points @ pose.T)[:, :3].reshape(-1, 3, 3)
        parts[colour] = Part(placed, np.full(len(triangles), 'ctrl', object))
    return parts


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


# ---------------------------------------------------------------- main
def main():
    fold_path, boards_dir, mock, prefix, *case_parts = sys.argv[1:]
    with open(fold_path, 'rb') as f:
        fold = pickle.load(f)

    def glb(name):
        return os.path.join(boards_dir, name + '.glb')

    def layout(name):
        return os.path.join(REPO, 'pcb', name, 'layout_L.json')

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
