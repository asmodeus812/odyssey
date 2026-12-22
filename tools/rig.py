"""A test rig: the keys of a layout on printed arches and a stand, to try a layout with real switches and keycaps
before you build the case.

    python tools/rig.py [--keys FILE] [--out DIR] [--halves L R] [--config FILE] [--fit MM] [--stand-of FILE]
                        [--assembled]

--keys: the key layout (default case/generator/data/keyframes.json, which tools/assets.py inputs makes).
--out: the folder for the files (default bin/rig/). It must be empty, or hold an earlier rig, which is replaced.
For each half (--halves, default both; the right half is the mirror image of the left) it writes, as STL and 3MF, each
part lying as it prints, flat side down, without supports:
  rig_<half>_arch_<column>   one per column of the key well: the case's own switch holders on a thin fin
  rig_<half>_thumbs_lower, rig_<half>_thumbs_upper   the two rows of thumb keys, the same way
  rig_<half>_stand           a rib under each of those, with a pocket for its fin's tongue, on bars that lie on the desk
The keys sit where the case puts them, at the same height above the desk. rig.json says which keys each part holds,
where it goes (print -> case axes, left half) and its volume; --assembled also writes assembled/, every part of the
left half where it goes, for pictures and checks.

A stand fits every layout whose home keys (the A row, and the thumb rows) are where they were: --stand-of the rig.json
of the stand you have says if it does.
"""

import argparse
import json
import os
import shutil
import sys
import tempfile

import manifold3d as m3
import numpy as np
from shapely.geometry import LineString, MultiPoint, Polygon
from shapely.geometry import box as rect
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [REPO, os.path.join(REPO, 'case', 'source', 'holders'), os.path.join(REPO, 'case', 'generator')]
import case_keys  # noqa: E402
import holders  # noqa: E402
from odyssey import load_config, mirror_x, write_3mf, write_stl  # noqa: E402

# mm
FIN_T = 1.7  # the fin, under the outer side wall of the holders: between the holder's edge and the switch's hole
# The room kept for a switch below its plate: its housing (Cherry MX: 5.0 below the plate's top), then its pins with a
# wire soldered on, its posts (holders.py: the pins and the 5-pin switch's pegs, on both sides for the right half) and
# its centre post (MX: all 3.3 below the housing)
HOUSING_HALF, HOUSING_LOW = 7.05, -5.2
PINS_LOW, SOLDER_R, CENTRE_R = -10.0, 1.5, 2.0
TONGUE_TOP = -5.4  # the top of the tongue and of the stand's rib, below the home key's plate (under its housing)
TONGUE_DEPTH, TONGUE_LENGTH = 5.0, 30.0
RIB_WALL = 1.2  # the stand's rib on both sides of the pocket, and around its ends
BASE_T, BAR_W = 3.0, 10.0  # the stand's bars on the desk
MIN_FLOOR = 1.0  # the least stand under a pocket's floor
BED_STEP = 2.0  # see band()
FOOT_INTO = 0.5  # a foot reaches this far into its holder's side wall, to be one solid with it
GAP = 0.3  # the least gap between a part and the holders, switches and caps of other parts
FIT = 0.1  # gap at the ends of the tongue in its pocket, twice that on its outer side (see make_rib)
CAP_TOP = 16.0  # the keycap space, as the case's keycap_height
CAP_LOW = 1.4  # the skirt of a pressed OEM cap, above the plate (keycaps.skirt_heights)


def solid(vertices, faces):
    mesh = m3.Mesh(vert_properties=np.asarray(vertices, np.float32), tri_verts=np.asarray(faces, np.uint32))
    return m3.Manifold(mesh)


def triangles(part):
    mesh = part.to_mesh()
    return np.asarray(mesh.vert_properties, np.float32)[:, :3][np.asarray(mesh.tri_verts)]


def moved(part, matrix):
    return part.transform(np.asarray(matrix, float)[:3, :4])


def block(frame, low, high):
    """A box given by its corners in a frame's axes."""
    return moved(m3.Manifold.cube(np.subtract(high, low).tolist()).translate(list(low)), frame)


def prism(polygon, frame, a0, a1):
    """A 2D (b, c) region of a frame, extruded along its a axis from a0 to a1: the frame's x, y, z = a, b, c."""
    section = m3.CrossSection([np.asarray(orient(polygon).exterior.coords[:-1], float)])
    slab = m3.Manifold.extrude(section, a1 - a0).translate([0, 0, a0])  # in (b, c, a)
    to_abc = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)  # (b, c, a) -> (a, b, c)
    return moved(slab, np.asarray(frame) @ to_abc)


def union(parts):
    return m3.Manifold.batch_boolean(list(parts), m3.OpType.Add)


def holder_solid(size):
    """The case's switch holder (case/source/holders/holder.step) of a key so many units long, in its axes."""
    import build123d as bd
    import trimesh

    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'h.stl')
        bd.export_stl(holders.make_holder(size), path, tolerance=0.01, angular_tolerance=0.2)
        mesh = trimesh.load(path)
    mesh.merge_vertices()
    return solid(mesh.vertices, mesh.faces)


# ---------------------------------------------------------------- the keys, where the case puts them
def case_frames(keys, cover_t):
    """Each key's holder frame in the case's axes (z = 0 the desk), and the lift (holders.py does the same)."""
    frames = [holders.holder_frame(key) for key in keys]
    lift = holders.key_lift(frames, cover_t)
    placed = []
    for frame in frames:
        frame = frame.copy()
        frame[2, 3] += lift - holders.FLOOR_Z
        placed.append(frame)
    return placed, lift


def holder_half(key):
    """Half the size of a key's holder along its x and y (holders.make_holder: a long key's is longer along x)."""
    return (holders.HALF * float(key['size'].rstrip('u')), holders.HALF)


def key_room(key, holder_frame, keyframe, keepout):
    """All that a key takes, GAP larger: its holder, its switch, its cap. A part keeps out of the other keys'."""
    half_x, half_y = holder_half(key)
    # up to where its cap's room starts, over the switch's top housing
    low, high = (-half_x - GAP, -half_y - GAP, -holders.HEIGHT - GAP), (half_x + GAP, half_y + GAP, CAP_LOW)
    holder = block(holder_frame, low, high)
    case_key = {'id': key['id'], 'M': keyframe, 'u': float(key['size'].rstrip('u'))}
    corners = case_keys.cap_corners(case_key, PROFILE, CAP_TOP, GAP, CAP_LOW - GAP)
    return union([holder, keepout, m3.Manifold.hull_points(case_keys.key_to_world(case_key, corners))])


def key_keepout(key, frame):
    """The room of a key's switch below its plate, and up through the plate: nothing of the rig goes there."""
    housing = block(frame, (-HOUSING_HALF, -HOUSING_HALF, HOUSING_LOW), (HOUSING_HALF, HOUSING_HALF, 0.01))
    posts = [(x, y, SOLDER_R) for x, y, _ in holders.PIN_POINTS]
    posts += [(x, y, holders.PEG_R) for x, y, _ in holders.PEG_POINTS]
    posts += [(-x, y, r) for x, y, r in posts] + [(0.0, 0.0, CENTRE_R)]
    below = [block(frame, (x - r, y - r, PINS_LOW), (x + r, y + r, HOUSING_LOW + 0.01)) for x, y, r in posts]
    return union([housing] + below)


def cap_space(key, keyframe):
    """The space of a key's cap from pressed to not pressed (case_keys.cap_corners), in the case's axes."""
    case_key = {'id': key['id'], 'M': keyframe, 'u': float(key['size'].rstrip('u'))}
    corners = case_keys.cap_corners(case_key, PROFILE, CAP_TOP, 0.0, CAP_LOW)
    return m3.Manifold.hull_points(case_keys.key_to_world(case_key, corners))


# ---------------------------------------------------------------- groups: a column, or a row of thumb keys
def groups_of(keys, columns):
    """The parts: (name, the ids of its keys, the id of its home key or None)."""
    groups = []
    for col in columns:
        ids = [k['id'] for k in keys if k['id'].startswith('c%d' % col)]
        if ids:
            groups.append(('arch_%s' % COLUMN_NAMES[col], ids, 'c%dr2' % col))
    lower = [i for i in ('T3', 'T2', 'N') if i in {k['id'] for k in keys}]
    upper = [i for i in ('U2', 'U3') if i in {k['id'] for k in keys}]
    groups += [('thumbs_lower', lower, None), ('thumbs_upper', upper, None)]
    return [g for g in groups if g[1]]


def group_frame(ids, home, keyframes):
    """The frame of a part: x across its row of keys (the fin's normal), y along it, z up from the home key's plate;
    at the home key, or the middle of a thumb row. The stand's pocket is in this frame.
    """
    first = keyframes[home or ids[0]]
    origins = np.array([keyframes[i][:3, 3] for i in ids])
    frame = first.copy()
    if len(ids) > 1:
        along = origins[-1] - origins[0]
        if abs(along @ first[:3, 0]) > abs(along @ first[:3, 1]):  # the keys go along x: turn, so that y is along
            frame = frame @ holders.QUARTER_TURN
    if home is None:
        frame[:3, 3] = origins.mean(0)
    return frame


def end_wall(holder_frame, half, frame, sign):
    """The corners of a holder's end wall, the one toward +b (sign 1) or -b (-1) of a part's frame, in its (b, c)."""
    to_part = np.linalg.inv(frame) @ holder_frame
    axis = int(np.argmax(np.abs(to_part[1, :2])))  # the holder's axis nearest the part's y (b)
    corners = []
    for u in (-1, 1):
        for z in (-holders.HEIGHT, 0.0):
            point = np.zeros(3)
            point[axis] = sign * np.sign(to_part[1, axis]) * half[axis]
            point[1 - axis] = u * half[1 - axis]
            point[2] = z
            corners.append(point)
    return (np.c_[corners, np.ones(4)] @ to_part.T)[:, 1:3]


def down_to_tongue(points):
    """Points of the (b, c) plane, and the same straight down at the tongue's top: the hull of both is under them."""
    return MultiPoint(np.vstack([points, np.c_[points[:, 0], np.full(len(points), TONGUE_TOP)]])).convex_hull


def fin_region(ids, holder_of, holder_frames, halves, frame):
    """The fin, in the (b, c) plane of the part's frame: under every holder straight down to the tongue's top, across
    the gap between the end walls of neighbouring holders (not over their plates), and the tongue."""
    inv = np.linalg.inv(frame)
    shadows = []
    for kid in ids:
        points = np.asarray(holder_of[kid].to_mesh().vert_properties)[:, :3]
        shadows.append((down_to_tongue((np.c_[points, np.ones(len(points))] @ inv.T)[:, 1:3]), kid))
    shadows.sort(key=lambda shadow: shadow[0].centroid.x)
    links = []
    for (_, a), (_, b) in zip(shadows, shadows[1:]):
        walls = np.vstack(
            [end_wall(holder_frames[a], halves[a], frame, 1), end_wall(holder_frames[b], halves[b], frame, -1)]
        )
        links.append(down_to_tongue(walls))
    tongue = rect(-TONGUE_LENGTH / 2, TONGUE_TOP - TONGUE_DEPTH, TONGUE_LENGTH / 2, TONGUE_TOP + 0.5)
    region = unary_union([shadow for shadow, _ in shadows] + links + [tongue])
    assert isinstance(region, Polygon), 'the fin is in pieces'
    return Polygon(region.exterior).simplify(0.01)


def across(frame, part):
    """How far a solid reaches along a frame's x: its least and its most."""
    points = np.asarray(part.to_mesh().vert_properties)[:, :3]
    a = (np.c_[points, np.ones(len(points))] @ np.linalg.inv(frame).T)[:, 0]
    return a.min(), a.max()


def band(frame, side, home_holder, group_holders):
    """The fin's range along the part's x, on that side (-1 or 1). Its outer face, the bed when printed, is the home
    key's holder's outer side wall; where a holder of the column, turned against the home key's, reaches out past it,
    the face moves out by whole steps of BED_STEP so that every holder is on the inside (and a stand still fits a
    layout that turns them a little more or less).
    """
    home = side * across(frame, home_holder)[(side + 1) // 2]
    reach = max(side * across(frame, h)[(side + 1) // 2] for h in group_holders)
    outer = side * (home + BED_STEP * np.ceil(max(0.0, reach - home - 0.01) / BED_STEP))
    return (outer, outer + FIN_T) if side < 0 else (outer - FIN_T, outer)


def foot(holder_frame, half, frame, outer):
    """The solid between a holder's outer side wall (the one nearest the bed) and the bed's plane: what carries a
    holder that is turned against the home key's. half: the holder's half sizes along its x and y."""
    to_part = np.linalg.inv(frame) @ holder_frame
    axis = int(np.argmax(np.abs(to_part[0, :2])))  # the holder's axis nearest the part's x
    sign = np.sign(to_part[0, axis]) * np.sign(outer)
    corners = []
    for u in (-1, 1):
        for z in (-holders.HEIGHT, 0.0):
            point = np.zeros(3)
            point[axis] = sign * (half[axis] - FOOT_INTO)
            point[1 - axis] = u * half[1 - axis]
            point[2] = z
            corners.append(point)
    wall = (np.c_[corners, np.ones(4)] @ to_part.T)[:, :3]
    bed = wall.copy()
    bed[:, 0] = outer
    return m3.Manifold.hull_points((np.r_[wall, bed] @ frame[:3, :3].T) + frame[:3, 3])


def make_part(ids, frame, side, fin_band, holder_of, holder_frames, halves, keepouts, rooms):
    """The holders of a part's keys on their fin, in the case's axes; and the volume of holder cut off at the bed (none,
    unless something is wrong). The fin keeps out of the room of its own switches, and of everything of the other
    keys (rooms)."""
    placed = [holder_of[i] for i in ids]
    a0, a1 = fin_band
    outer = a0 if side < 0 else a1  # the outer face, the bed when printed
    feet = [foot(holder_frames[i], halves[i], frame, outer) for i in ids]
    fin = union([prism(fin_region(ids, holder_of, holder_frames, halves, frame), frame, a0, a1)] + feet)
    others = union([room for i, room in rooms.items() if i not in ids])
    fin = fin - union([keepouts[i] for i in ids] + [others]) - swept(others, frame, -1)
    part = union(placed + [fin])
    cut_away = part - block(frame, (outer if side < 0 else -50, -200, -200), (50 if side < 0 else outer, 200, 200))
    part = part - cut_away if not cut_away.is_empty() else part
    return without_slivers(part), cut_away.volume()


def swept(part, frame, sign):
    """The space a part passes through on its way into its pocket, along its frame's z (sign 1: the part; -1: the
    things around it, seen from the part)."""
    steps = np.arange(0.5, TONGUE_DEPTH + 0.01, 0.5)
    return union([part.translate(list(sign * t * np.asarray(frame)[:3, 2])) for t in steps])


def without_slivers(part):
    """A solid without the loose slivers that cutting can leave."""
    return union([piece for piece in part.decompose() if piece.volume() > 1.0])


def print_matrix(frame, side, part):
    """The matrix from the case's axes to the part's print axes: its fin flat on the bed, the holders up."""
    to_print = np.eye(4)
    if side < 0:  # (a, b, c) -> (b, c, a), then moved onto the bed
        to_print[:3, :3] = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]
    else:  # (a, b, c) -> (b, -c, -a)
        to_print[:3, :3] = [[0, 1, 0], [0, 0, -1], [-1, 0, 0]]
    matrix = to_print @ np.linalg.inv(frame)
    low = np.asarray(moved(part, matrix).bounding_box()[:3])
    shift = np.eye(4)
    shift[:3, 3] = -low
    return shift @ matrix


def make_rib(frame, side, fin_band, fit):
    """The stand's rib under a part: a wall in the fin's plane down to the desk; and the pocket for the tongue, which is
    cut out of the whole stand. The keys lean the part toward its holders' side (they are all on that side of the fin):
    the tongue then rests on the pocket's floor and against its wall on that side, which is where the tongue is (no
    gap); the gap is all on the other side, and at both ends."""
    a0, a1 = fin_band
    low, high = (a0 - 2 * fit, a1) if side < 0 else (a0, a1 + 2 * fit)
    half = TONGUE_LENGTH / 2 + fit
    wall_low = (low - RIB_WALL, -half - RIB_WALL, TONGUE_TOP - 300)
    wall = block(frame, wall_low, (high + RIB_WALL, half + RIB_WALL, TONGUE_TOP))
    pocket = block(frame, (low, -half, TONGUE_TOP - TONGUE_DEPTH), (high, half, TONGUE_TOP + 1))
    above_desk = m3.Manifold.cube([1000, 1000, 500]).translate([-500, -500, 0])
    return wall ^ above_desk, pocket


def foot_of(rib):
    """The rib's footprint on the desk."""
    section = rib.slice(0.05)
    return unary_union([Polygon(p) for p in section.to_polygons() if len(p) > 2])


def make_base(feet):
    """Bars on the desk that join the ribs' feet: along a tree of the shortest links, one bar between the feet's
    front ends and one between their back ends."""
    import scipy.sparse.csgraph as csgraph
    from scipy.spatial.distance import cdist

    centres = np.array([f.centroid.coords[0] for f in feet])
    tree = csgraph.minimum_spanning_tree(cdist(centres, centres)).toarray()
    shapes = [f.buffer(2.0) for f in feet]

    def ends(foot):
        points = np.asarray(foot.minimum_rotated_rectangle.exterior.coords[:-1])
        sides = (points[1] - points[0], points[2] - points[1])
        axis = max(sides, key=np.linalg.norm)
        middle = points.mean(0)
        t = (points - middle) @ axis / (axis @ axis)
        return middle + axis * t.min(), middle + axis * t.max()

    for i, j in zip(*np.nonzero(tree)):
        (fi, bi), (fj, bj) = ends(feet[i]), ends(feet[j])
        if np.linalg.norm(fi - fj) + np.linalg.norm(bi - bj) > np.linalg.norm(fi - bj) + np.linalg.norm(bi - fj):
            fj, bj = bj, fj
        for p, q in ((fi, fj), (bi, bj)):
            shapes.append(LineString([p, q]).buffer(BAR_W / 2, cap_style='round'))
    plan = unary_union(shapes)
    polygons = list(plan.geoms) if hasattr(plan, 'geoms') else [plan]
    parts = []
    for polygon in polygons:
        polygon = orient(polygon)
        rings = [np.asarray(polygon.exterior.coords[:-1])] + [np.asarray(r.coords[:-1]) for r in polygon.interiors]
        parts.append(m3.Manifold.extrude(m3.CrossSection(rings, m3.FillRule.EvenOdd), BASE_T))
    return union(parts)


def clashes_of(part, rib, ids, keepouts, caps, holder_of):
    """What a part and its rib run into: the room of other keys' switches, the caps, other keys' holders."""
    found = {}
    for kid in keepouts:
        for what, solid_of in (('switch', keepouts), ('cap', caps), ('holder', holder_of)):
            if kid in ids:  # the part holds its own keys: only its rib must keep out of them
                hit = (rib ^ solid_of[kid]).volume() if what != 'holder' else 0.0
            else:
                hit = (part ^ solid_of[kid]).volume() + (rib ^ solid_of[kid]).volume()
            if hit > 1e-3:
                found['%s of %s' % (what, kid)] = hit
    return found


def pocket_corners(part, fit):
    """The corners of a part's pocket in the case's axes (as make_rib)."""
    frame, side, (a0, a1) = np.array(part['frame']), part['side'], part['fin']
    low, high = (a0 - 2 * fit, a1) if side < 0 else (a0, a1 + 2 * fit)
    half = TONGUE_LENGTH / 2 + fit
    heights = (TONGUE_TOP - TONGUE_DEPTH, TONGUE_TOP)
    corners = [(a, b, c, 1.0) for a in (low, high) for b in (-half, half) for c in heights]
    return (np.array(corners) @ frame.T)[:, :3]


def stand_misfit(name, part, old):
    """Why the stand of another rig (its rig.json) doesn't hold this part, or None."""
    if name not in old['parts']:
        return 'it has no rib for %s' % name
    moved = np.abs(pocket_corners(part, old['fit']) - pocket_corners(old['parts'][name], old['fit'])).max()
    return '%s goes %.2f mm elsewhere' % (name, moved) if moved > 0.01 else None


# ---------------------------------------------------------------- main
COLUMN_NAMES = {0: 'outer', 1: 'Q', 2: 'W', 3: 'E', 4: 'R', 5: 'T', 6: 'inner'}
PROFILE = 'oem'


def write(part, matrix, out, name, halves):
    """Write a part as it prints, for each half (the right one mirrored)."""
    tri = triangles(moved(part, matrix))
    for half in halves:
        half_tri = tri if half == 'L' else mirror_x(tri)
        file_name = 'rig_%s_%s' % (half, name)
        write_stl(half_tri, os.path.join(out, file_name + '.stl'))
        write_3mf(half_tri, os.path.join(out, file_name + '.3mf'), file_name)


def make_folder(out):
    """An empty folder for the rig: a new one, or one that holds an earlier rig (its files go)."""
    if os.path.isdir(out) and os.listdir(out):
        if not os.path.exists(os.path.join(out, 'rig.json')):
            sys.exit('%s is not empty and holds no rig: give a new folder' % out)
        for name in os.listdir(out):
            if name.startswith('rig_') and name.endswith(('.stl', '.3mf')) or name == 'rig.json':
                os.remove(os.path.join(out, name))
        if os.path.isdir(os.path.join(out, 'assembled')):
            shutil.rmtree(os.path.join(out, 'assembled'))
    os.makedirs(out, exist_ok=True)


def main():
    global PROFILE
    parser = argparse.ArgumentParser(prog='python tools/rig.py', description=__doc__.split('\n')[0])
    parser.add_argument('--keys', default=os.path.join(REPO, 'case', 'generator', 'data', 'keyframes.json'),
                        help='key layout (default: case/generator/data/keyframes.json)')
    parser.add_argument(
        '--out', default=os.path.join(REPO, 'bin', 'rig'), help='folder for the files (default: bin/rig/)'
    )
    parser.add_argument(
        '--halves', nargs='+', choices=['L', 'R'], default=['L', 'R'], help='halves to write (default: both)'
    )
    parser.add_argument('--config', default=os.path.join(REPO, 'odyssey.toml'),
                        help='settings: the columns, the keycap profile, the cover (default: odyssey.toml)')
    parser.add_argument('--fit', type=float, default=FIT,
                        help='gap at the ends of a tongue in its pocket, twice that beside it: 0 to 0.5 mm'
                        ' (default %g)' % FIT)
    parser.add_argument('--stand-of', help='rig.json of a stand you have: says if it holds these parts')
    parser.add_argument('--assembled', action='store_true', help='also write assembled/: the left half put together')
    args = parser.parse_args()
    if not 0 <= args.fit <= 0.5:
        sys.exit('--fit is %g, but must be 0 to 0.5' % args.fit)
    if not os.path.isfile(args.keys):
        sys.exit('no key layout %s' % args.keys)
    if args.stand_of and not os.path.isfile(args.stand_of):
        sys.exit('no file %s' % args.stand_of)
    old_stand = None
    if args.stand_of:  # read now: it may be in the folder that gets replaced
        with open(args.stand_of) as f:
            old_stand = json.load(f)
    halves = sorted(set(args.halves))
    cfg = load_config(args.config)
    case = cfg.get('case', {})
    PROFILE = cfg.get('layout', {}).get('well_keycap_profile', 'oem')
    left_out = {0: not case.get('outer_column', True), 6: not case.get('inner_column', False)}
    columns = [c for c in range(7) if not left_out.get(c)]
    cover_t = float(case.get('cover_thickness', 3.0))

    with open(args.keys) as f:
        all_keys = json.load(f)['keys']
    frames, lift = case_frames(all_keys, cover_t)  # every key of the layout counts for the lift, as in holders.py
    keyframes, holder_frames, keys = {}, {}, {}
    for key, frame in zip(all_keys, frames):
        keyframe = np.array(key['matrix'], float)
        keyframe[2, 3] += lift - holders.FLOOR_Z
        keyframes[key['id']], holder_frames[key['id']], keys[key['id']] = keyframe, frame, key
    used = [k for k in all_keys if not k['id'].startswith('c') or int(k['id'][1]) in columns]
    shapes = {size: holder_solid(float(size.rstrip('u'))) for size in {k['size'] for k in used}}
    holder_of = {k['id']: moved(shapes[k['size']], holder_frames[k['id']]) for k in used}
    keepouts = {k['id']: key_keepout(k, holder_frames[k['id']]) for k in used}
    half_sizes = {k['id']: holder_half(k) for k in used}
    rooms = {k['id']: key_room(k, holder_frames[k['id']], keyframes[k['id']], keepouts[k['id']]) for k in used}
    caps = {k['id']: cap_space(k, keyframes[k['id']]) for k in used}

    keys_path = os.path.abspath(args.keys)
    if keys_path.startswith(REPO + os.sep):
        keys_path = os.path.relpath(keys_path, REPO)
    report = {'keyframes': keys_path, 'floorZ': holders.FLOOR_Z, 'lift': lift,
              'cover_thickness': cover_t,
              'fit': args.fit, 'profile': PROFILE, 'parts': {}}
    placed_parts, ribs, pockets = {}, [], []
    for name, ids, home in groups_of(used, columns):
        frame = group_frame(ids, home, keyframes)
        tried = []
        for side in ((1, -1) if name == 'thumbs_lower' else (-1, 1)):
            fin_band = band(frame, side, holder_of[home or ids[0]], [holder_of[i] for i in ids])
            part, cut = make_part(ids, frame, side, fin_band, holder_of, holder_frames, half_sizes, keepouts, rooms)
            wall, pocket = make_rib(frame, side, fin_band, args.fit)
            clashes = clashes_of(part, wall - pocket, ids, keepouts, caps, holder_of)
            pieces = len(part.decompose())
            if pieces > 1:
                clashes['the fin cannot reach every holder (%d pieces)' % pieces] = 1.0
            tried.append((clashes, side, fin_band, part, cut, wall, pocket))
            if not clashes:
                break
        if tried[-1][0]:
            sides = ['  %s side: %s' % ('-x' if t[1] < 0 else '+x', ', '.join('%s %.1f mm3' % i for i in t[0].items()))
                     for t in tried]
            sys.exit('%s: neither side of its keys has room for its fin:\n%s' % (name, '\n'.join(sides)))
        clashes, side, fin_band, part, cut, wall, pocket = tried[-1]
        if pocket.bounding_box()[2] < MIN_FLOOR:
            sys.exit('%s: its home key is too low for the tongue: the pocket would reach %.2f mm above the desk (at'
                     ' least %g)' % (name, pocket.bounding_box()[2], MIN_FLOOR))
        if cut > 0.01:
            sys.exit('%s: %.2f mm3 of its holders would be cut off to lie flat' % (name, cut))
        matrix = print_matrix(frame, side, part)
        placed_parts[name] = (part, matrix)
        ribs.append(wall)
        pockets.append(pocket)
        report['parts'][name] = {
            'keys': ids,
            'side': side,
            'fin': list(fin_band),
            'frame': frame.tolist(),
            'to_case': np.linalg.inv(matrix).tolist(),
            'volume': part.volume(),
            'height': float(moved(part, matrix).bounding_box()[5]),
            'cut_off_holders': cut,
        }
        height = report['parts'][name]['height']
        print('%-12s %-26s %5.2f cm3, %4.1f mm high' % (name, ' '.join(ids), part.volume() / 1000, height))

    # the stand keeps out of each part's way into its pocket
    ways = [swept(part, report['parts'][name]['frame'], 1) + part for name, (part, _) in placed_parts.items()]
    stand = without_slivers(union(ribs + [make_base([foot_of(r) for r in ribs])]) - union(pockets) - union(ways))
    if len(stand.decompose()) > 1:
        sys.exit('the stand falls apart where the parts go through it')
    placed_parts['stand'] = (stand, np.eye(4))
    height = float(stand.bounding_box()[5])
    report['parts']['stand'] = {'to_case': np.eye(4).tolist(), 'volume': stand.volume(), 'height': height}
    print('stand        %5.2f cm3, %4.1f mm high' % (stand.volume() / 1000, height))

    make_folder(args.out)
    for name, (part, matrix) in placed_parts.items():
        write(part, matrix, args.out, name, halves)
    if args.assembled:
        os.makedirs(os.path.join(args.out, 'assembled'))
        for name, (part, _) in placed_parts.items():
            write_stl(triangles(part), os.path.join(args.out, 'assembled', name + '.stl'))
    with open(os.path.join(args.out, 'rig.json'), 'w') as f:
        json.dump(report, f, indent=1)
    print('wrote %d parts for each of the halves %s to %s' % (len(placed_parts), ' and '.join(halves), args.out))
    if old_stand:
        problems = [stand_misfit(name, part, old_stand) for name, part in report['parts'].items() if 'frame' in part]
        problems = [p for p in problems if p]
        verdict = 'does NOT fit: ' + '; '.join(problems) if problems else 'fits these parts'
        print('the stand of %s %s' % (args.stand_of, verdict))

if __name__ == '__main__':
    main()
