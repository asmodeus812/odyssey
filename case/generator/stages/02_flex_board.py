"""Stage 02: where the circuit boards lie in the case.

The boards of the keys are designed flat (pcb/well, pcb/thumbs) and then bent into the case: the
piece of board under each key ends up parallel to the key's plate, and the rest bends from one to the other.
board_layouts.BentBoard has the one shape of each board, the 3D model's too: every room, check and clearance of the
case takes the boards from there. Three sets of coordinates:
  flat    the flat board
  local   on one key's piece, with z = 0 in the middle of the board's thickness
  world   in the case
A key's "pose" turns local into flat.

The right boards are not exact mirror images of the left ones, because the switch sockets can't be
mirrored. The case leaves room for both: its boards are the left ones merged with the mirrored right
ones. (The setting BOARD_UNION 0 leaves out the right ones.)

Takes:    KEY and the helpers of stage 00.
Provides: well_layout, thumb_layout     the left layouts
          right_well_layout, right_thumb_layout
                                        the right ones mirrored into the left frame (None without
                                        BOARD_UNION)
          BOARD_KEYS                    by key id: T (local to world), pose, island (local), board
                                        ('well' / 'thumb')
          BOARD_PIECES                  these and the strip with the well board's connectors (board_layouts.STRIP), which
                                        lies flat in a plane of its own: T, pose and board
          left_board, right_board, BOARDS
                                        the boards of the left half, of the right one, and of both, as they lie: their
                                        parts (BoardParts)
          board_solid                   a key's parts of the boards as a solid, with clearance or without
          loose_solid, boards_solid     the same of a loose part, and of the whole boards of some keys or of all
          local_to_flat, flat_to_local  points, by a key's pose
          board_slab, board_box         solids given in a key's local coordinates
          island_of, polygons_of        helpers
          BOARD_THICKNESS, BOARD_HALF   board thickness, and half of it
          PCB_DIR                       the pcb folder
          SKIN_MIN, SKIN_BOARD_GAP      thinnest skin that may stay over a board; board clearance
          PARTS_DEPTH                   depth of the parts under the board
          thumb_rows, bare_row, tuck_moves, thumb_back_edge, TUCK_FRONT_DROPS, WAY_IN_DROP, SQUEEZE, HOOK_REACH,
          MAX_TUCK_OVERLAP              the thumb board's rows and the upper row's way in (thumb_way_in; stage 14)
Stops:    if a board comes closer than SKIN_MIN to a plate of the other board's keys, or the thumb board's
          rows go into each other on the upper row's way in.
"""

from dataclasses import dataclass

import matplotlib.tri as mtri
from board_layouts import STRIP, BentBoard, flat_to_local, local_to_flat, mirror_layout, strip_piece
from thumb_way_in import (
    HOOK_REACH,
    MAX_ROWS_OVERLAP,
    MAX_TUCK_OVERLAP,
    PARTS_DEPTH,
    SQUEEZE,
    TUCK_FRONT_DROPS,
    WAY_IN_DROP,
    LOWER,
    UPPER,
    ThumbRows,
    island_of,
    polygons_of,
    slab,
    union_island,
)

PCB_DIR = SETTINGS.get('PCBDIR', os.path.join(HERE, '..', '..', 'pcb'))
BOARD_UNION = setting('BOARD_UNION', 1.0) > 0
SKIN_MIN = setting('SKIN_MIN', 1.2)
SKIN_BOARD_GAP = setting('SKIN_CLR', 0.2)
# A key's flat parts of the left and the right board are joined snapped to this grid (mm): edges they share to within
# rounding become one, so no needle is left between them
PIECE_PRECISION = 1e-6


# ---------------------------------------------------------------- layouts
def load_layout(board, side):
    with open(os.path.join(PCB_DIR, board, 'layout_%s.json' % side)) as f:
        return json.load(f)


well_layout, thumb_layout = load_layout('well', 'L'), load_layout('thumbs', 'L')
if BOARD_UNION:
    right_well_layout = mirror_layout(load_layout('well', 'R'), well_layout)
    right_thumb_layout = mirror_layout(load_layout('thumbs', 'R'), thumb_layout)
else:
    right_well_layout, right_thumb_layout = None, None
BOARD_THICKNESS = float(well_layout['pcb_t'])
BOARD_HALF = BOARD_THICKNESS / 2
BOARD_MID_Z = float(well_layout['z_mid'])  # height of the middle of the board, in a key's own axes


# ---------------------------------------------------------------- are they the boards of these keys?
def check_board(board, side):
    """Stop if a board was made for other keys or for keys in other places, or can't be made."""
    layout = load_layout(board, side)
    own_keys = {kid for kid in KEY if kid.startswith('c') == (board == 'well')}
    if set(layout['keys']) != own_keys:
        sys.exit(
            'the boards in pcb/ were made with other columns than outer_column and inner_column ask for (pcb/%s, %s).'
            ' First run: python -m odyssey build pcb' % (board, side)
        )
    mirror = np.array([-1.0 if side == 'R' else 1.0, 1.0, 1.0])
    # the well's are in the key layout's heights, the thumbs' in the case's before the keys were lifted
    heights = np.array([0.0, 0.0, (floor_z if board == 'well' else 0.0) - KEY_LIFT])
    for kid, key in layout['keys'].items():
        board_frame, key_matrix = np.asarray(key['M'], float)[:3], KEY[kid]['M'][:3]
        normal, place = key_matrix[:, 2], key_matrix[:, 3] + BOARD_MID_Z * key_matrix[:, 2]
        moved = np.abs(board_frame[:, 3] * mirror - heights - place).max()
        tilted = np.abs(board_frame[:, 2] * mirror - normal).max()
        if max(moved, tilted) > 0.005:
            sys.exit(
                'the boards in pcb/ were made for another key layout (key %s of pcb/%s, %s).'
                ' First run: python -m odyssey build pcb' % (kid, board, side)
            )
    if layout.get('problems'):
        sys.exit('the board pcb/%s (%s) cannot be made: %s' % (board, side, layout['problems'][0]))


for board in ('well', 'thumbs'):
    for side in 'LR':
        check_board(board, side)


# ---------------------------------------------------------------- coordinates
def local_to_world(kid, layout_matrix):
    """The matrix from a key's local coordinates to the world.

    The board's axes are the key's own, but may be turned by 90, 180 or 270 degrees.
    """
    key_matrix = KEY[kid]['M']
    turn = (np.linalg.inv(key_matrix) @ np.asarray(layout_matrix, float))[:3, :3]
    if np.abs(turn - np.round(turn, 0)).max() < 0.02:
        turn = np.round(turn, 0)
    local = np.eye(4)
    local[:3, :3] = turn
    local[2, 3] = BOARD_MID_Z
    return key_matrix @ local


# ---------------------------------------------------------------- keys on the boards
def board_keys(layout, right_layout, board):
    """The keys of a board: each key's frame (T), place on the flat board (pose) and island.

    The case is made once and mirrored, so an island covers that of the left and of the right board.
    """
    keys = {}
    for kid, key in layout['keys'].items():
        island = union_island([layout] + ([right_layout] if right_layout else []), kid)
        keys[kid] = dict(
            T=local_to_world(kid, key['M']),
            pose=key['pose'],
            island=np.asarray(island.exterior.coords[:-1], float),
            board=board,
        )
    return keys


BOARD_KEYS = {
    **board_keys(well_layout, right_well_layout, 'well'),
    **board_keys(thumb_layout, right_thumb_layout, 'thumb'),
}
KEY_FRAMES = {kid: key['T'] for kid, key in BOARD_KEYS.items()}
BOARD_PIECES = BOARD_KEYS | {
    name: dict(piece, board='well') for name, piece in strip_piece(well_layout, KEY_FRAMES).items()
}


# ---------------------------------------------------------------- the boards as they lie
# What the case holds of a board is flat: the keys' islands and the clips' lips in the keys' planes, and the strip with
# the well board's connectors in its own. Each neck, bridge and arm is a strip that bends along its curve, and each of its
# two keys has half of it.
# The rest is loose: small corners beside the strips, and one joint, the plate that joins the Q, W, E and R columns'
# bottom keys to that strip (board_layouts.BentBoard).
STRIP_STEP = 0.5  # mm along a strip between its solid's cross sections
LOOSE_STEP = 0.5  # mm between the points of a loose part's solid
JOIN = 0.05  # mm that a loose part's solid reaches into the board around it, so that no film is left between them


@dataclass
class LoosePart:
    """A loose part of a board: its keys, its board (BentBoard) and its area there (BentBoard.loose_parts)."""

    keys: list
    board: BentBoard
    area: Polygon

    def is_same(self, other):
        """Whether it lies where another one does, as most are on the left and the right board."""
        same = self.keys == other.keys and abs(self.area.area - other.area.area) < 1e-3
        if same:
            ends = []
            for part in (self, other):
                corners = np.asarray(part.area.exterior.coords)
                places = part.board.place(np.c_[corners, np.zeros(len(corners))])
                ends.append([places.min(0), places.max(0)])
            same = np.allclose(*ends, rtol=0, atol=1e-3)
        return same


@dataclass
class BoardParts:
    """The parts of some boards as they lie. held: by key, what lies flat in its plane, in its local coordinates;
    strips: those that bend between two keys, each with its board's keys (T, pose); loose: the loose parts."""

    held: dict
    strips: list
    loose: list

    def joints(self):
        """The loose parts that are joints between keys."""
        return [part for part in self.loose if len(part.keys) > 1]


def board_parts_of(layouts):
    held, strips, loose = {}, [], []
    for layout in layouts:
        board = BentBoard(layout, KEY_FRAMES)
        bent = shapely.union_all(board.strip_areas.geometries)
        for kid, key in board.keys.items():
            flat = shapely.union_all([area for owner, area in board.held if owner == kid])
            flat = flat.intersection(board.outline).difference(bent)
            held[kid] = shapely.transform(flat, lambda points: flat_to_local(key['pose'], points))
        strips += [(strip, board.keys) for strip in board.strips]
        loose += [LoosePart(keys, board, area) for keys, area in board.loose_parts()]
    return BoardParts(held, strips, loose)


def same_strip(a, b):
    """Whether two strips are one in their keys' axes, as most are on the left and the right board."""
    shapes = [[*s.start, *s.along, s.length, s.width, *s.bend_start, s.twist] for s in (a, b)]
    return (a.key, a.other) == (b.key, b.other) and np.allclose(*shapes, rtol=0, atol=1e-6)


def both_boards(left, right):
    """The parts of both halves' boards, those that they share once."""
    held = {
        kid: shapely.make_valid(shapely.union_all([piece, right.held[kid]], grid_size=PIECE_PRECISION))
        for kid, piece in left.held.items()
    }
    left_strips = [strip for strip, _ in left.strips]
    strips = [(strip, keys) for strip, keys in right.strips if not any(same_strip(strip, own) for own in left_strips)]
    loose = [part for part in right.loose if not any(part.is_same(own) for own in left.loose)]
    return BoardParts(held, left.strips + strips, left.loose + loose)


left_board = board_parts_of([well_layout, thumb_layout])
right_board = board_parts_of([right_well_layout, right_thumb_layout]) if BOARD_UNION else None
BOARDS = both_boards(left_board, right_board) if BOARD_UNION else left_board


def strip_half_places(strip, kid, grow=0.0):
    """Places along a strip: the half on a key's side, from grow before its island's edge to the middle."""
    middle = strip.length / 2
    start, end = (-grow, middle) if kid == strip.key else (middle, strip.length + grow)
    return np.linspace(start, end, int(np.ceil((end - start) / STRIP_STEP)) + 1)


def strip_points(strip, keys, along, section):
    """Points of a strip in the world: at each place along it, those of a cross section (across, up)."""
    across, up = np.asarray(section, float).T
    u, w, z = np.repeat(along, len(across)), np.tile(across, len(along)), np.tile(up, len(along))
    return strip.place(np.c_[strip.start + u[:, None] * strip.along + w[:, None] * strip.side, z], keys)[0]


def strip_half(strip, keys, kid, grow=0.0):
    """The half of a strip on a key's side, as it bends, in the world, grown by `grow` all round."""
    along = strip_half_places(strip, kid, grow)
    w, z = strip.width / 2 + grow, BOARD_HALF + grow
    points = strip_points(strip, keys, along, [(-w, -z), (w, -z), (w, z), (-w, z)])
    faces, last = [(0, 2, 1), (0, 3, 2)], 4 * (len(along) - 1)
    faces += [(last, last + 1, last + 2), (last, last + 2, last + 3)]
    for section in range(0, last, 4):
        for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)):
            a, b, c, d = section + i, section + j, section + 4 + j, section + 4 + i
            faces += [(a, b, c), (a, c, d)]
    return solid_from_mesh(points, np.array(faces))


def strip_halves(kid, grow=0.0, parts=BOARDS):
    """The halves of the strips on a key's side, in the world, grown by `grow` all round."""
    halves = [strip_half(strip, keys, kid, grow) for strip, keys in parts.strips if kid in (strip.key, strip.other)]
    return m3.Manifold.batch_boolean(halves or [m3.Manifold()], m3.OpType.Add)


def loose_solid(part, grow=0.0):
    """A loose part of a board, as it bends, in the world, grown by `grow` all round."""
    if grow:
        area = part.area.buffer(grow, quad_segs=8)  # round corners: its own can be sharp, beside a strip
    else:
        area = part.area.buffer(JOIN).intersection(part.board.outline)
    flat = slab(np.eye(4), area, -BOARD_HALF - grow, BOARD_HALF + grow)
    return flat.refine_to_length(LOOSE_STEP).warp_batch(lambda points: part.board.place_beside(points, part.area))


# ---------------------------------------------------------------- solids in local coordinates
def board_slab(kid, region, z0, z1):
    """A region on a key's piece of board as a solid in the world, between two local heights."""
    return slab(BOARD_PIECES[kid]['T'], region, z0, z1)


def board_box(kid, cx, cy, width, depth, z0, z1):
    half_w, half_d = width / 2, depth / 2
    return board_slab(kid, shapely.box(cx - half_w, cy - half_d, cx + half_w, cy + half_d), z0, z1)


def board_solid(kid, grow=0.0, parts=BOARDS, corners='mitre', without=None):
    """A key's parts of the boards as they lie, in the world, grown by `grow` all round: what lies flat in its plane
    (less the local polygon `without`), its halves of the strips, and its loose parts."""
    held = parts.held[kid] if without is None else parts.held[kid].difference(without)
    held = held.buffer(grow, join_style=corners, quad_segs=8) if grow else held
    loose = [loose_solid(part, grow) for part in parts.loose if part.keys == [kid]]
    return m3.Manifold.batch_boolean(
        [board_slab(kid, held, -BOARD_HALF - grow, BOARD_HALF + grow), strip_halves(kid, grow, parts), *loose],
        m3.OpType.Add,
    )


def boards_solid(kids=BOARD_PIECES, grow=0.0, parts=BOARDS, corners='mitre'):
    """All that the boards have at some keys, as board_solid, with the joints between those and others."""
    solids = [board_solid(kid, grow, parts, corners) for kid in kids]
    solids += [loose_solid(part, grow) for part in parts.joints() if set(part.keys) & set(kids)]
    return m3.Manifold.batch_boolean(solids, m3.OpType.Add)


# ---------------------------------------------------------------- boards beside the other board's plates
# Each key's plate is part of the case, so it stays SKIN_MIN from the boards. The keys' own boards lie under
# their plates, but one board can pass beside a key of the other (the thumb board's zone behind U2 beside
# c6's plates): that only the key layout sets, so it is measured here, before anything is built.
def nearest_to_plate(key, points):
    """The distance from a key's plate (its 18 mm square, or longer for a longer key) to the nearest of the
    points, and that point in the key's axes."""
    local = (np.c_[points, np.ones(len(points))] @ np.linalg.inv(key['M']).T)[:, :3]
    half = np.array([9.0, 9.0 * key['u']])
    beyond = np.maximum(np.abs(local[:, :2]) - half, 0.0)
    distance = np.sqrt((beyond**2).sum(1) + local[:, 2] ** 2)
    nearest = int(np.argmin(distance))
    return distance[nearest], local[nearest]


def check_boards_beside_plates():
    """Stop if a board comes closer than SKIN_MIN to a plate of a key on the other board."""
    worst = (np.inf, None, None, None)
    for kid in BOARD_PIECES:
        points = mesh_from_solid(boards_solid([kid]).refine_to_length(0.4)).vertices
        for plate_kid, plate_key in KEY.items():
            if plate_kid in BOARD_KEYS and BOARD_KEYS[plate_kid]['board'] != BOARD_PIECES[kid]['board']:
                gap, where = nearest_to_plate(plate_key, points)
                if gap < worst[0]:
                    worst = (gap, kid, plate_kid, where)
    gap, kid, plate_kid, where = worst
    if gap < SKIN_MIN:
        # a board below the plate's plane is farther from a plate raised and tilted more
        way = 'more' if where[2] < 0 else 'less'
        sys.exit(
            'the board at %s comes %.2f mm from the plate of %s, case.skin_min is %.2f: set %s'
            ' layout.upper_thumb_tilt or layout.upper_thumb_height, a larger layout.thumb_distance, or a'
            ' smaller case.skin_min' % (kid, gap, plate_kid, SKIN_MIN, way)
        )


check_boards_beside_plates()


# ---------------------------------------------------------------- the upper thumb row's way in
# The thumb board's upper row goes in after the lower one, tilted and squeezed toward it, and turns up past the hooks
# (stage 14). Whether its rows then go into each other only the thumb keys' layout sets (thumb_way_in, which the key
# layout keeps them clear by): that is checked here.
thumb_rows = ThumbRows(
    [thumb_layout] + ([right_thumb_layout] if BOARD_UNION else []),
    {kid: BOARD_KEYS[kid]['T'] for kid in UPPER + LOWER},
    BOARD_HALF,
)
bare_row, tuck_moves, thumb_back_edge = thumb_rows.row, thumb_rows.moves, thumb_rows.back_edge
thumb_rows_overlap = thumb_rows.in_each_other()
if thumb_rows_overlap > MAX_ROWS_OVERLAP:
    sys.exit(
        'the thumb board\'s upper row goes %.2f mm3 into its lower row on its way into the case (front edge %g mm'
        ' down): the key layout and the boards are not made for each other. Run python tools/assets.py inputs, then'
        ' python -m odyssey build pcb' % (thumb_rows_overlap, WAY_IN_DROP)
    )
