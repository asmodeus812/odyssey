"""Stage 02: where the circuit boards lie in the case.

The boards of the keys are designed flat (pcb/well, pcb/thumbs) and then bent into the case: the
piece of board under each key ends up parallel to the key's plate, and the strips between two keys bend from one to
the other. Three sets of coordinates:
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
          flat_pieces                   by key id: its flat piece of board, without the strips that bend
          left_flat_pieces, right_flat_pieces
                                        the same of the left boards only, and of the right ones
          BENT_STRIPS                   the strips that bend between two keys, of both boards of both halves, each
                                        with its board's keys (T, pose)
          left_strips, right_strips     the same of one half
          strip_half, strip_halves      the half of a strip on a key's side, and all of a key's, as solids
          local_to_flat, flat_to_local  points, by a key's pose
          piece_to_local                a key's flat polygon to local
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

import matplotlib.tri as mtri
from board_layouts import flat_to_local, local_to_flat, mirror_layout, read_strips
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
PIECE_GRID = 0.4  # the boards are divided among the keys in squares of this size
# A key's pieces of the left and the right board are joined snapped to this grid (mm): edges they share to within
# rounding become one, so no needle is left between them to cross itself when the piece is moved to its key's axes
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


# ---------------------------------------------------------------- strips that bend
# Between the keys' pieces, the board bends: each neck, bridge and arm is a strip that takes the shape that bends it the
# least from one island to the other, with its twist (pcb/lib/flex_layout.py). The board's layout has that shape, the
# strip's `strip`, and it is the one of the 3D model of the bent boards too (board_layouts.Strip). So a strip is no part
# of either key's flat piece; each of its two keys has half of it as it bends (strip_half), wherever the case makes room
# for that key's board. Only the U-shaped joints in front of the bottom row and the inner column's arm have no such
# shape in the layout: they stay flat with the nearest key, and stage 03 makes room for their bend.
ON_STRIP = 1e-4  # mm: board this close beside a strip's outline is on the strip, as its own sides are
STRIP_STEP = 0.5  # mm along a strip between its solid's cross sections: within 0.002 mm of its curve


def bent_strips(layout):
    keys = {kid: dict(T=BOARD_KEYS[kid]['T'], pose=key['pose']) for kid, key in layout['keys'].items()}
    return [(strip, keys) for strip in read_strips(layout)]


def same_strip(a, b):
    """Whether two strips are one in their keys' axes, as most are on the left and the right board."""
    shapes = [[*s.start, *s.along, s.length, s.width, *s.bend_start, s.twist] for s in (a, b)]
    return (a.key, a.other) == (b.key, b.other) and np.allclose(*shapes, rtol=0, atol=1e-6)


left_strips = bent_strips(well_layout) + bent_strips(thumb_layout)
right_strips = bent_strips(right_well_layout) + bent_strips(right_thumb_layout) if BOARD_UNION else []
BENT_STRIPS = left_strips + [
    (strip, keys) for strip, keys in right_strips if not any(same_strip(strip, left) for left, _ in left_strips)
]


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


def strip_halves(kid, grow=0.0, strips=BENT_STRIPS):
    """The halves of the strips on a key's side, in the world, grown by `grow` all round."""
    halves = [strip_half(strip, keys, kid, grow) for strip, keys in strips if kid in (strip.key, strip.other)]
    return m3.Manifold.batch_boolean(halves or [m3.Manifold()], m3.OpType.Add)


# ---------------------------------------------------------------- pieces of board
def stiff_regions(well, thumbs):
    """Parts of the boards that belong to one key even where another is nearer: those with the cable
    connectors. Returns them by key, for each board.
    """
    strip_key, zone_key = 'c3r4', 'U2'
    strip_pose, zone_pose = well['keys'][strip_key]['pose'], thumbs['keys'][zone_key]['pose']
    strip = [Polygon(local_to_flat(strip_pose, well['strip'][part])) for part in ('poly', 'spine')]
    zone = Polygon(local_to_flat(zone_pose, thumbs['zone']['poly']))
    return {strip_key: unary_union(strip)}, {zone_key: zone}


def board_pieces(layout, board, stiff):
    """Divide a board, without its strips that bend, among its keys: each key gets the squares nearest to its island."""
    outline = Polygon(layout['outline'][0], layout['outline'][1:]).buffer(0)
    ids = [kid for kid in BOARD_KEYS if BOARD_KEYS[kid]['board'] == board]
    islands = [
        Polygon(local_to_flat(layout['keys'][kid]['pose'], BOARD_KEYS[kid]['island']))
        for kid in ids
    ]
    # cover the board with small squares, and give each to the nearest island
    g = PIECE_GRID
    x0, y0, x1, y1 = outline.bounds
    grid = np.meshgrid(np.arange(x0 - g, x1 + g, g), np.arange(y0 - g, y1 + g, g))
    x, y = grid[0].ravel(), grid[1].ravel()
    on_board = shapely.intersects_xy(outline.buffer(g), x, y)
    x, y = x[on_board], y[on_board]
    points = shapely.points(x, y)
    nearest = np.argmin(np.vstack([shapely.distance(island, points) for island in islands]), 0)
    taken = unary_union(list(stiff.values())).buffer(0.01)
    bent = unary_union([strip.flat(keys[strip.key]['pose']).buffer(ON_STRIP) for strip, keys in bent_strips(layout)])
    pieces = {}
    for i, kid in enumerate(ids):
        kx, ky = x[nearest == i], y[nearest == i]
        squares = shapely.box(kx - g / 2, ky - g / 2, kx + g / 2, ky + g / 2)
        piece = shapely.coverage_union_all(squares).intersection(outline).difference(taken)
        if kid in stiff:
            piece = unary_union([piece, stiff[kid].intersection(outline.buffer(0.01))])
        pieces[kid] = shapely.make_valid(piece.difference(bent).buffer(0))
    return pieces


def layout_pieces(well, thumbs):
    well_stiff, thumb_stiff = stiff_regions(well, thumbs)
    return {**board_pieces(well, 'well', well_stiff), **board_pieces(thumbs, 'thumb', thumb_stiff)}


def right_pieces_in_left_layout():
    """The pieces of the mirrored right boards, each moved to its key's place on the left board."""
    poses = {
        kid: lay['keys'][kid]['pose']
        for lay in (right_well_layout, right_thumb_layout)
        for kid in lay['keys']
    }

    def moved(kid, piece):
        left, right = BOARD_KEYS[kid]['pose'], poses[kid]
        return shapely.transform(piece, lambda P: local_to_flat(left, flat_to_local(right, P)))

    return {
        kid: moved(kid, piece)
        for kid, piece in layout_pieces(right_well_layout, right_thumb_layout).items()
    }


left_flat_pieces = layout_pieces(well_layout, thumb_layout)
right_flat_pieces = right_pieces_in_left_layout() if BOARD_UNION else {}
flat_pieces = {}
for kid, piece in left_flat_pieces.items():
    right_piece = [right_flat_pieces[kid]] if kid in right_flat_pieces else []
    flat_pieces[kid] = shapely.make_valid(shapely.union_all([piece] + right_piece, grid_size=PIECE_PRECISION))


# ---------------------------------------------------------------- solids in local coordinates
def board_slab(kid, region, z0, z1):
    """A region on a key's piece of board as a solid in the world, between two local heights."""
    return slab(BOARD_KEYS[kid]['T'], region, z0, z1)


def board_box(kid, cx, cy, width, depth, z0, z1):
    half_w, half_d = width / 2, depth / 2
    return board_slab(kid, shapely.box(cx - half_w, cy - half_d, cx + half_w, cy + half_d), z0, z1)


def piece_to_local(kid, piece):
    pose = BOARD_KEYS[kid]['pose']
    return shapely.transform(piece, lambda P: flat_to_local(pose, P))


# ---------------------------------------------------------------- boards beside the other board's plates
# Each key's plate is part of the case, so it stays SKIN_MIN from the boards. The keys' own boards lie under
# their plates, but one board can pass beside a key of the other (the thumb board's zone behind U2 beside
# c6's plates): that only the key layout sets, so it is measured here, before anything is built.
def board_surface_points(kid, step=0.2):
    """Points on both faces and the edges of a key's piece of board, and of its halves of the strips, in the world."""
    region = piece_to_local(kid, flat_pieces[kid])
    x0, y0, x1, y1 = region.bounds
    grid = np.meshgrid(np.arange(x0, x1 + step, step), np.arange(y0, y1 + step, step))
    inside = shapely.contains_xy(region, grid[0].ravel(), grid[1].ravel())
    flat = [np.c_[grid[0].ravel()[inside], grid[1].ravel()[inside]]]
    for polygon in polygons_of(region):
        for ring in [polygon.exterior, *polygon.interiors]:
            flat.append(np.asarray(ring.segmentize(step / 2).coords, float))
    flat = np.vstack(flat)
    faces = [np.c_[flat, np.full(len(flat), z), np.ones(len(flat))] for z in (-BOARD_HALF, BOARD_HALF)]
    points = [(np.vstack(faces) @ BOARD_KEYS[kid]['T'].T)[:, :3]]
    for strip, keys in BENT_STRIPS:
        if kid in (strip.key, strip.other):
            across = np.linspace(-strip.width / 2, strip.width / 2, int(np.ceil(strip.width / step)) + 1)
            section = [(w, z) for w in across for z in (-BOARD_HALF, BOARD_HALF)]
            points.append(strip_points(strip, keys, strip_half_places(strip, kid), section))
    return np.vstack(points)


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
    for kid in BOARD_KEYS:
        points = board_surface_points(kid)
        for plate_kid, plate_key in KEY.items():
            if plate_kid in BOARD_KEYS and BOARD_KEYS[plate_kid]['board'] != BOARD_KEYS[kid]['board']:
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
