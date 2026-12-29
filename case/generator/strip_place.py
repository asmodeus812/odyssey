"""Where the strip with the well board's connectors lies in the case, and how the board in front of the bottom row
bends.

The strip only has to be flat. It joins the bottom keys of the Q, W, E and R columns, which lie at different heights
and tilts: so it lies where that bends the board the least and pulls it the least longer or shorter, a little nearer the
top of the case, whose clips hold it, than that. The board between those keys and the strip is one loose piece: it
takes the shape that bends it the least (board_layouts.BentBoard).
"""

import numpy as np
import shapely
from board_layouts import BEND_SPAN, STRIP, BentBoard, on_flat
from flex_layout import SLOT
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

GRID = 0.25  # mm between the points at which the piece is worked out
PULLED = 1.0  # what a mm2 of board pulled 1 longer counts, against one that bends 1 rad/mm
CLIP_LENGTH = 0.03  # what a mm more of the clips counts, against those
ROUND = 20.0  # mm: a turn of the strip counts as its move this far from the axis
START = (-3.0, -3.0, 0.0, 0.0, 0.0, 2.0)  # the strip's turn (times ROUND) and move to start from, on the left board
# The slots' ends and the inner corners, which the mill rounds: where the board's outline turns inward by CORNER_TURN
# or more within SLOT of its length. The board folds sharply at such a corner, and bends shows that fold up to
# SLOT_END from it: how the board bends is measured beyond.
CORNER_TURN = np.radians(60)  # less is a gentle bend of the outline, which the board takes as it is
SLOT_END = SLOT / 2 + BEND_SPAN / 2  # mm: the half-round of a slot's end, and half the span that bends measures over


def front_piece(layout):
    """The part of a well layout that the strip moves: the strip, the keys that it joins (through the loops and the
    spine's branch), and the board between."""
    parent = layout['strip']['parent']
    ends = [(joint['A'], joint['B']) for joint in layout['joints'] if joint['kind'] == 'loop']
    ends.append((parent, layout['strip']['branch']['key']))
    keys = {key: layout['keys'][key] for end in ends for key in end}

    def island(key):
        return on_flat(key['pose'], shapely.Polygon(key.get('island', layout['island'])))

    lips = [lip for lip in layout['lips'] if lip['end'] == 'bottom' and lip['key'] in (STRIP, *keys)]
    around = [island(key) for key in keys.values()] + [shapely.Polygon(lip['flat']) for lip in lips]
    strip = on_flat(keys[parent]['pose'], shapely.Polygon(layout['strip']['poly']))
    area = shapely.union(shapely.union_all(around).envelope, strip.buffer(1.0))
    others = [island(key).buffer(1.2) for kid, key in layout['keys'].items() if kid not in keys]
    outline = shapely.Polygon(layout['outline'][0], layout['outline'][1:]).buffer(0)
    outline = outline.intersection(area).difference(shapely.union_all(others))
    outline = max(shapely.get_parts(outline), key=lambda part: part.area)
    rings = [list(outline.exterior.coords)] + [list(ring.coords) for ring in outline.interiors]
    return dict(layout, keys=keys, joints=[], lips=lips, outline=rings)


def bent_front(layout):
    piece = front_piece(layout)
    return BentBoard(piece, {kid: np.asarray(key['M'], float) for kid, key in piece['keys'].items()}, GRID)


def pulled(board):
    """How much longer, shorter or askew the board is at the grid's points than flat, as a share."""
    x, y = board.along_x, board.along_y
    longer = [np.linalg.norm(along, axis=-1) - 1 for along in (x, y)]
    return np.sqrt(longer[0] ** 2 + longer[1] ** 2 + (x * y).sum(-1) ** 2 / 2)


def turn_of(move, hinge):
    """The strip's place in its key's axes: turned about `hinge`, then moved."""
    turn = np.eye(4)
    turn[:3, :3] = Rotation.from_rotvec(np.asarray(move[:3]) / ROUND).as_matrix()
    turn[:3, 3] = hinge - turn[:3, :3] @ hinge + move[3:]
    return turn


def best_turn(layout, hinge_y, front_y):
    """The strip's place (`turn`, in the axes of the key that it hangs on) on the left board, whose layout has it in
    that key's plane. hinge_y: the front edge of that key's island; front_y: the strip's own, which the clips hold.
    """
    board = bent_front(layout)
    parent = board.keys[layout['strip']['parent']]
    loose = board.loose_nodes()
    # what is loose follows the strip in proportion: so it is worked out once, for the strip's middle and its two axes
    nodes = board.nodes[board.on_board][board.known]
    kinds = np.array([key for key, _ in board.held], object)
    areas = board.held_areas.query(shapely.points(nodes), predicate='dwithin', distance=1e-4)
    on_strip = np.zeros(len(nodes), bool)
    on_strip[areas[0][kinds[areas[1]] == STRIP]] = True
    c, s = np.cos(parent['pose'][0]), np.sin(parent['pose'][0])
    local = (nodes - parent['pose'][1:]) @ np.array([[c, -s], [s, c]])
    held = np.where(on_strip[:, None], 0.0, board.placed[board.known])
    axes = np.c_[local, np.ones(len(local))] * on_strip[:, None]
    follow = board.follow(np.c_[held, axes])
    hinge = np.array([0.0, hinge_y, 0.0])
    front = np.array([0.0, front_y, 0.0, 1.0])

    def lay(move):
        turn = turn_of(move, hinge)
        frame = (parent['T'] @ turn)[:3]
        placed = np.empty_like(board.placed)
        placed[board.known] = held + axes @ frame[:, [0, 1, 3]].T
        placed[~board.known] = follow[:, :3] + follow[:, 3:] @ frame[:, [0, 1, 3]].T
        board.shape_from(placed)
        return turn, (frame @ front)[2]

    def cost(move):
        _, height = lay(move)
        bends, longer = (np.nan_to_num(values[loose]) for values in (board.bends(), pulled(board)))
        return ((bends**2).sum() + PULLED * (longer**2).sum()) * GRID**2 - CLIP_LENGTH * height

    found = minimize(cost, START, method='Powell', options=dict(maxfev=2000, xtol=1e-3, ftol=1e-6))
    return turn_of(np.round(found.x, 3), hinge)


def inner_corners(outline):
    """The points of a board's outline (a polygon) where it turns inward by CORNER_TURN or more within SLOT of its
    length: the slots' ends and the inner corners."""
    corners = []
    for ring, outside in [(outline.exterior, True)] + [(ring, False) for ring in outline.interiors]:
        points = np.asarray(ring.coords)[:-1]
        if ring.is_ccw != outside:  # the board on the left of every ring
            points = points[::-1]
        step = np.roll(points, -1, 0) - points
        before = np.roll(step, 1, 0)
        across = before[:, 0] * step[:, 1] - before[:, 1] * step[:, 0]
        turn = np.arctan2(across, (before * step).sum(1))  # at each point: below 0, inward
        along = np.r_[0.0, np.cumsum(np.linalg.norm(step, axis=1))]
        length, along = along[-1], along[:-1]
        laps = np.r_[along - length, along, along + length]  # so that no stretch runs past the ring's start
        inward = np.r_[0.0, np.cumsum(np.tile(np.minimum(turn, 0.0), 3))]
        ends = np.searchsorted(laps, along - SLOT / 2), np.searchsorted(laps, along + SLOT / 2, 'right')
        stretch = inward[ends[1]] - inward[ends[0]]  # the turn of the SLOT long stretch around each point
        corners.append(points[(turn < 0) & (-stretch >= CORNER_TURN)])
    return np.concatenate(corners)


def plate_bends(board):
    """Where a bent board is loose, away from the slots' ends and the inner corners (SLOT_END), and how tightly it bends
    there: the grid's points (x, y on the flat board) and their bends, rad/mm.
    """
    bends = board.bends()
    loose = board.loose_nodes() & np.isfinite(bends)
    nodes = board.nodes[loose]
    corners = shapely.multipoints(inner_corners(board.outline))
    away = ~shapely.dwithin(shapely.points(nodes), corners, SLOT_END)
    return nodes[away], bends[loose][away]


def front_bend(layout, most):
    """How the board bends in front of the bottom row, as one piece, away from the slots' ends and the inner corners
    (plate_bends): the tightest, rad/mm; that of each loop (a, b) and of the spine's branch (its key, STRIP), over the
    points within its width of its middle line, {(a, b): rad/mm}; and those (a, b) that hold a point which bends more
    than `most`.
    """
    nodes, bends = plate_bends(bent_front(layout))
    points = shapely.points(nodes)
    branch = layout['strip']['branch']
    pieces = [((joint['A'], joint['B']), joint) for joint in layout['joints'] if joint['kind'] == 'loop']
    pieces.append(((branch['key'], STRIP), branch))
    kappas, tight = {}, []
    for piece, shape in pieces:
        held = shapely.dwithin(shapely.LineString(shape['path']), points, shape['wid'] / 2)
        kappas[piece] = float(bends[held].max(initial=0.0))
        if kappas[piece] > most:
            tight.append(piece)
    return float(bends.max(initial=0.0)), kappas, tight
