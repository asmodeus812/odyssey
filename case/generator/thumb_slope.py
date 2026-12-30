"""The slope of the case between the upper thumb keys and B (c5r3). Its top edge runs along U2's inner plate edge; from
there it falls in x to the line where it lands on B's plate, just outside B's opening. Stage 03 moves U2 next to B for
it, stage 07 builds it, and odyssey.py and stage 07 refuse settings for which it would not fall toward B (too_high): all
through these functions.

Frames are 4 x 4 key-to-world matrices (z = 0 is the top of the plate). Heights are in the case's axes
(case_keys.load_keys).
"""

import math

import numpy as np
from shapely.geometry.polygon import orient

# However far out U2 is, the case has the same shape beside B, so the opening and U2's plate start at most this far
# from B's plate.
U2_FROM_B = 6.3


def to_world(M, points):
    """World positions of points given in a frame's own axes."""
    return (np.c_[points, np.ones(len(points))] @ M.T)[:, :3]


def plate_z(M, x, y):
    """Height of a plate, extended as a plane, at plan points."""
    n, c = M[:3, 2], M[:3, 3]
    return c[2] - (n[0] * (x - c[0]) + n[1] * (y - c[1])) / n[2]


def u2_beside_b(b, u2):
    """U2's frame, moved along its plate toward B if it is farther than U2_FROM_B from B's outer plate edge, and how
    far it was moved. b, u2: the frames of B and U2.
    """
    back, front = to_world(b, np.array([[9.0, 9.0, 0.0], [9.0, -9.0, 0.0]]))[:, :2]
    outward = np.array([back[1] - front[1], front[0] - back[0]]) / np.linalg.norm(back - front)
    M = u2.copy()
    corner = to_world(u2, np.array([[-9.0, 9.0, 0.0]]))[0, :2]
    moved = max((corner - back) @ outward - U2_FROM_B, 0) / (M[:2, 0] @ outward)
    M[:3, 3] -= moved * M[:3, 0]
    return M, moved


def slope_edge(u2, edge_in, edge_rise, edge_climb):
    """The slope's top edge: x and z as straight functions of y, (dx/dy, x at y 0, dz/dy, z at y 0). It runs along
    U2's inner plate edge, edge_in in x toward B, edge_rise above U2's back inner plate corner, and climbs edge_climb
    per mm toward the back. u2: U2's frame, as u2_beside_b moved it.
    """
    front, back = to_world(u2, np.array([[-9.0, -9.0, 0.0], [-9.0, 9.0, 0.0]]))
    dx = (back[0] - front[0]) / (back[1] - front[1])
    return dx, back[0] - dx * back[1] - edge_in, edge_climb, back[2] + edge_rise - edge_climb * back[1]


def landing_line(b, b_opening, landing_out):
    """x as a function of y (np.polyval coefficients) of the line where the slope meets B's plate: the side of B's
    opening that faces away from B (along B's x), landing_out farther out in x. b_opening: B's opening seen from
    above (case_keys.cap_outline).
    """
    corners = np.asarray(orient(b_opening, 1.0).exterior.coords)
    edges = corners[1:] - corners[:-1]
    outward = np.c_[edges[:, 1], -edges[:, 0]] / np.linalg.norm(edges, axis=1)[:, None]  # counter-clockwise
    side = int(np.argmax(outward @ (b[:2, 0] / np.linalg.norm(b[:2, 0]))))
    (x, y), (dx, dy) = corners[side], edges[side]
    return np.array([dx / dy, x - dx / dy * y + landing_out])


def gradient(y, edge, landing, b):
    """How steeply the slope falls in x, from its edge to where it lands on B's plate, at these y. Below 0 at the back
    of U2 it does not fall toward B there but rises: the case would come down onto the end of B's board.
    """
    dx, x0, dz, z0 = edge
    edge_x, landing_x = dx * y + x0, np.polyval(landing, y)
    return (dz * y + z0 - plate_z(b, landing_x, y)) / (edge_x - landing_x)


def rise_at_u2(edge, landing, b, u2):
    """How much higher the edge is than B's plate where the slope lands, at the back of U2 (u2: as u2_beside_b moved
    it), and the slope's gradient there.
    """
    y = to_world(u2, np.array([[-9.0, 9.0, 0.0]]))[:, 1]
    dx, x0, dz, z0 = edge
    return float(dz * y[0] + z0 - plate_z(b, np.polyval(landing, y[0]), y[0])), float(gradient(y, edge, landing, b)[0])


def min_room(edge, landing, u2):
    """The least horizontal distance from B's landing line to the slope's top edge along U2's side."""
    y = np.linspace(*to_world(u2, np.array([[-9.0, -9.0, 0.0], [-9.0, 9.0, 0.0]]))[:, 1], 21)
    dx, x0, _, _ = edge
    return float(np.min(dx * y + x0 - np.polyval(landing, y)))


def board_cover_short(b, u2, edge, landing, board_points, cover):
    """Without the inner column: how much short (positive = violation) the floor bridging B's plate edge to U2's plate
    edge is of keeping cover above B's board and sockets under the gap between them.
    """
    if not len(board_points):
        return 0.0
    dx, x0, _, _ = edge
    x, y, z = board_points[:, 0], board_points[:, 1], board_points[:, 2]
    b_back, b_front = to_world(b, np.array([[9.0, 9.0, 0.0], [9.0, -9.0, 0.0]]))[:, :2]
    u2_front_y, u2_back_y = sorted(to_world(u2, np.array([[-9.0, -9.0, 0.0], [-9.0, 9.0, 0.0]]))[:, 1])
    outward = np.array([b_back[1] - b_front[1], b_front[0] - b_back[0]]) / np.linalg.norm(b_back - b_front)
    past_b = (board_points[:, :2] - b_back) @ outward
    in_gap = (past_b > 0.0) & (x <= dx * y + x0 + 2.0) & (y >= u2_front_y - 2.0) & (y <= u2_back_y + 2.0)
    if not in_gap.any():
        return 0.0
    xg, yg, zg = x[in_gap], y[in_gap], z[in_gap]
    # Linear floor bridge from B's plate edge (b_x) to U2's plate edge (u2_x)
    b_dx = (b_back[0] - b_front[0]) / (b_back[1] - b_front[1])
    b_x = b_front[0] + b_dx * (yg - b_front[1])
    u2_x = dx * yg + x0 + 1.0  # U2's inner plate edge (edge_in = 1.0)
    t = np.clip((xg - b_x) / np.maximum(u2_x - b_x, 1e-3), 0.0, 1.0)
    floor_z = (1.0 - t) * plate_z(b, b_x, yg) + t * plate_z(u2, u2_x, yg)
    return float(np.max(zg + cover - floor_z))


def too_high(rise):
    """Why the slope does not fall toward B, and what to set, in plain words. rise: from rise_at_u2. B stands where the
    T column's [well] settings put it; the thumb options move the upper thumb keys instead.
    """
    return (
        'the B key stands too high beside the upper thumb keys (the case between them would come down onto B\'s'
        ' board): lower the well.height of the T column, or set a larger well.tilt or a smaller well.roll of it, or'
        ' raise layout.upper_thumb_height%s or set a larger upper_thumb_tilt'
        % (' by at least %.2f' % (math.ceil(-rise * 100) / 100) if rise < 0 else '')
    )
