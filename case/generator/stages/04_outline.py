"""Stage 04: the outline of the case, seen from above.

A hexagon with rounded corners, around the openings:
  pinky side    straight
  back          two lines that meet at a shallow angle. The little finger's columns sit farther
                forward, so a single line would leave a thick strip behind them.
  inner side    straight beside the shelf, then slanted along the thumbs to the front, the way they run unturned
                (layout.thumb_turn = 0). Turned thumbs move it out, as far as they need to.
  front         straight

Then the controller board's place, which the outline decides. The board lies flat on the bottom
cover, under the shelf, with its parts up. Its size and its parts' places are those it is made with
(pcb/controller/controller_layout.py). It lies square to the back wall, its rails (made in stage 12) as
close to the inner side as the cover's ledge allows. The USB-C socket of its nice!nano points to the
back. A short cable, the extender, leads from a USB-C port in the case's back wall to that socket. The
port goes with the board: it is USB_OFFSET beside the socket. The extender in it and the room for its
cable to bend decide how far in front of the wall the board is.

Coordinates on the board: u along it, to the back; w across it, to the inner side; z up; the origin
is its centre. Coordinates of a port in the wall: x along the wall, y into the case, z up.

Takes:    the openings; the keys; the controller's box; the boards' rooms (03).
Provides: case_outline                       the outline
          sharp_outline                      the same with sharp corners
          pinky_side_x, palm_front_y         x of the pinky side; y of the front
          front_extend, front_extend_x       extra front length (mm) for tall protruding front keys, and its
                                             rightmost x; 0 when none protrudes
          SPLIT_OFFSET, split_y              the distance from the openings forward to the cut; y of the cut
                                             between the case and the palm rest; y of the cut there
          WELL_WALL                          least material kept around the openings
          OUTER_ROUND, OPENING_ROUND         radii of the rounded outer edge and opening lips
          least_wall                         least case kept beside the openings: WELL_WALL, or more
                                             where both rounds need more
          back_pinky_y                       y of the sharp back pinky corner
          thumb_back_y                       y of the thumbs' back outer corner
          thumb_side_dir, thumb_side_normal  direction of the thumbs' outer edge (toward the back);
                                             its outward normal
          points_around, unit                evenly spaced points along a polygon's boundary; a unit
                                             vector
          OUTER_WALL_T                       thickness of the outer wall
          controller_room, controller_room_top
                                             space reserved for the controller: plan and top
          controller_frame, controller_xy    board coordinates to world: as a matrix / for a plan
                                             point
          BOARD_HALF_L, BOARD_HALF_W         the board's half length and half width
          board_uw, usb_mouth                (u, w) of a part in the board's layout; of its USB-C mouth
          BATTERY_HALF_W                     half width of the battery's room between the rails' feet
          RAIL_END_CLEARANCE, RAIL_STOP_T    end clearance and thickness of the rails' front stop
          rails_box                          the rails in plan, on the board
          plan_from_board(plan, centre)      a plan on the board, moved to where the board is
          cover_ledge                        plan of the inside of the cover's ledge
          controller, grown_controller       the controller as a solid (left and right merged); with
                                             0.5 mm of clearance
          left_controller                    the left controller alone
          usb_extender                       the USB-C extender as a solid
          usb_x, usb_z                       centre of the USB port
          usb_frame, usb_chord, usb_normal, usb_wall_low, usb_wall_high
                                             the port's frame on the wall, as chord_frame gives it
          wall_y, frame_solid, chord_frame, check_wall
                                             helpers for wall ports
Stops:    if the controller's 3D models are of another board than its layout; if the keys' parts come too close to the
          cover, or the controller runs into the boards' rooms (the fit check, see fit.py): before the heights and
          the solids are made.
"""

import fit as fit_check
import shapely.affinity
from edgeband import roll
from scipy.ndimage import maximum_filter

sys.path.insert(0, os.path.join(PCB_DIR, 'controller'))
import controller_layout  # the controller board: its size, where its parts are

BACK_CORNER_R = setting('CORNER', 20)  # radius of the two back corners
FRONT_PINKY_R = setting('RFL', 25.0)  # radius of the front pinky corner
FRONT_INNER_R = setting('RFR', 1.25 * FRONT_PINKY_R)  # radius of the front inner corner
BACK_BEND_R = setting('RBEND', 100.0)  # radius of the bend in the back
# where the corner beside the thumbs starts to curve, from the corner's tip
THUMB_BEND_TANGENT = setting('BENDT', 12.0)
INNER_STRAIGHT = 1.0  # least straight piece of the inner side, between its rounded corners
CONTROLLER_MARGIN = setting('BPM', 3.0)  # least distance from the controller to the outline
MIN_BACK_STRIP = setting('BACKM', 12.0)  # least distance from a cap to the back
THINNEST_PINKY_KEY = SETTINGS.get('BACKKEYP', OUTER_TOP)  # the key with exactly that distance on the pinky line
ARC_SAMPLING = 0.5
OUTER_WALL_T = setting('WALLT', 3.0)  # thickness of the outer wall
COVER_INSET = setting('BWALL', 3.0)  # distance from the outline to the edge of the cover's recess
LEDGE_WIDTH = setting('BLEDGE', 2.5)  # width of the ledge the cover rests on
PINKY_MARGIN = setting('WALL', 11)  # from the keys' opening to the pinky side ...
THUMB_MARGIN = setting('THOFF', 10)  # ... and to the slanted inner side
WELL_WALL = setting('HWALL', 2.5)  # least material kept around the openings
OPENING_ROUND = setting('RL', 1.5)  # radius of the rounded opening lips
OUTER_ROUND = setting('RB', 2.5)  # radius of the rounded outer edge
MAX_RIDGE_SINK = 0.4  # where the two rounds meet on a narrow strip, they may lower its ridge by this much

for option, value, least in (
    ('pinky_margin', PINKY_MARGIN, WELL_WALL),
    ('thumb_margin', THUMB_MARGIN, WELL_WALL),
    ('corner_radius', BACK_CORNER_R, 1.0),
    ('palm_corner_radius', FRONT_PINKY_R, 1.0),
):
    if value < least:
        sys.exit('%s = %g is too small: it must be at least %g mm' % (option, value, least))


# ---------------------------------------------------------------- helpers
def rounds_width():
    """The narrowest strip between an opening and the outline that holds both rounds."""

    def ridge_sink(width):
        across = np.linspace(0, width, 400)
        return (roll(across, OUTER_ROUND) + roll(width - across, OPENING_ROUND)).min()

    low, high = 0.0, OUTER_ROUND + OPENING_ROUND
    for _ in range(40):
        middle = 0.5 * (low + high)
        if ridge_sink(middle) > MAX_RIDGE_SINK:
            low = middle
        else:
            high = middle
    return high


# The case beside the openings keeps the least material, or the width both rounds need if that is more.
least_wall = max(WELL_WALL, rounds_width())


def points_around(poly, step):
    """Evenly spaced points along a polygon's boundary."""
    line = poly.exterior
    n = max(16, int(line.length / step))
    return np.array([line.interpolate(i * line.length / n).coords[0] for i in range(n)])


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def smallest_passing(passes, start, step, limit, bisections, failure):
    """The smallest value, from start up, that passes a test. All larger values must pass it too. Past the limit:
    stop with the failure message, or None without one.
    """
    low = high = start
    while high <= limit and not passes(high):
        low, high = high, high + step
    if high > limit:
        if failure:
            sys.exit(failure)
        result = None
    else:
        for _ in range(bisections):
            middle = 0.5 * (low + high)
            if passes(middle):
                high = middle
            else:
                low = middle
        result = high
    return result


# ---------------------------------------------------------------- rounded corners
# A corner is given by its position and two unit vectors, along the edges that leave it.
def arc_corner(vertex, to_prev, to_next, radius):
    """Round a corner with an arc. Returns its points, and how far from the corner it starts."""
    angle = np.arccos(np.clip(to_prev @ to_next, -1, 1))
    tangent = radius / np.tan(angle / 2)
    centre = vertex + unit(to_prev + to_next) * radius / np.sin(angle / 2)
    start, end = vertex + to_prev * tangent - centre, vertex + to_next * tangent - centre
    start_angle = np.arctan2(start[1], start[0])
    turn = (np.arctan2(end[1], end[0]) - start_angle + np.pi) % (2 * np.pi) - np.pi
    n = max(2, int(np.ceil(abs(turn) * radius / ARC_SAMPLING)))
    angles = start_angle + turn * np.linspace(0, 1, n + 1)
    return centre + radius * np.c_[np.cos(angles), np.sin(angles)], tangent


def blend_corner(vertex, to_prev, to_next, tangent):
    """Round a corner so gently that no line shows where the curve begins.

    The curvature rises from zero and falls back to zero as a smooth bump (1 - cos). A plain arc on
    the thumb bend, which turns only about 11 degrees, would be a few mm long and show as a crease
    down the side wall.
    """
    heading0 = -to_prev
    turn = np.arctan2(heading0[0] * to_next[1] - heading0[1] * to_next[0], heading0 @ to_next)
    # walk along the blend in 4000 steps (u: the share done), at each heading where the curvature
    # has turned us by then; the sum of the steps is the path
    u = np.linspace(0, 1, 4001)
    heading = turn * (u - np.sin(2 * np.pi * u) / (2 * np.pi))
    c, s = np.cos(heading), np.sin(heading)
    path = np.c_[
        np.r_[0, np.cumsum(0.5 * (c[1:] + c[:-1]))],
        np.r_[0, np.cumsum(0.5 * (s[1:] + s[:-1]))],
    ] / (len(u) - 1)
    length = np.linalg.norm(to_next - to_prev) * tangent / np.linalg.norm(path[-1])
    rotation = np.array([[heading0[0], -heading0[1]], [heading0[1], heading0[0]]])
    n = max(4, int(np.ceil(length / ARC_SAMPLING)))
    picked = np.round(np.linspace(0, len(u) - 1, n + 1)).astype(int)
    return vertex + to_prev * tangent + length * path[picked] @ rotation.T


# the sides of the outline, counted from the one that starts at the bend beside the thumbs, and what
# to change when a side is too short for its rounded corners
SHORT_SIDE = {
    -3: ('back', 'a smaller corner_radius or back_margin'),
    -2: ('back', 'a smaller corner_radius or back_margin'),
    -1: ('inner side', 'a larger thumb_margin or back_margin'),
    0: ('thumb side', 'a smaller palm_corner_radius or a larger palm_length'),
    1: ('front', 'a smaller palm_corner_radius'),
    2: ('pinky side', 'a smaller corner_radius or palm_corner_radius'),
}


def edge_directions(vertices, i):
    vertex = vertices[i]
    following = vertices[(i + 1) % len(vertices)]
    return unit(vertices[i - 1] - vertex), unit(following - vertex)


def round_corners(vertices, radii, blended, strict=True):
    """Round the corners of a polygon, with arcs of these radii. The corner `blended` gets the gentle
    curve instead. A side too short for its corners stops the build, or gives None when not strict.
    """
    vertices = np.asarray(vertices, float)
    n = len(vertices)
    points, tangents = [], []
    for i, vertex in enumerate(vertices):
        to_prev, to_next = edge_directions(vertices, i)
        if i == blended:
            corner, tangent = (
                blend_corner(vertex, to_prev, to_next, THUMB_BEND_TANGENT),
                THUMB_BEND_TANGENT,
            )
        else:
            corner, tangent = arc_corner(vertex, to_prev, to_next, radii[i])
        points += list(corner)
        tangents.append(tangent)
    fits = True
    for i in range(n):
        edge_length = np.linalg.norm(vertices[(i + 1) % n] - vertices[i])
        taken = tangents[i] + tangents[(i + 1) % n]
        if taken > edge_length - 1e-6 and strict:
            side, remedy = SHORT_SIDE[i - blended]
            sys.exit(
                "the case's %s is %.1f mm long, but its rounded corners take %.1f mm: use %s"
                % (side, edge_length, taken, remedy)
            )
        fits = fits and taken <= edge_length - 1e-6
    return orient(Polygon(points), 1.0) if fits else None


# ---------------------------------------------------------------- sides and front
def thumb_outer_edge():
    """The back and front end of the thumb cluster's outer edge."""
    hull = case_keys.column_opening([CAP_OUTLINES[i] for i in CAP_OUTLINES if i in THUMB_IDS], MERGE_TOLERANCE)
    corners = np.asarray(hull.exterior.coords)
    edges = list(zip(corners[:-1], corners[1:]))
    # The way the thumb keys point, toward the back, seen from above: it turns with the cluster (layout.thumb_turn)
    along = unit(KEY['N']['M'][:2, 1])
    # The hull runs counter-clockwise, so its outer side runs along it. The short edges are the corners of tilted caps.
    side = [(a, b) for a, b in edges if unit(b - a) @ along > 0.7 and np.linalg.norm(b - a) > 10]
    ends = np.array([end for edge in side for end in edge])
    return ends[np.argmax(ends @ along)], ends[np.argmin(ends @ along)]


pinky_side_x = main_opening.bounds[0] - max(PINKY_MARGIN, least_wall)
if PINKY_MARGIN < least_wall:
    print(
        'top_edge_round = %g and opening_edge_round = %g need %.1f mm of case beside the keys: the pinky side is'
        ' made that far out instead of pinky_margin = %g' % (OUTER_ROUND, OPENING_ROUND, least_wall, PINKY_MARGIN)
    )
thumb_back, thumb_front = thumb_outer_edge()
thumb_side_dir = unit(thumb_back - thumb_front)
thumb_side_normal = np.array([thumb_side_dir[1], -thumb_side_dir[0]])
# The case's slanted inner side, beside the thumbs and the palm rest, runs the way the thumbs' outer edge runs unturned
# (layout.thumb_turn = 0), THUMB_MARGIN beside them. Turned thumbs move it out, still straight and the same way, as far
# as they need to keep THUMB_MARGIN where they come closest: the case gets wider, and so does the palm rest.
with open(data_path('layout.json')) as f:
    THUMB_TURN = float(json.load(f)['THUMB_TURN'])
turn_back = np.radians(THUMB_TURN)
UNTURN = np.array([[np.cos(turn_back), -np.sin(turn_back)], [np.sin(turn_back), np.cos(turn_back)]])
# the layout turns the thumbs about the back corner of T3 next to the key well (19.05 mm from key to key)
turn_pivot = key_to_world(KEY['T3'], np.array([[-9.0, 9.0 + (KEY['T3']['u'] - 1) * 19.05 / 2, 0.0]]))[0, :2]


def unturned(points):
    """Points of the thumbs where they are unturned."""
    return np.asarray(points) @ UNTURN.T + (turn_pivot - UNTURN @ turn_pivot)


thumb_opening_points = np.asarray(thumb_opening.exterior.coords)
side_dir = UNTURN @ thumb_side_dir
side_normal = np.array([side_dir[1], -side_dir[0]])


def thumb_side_x(y):
    """x of the slanted inner side, the line of points p where p @ side_normal = side_offset (below)."""
    return (side_offset - y * side_normal[1]) / side_normal[0]


# The boards, seen from above: the outer wall and their clearance are kept off them, as on the inner side
# (kept_side_x). Keys turned on their columns reach past their openings, so the openings alone don't keep it.
BOARD_WALL = FLEX_CLEARANCE + OUTER_WALL_T
board_plan = unary_union([Polygon(ring) for ring in all_boards.project().to_polygons()])


# The turned thumbs' board can reach out past their openings near the bend, beside the slanted side: it moves the side
# out too, if it must.
side_offset = max(
    THUMB_MARGIN
    + max(max(unturned(thumb_opening_points) @ side_normal), max(thumb_opening_points @ side_normal)),
    BOARD_WALL + max(float(max(np.asarray(ring.coords) @ side_normal)) for ring in shapely.get_parts(board_plan.boundary)),
)


def keeps_boards(outline):
    return (
        outline is not None
        and outline.contains(board_plan)
        and outline.exterior.distance(board_plan) >= BOARD_WALL - 1e-6
    )


def inner_side(push):
    """The inner side, moved out push from beside the shelf at kept_side_x and from the slanted side: beside the shelf,
    the curve of its bend onto the slanted side (round_corners blends that corner: the curve starts THUMB_BEND_TANGENT
    before the bend, inside the lines) and the slanted side, down past the boards.
    """
    side_x, offset = kept_side_x + push, side_offset + push * side_normal[0]
    bend = np.array([side_x, (offset - side_x * side_normal[0]) / side_normal[1]])
    curve = blend_corner(bend, np.array([0.0, 1.0]), -side_dir, THUMB_BEND_TANGENT)
    front_y = min(board_plan.bounds[1], controller_box.bounds[1]) - BOARD_WALL - CONTROLLER_MARGIN
    front = bend - side_dir * (bend[1] - front_y) / side_dir[1]
    return LineString(np.r_[[bend + [0.0, 1e3]], curve, [front]])


def keeps_inner_side(push):
    """Does the inner side moved out push keep the outer wall and its clearance off the boards, and CONTROLLER_MARGIN
    from the controller?
    """
    side = inner_side(push)
    return side.distance(board_plan) >= BOARD_WALL and side.distance(controller_box) >= CONTROLLER_MARGIN


thumb_back_y = thumb_back[1] + setting('BEND', 0.0)
shelf_side_x = main_opening.bounds[2] + setting('SHELFW', 40.61)
# The thumb board reaches out past the thumbs' openings: the inner side keeps the outer wall and the board's
# clearance beside it, farther out than the shelf and the thumbs if it must. Where its bend curves in past a board
# (turned thumbs' boards come out beside it), the whole inner side moves out. It keeps CONTROLLER_MARGIN from the
# controller under the shelf as well. Where the thumbs' side runs nearly straight back, it meets the side beside the
# shelf only far behind: no side keeps the controller then.
board_side_x = BOARD_WALL + mesh_from_solid(boards_solid(THUMB_IDS)).vertices[:, 0].max()
controller_side_x = controller_box.bounds[2] + CONTROLLER_MARGIN
held_by = 'thumb board' if board_side_x >= controller_side_x else 'controller'
kept_side_x = max(board_side_x, controller_side_x)
if kept_side_x > max(shelf_side_x, thumb_side_x(thumb_back_y)):
    if side_normal[1] < -1e-9:
        push = smallest_passing(
            keeps_inner_side,
            start=0.0,
            step=0.1,
            limit=20,
            bisections=30,
            failure="the case's side beside the thumbs comes too close to the thumb board or to the controller under"
            ' the shelf: set layout.thumb_turn nearer to 0, or a larger thumb_margin',
        )
        kept_side_x, side_offset = kept_side_x + push, side_offset + push * side_normal[0]
    print(
        'the %s reaches into the outer wall beside the display shelf: the inner side is moved out %.1f mm'
        % (held_by, kept_side_x - max(shelf_side_x, thumb_side_x(thumb_back_y)))
    )
    shelf_side_x = kept_side_x
if thumb_side_x(thumb_back_y) >= shelf_side_x:
    # the thumbs reach farther out than the shelf
    inner_side_x, bend_y = (thumb_side_x(thumb_back_y), thumb_back_y)
elif side_normal[1] < -1e-9:
    inner_side_x, bend_y = (
        shelf_side_x,
        (side_offset - shelf_side_x * side_normal[0]) / side_normal[1],
    )
else:
    sys.exit(
        'thumb_margin = %g is too small: the thumb side never reaches the side of the display shelf'
        % THUMB_MARGIN
    )
PALM_LENGTH = setting('PALM', 85)
# When a well puts tall bottom-row keys in front of the thumb-anchored palm crest (peak_y), the palm slope has already
# fallen by the time it reaches them, reducing or erasing the rounded crest in front of those keys. Extending
# palm_front_y forward by front_extend keeps the full palm rest length and lets stage 06/07 advance the local crest
# line in front of those protruding keys while leaving middle columns, the S-curve, and the thumbs unmoved (0 mm on
# 1.4.2 and default 360).
MAX_FRONT_EXTEND = setting('PEXTMAX', 9.0)
MIN_CREST_DROP = setting('PCRDROP', 1.4)


def _key_plate_z(key, x, y):
    m = key['M']
    n = m[:3, 2]
    return float(m[2, 3] - (n[0] * (x - m[0, 3]) + n[1] * (y - m[1, 3])) / n[2])


def adaptive_front_extend():
    """Extra front length (mm) and rightmost protruding x needed so tall protruding bottom-row keys keep a rounded
    crest above their lips. Derived directly from the [palm] settings and T3's plate height."""
    pk_id = SETTINGS.get('PKKEY', 'T3')
    pk_x = float(KEY[pk_id]['M'][0, 3])
    apex_x = pk_x + setting('PALM_DX', -9.5)
    pk_line = LineString([(pk_x, -1e3), (pk_x, 1e3)]).intersection(thumb_opening.exterior)
    pk_y = float(min(point.y for point in getattr(pk_line, 'geoms', [pk_line])))
    front_crest_target = setting('FCREST', 5.0)
    # Approximate stage 06's un-fallen pinky-side palm height and front slope directly from the [palm] settings.
    t3_edge_z = _key_plate_z(KEY[pk_id], pk_x, pk_y) + 6.5 - setting('DECKCAP', 1.0)
    tri_t3 = (30.0 + KEY_LIFT) - np.tan(np.radians(10.0)) * abs(setting('PALM_DX', -9.5)) - 2.0
    excess_t3 = max(t3_edge_z - tri_t3, 0.0)
    excess_fall = np.tan(np.radians(setting('PTSL', 4.5)))
    pinky_back_z = setting('PALM_ZB0', 27.4) + KEY_LIFT
    back_rise = np.tan(np.radians(setting('PALM_SXB', 1.5)))
    pinky_front_z = setting('PALM_ZLOW', 20.4) + KEY_LIFT
    need, extend_x = 0.0, -1e9
    for kid in FRONT_IDS:
        k = KEY[kid]
        edges = key_to_world(k, np.array([[-9.0, -9.0 * k['u'], 0.0], [0.0, -9.0 * k['u'], 0.0], [9.0, -9.0 * k['u'], 0.0]]))
        fy = float(edges[:, 1].min())
        fx, max_pz = float(edges[1, 0]), float(edges[:, 2].max())
        right_x = float(edges[:, 0].max())
        if fy >= pk_y or right_x >= apex_x - 12.0:
            continue
        palm_crest_z = pinky_back_z + back_rise * (fx - (-74.57)) + max(excess_t3 - excess_fall * abs(pk_x - fx), 0.0)
        palm_slope_y = max((palm_crest_z - pinky_front_z) / max(PALM_LENGTH, 1.0), 0.05)
        fallen = max(pk_y - (fy - front_crest_target), 0.0) * palm_slope_y
        shortfall = (max_pz + OPENING_ROUND + 0.2 + MIN_CREST_DROP) - (palm_crest_z - fallen)
        if shortfall > 0:
            useful = max(pk_y - (fy - front_crest_target), 0.0)
            need = max(need, min(shortfall / palm_slope_y, useful))
            extend_x = max(extend_x, float(edges[:, 0].max()))
    ext = float(min(need, MAX_FRONT_EXTEND))
    return ext, (float(extend_x) if ext > 0.05 else None)


front_extend, front_extend_x = adaptive_front_extend()
if front_extend > 0.05:
    print('tall protruding front keys: extending the palm front %.1f mm for a fuller crest' % front_extend)
# The palm rest is cut off the case along a straight line across, SPLIT_OFFSET in front of the openings: always there,
# whatever stands beside it. Nothing else is measured from the cut: the case and the palm rest together keep their
# shape, and the cut only says which of the two a part of it belongs to.
SPLIT_OFFSET = setting('SPL_OFF', 8.0)
split_y = joined_opening.bounds[1] - SPLIT_OFFSET
# The palm rest's front is measured from the thumb keys, as the palm's crest (stage 05) is: the keys of the
# main well can stand closer to the palm without moving it. It moves forward or back with the thumbs' front (as far as
# the turn moves that), and forward if the main well itself reaches past the thumbs' front or needs crest room.
front_shift = min(thumb_opening_points[:, 1].min(), main_opening.bounds[1]) - unturned(thumb_opening_points)[:, 1].min()
palm_front_y = unturned([KEY[i]['M'][:2, 3] for i in THUMB_IDS])[:, 1].min() - PALM_LENGTH + front_shift - front_extend
palm_front_inner_x = thumb_side_x(palm_front_y)
FRONT_CORNERS = [
    (inner_side_x, bend_y),
    (palm_front_inner_x, palm_front_y),
    (pinky_side_x, palm_front_y),
]  # thumb bend, front inner, front pinky

# ---------------------------------------------------------------- the back, inner line
# The line is y = slope * x + offset. It lies MIN_BACK_STRIP behind the key nearest to it, whichever that is, and rises
# toward the shelf as much as the controller needs. The pinky columns have their own line (below): this one may not rise
# so far that one of their keys is the nearest.
CAP_BACK = {  # the middle of each cap's back edge, seen from above
    i: key_to_world(KEY[i], np.array([[0.0, (19 * KEY[i]['u'] - 1) / 2, 0.0]]))[0, :2]
    for i in KEY
    if i not in THUMB_IDS
}


def back_offset(slope):
    """The offset that puts a line of this slope MIN_BACK_STRIP behind the nearest cap."""
    return max(float(xy[1] - slope * xy[0]) for xy in CAP_BACK.values()) + MIN_BACK_STRIP


def nearest_to_back(slope):
    """The key whose cap is nearest to a line of this slope behind them all."""
    return max(CAP_BACK, key=lambda i: CAP_BACK[i][1] - slope * CAP_BACK[i][0])


def clears_controller(outline):
    return (
        outline is not None
        and outline.contains(controller_box)
        and outline.exterior.distance(controller_box) >= CONTROLLER_MARGIN
    )


def inner_corner_radius(corner, slope, radius):
    """The radius of the inner back corner: the given one, or less if the inner side is too short for it beside the
    curve of the thumb bend. A straight piece of at least INNER_STRAIGHT is left between them.
    """
    room = corner[1] - bend_y - THUMB_BEND_TANGENT - INNER_STRAIGHT
    angle = np.arccos(np.clip(unit([-1.0, -slope]) @ np.array([0.0, -1.0]), -1, 1))
    return float(min(radius, room * np.tan(angle / 2))) if room > 0 else radius


def single_line_outline(slope, radius=None):
    radius = inner_back_r if radius is None else radius
    offset = back_offset(slope)
    back_corners = [
        (pinky_side_x, slope * pinky_side_x + offset),
        (inner_side_x, slope * inner_side_x + offset),
    ]
    radii = [radius, inner_corner_radius(back_corners[1], slope, radius), None, FRONT_INNER_R, FRONT_PINKY_R]
    # a trial outline: a side too short for its corners only rules out this slope, as one too near the controller does
    return round_corners(back_corners + FRONT_CORNERS, radii, blended=2, strict=False)


slopes = np.arange(-0.6, 0.6, 1e-4)
slopes = slopes[[int(nearest_to_back(slope)[1]) > 1 for slope in slopes]]
# The inner back corner: corner_radius, or the largest radius that leaves the controller room when it doesn't.
inner_back_r = BACK_CORNER_R
if not clears_controller(single_line_outline(slopes.max())):
    fitting = [
        radius
        for radius in np.arange(1, BACK_CORNER_R, 0.5)
        if clears_controller(single_line_outline(slopes.max(), radius))
    ]
    if not fitting:
        sys.exit('back_margin = %g is too small. The controller has no room in the back corner.' % MIN_BACK_STRIP)
    inner_back_r = float(max(fitting))
    print(
        'corner_radius = %g leaves the controller no room in the back corner: the inner back corner is made %g'
        ' instead' % (BACK_CORNER_R, inner_back_r)
    )
# more slope, if the controller needs it
inner_slope = smallest_passing(
    lambda slope: clears_controller(single_line_outline(slope)),
    start=float(slopes.min()),
    step=0.01,
    limit=0.6,
    bisections=40,
    failure='no back line clears the controller',
)
inner_offset = back_offset(inner_slope)

# ---------------------------------------------------------------- back, pinky line
# This line is as low as the keys allow, but turns at most BTURN degrees from the inner line. Rounding
# the bend between the two cuts into the strip behind the keys, so the line is then raised again.
pinky_start = CAP_BACK[THINNEST_PINKY_KEY] + np.array([0.0, MIN_BACK_STRIP])
pinky_slope = max(
    (xy[1] + MIN_BACK_STRIP - pinky_start[1]) / (xy[0] - pinky_start[0])
    for xy in CAP_BACK.values()
    if pinky_start[0] + 1 < xy[0] <= CAP_BACK[nearest_to_back(inner_slope)][0] + 1e-6
)
max_turn = np.radians(setting('BTURN', 16.0))
pinky_slope = min(pinky_slope, np.tan(np.arctan(inner_slope) + max_turn))

# Keys turned on their columns reach behind the middles of their caps, which back_margin is measured from: the inner
# line is raised, when it must be, to keep the wall behind their openings. Raising the pinky line moves the bend
# toward the pinky side, so the inner line keeps it behind every key the pinky line is fitted to.
opening_points = np.asarray(joined_opening.exterior.coords)
opening_points = opening_points[opening_points[:, 0] > pinky_start[0] + 1]
wall_offset = float(max(opening_points[:, 1] - inner_slope * opening_points[:, 0]))
wall_offset += least_wall * np.hypot(1, inner_slope)
if wall_offset > inner_offset:
    print(
        'back_margin = %g leaves less than %.1f mm of case behind the keys: the back is moved out %.1f mm more'
        % (MIN_BACK_STRIP, least_wall, wall_offset - inner_offset)
    )
    inner_offset = wall_offset


def hexagon_corners(lift):
    """The corners of the hexagon, with the pinky line raised by `lift`."""
    pinky_offset = pinky_start[1] + lift - pinky_slope * pinky_start[0]
    bend_x = (inner_offset - pinky_offset) / (pinky_slope - inner_slope)
    return [
        (pinky_side_x, pinky_slope * pinky_side_x + pinky_offset),
        (bend_x, inner_slope * bend_x + inner_offset),
        (inner_side_x, inner_slope * inner_side_x + inner_offset),
    ] + FRONT_CORNERS


def hexagon_outline(lift, pinky_radius=BACK_CORNER_R, strict=True):
    corners = hexagon_corners(lift)
    inner_radius = inner_corner_radius(corners[2], inner_slope, inner_back_r)
    radii = [pinky_radius, BACK_BEND_R, inner_radius, None, FRONT_INNER_R, FRONT_PINKY_R]
    return round_corners(corners, radii, blended=3, strict=strict)


def strip_to_outline(outline, i):
    """Distance in y from a cap to the rounded outline; 0 if the cap is outside it."""
    x, y = CAP_BACK[i]
    if outline.contains(Point(x, y)):
        crossing = outline.exterior.intersection(LineString([(x, y), (x, y + 300)]))
        strip = float(min(point.y for point in getattr(crossing, 'geoms', [crossing])) - y)
    else:
        strip = 0.0
    return strip


def keeps_strips(outline):
    return min(strip_to_outline(outline, i) for i in NUMBER_ROW_IDS) >= MIN_BACK_STRIP - 1e-3


def back_lift(pinky_radius):
    """How far the pinky line must be raised to keep MIN_BACK_STRIP behind every number-row cap."""
    return smallest_passing(
        lambda lift: keeps_strips(hexagon_outline(lift, pinky_radius)),
        start=0.0,
        step=0.25,
        limit=50,
        bisections=30,
        failure='back_margin = %g: no back of the case keeps this distance from every key' % MIN_BACK_STRIP,
    )


def keeps_well_wall(outline):
    return (
        outline is not None
        and outline.contains(joined_opening)
        and outline.exterior.distance(joined_opening) >= least_wall - 1e-6
    )


def keeps_sides(outline):
    """Does the outline keep least_wall of case beside the openings, and the outer wall and its clearance off the
    boards?
    """
    return keeps_well_wall(outline) and keeps_boards(outline)


# Keys turned on their columns reach behind the middles of their caps, which back_margin is measured from, and the back
# pinky corner is rounded across the corner of the pinky column's opening and its board: either can leave less than
# least_wall of case beside the keys, or the outer wall and its clearance on the boards. Then the pinky line is raised
# (which shortens it) or the back pinky corner made smaller, whichever is needed: the least lift that any corner allows,
# and the largest corner, up to corner_radius, at that lift.
def least_lift(radius):
    """The least lift of the pinky line that keeps the strip behind the keys, the wall beside them and the room for
    the boards with this back pinky corner, or None.
    """
    start = back_lift(radius)
    return smallest_passing(
        lambda raised: keeps_sides(hexagon_outline(raised, radius, strict=False)),
        start=start,
        step=0.25,
        limit=start + 20,
        bisections=30,
        failure=None,
    )


def keeps_both(lift, radius):
    """Do the strip behind the keys, the wall beside them and the room for the boards hold with this lift and back
    pinky corner?
    """
    outline = hexagon_outline(lift, radius, strict=False)
    return outline is not None and keeps_strips(outline) and keeps_sides(outline)


lift = least_lift(1.0)  # a larger corner needs at least as much
if lift is None:
    sys.exit(
        'back_margin = %g, pinky_margin = %g and corner_radius = %g leave less than %.1f mm of case beside the keys,'
        ' or less than wall_thickness + %g mm beside their boards'
        % (MIN_BACK_STRIP, PINKY_MARGIN, BACK_CORNER_R, least_wall, FLEX_CLEARANCE)
    )
pinky_corner_r = BACK_CORNER_R
if not keeps_both(lift, pinky_corner_r):
    low, high = 1.0, BACK_CORNER_R
    for _ in range(20):
        middle = 0.5 * (low + high)
        if keeps_both(lift, middle):
            low = middle
        else:
            high = middle
    pinky_corner_r = low
    if keeps_well_wall(hexagon_outline(lift, BACK_CORNER_R, strict=False)):
        print(
            'corner_radius = %g leaves less than wall_thickness + %g mm beside the pinky keys\' boards with back_margin'
            ' = %g and pinky_margin = %g: the back pinky corner is made %.1f instead'
            % (BACK_CORNER_R, FLEX_CLEARANCE, MIN_BACK_STRIP, PINKY_MARGIN, pinky_corner_r)
        )
    else:
        print(
            'corner_radius = %g leaves less than %.1f mm of case beside the keys with back_margin = %g and'
            ' pinky_margin = %g: the back pinky corner is made %.1f instead'
            % (BACK_CORNER_R, least_wall, MIN_BACK_STRIP, PINKY_MARGIN, pinky_corner_r)
        )
strip_lift = back_lift(pinky_corner_r)
if not keeps_sides(hexagon_outline(strip_lift, pinky_corner_r, strict=False)):
    print(
        'back_margin = %g leaves less than %.1f mm of case behind the keys, or less than wall_thickness + %g mm'
        ' behind their boards: the back on the pinky side is moved out %.2f mm more'
        % (MIN_BACK_STRIP, least_wall, FLEX_CLEARANCE, lift - strip_lift)
    )

# ---------------------------------------------------------------- the outline
case_outline = hexagon_outline(lift, pinky_corner_r)
outline_corners = hexagon_corners(lift)
inner_corner_r = inner_corner_radius(outline_corners[2], inner_slope, inner_back_r)
if inner_corner_r < inner_back_r:
    print(
        "corner_radius = %g does not fit on the case's inner side beside the thumbs: the inner back corner is made"
        ' %.1f instead' % (BACK_CORNER_R, inner_corner_r)
    )
sharp_outline = Polygon(outline_corners)
back_pinky_y = outline_corners[0][1]
controller_margin = case_outline.exterior.distance(controller_box)
if not (case_outline.contains(controller_box) and controller_margin >= CONTROLLER_MARGIN - 1e-6):
    sys.exit('back_margin = %g leaves no room for the controller' % MIN_BACK_STRIP)
if not keeps_boards(case_outline):
    sys.exit(
        'only %.1f mm is left between the outline and the boards, and the outer wall and its clearance need %.1f: a'
        ' larger pinky_margin, thumb_margin or back_margin, or a smaller corner_radius, palm_corner_radius or'
        ' wall_thickness, makes room' % (case_outline.exterior.distance(board_plan), BOARD_WALL)
    )
opening_margin = case_outline.exterior.distance(joined_opening)
if not (case_outline.contains(joined_opening) and opening_margin >= least_wall - 1e-6):
    y = shapely.ops.nearest_points(case_outline.exterior, joined_opening)[0].y
    if y > thumb_back_y:
        problem = 'pinky_margin = %g or back_margin = %g is too small, or corner_radius = %g too large' % (
            PINKY_MARGIN,
            MIN_BACK_STRIP,
            BACK_CORNER_R,
        )
    else:
        problem = 'palm_length = %g is too small, or palm_corner_radius = %g too large' % (
            PALM_LENGTH,
            FRONT_PINKY_R,
        )
    if least_wall > WELL_WALL:
        problem += ' (or top_edge_round = %g and opening_edge_round = %g, which need it, too large)' % (
            OUTER_ROUND,
            OPENING_ROUND,
        )
    sys.exit(
        '%s: only %.1f mm of case is left beside the keys, and it must be at least %.1f'
        % (problem, opening_margin, least_wall)
    )


# ---------------------------------------------------------------- the controller's place
# The controller board and its cables reach past the box that shaped the outline, so they need some more room.
# Nothing is cut here: the later stages keep out of this room.
def long_axes(box):
    """The directions along a box and across it, to the inner side, seen from above."""
    corners = np.asarray(box.exterior.coords[:-1])
    edges = [corners[(i + 1) % 4] - corners[i] for i in range(4)]
    along = unit(max(edges, key=np.linalg.norm))
    if along[1] <= 0:
        along = -along
    return along, np.array([along[1], -along[0]])


box_strip = long_axes(controller_box)[1] * setting('CTRL_EXT', 12.5)
controller_room = unary_union(
    [controller_box, shapely.affinity.translate(controller_box, -box_strip[0], -box_strip[1])]
).convex_hull
controller_room_top = max(controller_box_z1, setting('CTRL_TOP', 23.3))

# ---- controller board
BATTERY_HEIGHT = setting('RAIL_BATT', 6.0)  # height of the battery slot
BATTERY_HALF_W = 34.5 / 2 + 0.5  # half width of the battery's room: a 503450 battery is at most 34.5 mm wide
BOARD_HALF_L = controller_layout.HEIGHT / 2  # half length
BOARD_HALF_W = controller_layout.WIDTH / 2  # half width
CONTROLLER_THICKNESS = setting('CTRL_T', 1.6)
RAIL_SIDE = setting('RAIL_SIDE', 0.4)  # the rails beside the board (stage 12): their clearance to it,
RAIL_WALL = setting('RAIL_WALL', 4.0)  # the thickness of their feet,
RAIL_CORNER_R = setting('RAIL_CORNER_R', 2.0)  # and the radius of their outer corners
RAIL_END_CLEARANCE = setting('RAIL_ENDCLR', 0.2)  # the rails' stop in front of the board: clearance to it,
RAIL_STOP_T = setting('RAIL_STOP_T', 1.6)  # and its thickness
RAIL_ROOM = 0.35  # mm: the rails stay this far from the cover's ledge (stage 19 checks 0.3)
cover_ledge = case_outline.buffer(-COVER_INSET - LEDGE_WIDTH, join_style=1)
EXTENDER_CLEARANCE = setting('CTRL_EXTCLR', 1.0)  # clearance to the extender and its cable
PIN_ROOM = 1.75  # for the ends of pins under the board
controller_bottom_z = COVER_T + BATTERY_HEIGHT + 1.0 + PIN_ROOM  # underside of the board
controller_top_z = controller_bottom_z + CONTROLLER_THICKNESS

# ---- USB cable, from the extender up to the controller
USB_BEND_R = setting('USB_BEND_R', 10.0)  # how tightly it can bend, measured at its centre
USB_CABLE_D = setting('USB_CD', 4.5)  # thickness

# ---------------------------------------------------------------- the board's direction
inner_wall = case_outline.buffer(-OUTER_WALL_T, join_style=1).exterior
# u is square to the back wall, on its inner line, and w runs along the wall
U_AXIS = unit([-inner_slope, 1.0])
W_AXIS = np.array([U_AXIS[1], -U_AXIS[0]])


def board_frame(centre):
    frame = np.eye(4)
    frame[:2, 0], frame[:2, 1], frame[:2, 3] = U_AXIS, W_AXIS, centre
    return frame


def plan_from_board(plan, centre):
    """A plan given in u and w, where the board has this centre."""
    return shapely.affinity.affine_transform(plan, [U_AXIS[0], W_AXIS[0], U_AXIS[1], W_AXIS[1], *centre])


# ---------------------------------------------------------------- the controller's real shape
# The shape is read from the 3D models pcb/render3d/controller_*.glb, which `build pcb` makes: the height of the
# parts in each square of about 1 mm of the board, above and below it. In the models (in mm here), the boards
# are where they are on their KiCad pages. The parts point down; the board is from 0 to 1.6.
MODEL_TOLERANCE = 0.15  # mm: how far the middle of a part's pins may be off its place (the reset button's is 0.1)
BOARD_CENTRE_Y = controller_layout.PAGE_Y + BOARD_HALF_L
LEFT_CENTRE_X, RIGHT_CENTRE_X = (controller_layout.PAGE_X[side] + BOARD_HALF_W for side in ('left', 'right'))
CELL_U = np.linspace(-BOARD_HALF_L, BOARD_HALF_L, round(2 * BOARD_HALF_L) + 1)
CELL_W = np.linspace(-BOARD_HALF_W, BOARD_HALF_W, round(2 * BOARD_HALF_W) + 1)


def board_uw(part):
    """(u, w) of the middle of a part's pins, by its name in the board's layout."""
    x, y = controller_layout.LAYOUT[part]
    return BOARD_HALF_L - y, BOARD_HALF_W - x


def check_model(scene, path, side):
    """Stop if a model is of another controller board than controller_layout.py describes: another size, or a part
    whose pins, the deepest it has, are not in the middle of its place.
    """
    pieces = set(scene.graph.nodes_geometry)

    def middle_and_size(nodes, depth=np.inf):
        """Of the pieces down to `depth` mm from their deepest point, in the board's plan."""
        placed = [scene.graph[node] for node in nodes]
        points = 1000.0 * np.vstack([trimesh.transform_points(scene.geometry[g].vertices, m) for m, g in placed])
        plan = points[points[:, 1] >= points[:, 1].max() - depth][:, [0, 2]]
        x, y = (plan.min(0) + plan.max(0)) / 2 - (controller_layout.PAGE_X[side], controller_layout.PAGE_Y)
        return (x if side == 'left' else controller_layout.WIDTH - x, y), np.ptp(plan, axis=0)

    parts = [scene.graph.transforms.successors(name) & pieces for name in scene.graph.nodes if name[0] in 'JSU']
    _, size = middle_and_size(pieces.difference(*parts))
    pins = np.array([middle_and_size(part, 0.3)[0] for part in parts])
    places = [place for name, place in controller_layout.LAYOUT.items() if name not in ('hole', 'label')]
    off = [np.hypot(*(pins - place).T).min() for place in places]
    off.extend(np.abs(size - (controller_layout.WIDTH, controller_layout.HEIGHT)))
    if len(parts) != len(places) or max(off) > MODEL_TOLERANCE:
        sys.exit(
            '%s is not the model of the controller board in pcb/controller/controller_layout.py.'
            ' First run: python -m odyssey build pcb' % os.path.relpath(path)
        )


def model_points(path, side):
    """Points all over the model of a controller board, in mm, as (x, y, depth)."""
    scene = trimesh.load(path)
    check_model(scene, path, side)
    model = scene.to_geometry()
    samples, _ = trimesh.sample.sample_surface(model, 400000, seed=3)
    points = np.r_[samples, model.vertices] * 1000.0
    return points[:, 0], points[:, 2], points[:, 1]


def cell_heights(u, w, depth):
    """Height of the parts in each square, above the board and below it."""
    cells = (
        np.clip(np.searchsorted(CELL_U, u, 'right') - 1, 0, len(CELL_U) - 2),
        np.clip(np.searchsorted(CELL_W, w, 'right') - 1, 0, len(CELL_W) - 2),
    )
    above = np.zeros((len(CELL_U) - 1, len(CELL_W) - 1))
    below = np.zeros_like(above)
    np.maximum.at(above, cells, np.maximum(-depth, 0.0))
    np.maximum.at(below, cells, np.maximum(depth - CONTROLLER_THICKNESS, 0.0))
    return above, below


def find_usb_mouth(u, w, depth):
    """Find the USB-C port on the nice!nano: its opening (u, w), and its height above the board."""
    nano_u, nano_w = board_uw('nano')
    receptacle = (depth < -10.5) & (np.abs(w - nano_w) < 6.0) & (u > nano_u + 10.0)
    if receptacle.sum() > 50:
        # across, the middle of its sides: a median of the sampled points moves with the sampling
        mouth = float(np.max(u[receptacle])), float((w[receptacle].min() + w[receptacle].max()) / 2)
        height = float(-depth[receptacle].min() - 1.6)
    else:
        mouth, height = (nano_u + 17.5, nano_w), 11.3
    return mouth, height


def default_model(side):
    return os.path.join(PCB_DIR, 'render3d', 'controller_%s.glb' % side)


left_model = SETTINGS.get('CTRL_GLB', default_model('L'))
x, y, depth = model_points(left_model, 'left')
left_u, left_w = BOARD_CENTRE_Y - y, LEFT_CENTRE_X - x
left_parts = cell_heights(left_u, left_w, depth)
usb_mouth, usb_height = find_usb_mouth(left_u, left_w, depth)

# The right board is not an exact mirror image: two connectors are turned round. The case has room
# for both boards.
both_parts = left_parts
right_model = SETTINGS.get('CTRL_GLB_R', default_model('R'))
if BOARD_UNION and os.path.exists(right_model):
    x, y, depth = model_points(right_model, 'right')
    right_parts = cell_heights(BOARD_CENTRE_Y - y, x - RIGHT_CENTRE_X, depth)
    both_parts = tuple(map(np.maximum, left_parts, right_parts))
    raised_above, raised_below = (both - left for both, left in zip(both_parts, left_parts))
    print(
        'board union: controller_R.glb mirrored: %d cells raised (parts up to +%.2f mm, pins up to'
        ' +%.2f mm over the left envelope)'
        % (
            ((raised_above > 1e-6) | (raised_below > 1e-6)).sum(),
            raised_above.max(),
            raised_below.max(),
        )
    )
del x, y, depth, left_u, left_w
parts_above, parts_below = both_parts[0].max(), both_parts[1].max()
print(
    'controller model %s: parts up to %.2f above the board top, pins %.2f below the bottom; USB-C'
    ' receptacle mouth u %.1f w %.1f, centre %.1f above the top'
    % (os.path.basename(left_model), parts_above, parts_below, *usb_mouth, usb_height)
)


# ---------------------------------------------------------------- wall ports
def wall_y(x):
    """y of the inside of the back wall."""
    crossing = LineString([(x, -300), (x, 300)]).intersection(inner_wall)
    return max(point.y for point in getattr(crossing, 'geoms', [crossing]))


def wall_is_straight(x, half_w):
    """Is there a back wall around x, straight enough for a port that is 2 * half_w wide?"""
    left, _, right, _ = inner_wall.bounds
    straight = False
    if left < x - half_w and x + half_w < right:
        xs = np.linspace(x - half_w, x + half_w, 21)
        ys = np.array([wall_y(q) for q in xs])
        straight = np.abs(ys - np.interp(xs, xs[[0, -1]], ys[[0, -1]])).max() <= 1.0
    return straight


def check_wall(option, value, x, half_w, x_of):
    """Stop if a port's place isn't good. x_of gives the place for a value of the option."""
    if not wall_is_straight(x, half_w):
        values = np.arange(-200.0, 200.0, 0.5)
        good = values[[wall_is_straight(x_of(q), half_w) for q in values]]
        limits = 'from %g to %g' % (good.min(), good.max()) if len(good) else 'different'
        sys.exit(
            'case.%s is %g, but must be %s: the back wall is not straight there' % (option, value, limits)
        )


def frame_solid(section_xz, y0, y1, frame):
    """A shape on the wall, given in x and z, made solid along y."""
    section = m3.CrossSection([np.asarray(orient(section_xz, 1.0).exterior.coords[:-1], float)])
    axes = np.array([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    return m3.Manifold.extrude(section, y1 - y0).transform((frame @ axes)[:3, :4])


def chord_frame(x0, x1, x_origin, z):
    """Coordinates for a port in the back wall. The wall is slightly curved, so they lie on the
    straight line between its points at x0 and x1.

    Returns the coordinates' matrix, the line's ends, its direction out of the case, and how far the
    wall is behind the line, at most and at least.
    """
    ends = np.array([[x, wall_y(x)] for x in (x0, x1)])
    along = unit(ends[1] - ends[0])
    outward = np.array([-along[1], along[0]])
    if outward[1] <= 0:
        outward = -outward
    frame = np.eye(4)
    frame[:3, 0] = np.r_[along, 0]
    frame[:3, 1] = np.r_[-outward, 0]
    frame[:3, 3] = np.r_[ends[0] + along * (x_origin - ends[0][0]) / along[0], z]
    wall = [np.array([x, wall_y(x)]) for x in np.linspace(x0, x1, 41)]
    behind = np.array([(point - ends[0]) @ outward for point in wall])
    return frame, ends, outward, float(behind.max()), float(behind.min())


# ---------------------------------------------------------------- USB-C extender
usb_z = setting('USB_Z', 13.0)
USB_OFFSET = setting('USB_PORTDX', 20.0)  # in x from the controller's USB-C socket to the port, toward the pinky side


def port_place(centre):
    """x of the port's middle and its offset from the socket, for a board with this centre.

    The offset is USB_OFFSET, or the least one from there on at which the back wall is straight for the port. Beside
    the controller the wall curves into the back corner, more so with a large corner_radius: there the port moves on,
    toward the pinky side.
    """
    socket_x = (centre + usb_mouth[0] * U_AXIS + usb_mouth[1] * W_AXIS)[0]

    def place(offset):
        return float(np.round(socket_x - offset, 1))

    tried = USB_OFFSET + np.arange(0.0, 60.0, 0.5)
    straight = [q for q in tried if wall_is_straight(place(q), 16)]
    offset = float(straight[0]) if straight else USB_OFFSET
    x = setting('USB_XC', place(offset))
    check_wall('usb_port_offset', USB_OFFSET, x, 16, place)
    return x, offset


def port_on_wall(x):
    """The port's frame on the wall and the rest of what chord_frame gives, for a port with this x."""
    frame, chord, *rest = chord_frame(x - 16, x + 16, x, usb_z)
    frame[:3, 3] = np.r_[chord.mean(0), usb_z]
    return frame, chord, *rest


def extender_solid(frame):
    """The extender's port, with its two screws and nuts."""

    def block(half_x, y0, y1, half_z):
        return frame_solid(shapely.box(-half_x, -half_z, half_x, half_z), y0, y1, frame)

    def rod(x, radius, y0, y1):
        return frame_solid(Point(x, 0).buffer(radius, quad_segs=8), y0, y1, frame)

    screws_x = (-12.5, 12.5)
    plate = block(16, 0.0, 2.0, 3.5)
    rear_body = block(11, 2.0, 10.0, 3.2)
    middle = block(6, 10.0, 22.0, 3.0)
    cable_boot = block(4, 22.0, 28.0, 2.6)
    nuts = [rod(x, 3.665, 2.0, 4.4) for x in screws_x]
    screws = [rod(x, 1.42, -6.0, 12.0) for x in screws_x]
    parts = [plate, rear_body, middle, cable_boot] + nuts + screws
    return m3.Manifold.batch_boolean(parts, m3.OpType.Add)


# ---------------------------------------------------------------- the board's position
def extender_front(centre):
    """u of the extender's front end, where its cable comes out, for a board with this centre."""
    to_board = np.linalg.inv(board_frame(centre))[:3, :]
    return float(usb_extender.transform(to_board).bounding_box()[0])


def cable_bend_gap(centre):
    """The room between extender and board for the cable to bend up over the board's edge, and past the parts on it."""
    bend_centre_height = usb_z + USB_BEND_R - controller_top_z
    outer_radius = USB_BEND_R + USB_CABLE_D / 2 + EXTENDER_CLEARANCE
    gap = float(np.sqrt(max(outer_radius**2 - bend_centre_height**2, EXTENDER_CLEARANCE**2)))
    cable_w = (usb_frame[:2, 3] - centre) @ W_AXIS
    beside = np.abs((CELL_W[:-1] + CELL_W[1:]) / 2 - cable_w) < USB_CABLE_D / 2 + EXTENDER_CLEARANCE + 0.5
    for u, heights in zip(CELL_U[1:], both_parts[0][:, beside]):
        height = heights.max(initial=0.0)
        if height > 0.05:
            below_centre = max(bend_centre_height - height, 0.0)
            reach = np.sqrt(max(outer_radius**2 - below_centre**2, 0.0))
            gap = max(gap, float(reach - (BOARD_HALF_L - u)))
    return gap


def rails_box():
    """The plan of the rails and what is between them, in the board's u and w. Their feet stand beside the board and
    the battery."""
    front = -BOARD_HALF_L - RAIL_END_CLEARANCE - RAIL_STOP_T  # with their stop in front of the board
    outer_w = max(BOARD_HALF_W + RAIL_SIDE, BATTERY_HALF_W) + RAIL_WALL
    return shapely.box(front, -outer_w, BOARD_HALF_L, outer_w).buffer(-RAIL_CORNER_R).buffer(RAIL_CORNER_R)


def beside_the_ledge(centre):
    """The board's centre, moved along the back wall until its rails are RAIL_ROOM from the cover's ledge on the inner
    side."""
    ledge = cover_ledge.buffer(-RAIL_ROOM)
    centre = centre + (cover_ledge.bounds[2] - centre[0]) / W_AXIS[0] * W_AXIS
    move = smallest_passing(
        lambda move: ledge.contains(plan_from_board(rails_box(), centre - move * W_AXIS)),
        start=0.0,
        step=1.0,
        limit=100,
        bisections=20,
        failure='the rails of the controller board do not fit beside the ledge of the bottom cover (cover_ledge)',
    )
    return centre - move * W_AXIS


# The port goes with the board, and the board keeps its distance from the extender in the port. The back wall is
# straight along w, so the second round only confirms the first, unless the port is where the wall curves.
usb_x, controller_centre = None, np.asarray(controller_room.centroid.coords[0])
for _ in range(10):
    next_x, usb_offset = port_place(controller_centre)
    if next_x == usb_x:
        break
    usb_x = next_x
    usb_frame, usb_chord, usb_normal, usb_wall_high, usb_wall_low = port_on_wall(usb_x)
    usb_extender = extender_solid(usb_frame)
    extender_u, bend_gap = extender_front(controller_centre), cable_bend_gap(controller_centre)
    controller_centre = beside_the_ledge(
        controller_centre + (extender_u - bend_gap - BOARD_HALF_L) * U_AXIS
    )
if usb_offset != USB_OFFSET and 'USB_XC' not in SETTINGS:
    print(
        '[case] usb_port_offset %g: the back wall curves into the corner there (corner_radius %g), so the port is'
        ' at %g' % (USB_OFFSET, setting('CORNER', 20), usb_offset)
    )
controller_frame = board_frame(controller_centre)


def controller_xy(u, w):
    return controller_centre + u * U_AXIS + w * W_AXIS


# ---------------------------------------------------------------- the controller as a solid
def controller_solid(heights, grow=0.0):
    """The controller board and its parts, as a solid. grow: clearance on all sides."""

    def block(u0, u1, w0, w1, z0, z1):
        cube = m3.Manifold.cube([u1 - u0, w1 - w0, z1 - z0])
        return cube.translate([u0, w0, z0]).transform(controller_frame[:3, :])

    def part_block(i, first, last, height, above):
        """A block for a run of neighbouring squares with the same height."""
        if above:
            z0, z1 = controller_top_z - 0.01, controller_top_z + height + grow
        else:
            z0, z1 = controller_bottom_z - height - grow, controller_bottom_z + 0.01
        u0, u1 = CELL_U[i] - grow, CELL_U[i + 1] + grow
        return block(u0, u1, CELL_W[first] - grow, CELL_W[last + 1] + grow, z0, z1)

    size = [
        2 * BOARD_HALF_L + 2 * grow,
        2 * BOARD_HALF_W + 2 * grow,
        controller_top_z - controller_bottom_z + 2 * grow,
    ]
    board = m3.Manifold.cube(size).translate(
        [-BOARD_HALF_L - grow, -BOARD_HALF_W - grow, controller_bottom_z - grow]
    )
    blocks = [board.transform(controller_frame[:3, :])]
    for side_heights, above in zip(heights, (True, False)):
        if grow > 0:
            side_heights = maximum_filter(side_heights, size=2 * int(np.ceil(grow)) + 1)
        for i, row in enumerate(np.ceil(side_heights / 0.25) * 0.25):
            first = 0
            while first < len(row):
                last = first
                while last + 1 < len(row) and row[last + 1] == row[first]:
                    last += 1
                if row[first] > 0.05:
                    blocks.append(part_block(i, first, last, row[first], above))
                first = last + 1
    return m3.Manifold.batch_boolean(blocks, m3.OpType.Add)


controller = controller_solid(both_parts)
grown_controller = controller_solid(both_parts, 0.5)
left_controller = controller_solid(left_parts)

# ---------------------------------------------------------------- report
print(
    'controller vs USB-C extender: extender front face %.2f from the back wall, cable bend gap %.2f (R %.1f, OD %.1f,'
    ' clearance %.1f); extender vs board + parts %.4f mm3, min gap %.2f mm; rails %.2f mm from the cover ledge'
    % (
        (usb_frame[:2, 3] - controller_centre) @ U_AXIS - BOARD_HALF_L - bend_gap,
        bend_gap,
        USB_BEND_R,
        USB_CABLE_D,
        EXTENDER_CLEARANCE,
        (usb_extender ^ controller).volume(),
        usb_extender.min_gap(controller, 10.0),
        cover_ledge.exterior.distance(plan_from_board(rails_box(), controller_centre)),
    )
)
print(
    'controller: board centre (%.1f, %.1f), axis (%.4f, %.4f), back edge %.1f mm in front of'
    ' the back wall inner face at the port, underside z %.2f, top z %.2f, parts top z %.2f;'
    ' corners %s; USB-C receptacle mouth (%.1f, %.1f) (no plug modelled)'
    % (
        *controller_centre,
        *U_AXIS,
        (usb_frame[:2, 3] - controller_centre) @ U_AXIS - BOARD_HALF_L,
        controller_bottom_z,
        controller_top_z,
        controller_top_z + parts_above,
        ' '.join(
            '(%.1f %.1f)' % tuple(controller_xy(u, w))
            for u in (-BOARD_HALF_L, BOARD_HALF_L)
            for w in (-BOARD_HALF_W, BOARD_HALF_W)
        ),
        *controller_xy(*usb_mouth),
    )
)
clearances = [
    *piece_rooms.items(),
    *((name, room) for name, _, room in connector_rooms),
    *((bend['name'], bend['m']) for bend in board_bends),
    *((lip.name + ' lip', solid) for lip, solid in zip(left_lips + extra_right_lips, lip_rooms)),
    ('T slide', thumb_slide_room),
]
for name, solid in clearances:
    clash = controller ^ solid
    if clash.volume() > 1e-4:
        bounds = np.asarray(clash.bounding_box()).round(1)
        print(
            '  controller clash with %s clearance: %.3f mm3, bbox %s'
            % (name, clash.volume(), bounds)
        )

# ---------------------------------------------------------------- fit check (see fit.py)
fit_check.begin()
fit_check.pair(
    'cover top',
    'lowest part under the keys (socket, switch pins, pegs)',
    fit_check.PART_ROOM,
    fit_check.lowest_part(KEYS) - COVER_T,
    'cover_thickness; the keys follow it after python tools/assets.py inputs',
)
fit_clash = fit_check.volume_of(controller, flex_room)
fit_check.overlap(
    'controller',
    'board clearance (%s)'
    % (
        fit_check.worst(controller, clearances)[1]
        if fit_clash > fit_check.MOST_OVERLAP
        else 'boards, connectors, bends, lips, thumb slide'
    ),
    fit_clash,
    'battery_slot, cover_thickness, usb_cable_bend_radius, reserve_header_space, the thumb options in [layout]',
)
fit_check.stop_if_failed('04')
