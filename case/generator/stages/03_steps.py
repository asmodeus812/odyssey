"""Stage 03: the steps between key columns, and the openings.

Neighbouring key columns sit at different heights. Where they differ by MIN_STEP_HEIGHT or more,
there is a step: a wall, the "face", that drops from the high column to the low one, with a rounded
edge at its top and its foot. The same rule makes all the steps:

  chain      a line along the side of the high column's plates, from back to front. It also goes on
             straight back behind the number row; that part is called the band.
  stations   points along the chain, STATION_SPACING apart
  section    the shape of the step if you cut across it at a station: the high plate, a round, the
             face, a round, the low plate. Its formulas are in ../step_profile.py.

Positions in a section are given by s, the distance from the chain toward the low column. The face
must start far enough out to cover the high column's board, but not so far that it touches the low
column's keycaps. Where its top is, st, is chosen once, here (../case_steps.py, which the layout and
odyssey.py measure with too); stage 09 only reads it.

A step is a dict of arrays, with one value per station. Stage 09, which builds the floor from the
sections, explains most of them. These are used only here and in case/checks/gates.py:
  ok, dz              whether the section meets the low column; the face's height
  st                  s of the face's top
  need, cap           least and greatest s of the face's top
  lom                 the s that the well's needs ask of the whole step
  cap_gap             the gap to the keycaps that the face keeps
  lam                 the face's lean (case_steps.shape_face)
  top_round, foot_round, top_room
                      the radii of its rounds, as case_steps.shape_face chose them, and the largest top round the switch
                      holes leave room for; stage 09 builds them (rT, rB)
  nband, pull, btilt  the band: number of stations; s where it starts, and how much s changes along it
  bneed               the least s in the band, to cover the board
  lam0, lamc, sgx     lean of the face; lean of the column; which side faces the low column

Takes:    the column openings (01), the keys, the boards' pieces (02), the well boards' islands as made
          (pcb/well/geom.py).
Provides: STEPS, step_walls             the steps; their walls behind the number row
          section_geometry, step_profile (from step_profile.py), step_samples, zone_end, face_row_gap,
          face_keep_off, running_envelope
                                        for stage 09
          all_part_samples              points on the boards, sockets, connectors and bends' rooms, and the
                                        cover each keeps, for stages 07 and 09
          FLEX_CLEARANCE, BEND_REACH, grown_board, contacts, bend_hull
                                        the boards' clearance and bends
          connectors, connector_room    the connectors; the room for one
          part_movers                   the settings that move the parts of some keys up or down
          MIN_STEP_HEIGHT, STEP_ROUND, STATION_SPACING, FACE_BEND, MERGE_DISTANCE, STEP_CAP_GAP,
          STEP_EPSILON, BOARD_COVER, BEND_COVER, PART_COVER
                                        dimensions, see below
          main_opening                  the opening of the main well
          PINKY_BRIDGE, PINKY_ARCS      the case between c0r1 / c1r1 and c0r0 / c1r0 moved back
                                        (layout.pinky_number_row_back), and its arcs along c0 and c1 (None:
                                        no bridge); plate_edge_z, for its heights in stage 06
          thumb_opening                 the thumbs' opening, outside the main well
          thumb_hull_opening            the thumbs' opening with the part inside the main well
          SLOPE_U2, U2_EXTENSION        U2, moved next to B if it is farther out; how far it was moved
          joined_opening                both openings, joined into one
          straight_inner_opening        the innermost column's opening (c6, or c5 without the inner column)
                                        with its straight edges
          straight_inner_main_opening   the main opening with those edges
          number_row_back_y(x)          a curve just behind the number row
          number_row_x0, number_row_x1  where it starts and ends
          past_c1_x                     x just past column c1
          piece_rooms                   by key id: the clearance of its piece (the boards' rooms, at the end)
          piece_solids, all_boards      the boards' exact solids: one per key / all
          board_bends                   dicts with the keys a and b, the room m and the bend itself part
          connector_rooms               (name, key id, clearance solid) of each connector
          left_lips, extra_right_lips   the left boards' lips; the right ones that lie elsewhere
          lip_rooms                     clearance of left_lips + extra_right_lips
          clip_lip_names                names of the lips that get a clip
          thumb_slide_room              what the thumb board sweeps when it slides onto its clips
          flex_room, flex_plan          the whole clearance: as a solid / in plan
"""

from collections import namedtuple

from scipy.optimize import linprog
from step_profile import section_geometry, section_rounds, step_profile
import case_steps  # the steps' rule, shared with the layout and odyssey.py's checks
import thumb_slope  # the slope between the upper thumb keys and B, shared with odyssey.py

sys.path.insert(0, os.path.join(PCB_DIR, 'well'))
import geom  # the key-well board: where its connectors sit on the strip (strip_parts), its islands as made

# The steps' rule (case_steps.py), with this build's settings: the layout and odyssey.py's checks measure with it too
STEP_RULE = case_steps.rule(SETTINGS)
MIN_STEP_HEIGHT = STEP_RULE.MIN_STEP_HEIGHT
STEP_ROUND = STEP_RULE.STEP_ROUND  # radius of the rounds
STATION_SPACING = STEP_RULE.STATION_SPACING
ROUND_SAMPLING_DEG = setting('STEPDEG', 7.5)  # the rounds have a point every so many degrees
FACE_BEND = STEP_RULE.FACE_BEND  # the most the face's top bends along the step: 1/mm
MERGE_DISTANCE = setting('STEPDUP', 0.01)  # samples closer than this are merged
STEP_CAP_GAP = STEP_RULE.STEP_CAP_GAP  # gap to the low column's keycaps
STEP_EPSILON = STEP_RULE.STEP_EPSILON  # the same, where the high column's switch or board needs the room
BOARD_COVER = STEP_RULE.BOARD_COVER  # the least the case's top keeps over the boards and parts (case_steps.rule)
BEND_COVER = STEP_RULE.BEND_COVER  # and over the bends' rooms
PART_COVER = STEP_RULE.PART_COVER  # more than BOARD_COVER where the case is built, for its mesh
NO_LIMIT = case_steps.NO_LIMIT  # mm; stands for "unlimited"


# ---------------------------------------------------------------- a section
def face_row_gap(lam):
    """How far apart a face's rows of mesh points are, seen from above: on a steep face they are very close."""
    return np.clip(lam * setting('STEPFZ', 0.7), 0.025, STATION_SPACING)


def face_keep_off(lam):
    """How far a face's mesh points keep off a plate's edge, seen from above: about as far as its rows are apart."""
    return np.minimum(0.03, 0.3 * face_row_gap(lam))


def step_samples(S, i):
    """The values of s at which the floor gets mesh points, in one station's section."""
    names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam', 'rT', 'rB')
    zH0, gH, zLw, gL, w, st, lam, rT, rB = (float(S[name][i]) for name in names)
    geometry = section_geometry(*(np.array([v]) for v in (zH0, gH, zLw, gL, w, st, lam)))
    top_z, _, foot_s, top_turn, foot_turn = (float(v[0]) for v in geometry[:5])
    top_start, top_end, foot_start, foot_end = section_rounds(
        gH, gL, st, lam, rT, rB, foot_s, top_turn, foot_turn
    )
    high_len, face_len, low_len = np.sqrt(1 + gH**2), np.sqrt(1 + lam**2), np.sqrt(1 + gL**2)

    def round_samples(centre_s, radius, angle0, angle1):
        """Points at even angles on a circle, its ends left out."""
        n = max(int(np.ceil(abs(angle1 - angle0) / np.radians(ROUND_SAMPLING_DEG))), 1)
        return list(centre_s + radius * np.cos(np.linspace(angle0, angle1, n + 1)[1:-1]))

    def face_rows():
        """Rows of points on the face, at the same heights in all stations: they connect as level lines."""
        spacing = face_row_gap(lam) / lam
        margin = max(0.3 * spacing, 1.2 * MERGE_DISTANCE / lam)
        high_z, low_z = top_z - (top_end - st) / lam, top_z - (foot_start - st) / lam
        # rows counted from the key lift, so lifted keys get the same rows, only higher
        first = np.ceil((low_z - KEY_LIFT + margin) / spacing)
        last = np.floor((high_z - KEY_LIFT - margin) / spacing)
        z = np.arange(first, last + 1) * spacing + KEY_LIFT
        return list(st + lam * (top_z - z))

    start = S['s0'][i]
    end = w
    if S.get('ext') is not None and S['ext'][i]:
        end = max(w, foot_s + STEP_ROUND)  # as in zone_end
    s = list(np.arange(start, top_start, STATION_SPACING)) + [top_start]
    if rT > 1e-3:
        # angles, seen from the round's centre, at which it touches the high plane and the face
        angles = np.arctan2(1 / high_len, -gH / high_len), np.arctan2(lam / face_len, 1 / face_len)
        s += round_samples(top_start + rT * gH / high_len, rT, *angles)
    face = np.asarray([top_end, foot_start] + face_rows())
    if rB > 1e-3:
        # the same for the face and the low plane
        angles = np.arctan2(-lam / face_len, -1 / face_len), np.arctan2(-1 / low_len, gL / low_len)
        s += round_samples(foot_end - rB * gL / low_len, rB, *angles)
    s += [foot_end] + list(np.arange(foot_end + STATION_SPACING, end - 0.5 * STATION_SPACING, STATION_SPACING))

    # The points stop short of the end, where the low plate's edge has points of its own: those on the rounds and the
    # low plate by 0.4 of their spacing; those on the face, whose rows are close together seen from above, as they keep
    # off a plate's edge (face_keep_off). Where the face's foot is at the end, it so keeps all of its height but the last
    # face_keep_off / lam, as at the high plate's edge (stage 09's step_zone_points).
    s = np.asarray(s)
    s = np.sort(np.r_[s[s < end - 0.4 * STATION_SPACING], face[face < end - face_keep_off(lam)]])
    s = s[s > start - 1e-9]
    if len(s):
        far_from_previous = np.r_[True, np.diff(s) > MERGE_DISTANCE]
        s = s[far_from_previous]
    return s


def zone_end(S):
    """Up to which s the floor follows the step: to the low plate's edge. Where it was extended (behind
    the number row, past the low column's front) there is no low plate, so it goes STEP_ROUND past the
    face's foot.
    """
    end = S['w']
    if S.get('ext') is not None:
        names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam')
        foot_s = section_geometry(*(S[name] for name in names))[2]
        end = np.where(S['ext'], np.maximum(S['w'], foot_s + STEP_ROUND), S['w'])
    return end


# ---------------------------------------------------------------- helpers
running_envelope = case_steps.running_envelope
back_edge = case_steps.back_edge
plane_gradient, plane_height = case_keys.plane_gradient, case_keys.plane_height  # a key's plate as a plane


def column_centre(column):
    return np.mean([KEY[i]['M'][:2, 3] for i in COLUMN_IDS[column]], 0)


def facing_side(key, toward):
    """Which side of a key faces a point: +1 or -1 in the key's x."""
    return np.sign((toward - key['M'][:2, 3]) @ key['M'][:2, 0])


# ---------------------------------------------------------------- the pinky bridge
# With layout.pinky_number_row_back, c0r0 and c1r0 sit further back than the rest of their columns. The gap
# between their caps and those of c0r1 / c1r1 is then case top, not opening: a bridge from the case's outer side to
# column c2. Its edges are lips, rounded as any other; stage 06 gives them and its top their heights. The r1 openings
# stay what they are for any key. Toward c2 it ends along one straight line along column c2, touching c2's
# caps beside it.
# Its top (stage 06) is, along each pinky column, an arc with the column's own curvature (the circle through its
# plate centres r1..r4), rising from the lip r1 has at its back edge (A: its plate + the side rim, the lip rule of
# stage 05) through the lip that would cover r0's switch at the front of r0's cap (r0's plate at its front edge + the
# side rim). It goes on rising under r0's cap until it comes CAP_CLEARANCE from r0's pressed keycap: there the bridge
# ends, and drops into r0's opening. Between the centres of c0 and c1 both the heights and that end go from c0's to
# c1's, so the top, its back edge and the drop have no step between the columns. Stage 06's SIDE_RISE raises the
# arc's start as the lip beside it, keeping its end.
# A bridge needs a gap between the caps of r1 and r0, and room for the rounds of its two edges and BRIDGE_LEAST_TOP
# between them, along both columns. With less (c0r0 and c1r0 moved back only a little), there is no bridge: the gap
# stays part of the opening, as between any two keys.
# The arcs come first: with a bridge, the steps along c0 and c1 curve over it (Chain). Its outline comes after the
# openings, below.
BRIDGE_LEAST_TOP = setting('BRIDGETOP', 1.0)  # mm
BRIDGE_ROUND = setting('RL', 1.5)  # the rounds of its edges (stage 04's OPENING_ROUND)
BRIDGE_FRONT_OFFSET = setting('BRIDGEDA', 0.0)  # mm added to A
BRIDGE_BACK_OFFSET = setting('BRIDGEDB', 0.0)  # mm added to the arc's height at the front of r0's cap
BRIDGE_RADIUS = setting('BRIDGER', 0.0)  # mm, the arc's radius; 0: the column's
with open(data_path('layout.json')) as f:
    NUMBER_ROW_BACK = float(json.load(f)['PINKY_NUMBER_ROW_BACK'])  # how far c0r0 and c1r0 moved back


def column_radius(c):
    """Radius of the circle through the plate centres of c's rows 1..4, seen from the side."""
    yz = np.array([KEY[f'c{c}r{r}']['M'][1:3, 3] for r in (1, 2, 3, 4)])
    centre_y, centre_z, k = np.linalg.lstsq(np.c_[2 * yz, np.ones(4)], (yz**2).sum(1), rcond=None)[0]
    return float(np.sqrt(k + centre_y**2 + centre_z**2))


def edge_y(outline, x, back):
    """y of an outline's back (or front) edge at x."""
    cut = LineString([(x, -1e3), (x, 1e3)]).intersection(outline)
    return cut.bounds[3] if back else cut.bounds[1]


def plate_edge_z(key, local_y, x):
    """Height of a key's plate along its edge at local_y (key axes), at x."""
    ends = key_to_world(key, np.array([[-9.0, local_y, 0.0], [9.0, local_y, 0.0]]))
    return ends[0, 2] + (x - ends[0, 0]) * (ends[1, 2] - ends[0, 2]) / (ends[1, 0] - ends[0, 0])


def pressed_cap_distance(key, y, z):
    """Distance, in the column's side view, from a point to the space of a key's cap, pressed or not."""
    d = np.array([0.0, y - key['M'][1, 3], z - key['M'][2, 3]])
    return float(cap_side_view(key).distance(Point(d @ key['M'][:3, 1], d @ key['M'][:3, 2])))


def arc_centre(start, through, radius):
    """Centre (y, z) of the circle of a radius, curving up, from start (y, z) through a point behind it."""
    start, through = np.asarray(start, float), np.asarray(through, float)
    half = np.linalg.norm(through - start) / 2
    up = np.array([start[1] - through[1], through[0] - start[0]]) / (2 * half)
    return (start + through) / 2 + up * np.sqrt(radius**2 - half**2)


def column_arc(c):
    """The bridge's arc along column c, at its centre x: where it starts and ends, its heights there, its circle."""
    r1, r0 = KEY[f'c{c}r1'], KEY[f'c{c}r0']
    x = (r1['M'][0, 3] + r0['M'][0, 3]) / 2
    y_a, y_cap = edge_y(CAP_OUTLINES[r1['id']], x, True), edge_y(CAP_OUTLINES[r0['id']], x, False)
    a = plate_z(r1, (x, y_a)) + SIDE_RULE + BRIDGE_FRONT_OFFSET
    z_cap = plate_edge_z(r0, -(19 * r0['u'] - 1) / 2, x) + SIDE_RULE + BRIDGE_BACK_OFFSET
    radius = BRIDGE_RADIUS or column_radius(c)
    centre = arc_centre((y_a, a), (y_cap, z_cap), radius)
    ys = np.arange(y_a, r0['M'][1, 3], 0.005)
    zs = centre[1] - np.sqrt(radius**2 - (ys - centre[0]) ** 2)
    clear = np.array([pressed_cap_distance(r0, y, z) for y, z in zip(ys, zs)])
    end = max(int(np.argmax(clear < CAP_CLEARANCE)) if (clear < CAP_CLEARANCE).any() else len(ys), 1) - 1
    y_b, b = float(ys[end]), float(zs[end])
    print('pinky bridge: c%d from y %.2f at %.2f to y %.2f at %.2f, radius %.1f' % (c, y_a, a, y_b, b, radius))
    return dict(x=x, y_a=y_a, y_b=y_b, a=a, b=b, radius=radius, centre=centre, r1=r1, r0=r0)

def pinky_caps(row):
    """The cap outlines of c0 and c1 (or c1 alone, without the outer column) in a row."""
    return unary_union([CAP_OUTLINES['c%dr%d' % (c, row)] for c in range(OUTER_COL, 2)])


def bridge_arcs():
    """The bridge's arcs along c0 and c1, or along c1 alone without the outer column (None: no bridge)."""
    r0, r1 = pinky_caps(0), pinky_caps(1).convex_hull
    arcs = None
    if NUMBER_ROW_BACK > 0 and r0.distance(r1) > 0:
        arcs = tuple(column_arc(c) for c in range(OUTER_COL, 2))
        top = min(arc['y_b'] - arc['y_a'] for arc in arcs) - 2 * BRIDGE_ROUND
        if top < BRIDGE_LEAST_TOP:
            print('pinky bridge: none, its top would be %.2f mm wide (least %g)' % (top, BRIDGE_LEAST_TOP))
            arcs = None
    return arcs


PINKY_ARCS = bridge_arcs()

# ---------------------------------------------------------------- chains
def column_chain(column, toward):
    """The line along the side of a column's plates that faces a point (case_steps.Chain). With the pinky bridge, the
    chains of c0 and c1 curve over it.
    """
    keys = [KEY[i] for i in COLUMN_IDS[column] if i not in THUMB_IDS]
    return case_steps.Chain(keys, toward, bool(PINKY_ARCS) and column in (0, 1), STATION_SPACING)


cross_chain = case_steps.cross_chain


# ---------------------------------------------------------------- what limits the face
def solid_samples(solids, area_per_sample):
    """Points spread over the surface of some solids, and their corners."""
    points = []
    for solid in solids:
        surface = mesh_from_solid(solid)
        if len(surface.faces):
            n = max(int(surface.area / area_per_sample), 10)
            points += [surface.vertices, trimesh.sample.sample_surface(surface, n, seed=3)[0]]
    return np.vstack(points) if points else np.zeros((0, 3))


def part_samples(keys):
    """The boards and sockets of some keys, of the left and right boards together, as the fit check of
    stage 13 measures them.
    """
    boards, sockets = [], []
    for key in keys:
        i = key['id']
        boards.append(board_slab(i, piece_to_local(i, flat_pieces[i]), -BOARD_HALF, BOARD_HALF) + strip_halves(i))
        island = Polygon(BOARD_KEYS[i]['island']).buffer(-case_steps.SOCKET_INSET)
        sockets.append(board_slab(i, island, -BOARD_HALF - case_steps.SOCKET_HEIGHT, -BOARD_HALF))
    return solid_samples(boards + sockets, 0.02)


# The boards' bends, as the boards' rooms (below) make room for them and stage 13 measures them
FLEX_CLEARANCE = STEP_RULE.FLEX_CLEARANCE  # clearance around the boards
BEND_REACH = setting('FX_JB', 2.5)  # a bend covers this much of both pieces


def grown_board(kid, piece):
    """A flat piece of a key's board and its halves of the strips, with clearance around them."""
    region = piece_to_local(kid, piece).buffer(FLEX_CLEARANCE, join_style=2)
    slab = board_slab(kid, region, -BOARD_HALF - FLEX_CLEARANCE, BOARD_HALF + FLEX_CLEARANCE)
    return slab + strip_halves(kid, FLEX_CLEARANCE)


def contacts(a, b):
    """Where the flat pieces of two keys meet on the flat board: at the U-shaped joints, which are no strips."""
    regions = []
    same_board = BOARD_KEYS[a]['board'] == BOARD_KEYS[b]['board']
    if same_board and flat_pieces[a].distance(flat_pieces[b]) <= 0.05:
        overlap = flat_pieces[a].buffer(0.05).intersection(flat_pieces[b].buffer(0.05))
        regions = [q for q in polygons_of(overlap) if q.area >= 0.05]
    return regions


def ball_corners(radius, segments=24):
    """The corners of a ball whose faces touch the round ball of radius from outside: a hull of copies of it holds all
    that is within radius of the hull's corners."""
    ball = m3.Manifold.sphere(1.0, segments).to_mesh()
    corners, faces = np.asarray(ball.vert_properties)[:, :3], np.asarray(ball.tri_verts)
    a, b, c = corners[faces[:, 0]], corners[faces[:, 1]], corners[faces[:, 2]]
    normals = np.cross(b - a, c - a)
    inner = np.abs((normals * a).sum(1) / np.linalg.norm(normals, axis=1)).min()
    return corners * (radius / inner)


FLEX_BALL = ball_corners(FLEX_CLEARANCE)


def bend_hull(a, b, contact, grown=True):
    """The hull of the two pieces' ends where they meet: the bend itself. grown: the room for the bend, all that is
    within FLEX_CLEARANCE of it (the hull with that ball at each corner), which the top and the floor keep BEND_COVER
    below them (all_part_samples) and stage 13 makes room for.
    """
    near = contact.buffer(BEND_REACH)
    ends = []
    for kid in (a, b):
        piece = flat_pieces[kid].intersection(near)
        ends.append(board_slab(kid, piece_to_local(kid, piece), -BOARD_HALF, BOARD_HALF))
    bend = m3.Manifold.batch_boolean(ends, m3.OpType.Add).hull()
    if grown:
        corners = np.asarray(bend.to_mesh().vert_properties)[:, :3]
        bend = m3.Manifold.hull_points((corners[:, None, :] + FLEX_BALL[None]).reshape(-1, 3))
    return bend


def strip_bend_solid(strip, keys, grow=0.0):
    """A strip that bends between two keys, whole."""
    return strip_half(strip, keys, strip.key, grow) + strip_half(strip, keys, strip.other, grow)


# ---------------------------------------------------------------- connectors
# HDGC cable connectors, 16 and 10 pins: width, depth, height; the solder joints above the board
FFC_SOCKET_16PIN_WIDTH = setting('HDGC_W16', 18.0)
FFC_SOCKET_10PIN_WIDTH = setting('HDGC_W10', 12.0)
FFC_SOCKET_DEPTH = setting('HDGC_D', 2.85)
FFC_SOCKET_HEIGHT = setting('HDGC_H', 4.54)
SOLDER_STUB = setting('THT_STUB', 1.2)
# the flat cables' widths
CABLE_16PIN_WIDTH = setting('FFC_W16', 17.0)
CABLE_10PIN_WIDTH = setting('FFC_W10', 11.0)
KEEP_J2_ROOM = setting('J2_ON', 1.0) > 0  # keep room for the pin headers J2 with plugs on them
# On the underside of the boards. Positions are in the key's local coordinates. ffc_w is the width
# of the flat cable, or 0 for a pin header.
Connector = namedtuple('Connector', 'name kid x y width depth height ffc_w')


def list_connectors():
    zone = thumb_layout['zone']
    parts = geom.strip_parts(well_layout)
    connectors = [
        Connector(
            'well J1 HDGC 16P',
            'c3r4',
            *parts['J1'],
            FFC_SOCKET_16PIN_WIDTH,
            FFC_SOCKET_DEPTH,
            FFC_SOCKET_HEIGHT,
            CABLE_16PIN_WIDTH,
        )
    ]
    if KEEP_J2_ROOM:
        connectors.append(Connector('well J2 2x8 header', 'c3r4', *parts['J2'], *geom.J2_BOX, 0))
    x, y = zone['molex'][:2]
    connectors.append(
        Connector(
            'thumb J1 HDGC 10P',
            'U2',
            x,
            y,
            FFC_SOCKET_10PIN_WIDTH,
            FFC_SOCKET_DEPTH,
            FFC_SOCKET_HEIGHT,
            CABLE_10PIN_WIDTH,
        )
    )
    if KEEP_J2_ROOM:
        x, y = zone['header'][:2]
        connectors.append(Connector('thumb J2 2x5 header', 'U2', x, y, *zone['header_box'][:3], 0))
    return connectors


def connector_room(c):
    """Room for a connector below the board, and for the solder on its pins above."""
    body_bottom = -BOARD_HALF - c.height - FLEX_CLEARANCE
    width, depth = c.width + 2 * FLEX_CLEARANCE, c.depth + 2 * FLEX_CLEARANCE
    stubs_top = BOARD_HALF + SOLDER_STUB + FLEX_CLEARANCE
    return board_box(c.kid, c.x, c.y, width, depth, body_bottom, -BOARD_HALF + 0.01) + board_box(
        c.kid, c.x, c.y, c.width - 1.0, 2.6, BOARD_HALF - 0.01, stubs_top
    )


connectors = list_connectors()


def all_part_samples():
    """Points on every key's board and socket, on every connector's room and on every bend's room, and the
    cover that the top (stage 07) and the floor (stage 09) keep above each (case_steps.rule): BOARD_COVER,
    and BEND_COVER over the bends' rooms.
    """
    ids = list(flat_pieces)
    bends = [
        bend_hull(a, b, contact)
        for i, a in enumerate(ids)
        for b in ids[i + 1 :]
        for contact in contacts(a, b)
    ] + [strip_bend_solid(strip, keys, FLEX_CLEARANCE) for strip, keys in BENT_STRIPS]
    # rooms of their own: measuring the shared ones here would change how later stages join them
    rooms = [connector_room(c) for c in connectors]
    board_points = np.vstack([part_samples([dict(id=kid) for kid in ids]), solid_samples(rooms, 0.02)])
    bend_points = solid_samples(bends, 0.02)
    covers = np.r_[np.full(len(board_points), BOARD_COVER), np.full(len(bend_points), BEND_COVER)]
    return np.r_[board_points, bend_points], covers


# the [layout] options that move a key's part of the board, by column (case_steps); the thumb keys' own
PART_MOVERS = case_steps.PART_MOVERS
THUMB_MOVERS = 'upper_thumb_height, upper_thumb_tilt, thumb_distance'


def part_movers(kids):
    """The settings that move parts of these keys up or down against the visible top."""
    movers = ['case.skin_min']
    for kid in kids:
        movers += [
            'layout.' + name
            for name in PART_MOVERS.get(kid[:2], THUMB_MOVERS).split(', ')
            if 'layout.' + name not in movers
        ]
    return ', '.join(movers)


def collect_obstacles(S, high, low):
    """What limits where the face may stand (case_steps.step_obstacles): the low column's caps, the high column's
    switch holes and spaces, and its boards and sockets: their islands as the boards were made (geom.made_boards, cut
    back beside the steps), as the layout and odyssey.py's check measure them (case_steps.high_boards).
    """
    board, parts = case_steps.high_boards(S, high.keys, geom.made_boards)
    return case_steps.step_obstacles(STEP_RULE, S, high, low, WELL_PROFILE, CAP_TOP, board, parts)


def refuse(S, refused):
    """Stop where the step's face can't be placed (case_steps.place_face's 'refused'): the low column's keycaps keep it
    from going out far enough over the high column's boards (parts) or around its switches (rim), or no face
    that far out turns as little as the gate allows (turn).
    """
    if refused is not None:
        hi, lo = 'c%d' % S['hi'], 'c%d' % S['lo']
        movers = ', '.join(sorted(set(PART_MOVERS[hi].split(', ') + PART_MOVERS[lo].split(', '))))
        what = {
            'parts': 'the skin over %s\'s board thinner than case.skin_min + case.board_clearance (%.2f mm): set a lower'
                     ' case.skin_min, or' % (hi, BOARD_COVER),
            'rim': 'less than %.2f mm of case around %s\'s switches: set' % (case_steps.MIN_WALL, hi),
            'turn': 'a face that turns more than %g degrees every %g mm: set' % (case_steps.MAX_TURN,
                                                                            case_steps.TURN_LENGTH),
        }[refused]
        sys.exit('the step from %s down to %s would leave %s layout.%s closer to their defaults, or a larger'
                 ' layout.well_column_gap (or 0 for the measured spacing), as %s\'s keycaps keep the step\'s face from'
                 ' going out' % (hi, lo, what, movers, lo))


def place_face(S, obstacles):
    """Place the face's top once (case_steps.place_face): st, and what limited it, for stage 09 and the gates' table."""
    st, found = case_steps.place_face(STEP_RULE, S, obstacles)
    refuse(S, found['refused'])
    in_band = S['band'] & S['ok']
    n_band = S['nband']
    S.update(
        st=st,
        need=found['need'],
        cap=found['cap'],
        dz=found['height'],
        lom=found['level'],
        # how far the face keeps from the caps: STEP_EPSILON where it stands nearer than STEP_CAP_GAP
        cap_gap=np.where(S['ok'] & (st > found['upper_far'] + 1e-6), STEP_EPSILON, STEP_CAP_GAP),
        pull=float(st[n_band]) if in_band.any() else None,
        btilt=float((st[n_band] - st[0]) / (n_band * STATION_SPACING)) if in_band.any() else 0.0,
        bneed=float(np.max(case_steps.or_unlimited(found['board'][in_band], -NO_LIMIT))) if in_band.any() else None,
    )


# ---------------------------------------------------------------- the ends
def line_past(S, end, inside, stations):
    """The face's top (st) at stations past an end of the step: in plan its line goes on straight, along its tangent at
    the end station (end; inside: its neighbour toward the step), so that the face does not turn where the end begins.
    """
    top = S['P'][[end, inside]] + S['st'][[end, inside], None] * S['N'][[end, inside]]
    tangent = top[0] - top[1]
    offset = top[0] - S['P'][stations]  # each station's s along N where its section meets that line
    return cross2(offset.T, tangent) / cross2(S['N'][stations].T, tangent)


# ---------------------------------------------------------------- the back end
def extend_back_end(S, low):
    """Extend a step straight back, through the back wall of the opening.

    Otherwise it would stop just short of the wall and leave an untidy corner in the floor. The added
    stations, marked "ext", go on along the face's line (line_past): behind the number row, the band's.
    """
    back_dir, start = -S['D'][0], S['P'][0]
    distances = [0.0]
    for column in (S['hi'], S['lo']):
        edge_point, _, normal = back_edge(hull_openings[column])
        if abs(back_dir @ normal) > 0.3:
            distances.append(float((edge_point - start) @ normal / (back_dir @ normal)))
    n = int(np.ceil((max(distances) + setting('STEPBX', 2.0)) / STATION_SPACING))
    added = start + (np.arange(n, 0, -1) * STATION_SPACING)[:, None] * back_dir

    low.extend_back(30.0)
    was_found, n_band = S['ok'], S['nband']
    first_valid = int(np.argmax(S['valid']))
    # put n new stations in front of every array of the step, with neutral values
    fills = dict(
        band=True,
        zH0=0.0,
        gH=0.0,
        zLw=np.nan,
        gL=0.0,
        w=0.0,
        ok=False,
        lam=S['lam0'],
        st=0.0,
        need=-np.inf,
        top_room=STEP_ROUND,
        top_round=STEP_ROUND,
        foot_round=STEP_ROUND,
        cap=np.inf,
        dz=0.0,
        cap_gap=S['cap_gap'][first_valid],
        valid=False,
    )
    for name, value in fills.items():
        S[name] = np.r_[np.full(n, value), S[name]]
    S['P'] = np.r_[added, S['P']]
    S['N'] = np.r_[np.tile(S['N'][0], (n, 1)), S['N']]
    S['D'] = np.r_[np.tile(S['D'][0], (n, 1)), S['D']]
    back_key = KEY[S['kh'][0]]
    S['zH0'][:n] = plane_height(back_key, added)
    S['gH'][:n] = plane_gradient(back_key) @ S['N'][0]

    # where the new stations, and old ones that missed it, meet the lengthened low column
    w, hits, found = cross_chain(S['P'], S['N'], low)
    low_z, low_gradient = low.at(hits, found)
    ext = np.r_[np.ones(n, bool), ~was_found] & found
    S['w'] = np.where(ext, w, S['w'])
    S['zLw'] = np.where(ext, low_z, S['zLw'])
    S['gL'] = np.where(ext, (low_gradient * S['N']).sum(1), S['gL'])
    S['ok'] = S['ok'] | ext
    # their face goes on along the line's tangent at the first station (in the band: the band's straight line)
    end, past = n + first_valid, np.nonzero(ext)[0]
    S['st'][past] = line_past(S, end, end + 1, past)
    names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam')
    top_z, foot_z = section_geometry(*(S[name] for name in names))[:2]
    S['dz'] = np.where(ext, top_z - foot_z, S['dz'])
    S['valid'] = np.where(ext, S['ok'] & (S['dz'] >= 0.5 * MIN_STEP_HEIGHT), S['valid'])
    S['ext'] = ext
    S['nband'] = n_band + n


# ---------------------------------------------------------------- the front end
def extend_front_end(S, low):
    """Extend a step straight forward, through the front wall of the opening, where the low column ends before the
    high one: as extend_back_end does at the back. Otherwise the face would stop where the low column's last plate
    ends, and the free floor would close the step's end with a creased corner.

    The added stations, and those past the low column's end, get the low plane from the lengthened low column (its
    last key's plane), and the face goes on along its line (line_past). They are marked "ext".
    """
    valid = np.nonzero(S['valid'])[0]
    last, count = int(valid[-1]), len(S['P'])
    if last + 1 < count and not S['ok'][last + 1]:
        start, forward = S['P'][-1], S['D'][-1]
        distances = [0.0]
        for column in (S['hi'], S['lo']):
            edge_point, _, normal = back_edge(hull_openings[column], -1.0)
            if abs(forward @ normal) > 0.3:
                distances.append(float((edge_point - start) @ normal / (forward @ normal)))
        n = int(np.ceil((max(distances) + setting('STEPBX', 2.0)) / STATION_SPACING))
        added = start + (np.arange(1, n + 1) * STATION_SPACING)[:, None] * forward
        # n new stations after every array of the step: as the last station, but for these values
        fills = dict(
            zLw=np.nan, gL=0.0, w=0.0, ok=False, valid=False, ext=False, lam=S['lam0'], need=-np.inf, cap=np.inf,
            top_room=STEP_ROUND, top_round=STEP_ROUND, foot_round=STEP_ROUND, dz=0.0,
        )
        for name, values in list(S.items()):
            if isinstance(values, np.ndarray) and len(values) == count:
                tail = np.full(n, fills[name]) if name in fills else np.repeat(values[-1:], n, axis=0)
                S[name] = np.r_[values, tail]
        S['P'] = np.r_[S['P'][:count], added]
        front_key = KEY[S['kh'][-1]]
        S['zH0'][count:] = plane_height(front_key, added)
        S['gH'][count:] = plane_gradient(front_key) @ S['N'][-1]

        low.extend_front(30.0)
        past = np.arange(last + 1, len(S['P']))
        w, hits, found = cross_chain(S['P'][past], S['N'][past], low)
        low_z, low_gradient = low.at(hits, found)
        past = past[found]
        S['w'][past], S['zLw'][past] = w[found], low_z[found]
        S['gL'][past] = (low_gradient[found] * S['N'][past]).sum(1)
        S['st'][past] = line_past(S, last, last - 1, past)
        S['ok'][past] = S['ext'][past] = True
        names = ('zH0', 'gH', 'zLw', 'gL', 'w', 'st', 'lam')
        top_z, foot_z = section_geometry(*(S[name][past] for name in names))[:2]
        S['dz'][past] = top_z - foot_z
        S['valid'][past] = S['dz'][past] >= 0.5 * MIN_STEP_HEIGHT


def shape_extended(S, high):
    """The face where the ends extended it (ext) as case_steps.shape_face shapes it, along with the rest; where it was
    placed (case_steps.place_face), it stays as it was measured there.
    """
    holes = case_steps.Convex(S, case_steps.cavities(high.keys)[0])
    shaped = case_steps.shape_face(STEP_RULE, S, S['st'], holes)
    for name, values in shaped.items():
        S[name] = np.where(S['ext'], values, S[name])


# ---------------------------------------------------------------- the steps
def make_step(column):
    """The step between a column and the next one, or None."""
    left = column_chain(column, column_centre(column + 1))
    right = column_chain(column + 1, column_centre(column))
    pair = case_steps.has_step(STEP_RULE, left.keys, right.keys)
    S = None
    if pair is not None:
        high, low = (left, right) if pair[0] is left.keys else (right, left)
        columns = int(high.keys[0]['id'][1]), int(low.keys[0]['id'][1])
        S = case_steps.make_stations(STEP_RULE, high, low, *columns, hull_openings[columns[1]])
        obstacles = collect_obstacles(S, high, low)
        place_face(S, obstacles)
        S['valid'] = S['ok'] & (S['dz'] >= 0.5 * MIN_STEP_HEIGHT)
        extend_back_end(S, low)
        extend_front_end(S, low)
        shape_extended(S, high)
    return S


# All steps are measured on the same openings, so the order in which they are made doesn't matter.
hull_openings = dict(column_openings)
STEPS = [S for S in map(make_step, range(OUTER_COL, INNER_COL)) if S]

# ---------------------------------------------------------------- step walls behind the number row
# Where the low column reaches farther back than the high one, the step goes on as a wall of the
# opening. To make the wall straight, the opening gains a wedge on one side of its line and loses a
# tongue on the other.
step_wall_corners, step_walls = [], []
REACH = 200


def opening_half_plane(origin, along, toward):
    """All of one side of a line (a very big rectangle): the side that `toward` points to."""
    return Polygon(
        [
            origin - REACH * along,
            origin + REACH * along,
            origin + REACH * along + REACH * toward,
            origin - REACH * along + REACH * toward,
        ]
    )


def square_to(direction, like):
    """The unit vector at a right angle to `direction`, on the side that `like` points to."""
    normal = np.array([direction[1], -direction[0]])
    return normal * np.sign(normal @ like)


def band_line(S):
    """The line of the face's top in the band: a point, its direction (to the back), and the direction
    across it to the low column.
    """
    key = KEY['c%dr0' % S['hi']]
    side = facing_side(key, column_centre(S['lo']))
    half_y = 9.0 * key['u']
    front, back = key_to_world(key, np.array([[side * 9.0, -half_y, 0], [side * 9.0, half_y, 0]]))[
        :, :2
    ]
    along = (back - front) / np.linalg.norm(back - front)
    across = square_to(along, side * key['M'][:2, 0])
    front, back = front + S['pull'] * across, back + S['pull'] * across
    first = S['nband']
    tilt = S['btilt'] * np.sign(S['D'][first] @ along)
    well_t = (S['P'][first] - front) @ along
    length = np.linalg.norm(back - front)
    front, back = front + tilt * (0 - well_t) * across, back + tilt * (length - well_t) * across
    along = (back - front) / np.linalg.norm(back - front)
    return front, along, square_to(along, across)


def add_step_wall(S):
    """Where the low column's opening reaches farther back than the high one's: let the band's straight
    line be the edge of the opening between the two back edges.

    The wedge on the low side of that line is added to the low column's opening; the tongue on its
    high side, behind the high column, becomes case again.
    """
    high, low = S['hi'], S['lo']
    high_point, high_dir, high_normal = back_edge(hull_openings[high])
    low_point, low_dir, _ = back_edge(hull_openings[low])
    low_reaches_behind = (low_point - high_point) @ high_normal > 0
    if low_reaches_behind and S['pull'] is not None:
        origin, along, across = band_line(S)

        def meet(point, direction):
            t = cross2(point - origin, direction) / cross2(along, direction)
            return origin + along * t

        start, end = meet(high_point, high_dir), meet(low_point, low_dir)
        old = column_openings[low]
        wedge = MultiPoint([*old.exterior.coords, tuple(start), tuple(end)]).convex_hull
        wedge = wedge.intersection(opening_half_plane(start, along, across))
        wedge = wedge.intersection(opening_half_plane(start, across, along))
        away = high_dir if high_dir @ across < 0 else -high_dir
        tongue = Polygon(
            [
                start,
                start + REACH * along,
                start + REACH * along + REACH * away,
                start + REACH * away,
            ]
        ).intersection(opening_half_plane(start, away, high_normal))
        new = orient(largest_polygon(unary_union([old, wedge]).difference(tongue)), 1.0)
        column_openings[low] = new
        step_wall_corners.append((start, tongue))
        step_walls.append(dict(kid='c%dr0' % high, pa=start, pb=end, u=along, s=across))


for S in STEPS:
    add_step_wall(S)

# ---------------------------------------------------------------- the innermost column's inner edge
# The edge between the main well and the shelf is one smooth curve instead of a straight edge per
# key. It is the straight line between its ends plus (y - y0)(y - y1)(c0 + c1 y): the flattest such
# curve that stays outside the keys' corners and never bends back.
# The curve is made of straight pieces of this length (longer than MIN_SEGMENT of stage 05).
C6_CHORD = setting('C6CHORD', 2.5)


def inner_run(corners):
    """Indices of the corners on the inner side."""
    n = len(corners)
    edges = np.roll(corners, -1, 0) - corners
    faces_inner = (edges[:, 1] / np.linalg.norm(edges, axis=1)) > 0.3
    starts = [i for i in range(n) if faces_inner[i] and not faces_inner[i - 1]]
    if len(starts) != 1:
        sys.exit('C6 FAIR RIM: c6 inner run not found (%d starts)' % len(starts))
    run = [starts[0]]
    while faces_inner[run[-1] % n]:
        run.append(run[-1] + 1)
    return [i % n for i in run]


def with_fair_inner_edge(hull):
    """The innermost column's opening with its inner edge, a run of short straight pieces, replaced by one
    smooth curve just outside it.

    The curve is x over y: the straight chord between the edge's ends plus a "bulge", a cubic that is
    0 at both ends and has two unknown numbers (c). A linear program picks the pair that bulges least
    on average, while the curve stays outside all the edge's corners and never bends inward.
    """
    corners = np.asarray(orient(hull, 1.0).exterior.coords[:-1])
    n = len(corners)
    run = inner_run(corners)
    edge = corners[run]
    (x0, y0), (x1, y1) = edge[0], edge[-1]
    middle = 0.5 * (y0 + y1)

    def chord_x(y):
        return x0 + (x1 - x0) * (y - y0) / (y1 - y0)

    def zero_at_ends(y):
        return (y - y0) * (y - y1)

    def bulge_terms(y):
        """What c[0] and c[1] are multiplied by; bulge = c[0] * first + c[1] * second."""
        return np.c_[zero_at_ends(y), zero_at_ends(y) * (y - middle)]

    def curvature_terms(y):
        """The same for the bulge's second derivative: negative where the curve bends outward."""
        return np.array([2.0, 6 * y - 2 * (y0 + y1) - 2 * middle])

    ys = np.linspace(y0, y1, 400)
    inner = edge[1:-1]
    # least bulge needed at each corner
    clearance = inner[:, 0] + 0.02 - chord_x(inner[:, 1])  # 0.02: the straight pieces cut the curve a little
    fit = linprog(
        bulge_terms(ys).mean(0),
        A_ub=np.r_[-bulge_terms(inner[:, 1]), [curvature_terms(y0)], [curvature_terms(y1)]],
        b_ub=np.r_[-clearance, 0.0, 0.0],
        bounds=[(None, None)] * 2,
    )
    if not fit.success:
        sys.exit('C6 FAIR RIM: LP failed: %s' % fit.message)
    c = fit.x

    def curve_x(y):
        return chord_x(y) + zero_at_ends(y) * (c[0] + c[1] * (y - middle))

    # cut the curve into chords of equal length
    travelled = np.r_[0, np.cumsum(np.hypot(np.diff(curve_x(ys)), np.diff(ys)))]
    n_chords = max(int(round(travelled[-1] / C6_CHORD)), 1)
    chord_y = np.interp(np.linspace(0, travelled[-1], n_chords + 1), travelled, ys)
    curve = np.c_[curve_x(chord_y), chord_y]
    curve[0], curve[-1] = edge[0], edge[-1]
    rest = corners[[(run[-1] + 1 + k) % n for k in range(n - len(run))]]
    fair = orient(Polygon(np.r_[curve, rest]), 1.0)
    if not (fair.is_valid and fair.buffer(1e-6).contains(hull)):
        sys.exit('C6 FAIR RIM: fair c6 hull invalid or not enclosing the column hull')
    return fair


straight_inner_opening = column_openings[INNER_COL]
column_openings[INNER_COL] = with_fair_inner_edge(straight_inner_opening)


# ---------------------------------------------------------------- the main well
SHARP_CORNER_ROUND = 0.15  # radius of a step wall's corner: EDGE_STEP (stage 07) can follow it


def is_inner_corner(region, point):
    """Whether a point is a concave corner of a region's outline: a vertex where the outline turns away from it."""
    points = np.asarray(orient(region, 1.0).exterior.coords[:-1])
    i = int(np.argmin(np.linalg.norm(points - point, axis=1)))
    before, after = points[i] - points[i - 1], points[(i + 1) % len(points)] - points[i]
    return bool(np.allclose(points[i], point) and cross2(before, after) < 0)


def build_main_opening(columns, cut=None):
    """The opening of the well, less a cut (the pinky bridge's strip). Its corners are rounded (round_poly), but at a
    step wall's corner what the round takes from the tongue of case behind it stays case, the corner rounded by
    SHARP_CORNER_ROUND, where the corner is an inner one: where a gap between the two columns ends at it, it sticks
    out, and is rounded as all such corners are. Only that corner's own piece of the round stays case: the tongue
    reaches on along the other columns' backs, whose corners are rounded as all others.
    """
    unrounded = unary_union(list(columns.values()))
    if unrounded.geom_type != 'Polygon':
        sys.exit('key_clearance is too small (%.2f): the key openings do not meet' % CAP_CLEARANCE)
    if cut is not None:
        unrounded = orient(largest_polygon(unrounded.difference(cut)), 1.0)
    shallow = round_shallow_bends(unrounded)
    taken = round_poly(shallow, CONVEX_ROUND, CONCAVE_ROUND).difference(shallow)  # what the round adds
    # the piece of it in each tongue at the tongue's corner
    corner_pieces = [
        min(getattr(piece, 'geoms', [piece]), key=Point(corner).distance)
        for corner, piece in ((corner, taken.intersection(tongue)) for corner, tongue in step_wall_corners)
        if is_inner_corner(unrounded, corner)
    ]
    return orient(round_poly(shallow, CONVEX_ROUND, CONCAVE_ROUND, corner_pieces, SHARP_CORNER_ROUND), 1.0)


# stages 05 and 06 work out heights on the straight edges
straight_inner_main_opening = build_main_opening({**column_openings, INNER_COL: straight_inner_opening})
main_opening = build_main_opening(column_openings)

# ---------------------------------------------------------------- the pinky bridge's outline
def pinky_bridge(arcs):
    """The bridge, seen from above (None: no bridge)."""
    r1 = pinky_caps(1).convex_hull
    bridge = strip = None
    if arcs:
        # it ends straight across each column, and from c0's end to c1's between their centres
        ends = [(arc['x'], arc['y_b']) for arc in reversed(arcs)]
        back = [(1e3, ends[0][1]), *ends, (-1e3, ends[-1][1])]
        band = Polygon([(-1e3, r1.bounds[3] - 1.0), (1e3, r1.bounds[3] - 1.0), *back]).difference(r1)
        c2 = np.array([KEY['c2r1']['M'][:2, 3], KEY['c2r0']['M'][:2, 3]])
        along = (c2[1] - c2[0]) / np.linalg.norm(c2[1] - c2[0])
        toward_c2 = np.array([along[1], -along[0]])
        c2_caps = unary_union([CAP_OUTLINES[i] for i in COLUMN_IDS[2]]).intersection(shapely.box(*band.bounds))
        reach = min((np.asarray(c2_caps.convex_hull.exterior.coords) - c2[0]) @ toward_c2)
        end = c2[0] + reach * toward_c2
        c2_side = Polygon(
            [end - 1e3 * along, end + 1e3 * along, end + 1e3 * (along + toward_c2), end - 1e3 * (along - toward_c2)]
        )
        strip = band.difference(c2_side)
        bridge = largest_polygon(strip.intersection(main_opening))
        gap = pinky_caps(0).distance(r1)
        print('pinky bridge: %.1f mm2, gap between the caps %.2f mm' % (bridge.area, gap), flush=True)
    return bridge, strip


# The bridge's outline comes from the opening. Then the opening is made again without the bridge's strip, so that its
# new corners are rounded, and the step walls' corners sharpened, as all others are.
PINKY_BRIDGE, pinky_strip = pinky_bridge(PINKY_ARCS)
if PINKY_BRIDGE is not None:
    straight_inner_main_opening = build_main_opening(
        {**column_openings, INNER_COL: straight_inner_opening}, pinky_strip
    )
    main_opening = build_main_opening(column_openings, pinky_strip)

# ---------------------------------------------------------------- the back of the number row
back_cap_points = np.array([p for i in NUMBER_ROW_IDS for p in CAP_OUTLINES[i].exterior.coords])
back_curve = np.polyfit(back_cap_points[:, 0], back_cap_points[:, 1], 2)
back_curve[-1] += max(back_cap_points[:, 1] - np.polyval(back_curve, back_cap_points[:, 0]))


def number_row_back_y(x):
    return np.polyval(back_curve, x)


number_row_x0, number_row_x1 = back_cap_points[:, 0].min(), back_cap_points[:, 0].max()
past_c1_x = CAP_OUTLINES['c2r0'].bounds[0] + setting('RAMPX', 3.0)

# ---------------------------------------------------------------- the thumbs
# However far out U2 is, the case has the same shape beside B (c5r3): U2 is moved toward B for the opening and the
# slope (thumb_slope.u2_beside_b).
slope_u2_frame, U2_EXTENSION = thumb_slope.u2_beside_b(KEY['c5r3']['M'], KEY['U2']['M'])
SLOPE_U2 = dict(KEY['U2'], M=slope_u2_frame)
near_outline = shapely.affinity.translate(CAP_OUTLINES['U2'], *(SLOPE_U2['M'] - KEY['U2']['M'])[:2, 3])
thumb_hull = case_keys.column_opening(
    [CAP_OUTLINES[i] for i in CAP_OUTLINES if i in THUMB_IDS] + [near_outline], MERGE_TOLERANCE
)
thumb_hull_opening = orient(round_poly(thumb_hull, CONVEX_ROUND, CONCAVE_ROUND), 1.0)

# ---------------------------------------------------------------- both joined
# Where the two openings come close, they become one: the gap is filled, with JOIN_ROUND as the
# radius of the corners.
JOIN_ROUND = setting('RJ', 4.0)
both = unary_union([main_opening, thumb_hull_opening])
closed = both.buffer(JOIN_ROUND, join_style=1, quad_segs=32).buffer(
    -JOIN_ROUND, join_style=1, quad_segs=32
)
fill = closed.difference(both)
join = unary_union(
    [
        q
        for q in getattr(fill, 'geoms', [fill])
        if q.area > 1e-3
        and q.distance(main_opening) < 1e-6
        and q.distance(thumb_hull_opening) < 1e-6
    ]
)
joined_opening = add_touching([main_opening, thumb_hull_opening], join)
thumb_opening = orient(largest_polygon(thumb_hull_opening.difference(main_opening)), 1.0)
if joined_opening.geom_type != 'Polygon':
    sys.exit('merged opening is not one polygon')
# without the island that can be left between them when the thumbs are further out
joined_opening = orient(Polygon(joined_opening.exterior), 1.0)

# ---------------------------------------------------------------- the boards' rooms
# Measured down from the top of a key's plate, the board is 5.0 mm below it. Under the 0.6 mm board
# are the switch's socket (1.85 mm), smaller parts, and the switch's pins (2.7 mm).
#
# A board needs space (its "room") for:
#   pieces      each key's piece of board, with its parts
#   bends       the strips that bend between two pieces (stage 02), and the places where two pieces meet
#   connectors  the cable connectors, and their solder joints on the other side
#   lips        ledges on the board's edge. Clips hold some of them (stage 14), and others lie in
#               pockets. Hooks also hold the thumb board's back edge (stage 14).
#
# Nothing is cut here. They are made this early so that stage 04 can check the controller against
# them as soon as it has its place.
BOARD_LIP_CLEARANCE = setting('LIP_REL', 0.1)  # clearance around a lip
POCKET_DROP = setting('POCKET_DROP', 3.0)  # a lip without a clip comes in from this far below
rooms_start = time.time()


# ---------------------------------------------------------------- pieces
def grown_island(kid):
    """A key's island and its parts, with clearance around it."""
    region = Polygon(BOARD_KEYS[kid]['island']).buffer(FLEX_CLEARANCE, join_style=2)
    return board_slab(
        kid, region, -BOARD_HALF - PARTS_DEPTH - FLEX_CLEARANCE, BOARD_HALF + FLEX_CLEARANCE
    )


piece_rooms, piece_solids = {}, []
for kid, piece in flat_pieces.items():
    piece_solids.append(board_slab(kid, piece_to_local(kid, piece), -BOARD_HALF, BOARD_HALF) + strip_halves(kid))
    piece_rooms[kid] = grown_board(kid, piece) + grown_island(kid)


# ---------------------------------------------------------------- bends
board_bends = []
piece_ids = list(flat_pieces)
for i, a in enumerate(piece_ids):
    for b in piece_ids[i + 1 :]:
        board_bends += [
            dict(a=a, b=b, m=bend_hull(a, b, contact), part=bend_hull(a, b, contact, grown=False))
            for contact in contacts(a, b)
        ]
board_bends += [
    dict(
        a=strip.key,
        b=strip.other,
        m=strip_bend_solid(strip, keys, FLEX_CLEARANCE),
        part=strip_bend_solid(strip, keys),
    )
    for strip, keys in BENT_STRIPS
]

# ---------------------------------------------------------------- connectors (listed above)
connector_rooms = [(c.name, c.kid, connector_room(c)) for c in connectors]


# ---------------------------------------------------------------- lips
class BoardLip:
    """A ledge on a board's edge.

    It has its own axes: o points out from the board's edge, n is at a right angle to the board, and
    a runs along the edge. The origin is the middle of the lip.
    """

    DEPTH = 2.0

    def __init__(self, lip, clip_gap, clip_side):
        self.kid, self.end = lip['key'], lip['end']
        self.name = '%s %s' % (self.kid, self.end)
        self.clip_top = -BOARD_HALF - clip_gap  # top of the clip's ledge, under the lip
        self.clip_side = clip_side  # how much wider the clip is than the lip, on each side
        layout = well_layout if self.kid in well_layout['keys'] else thumb_layout
        layout_matrix = np.asarray(layout['keys'][self.kid]['M'], float)
        corners = flat_to_local(BOARD_KEYS[self.kid]['pose'], lip['flat'])
        self.poly = Polygon(corners)

        out = np.linalg.inv(layout_matrix)[:3, :3] @ np.asarray(lip['out'], float)
        out = np.array([out[0], out[1], 0.0])
        out /= np.linalg.norm(out)
        centre = np.array([*np.asarray(self.poly.centroid.coords[0]), 0.0])
        offsets = np.c_[corners, np.zeros(len(corners))] - centre
        self.edge = float(max(offsets @ out))  # the lip's outer edge, along o
        self.length = float(np.ptp(offsets @ np.cross([0, 0, 1.0], out)))

        to_world = BOARD_KEYS[self.kid]['T']
        self.out, self.normal = to_world[:3, :3] @ out, to_world[:3, 2]
        self.centre = to_world[:3, :3] @ centre + to_world[:3, 3]
        self.frame = np.eye(4)
        self.frame[:3, 0], self.frame[:3, 1] = self.out, self.normal
        self.frame[:3, 2] = np.cross(self.out, self.normal)
        self.frame[:3, 3] = self.centre

    def box(self, grow, grow_along, drop):
        """The space around the lip, also extended down."""
        o0, o1 = self.edge - self.DEPTH - grow, self.edge + grow
        n0, n1 = -BOARD_HALF - grow - drop, BOARD_HALF + grow
        section = m3.CrossSection([np.array([(o0, n0), (o1, n0), (o1, n1), (o0, n1)])])
        solid = m3.Manifold.extrude(section, self.length + 2 * (grow + grow_along))
        start = -self.length / 2 - grow - grow_along
        return solid.translate([0, 0, start]).transform(self.frame[:3, :4])


def board_lips(well_lips, thumb_lips):
    return [BoardLip(lip, 0.12, 0.5) for lip in well_lips] + [
        BoardLip(lip, 0.2, 0.45) for lip in thumb_lips
    ]


def moved_right_lips(layout):
    """The lips of a mirrored right board, moved to where their keys are on the left board."""

    def moved(lip):
        left, right = BOARD_KEYS[lip['key']]['pose'], layout['keys'][lip['key']]['pose']
        return dict(lip, flat=local_to_flat(left, flat_to_local(right, lip['flat'])).tolist())

    return [moved(lip) for lip in layout['lips']]


def lies_on_left_lip(right_lip):
    return any(
        lip.name == right_lip.name and lip.poly.buffer(0.01).contains(right_lip.poly)
        for lip in left_lips
    )


def lip_clearance(lip):
    along = 0.4 if BOARD_KEYS[lip.kid]['board'] == 'thumb' else 0.0
    return lip.box(BOARD_LIP_CLEARANCE, along, 0.0 if lip.name in clip_lip_names else POCKET_DROP)


left_lips = board_lips(well_layout['lips'], thumb_layout['lips'])
# Some right lips are not where the left ones are. They get a space, but no clip.
extra_right_lips = []
if BOARD_UNION:
    right_lips = board_lips(
        moved_right_lips(right_well_layout), moved_right_lips(right_thumb_layout)
    )
    extra_right_lips = [lip for lip in right_lips if not lies_on_left_lip(lip)]
# all lips of the well board get a clip, and these of the thumb board
clip_lip_names = set(SETTINGS.get('TAB_THUMB', 'T3 front,N front').split(','))
clip_lip_names |= {lip.name for lip in left_lips if BOARD_KEYS[lip.kid]['board'] == 'well'}
lip_rooms = [lip_clearance(lip) for lip in left_lips + extra_right_lips]
print(
    'board union: %d mirrored right lips off their left twin: %s'
    % (len(extra_right_lips), ', '.join(lip.name for lip in extra_right_lips))
)


# ---------------------------------------------------------------- the whole clearance
def thumb_slide():
    """The space that the thumb board passes through when it goes in: it starts 1.5 mm too far back
    and slides forward onto its clips.
    """
    front_lips = [
        lip.out for lip in left_lips if lip.end == 'front' and lip.kid in ('T3', 'T2', 'N')
    ]
    forward = np.mean(front_lips, 0)
    forward /= np.linalg.norm(forward)
    steps = np.arange(0.25, 1.5 + 1e-9, 0.25)
    swept = [
        piece_rooms[kid].translate(list(-t * forward)) for kid in ('N', 'T2', 'T3') for t in steps
    ]
    return m3.Manifold.batch_boolean(swept, m3.OpType.Add)


def in_plan(kid, region, z):
    """The outline, seen from above, of a local polygon of a key at a local height."""
    to_world = BOARD_KEYS[kid]['T']

    def project(points):
        return (np.c_[points, np.full(len(points), z), np.ones(len(points))] @ to_world.T)[:, :2]

    return shapely.transform(region.buffer(FLEX_CLEARANCE, join_style=2), project)


thumb_slide_room = thumb_slide()
flex_room = m3.Manifold.batch_boolean(
    [
        *piece_rooms.values(),
        *(bend['m'] for bend in board_bends),
        *(room for *_, room in connector_rooms),
        *lip_rooms,
        thumb_slide_room,
    ],
    m3.OpType.Add,
)
all_boards = m3.Manifold.batch_boolean(piece_solids, m3.OpType.Add)
flex_plan = unary_union(
    [
        in_plan(kid, piece_to_local(kid, flat_pieces[kid]), BOARD_HALF + FLEX_CLEARANCE)
        for kid in flat_pieces
    ]
    + [
        in_plan(kid, Polygon(BOARD_KEYS[kid]['island']), -BOARD_HALF - PARTS_DEPTH - FLEX_CLEARANCE)
        for kid in flat_pieces
    ]
    + [Polygon(ring) for bend in board_bends for ring in bend['m'].project().to_polygons()]
)
print(
    'flex: %d pieces, %d bend hulls, %d connectors, %d lips (%d tabbed); clearance %.0f mm3, board'
    ' %.0f mm3; %.1fs'
    % (
        len(piece_rooms),
        len(board_bends),
        len(connector_rooms),
        len(left_lips + extra_right_lips),
        sum(lip.name in clip_lip_names for lip in left_lips),
        flex_room.volume(),
        all_boards.volume(),
        time.time() - rooms_start,
    )
)
