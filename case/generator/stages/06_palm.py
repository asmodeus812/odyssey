"""Stage 06: the palm rest's surface, the height of the whole rim, and the height of the outline.

The palm rest is a low hill of three soft slopes. They fall from its highest point, the apex, which
is near the main thumb key:
  ridge    the line at x = APEX_X, from the apex down to the front. Behind the apex it is level.
  pinky    the slope on the little finger's side of the ridge
  inner    the slope on the other side
The palm rolls down at its front and sides. Where the edge of the thumb opening stands higher than
the palm, that extra height fades out toward the front. With default settings that is all. The three
height settings then move the apex, the front and the front pinky corner up or down from there, and
the slope setting tilts the inner side.

The deck is the surface around the thumb keys: the higher of shelf and palm, blended. The palm's own rules take the
shelf where the default case has it, and the back of the palm from fixed places, so that the key well never moves the
palm.

The rim is the edge of the main well and the thumb opening together. It takes the height of the lip
(stage 05) along the main well. In front of the thumbs it stands rim_thumb above their plates, behind
them at least that. Where the two openings face each other, it dips to the level of the keys.

The flank is the strip of the top beside the thumbs. It is one straight slope that runs out into the
palm.

Without the inner column (inner_column = false), the shelf is not the one stage 05 lays from the keys:
it slopes up from the flank's top behind the upper thumbs, just steep enough to stay on or above the
T column's inner lip.

Last, the left and right sides are raised to RIM_SIDES as smooth curves, and the shelf is tilted up to match. In front
of the Q row the pinky side follows the outer column's keys, as high above each as beside the Q row's. The lip
in front of the bottom row is raised to RIM_FRONT, and runs onto the thumbs' lip as one curve. Behind the thumbs the
edge becomes one arch.

The fill is the part of the palm in front of the thumbs. The rules above all meet there, and adding
them up would make it bumpy. So it is instead the smoothest surface that joins what is around it.

Takes:    the outline (04); the openings; the lip rings, the shelf and the palm's peak (05).
Provides: rim_points, rim_z, rim_tree  the rim: points every rim_step, heights, search tree
          front_rise_z                 how much of rim_z is the front's rise (FRONT_RISE)
          on_main_edge                 which of them are on the main well's own edge
          thumb_share                  how much of each rim point's height is the thumbs' lip's: 0 on the main well's
                                       lip, 1 on the thumbs', blended between
          main_segments                the segments of the main well's ring, with its front corners
                                       lifted onto the palm
          outline_points, outline_z    points along the outline, and the top's height there
          palm_outline_z               the same as if the pinky side's edge went on straight from the palm rest
          palm_height(x, y)            the palm's height
          SHELF_PLANE                  the shelf's plane, raised beside high upper thumb keys, now with the tilt of the
                                       raised sides
          palm_spots                   x, y of the three points whose heights are settings
          CREST_Y, crest_y_at(x)       y of the palm's crest (global / local ahead of protruding outer keys)
          FACING_Y                     the main well's lip faces the palm in front of this y
          plate_edge_z(key, p)         height of the nearest point on a key's 18 x 18u switch plate
          slope_end_y                  y where the slope in front of the thumbs ends on the palm rest
          thumb_corner                 the thumbs' front corner outside N, before it is rounded
          corner_cap                   the outline of N's opening there (CORNER_KEY)
          thumb_corner_fall            how steeply the slope may leave the thumbs' lip round that corner, at each
                                       rim point
          thumb_round_share            how much of its round the thumbs' lip has in front of the thumbs and beside N, at
                                       each rim point; the rest of its depth is the slope's
          fill_region                  plan of the inner front
          c6_back_corner_x             x of the inner back corner of c6r0
          soft_min, soft_minimum       a minimum with a rounded crease: by width / by height
          smoothstep                   helper
"""

from scipy.interpolate import BPoly, BSpline, CubicHermiteSpline, CubicSpline
from scipy.optimize import brentq, nnls

# ---- the finished palm's heights (the settings). The apex is measured from the edge of the thumb opening in front of
# it (apex_height). The front heights are from the desk with the keys not lifted, so they rise with the keys by
# KEY_LIFT (stage 00).
APEX_ABOVE_EDGE = setting('PALM_ZA', 1.4)  # near the apex
PALM_FRONT_HEIGHT = setting('PALM_ZFT', 28.7) + KEY_LIFT  # at the front end of the ridge
PALM_PINKY_HEIGHT = setting('PALM_ZLOW', 20.4) + KEY_LIFT  # at the front pinky corner (palm_side_x)
PALM_INNER_SLOPE = setting('PALM_IN', 8)  # degrees: how steeply it falls to the inner side

# ---- the palm triangle, before the thumbs' edge raises it: heights in mm, angles in degrees
DEFAULT_APEX_OFFSET = -9.5
APEX_OFFSET = setting('PALM_DX', DEFAULT_APEX_OFFSET)
APEX_X = peak_x + APEX_OFFSET  # the apex: x,
CREST_Y = peak_y  # y, anchored to the thumbs
CREST_TRANSITION = setting('PEXTW', 32.0)  # horizontal width over which local crest_y returns to peak_y
APEX_Z = 30.0 + KEY_LIFT  # and height
CREST_ROUND = setting('PALM_CRW', 8)  # length of the round where the level crest starts to fall
RIDGE_CROWN = setting('PALM_CROWN', 0.5)  # how much the ridge bulges halfway down
FRONT_PINKY_Z = 11.5 + KEY_LIFT  # height near the front pinky corner
RIDGE_FRONT_Z = 18.0 + KEY_LIFT  # height at the front end of the ridge
INNER_FALL = np.tan(np.radians(10))
PINKY_BACK_Z = setting('PALM_ZB0', 27.4) + KEY_LIFT  # the line across the palm's back, on the pinky side: its height at the start,
KNEE_X = setting('PALM_XK', -30)  # the x where it gets steeper,
KNEE_ROUND = setting('PALM_KRW', 15)  # the length of the round there,
BACK_RISE = np.tan(np.radians(setting('PALM_SXB', 1.5)))  # and its slope before that
RIDGE_ROUND = setting('PRW', 20)
SLOPE_FADE = setting('PALM_INF', 40.0)  # palm_inner_slope counts fully from this distance to the thumbs' edge
EDGE_ROLL_WIDTH = setting('PROLLW', 12)  # how far the palm's edges roll down, and over what width
EDGE_ROLL_DROP = setting('PROLLD', 3)
# the extra height in front of the thumbs: how steeply it fades, and the round where it ends
EXCESS_FALL = np.tan(np.radians(setting('PTSL', 4.5)))
EXCESS_ROUND = setting('PTK', 2.0)
# The thumbs' edge stands at least RIM_THUMBS above their plates (stage 05). The palm's own rules (its raise in front of
# the thumbs, the apex, the flank) take the thumbs' edge as standing PALM_THUMB_EDGE above them, whatever rim_thumb is:
# rim_thumb changes the lip, and the free top between the lip and the palm takes up the difference (stage 07).
PALM_THUMB_EDGE = setting('DECKMIN', 1.5)

# The palm's slope on the pinky side is laid from these fixed places, so that the palm does not move with the pinky
# columns: where a case with 1u caps on the outer column has its pinky side and the main well's front corner. Where the
# columns put the case's side further out, the slope runs on to there; a narrower case (without the outer column) has
# its slope laid from its own side.
PALM_SIDE_X, PALM_WELL_X = -85.56, -74.57
palm_side_x = max(pinky_side_x, PALM_SIDE_X)
past_palm_side = palm_side_x - pinky_side_x  # how much further out the case's side is
# These heights are 3 mm inside the front and that side.
anchor_x, anchor_y = palm_side_x + 3, palm_front_y + 3
palm_depth = CREST_Y - anchor_y
anchor_z = FRONT_PINKY_Z + EDGE_ROLL_DROP * (1 - 3 / EDGE_ROLL_WIDTH) ** 2  # without the roll at the edge
# The main well's lip faces the palm in front of this y: anchored to peak_y so middle columns still face the palm
FACING_Y = max(peak_y + 2, main_opening.bounds[1] + 1)
# slope of the line across the palm's back after KNEE_X
knee_rise = (APEX_Z - (PINKY_BACK_Z + BACK_RISE * (KNEE_X - PALM_WELL_X))) / (APEX_X - KNEE_X)
front_rise = (RIDGE_FRONT_Z - anchor_z) / (APEX_X - anchor_x)


# ---------------------------------------------------------------- helpers
def smoothstep(t):
    """A smooth curve from 0 to 1 for t from 0 to 1, flat at both ends."""
    return t * t * (3 - 2 * t)


def soft_min(a, b, width):
    """Minimum of a and b, rounded where they differ by less than width."""
    overlap = np.maximum(width - np.abs(a - b), 0) / width
    return np.minimum(a, b) - overlap * overlap * width / 4


def soft_minimum(a, b, height):
    """The smaller of a and b, with a smooth change from one to the other."""
    return a - hinge(a - b, height / 2)


def crest_y_at(x):
    """Y where the palm's level crest begins to fall: peak_y across middle columns and thumbs, smoothly advancing by
    front_extend in front of protruding tall outer keys (x <= front_extend_x) so they keep a full rounded crest
    without flattening the S-curve or moving the apex."""
    x = np.asarray(x, float)
    if front_extend <= 1e-6 or front_extend_x is None:
        return np.full_like(x, CREST_Y, dtype=float)
    width = max(min(CREST_TRANSITION, APEX_X - 6.0 - front_extend_x), 6.0)
    share = 1.0 - smoothstep(np.clip((x - front_extend_x) / width, 0.0, 1.0))
    return CREST_Y - front_extend * share


# ---------------------------------------------------------------- palm and deck
def palm_triangle(x, y):
    """Height of the palm's hill alone: the three slopes, without the rules at its edges."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    cy = crest_y_at(x)
    # 0 at the crest, 1 at the front
    forward = hinge(cy - y, CREST_ROUND / 2) / (cy - anchor_y)
    crown = RIDGE_CROWN * 4 * forward * (1 - forward)
    back_line = (
        PINKY_BACK_Z
        + BACK_RISE * (x - PALM_WELL_X)
        + (knee_rise - BACK_RISE) * hinge(x - KNEE_X, KNEE_ROUND / 2)
    )
    front_line = anchor_z + (RIDGE_FRONT_Z - anchor_z) * (x - anchor_x) / (APEX_X - anchor_x)
    pinky = back_line + (front_line - back_line) * forward + crown
    inner = APEX_Z + (RIDGE_FRONT_Z - APEX_Z) * forward + crown - INNER_FALL * (x - APEX_X)
    round_height = RIDGE_ROUND * (0.5 * (knee_rise + front_rise) + INNER_FALL)
    return soft_minimum(pinky, inner, round_height)


def thumb_rim_excess(x, y):
    """How much the palm is raised in front of the thumbs, to meet the edge of their opening.

    With the apex far to the inner side, the edge needs more raise at its two ends than in between. The raises of both
    parts then meet in a valley. It is rounded, as much as it can be without raising the edge's end.
    """
    excess = front_rim_z - palm_triangle(*front_rim.T)

    def raise_of(part, px, py):
        raised = np.full(len(px), -1e9)
        chunk = 4000
        for i in range(0, len(px), chunk):
            near = slice(i, i + chunk)
            distance = np.hypot(px[near, None] - front_rim[None, part, 0], py[near, None] - front_rim[None, part, 1])
            raised[near] = (excess[None, part] - EXCESS_FALL * distance).max(1)
        return raised

    pinky_part = front_rim[:, 0] <= front_rim[np.argmin(excess), 0]
    inner_part = ~pinky_part
    end = front_rim[pinky_part][np.argmax(excess[pinky_part])][None]
    valley = float((raise_of(pinky_part, *end.T) - raise_of(inner_part, *end.T))[0])
    if valley > 0:
        raised = raise_of(pinky_part, x, y)
        raised = raised + hinge(raise_of(inner_part, x, y) - raised, valley)
    else:
        raised = raise_of(slice(None), x, y)
    return hinge(raised, EXCESS_ROUND / 2)


def edge_roll(x, y):
    """How far the palm rolls down at its front and sides."""
    distance = shapely.distance(case_outline.exterior, shapely.points(x, y))
    t = np.clip(1 - distance / EDGE_ROLL_WIDTH, 0, 1)
    fade = smoothstep(np.clip((crest_y_at(x) - y) / 6.0, 0, 1))
    return EDGE_ROLL_DROP * t * t * fade


def fill_edge_roll(x, y):
    """The same for the fill."""
    g = np.clip((flank_front_y - np.asarray(y, float)) / FILL_ROLL_FADE, 0, 1)
    return edge_roll(x, y) * g * g * (3 - 2 * g)


def palm_height(x, y, plain=False):
    """The palm's height. plain: without the flank and the fill."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    shape = np.shape(x * y)
    x, y = np.broadcast_to(x, shape).ravel(), np.broadcast_to(y, shape).ravel()
    roll_drop = edge_roll(x, y)
    z = palm_triangle(x, y) + thumb_rim_excess(x, y) + palm_change(x, y) - roll_drop
    if not plain:
        z = flank(np.c_[x, y], z)
        share = fill_share(x, y)
        k = share > 0
        if k.any():
            fill = fill_spline.ev(y[k], x[k]) - fill_edge_roll(x[k], y[k])
            z[k] = z[k] + share[k] * (fill - z[k])
    return z.reshape(shape)


def higher_blended(a, b):
    """The higher of two heights, blended."""
    top = np.maximum(a, b)
    return top + DECK_BLEND * np.log(np.exp((a - top) / DECK_BLEND) + np.exp((b - top) / DECK_BLEND))


def deck(x, y):
    """The height of the surface around the thumbs: the higher of shelf and palm, blended."""
    return higher_blended(shelf(x, y), palm_triangle(x, y))


def palm_deck(x, y):
    """The deck as the palm's own rules take it: on the palm's shelf (palm_shelf), not the key well's."""
    return higher_blended(palm_shelf(x, y), palm_triangle(x, y))


# ---------------------------------------------------------------- the thumbs' edge
PLATE_BLEND_POWER = setting('JPOW', 4.0)


def blended_plate(points, keys):
    """The plate of some keys at plan points: their plates averaged, each weighted by how near its cap is, as
    (1 + distance) ** -PLATE_BLEND_POWER. Beside a key that is its own plate; between two keys it passes from one to
    the other without a step. With the distance to the nearest of the caps.
    """
    xy = shapely.points(points[:, 0], points[:, 1])
    distance = np.array([shapely.distance(CAP_OUTLINES[key['id']], xy) for key in keys])
    # an edge may be this far off and still be next to the key
    distance = np.maximum(distance - MERGE_TOLERANCE, 0)
    plates = np.array([plate_z(key, points.T) for key in keys])
    weight = (1 + distance) ** -PLATE_BLEND_POWER
    return (weight * plates).sum(0) / weight.sum(0), distance.min(0)


def thumb_plate(points):
    """The thumb keys' plate at plan points (blended_plate), as the palm and the deck take it."""
    return blended_plate(np.atleast_2d(np.asarray(points, float)), THUMB_KEYS)[0]


RIM_PLATE_BLEND = setting('JBLEND', 2.8)  # how far a thumb key's plate reaches along the rim past its cap
RIM_PLATE_TAIL = 1e-3  # the far reach, for rim points away from all thumb keys: this much of blended_plate's weight
RIM_PLATE_SMOOTH = setting('RPSM', 4.0)  # a key's share of the rim passes to the next over this (gaussian sigma, mm)


def rim_thumb_plate(points, step):
    """The thumb keys' plate under the thumbs' rim, only the rim's (points: the whole rim, in order, step apart). Each
    key's own plate, as a plane, weighted by the key's share of the rim. Its share is exp(-(distance / RIM_PLATE_BLEND)
    ** 2) to its cap, plus RIM_PLATE_TAIL * (1 + distance) ** -PLATE_BLEND_POWER, as a share of all keys', smoothed
    along the rim over RIM_PLATE_SMOOTH. So beside a key the rim is on that key's plate, exactly, also where the rim
    curves; between two keys it passes from one plate to the next as one smooth curve, over about a key's width
    instead of the gap between the caps. The palm keeps thumb_plate.
    """
    points = np.atleast_2d(np.asarray(points, float))
    xy = shapely.points(points[:, 0], points[:, 1])
    distance = np.array([shapely.distance(CAP_OUTLINES[key['id']], xy) for key in THUMB_KEYS])
    plates = np.array([plate_z(key, points.T) for key in THUMB_KEYS])
    weight = np.exp(-((distance / RIM_PLATE_BLEND) ** 2)) + RIM_PLATE_TAIL * (1 + distance) ** -PLATE_BLEND_POWER
    share = gaussian_filter1d(weight / weight.sum(0), RIM_PLATE_SMOOTH / step, axis=1, mode='wrap')
    return (share * plates).sum(0) / share.sum(0)


def thumb_cap_limit(points):
    """The highest that the deck (or the palm, the flank) carries the edge beside the thumbs' keycaps."""
    plates = []
    for p in points:
        beside = [
            key
            for key in THUMB_KEYS
            if CAP_OUTLINES[key['id']].distance(Point(p)) < BESIDE_DISTANCE
        ]
        plates.append(min(plate_z(key, p) for key in beside or [nearest(THUMB_KEYS, p)]))
    return np.array(plates) + CAP_SKIRT - DECK_SKIRT_GAP


def thumb_edge_height(points, least, plate=thumb_plate, surface=deck):
    """The thumbs' edge: least above the nearest thumb plate, or the deck where that is higher, as far as the deck goes
    below the keycaps (thumb_cap_limit). The edge is the opening's, outside each cap's outline by key_clearance
    (case_keys.cap_outline), so a cap never comes down on it, at any height: least always holds. plate: the thumb
    plates under the edge, the palm's (thumb_plate) or the rim's (rim_thumb_plate); surface: the deck, or the palm's
    (palm_deck).
    """
    z = np.minimum(surface(points[:, 0], points[:, 1]), thumb_cap_limit(points))
    return np.maximum(z, plate(points) + least)


# ---------------------------------------------------------------- the rim, and the shelf beside the thumbs
def points_along(line):
    n = int(np.ceil(line.length / LIP_SAMPLING))
    points = shapely.line_interpolate_point(line, np.arange(n) * line.length / n)
    return shapely.get_coordinates(points), line.length / n


rim_points, rim_step = points_along(joined_opening.exterior)
rim_tree = cKDTree(rim_points)
ring_points = shapely.points(rim_points[:, 0], rim_points[:, 1])
on_main_edge = shapely.distance(main_opening.exterior, ring_points) < 0.02
# The thumb flank (below) starts at the back of the thumbs' outer edge, at least FLANK_ROUND / 2 above the least
# height of that edge. Starting more than FLANK_ABOVE_SHELF above the shelf, it would leave a trough at the shelf's
# front edge. Upper thumb keys that high above the shelf raise the shelf instead.
FLANK_ROUND = setting('FLK', 1.0)  # round where the flank rises above the surface around it
FLANK_ABOVE_SHELF = 4.0
# the thumbs' outer edge: p @ thumb_side_normal
outer_edge = float(max(np.asarray(thumb_opening.exterior.coords) @ thumb_side_normal))
edge_points = rim_points[(rim_points @ thumb_side_normal > outer_edge - 1.0) & ~on_main_edge]
flank_front_y, flank_back_y = edge_points[:, 1].min(), edge_points[:, 1].max()
edge_floor = thumb_plate(edge_points) + PALM_THUMB_EDGE  # the palm's, as the flank is part of it
forward = flank_back_y - edge_points[:, 1]


def lowest_flank_top(slope):
    """The lowest start from which a flank of this slope stays above the least height of the edge."""
    k = forward > 1.0
    return float(np.max(edge_floor[k] + FLANK_ROUND / 2 + slope * forward[k]))


flank_back_x = (outer_edge - flank_back_y * thumb_side_normal[1]) / thumb_side_normal[0]
# The flank's top is at most FLANK_CAP_GAP below the keycaps at its back (thumb_cap_limit).
FLANK_CAP_GAP = setting('FLANKM', 0.3)
edge_cap_limit = thumb_cap_limit(edge_points)
back_cap_limit = float(edge_cap_limit[np.argmax(edge_points[:, 1])])


# The palm's own rules take the shelf where the default case has it: through the flank's top at its back, as
# 1.4.2's shelf_from_flank laid it, rising PALM_SHELF_SLOPE toward the back. Only the thumbs place it, so neither the
# [well] settings nor the inner column move the palm.
PALM_SHELF_SLOPE = 0.193526917
G_PLATE_CLIMB = setting('TCLIMB', 16.346)  # pre-tilt shelf height above G's inner plate edge (1.4.2's)
MIN_SHELF_SLOPE = np.tan(np.radians(setting('SHMIN', 9.5)))  # gentlest pre-tilt shelf slope (~7.6 deg post-tilt)
SHELF_COL_SHARE = setting('SHCOL', 0.65)  # share of the T column (vs the thumbs' flank) in placing the shelf height
SHELF_SLOPE_EASE = setting('SHSEASE', 0.25)  # how much the slope eases toward 5 when 5 sits lower than 1.4.2's plane


def shelf_from_flank():
    """Without the inner column: one flat shelf plane balancing the thumbs' flank and the T column. At 1.4.2's slope
    (PALM_SHELF_SLOPE) both place the shelf at the same height on 1.4.2; when the T column sits higher or lower than
    the thumbs, the plane's front at the flank shifts by SHELF_COL_SHARE of that offset. From that front pivot the
    slope tilts steeper if 5's back corner requires it, or eases by SHELF_SLOPE_EASE toward 5 when 5 sits low, clamped
    above MIN_SHELF_SLOPE so the shelf keeps a sleek upward sweep.
    """
    proud = setting('SHELFPROUD', 0.0)
    front_z = back_cap_limit - FLANK_CAP_GAP
    front_y = float(levelling_y(flank_back_y))
    g_in = key_to_world(KEY['c%dr2' % INNER_COL], np.array([[9.0, 0.0, 0.0]]))[0]
    gx, gy, gz_col = float(g_in[0]) + 15.0, float(levelling_y(g_in[1])), float(g_in[2]) + G_PLATE_CLIMB
    gz_flank = front_z + SHELF_SLOPE_X * (gx - flank_back_x) + PALM_SHELF_SLOPE * (gy - front_y)
    front_eff = front_z + SHELF_COL_SHARE * (gz_col - gz_flank)
    slopes = [
        (z - proud - front_eff - SHELF_SLOPE_X * (p[0] - flank_back_x)) / (float(levelling_y(p[1])) - front_y)
        for p, z in c6_lip_points
        if local_y(KEY[INNER_FRONT], p) > 0 and levelling_y(p[1]) > front_y
    ]
    slope_5 = max(slopes, default=PALM_SHELF_SLOPE)
    if slope_5 >= PALM_SHELF_SLOPE:
        slope = slope_5
    else:
        slope = max(PALM_SHELF_SLOPE + SHELF_SLOPE_EASE * (slope_5 - PALM_SHELF_SLOPE), MIN_SHELF_SLOPE)
    z0_front = front_eff - SHELF_SLOPE_X * flank_back_x - slope * front_y
    z0_clear = max(
        z - proud - SHELF_SLOPE_X * p[0] - slope * float(levelling_y(p[1]))
        for p, z in c6_lip_points
        if local_y(KEY[INNER_FRONT], p) > 0
    )
    return np.array([max(z0_front, z0_clear), SHELF_SLOPE_X, slope])


def palm_shelf(x, y):
    """The shelf's height as the palm takes it."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    return back_cap_limit - FLANK_CAP_GAP + SHELF_SLOPE_X * (x - flank_back_x) + PALM_SHELF_SLOPE * (y - flank_back_y)


if not INNER_COLUMN:
    SHELF_PLANE = shelf_from_flank()
    SHELF_SLOPE_Y = float(SHELF_PLANE[2])
    print('without the inner column, the shelf slopes %.1f deg' % np.degrees(np.arctan(SHELF_SLOPE_Y)), flush=True)
shelf_raise = lowest_flank_top(0) - FLANK_ABOVE_SHELF - float(shelf(flank_back_x, flank_back_y))
if shelf_raise > 0:
    print('the upper thumb keys stand high beside the display shelf: the shelf is raised %.1f mm' % shelf_raise)
    SHELF_PLANE = SHELF_PLANE + np.array([shelf_raise, 0, 0])


# ---------------------------------------------------------------- the main well's lip
def lifted_onto_palm(p, z):
    """A corner's height, raised to the palm if it is in front of the little finger's columns."""
    in_front_of_pinky = p[1] < FACING_Y and p[0] < KNEE_X
    return max(z, float(palm_triangle(*p))) if in_front_of_pinky else z


main_lip_points, main_lip_z, main_lip_segment, main_segments, _ = build_ring(
    main_opening, True, change_corner=lifted_onto_palm
)
check_segments(main_segments, True)

# The rules of stage 05 would make c6's inner lip rise in stairs and meet the back lip in a peak.
# Instead its height is one smooth curve, as close to those rules as it can be. Its meeting with the
# back lip is rounded.
C6_KNOT_SPACING = setting('C6ZKNOT', 20.0)  # spacing of the curve's knots
C6_CORNER_ROUND = setting('C6ZRND', 3.5)  # depth of the round at the back corner


def fit_fair_curve(s, z, slope0, slope1):
    """A smooth curve (cubic spline) through the points' ends and near the rest, with these slopes.
    """
    length = s[-1]
    spans = max(int(round(length / C6_KNOT_SPACING)), 1)
    knots = np.r_[[0.0] * 4, np.linspace(0, length, spans + 1)[1:-1], [length] * 4]
    basis = BSpline.design_matrix(s, knots, 3).toarray()
    n = basis.shape[1]
    unit_vectors = np.eye(n)
    conditions = ((0.0, 0), (0.0, 1), (length, 0), (length, 1))  # (position, derivative)
    constraints = np.array(
        [
            [BSpline(knots, unit_vectors[i], 3)(position, nu) for i in range(n)]
            for position, nu in conditions
        ]
    )
    system = np.block([[2 * basis.T @ basis, constraints.T], [constraints, np.zeros((4, 4))]])
    target = np.r_[2 * basis.T @ z, z[0], slope0, z[-1], slope1]
    return BSpline(knots, np.linalg.solve(system, target)[:n], 3)


def cubic_soft_min(a, b, width):
    overlap = np.maximum(width - np.abs(a - b), 0) / width
    return np.minimum(a, b) - overlap**3 * width / 6


def fair_c6_lip(heights):
    """The main lip's heights, with the smooth curve along c6."""
    n_segments = len(main_segments)
    # the run: c6's inner segments; before and behind it, the front and the back lip
    run = [j for j, s in enumerate(main_segments) if INNER_COL in s['own'] and s['normal'][0] > 0.3]
    before, behind = (run[0] - 1) % n_segments, (run[-1] + 1) % n_segments

    def point_ranges(segments):
        """The first and last point of each of the four parts: the front lip, the run's ends and the back lip."""
        ends = [np.nonzero(segments == j)[0][[0, -1]] for j in (before, run[0], run[-1], behind)]
        return int(ends[0][0]), int(ends[1][0]), int(ends[2][1]), int(ends[3][0]), int(ends[3][1])

    # The ring starts at one of its points. If the part changed here runs over that start, it is counted from the
    # point after the back lip instead, and turned back at the end.
    front_start, start, end, back_start, back_end = point_ranges(main_lip_segment)
    in_order = front_start < start < end < back_start < back_end
    shift = 0 if in_order else (back_end + 1) % len(main_lip_points)
    points, segments, z = (np.roll(a, -shift, axis=0) for a in (main_lip_points, main_lip_segment, heights))
    front_start, start, end, back_start, back_end = point_ranges(segments)
    if not front_start < start < end < back_start < back_end:
        sys.exit('C6 FAIR RIM: c6 run wraps the ring start')
    # travelled: distance along the lip of each of its points
    travelled = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]

    # start from the heights that the rules give for the opening as it was, at the nearest points
    rule_points, rule_z, *_ = build_hull_ring(change_corner=lifted_onto_palm)
    changed = slice(front_start, back_end + 1)
    z[changed] = rule_z[cKDTree(rule_points).query(points[changed])[1]]

    # a smooth curve along the run, which leaves it at both ends as steep as the run did
    one_mm = int(1.0 / LIP_SAMPLING)
    s, run_z = travelled[start : end + 1] - travelled[start], z[start : end + 1]
    length = s[-1]
    slope0 = float(np.median(np.gradient(run_z[:one_mm], s[:one_mm])))
    slope1 = float(np.median(np.gradient(run_z[-one_mm:], s[-one_mm:])))
    curve = fit_fair_curve(s, run_z, slope0, slope1)

    # extend the curve past the corner, and the back lip the other way, to round where they cross
    ring_s = travelled[start : back_end + 1]
    t = ring_s - travelled[start]
    end_z, end_slope = float(curve(length)), float(curve(length, 1))
    inner_line = np.where(
        t <= length, curve(np.minimum(t, length)), end_z + end_slope * (t - length)
    )
    back_s = travelled[back_start]
    corner = slice(back_start, back_start + one_mm)
    back_slope = float(np.median(np.gradient(z[corner], travelled[corner])))
    back_line = np.where(
        ring_s < back_s, z[back_start] + back_slope * (ring_s - back_s), z[start : back_end + 1]
    )
    # the round ends where the lines are far enough apart
    parted = np.nonzero((ring_s > back_s) & (inner_line - back_line > C6_CORNER_ROUND))[0]
    if not len(parted):
        sys.exit('C6 FAIR RIM: back corner round does not end on the back edge')
    count = int(parted[0])
    faired = slice(start, start + count)
    old = z[faired].copy()
    shelf_z = shelf(points[faired, 0], points[faired, 1])
    new = cubic_soft_min(inner_line, back_line, C6_CORNER_ROUND)[:count]
    new = np.minimum(new, np.maximum(shelf_z, old))  # not above the shelf, unless it was before
    z[faired] = new
    return np.roll(z, shift)


main_lip_z = fair_c6_lip(main_lip_z)


# ---------------------------------------------------------------- the rim of the joined opening
# The two openings are now one. Near where they join, the heights of the main lip and of the deck
# blend, depending on how far a point is from each opening.
JOIN_FADE = setting('JFADE', 12.0)


on_thumb_edge = ~on_main_edge & (shapely.distance(thumb_opening.exterior, ring_points) < 0.02)
# the front of the thumbs' lip: the straight edge in front of T3, T2 and N
to_front = rim_points @ thumb_side_dir - float((shapely.get_coordinates(thumb_opening.exterior) @ thumb_side_dir).min())
on_thumb_front = on_thumb_edge & (to_front < 0.02)
on_new_edge = ~on_main_edge & ~on_thumb_edge
to_hull, to_well = shapely.distance(thumb_hull_opening, ring_points), shapely.distance(
    main_opening, ring_points
)
thumb_share = smoothstep(np.clip(0.5 + (to_well - to_hull) / (2 * JOIN_FADE), 0, 1))
blended = (thumb_share > 0) & (thumb_share < 1)


def main_rim_heights(thumb_z):
    """The main lip's height, extended to the thumbs' edges: from the nearest main lip point, it
    follows the tilt of the nearest main key, but stays below the deck.
    """
    z = main_lip_z[cKDTree(main_lip_points).query(rim_points)[1]]
    nearest_main = np.nonzero(on_main_edge)[0][
        cKDTree(rim_points[on_main_edge]).query(rim_points)[1]
    ]
    off_edge = np.nonzero(~on_main_edge & (thumb_share < 1))[0]
    main_keys = [KEY[i] for i in MAIN_IDS]
    for j in off_edge:
        key, foot = nearest(main_keys, rim_points[j]), nearest_main[j]
        z[j] = plate_z(key, rim_points[j]) + (z[foot] - plate_z(key, rim_points[foot]))
    limit = np.where(thumb_share[off_edge] > 0, thumb_z[off_edge], np.inf)
    z[off_edge] = np.minimum(z[off_edge], limit)
    return z


on_thumbs = thumb_share > 0
thumb_plates = np.zeros(len(rim_points))
# The rim's plate passes from key to key along the rim as one smooth curve (rim_thumb_plate): the keys' plates are
# planes with their own slopes along the rim, so if the rim passed from one to the next within the gap between two caps,
# the lip would bend at each junction.
rim_plate_along = rim_thumb_plate(rim_points, rim_step)
thumb_plates[on_thumbs] = rim_plate_along[on_thumbs]
thumb_z = np.zeros(len(rim_points))
thumb_z[on_thumbs] = thumb_edge_height(rim_points[on_thumbs], RIM_THUMBS, lambda points: rim_plate_along[on_thumbs])
# The deck lies behind and beside the thumbs. In front of them is the palm rest, so there the lip's height comes from
# the keys alone: the shelf's plane, carried on to there, would lift it between T3 and T2.
thumb_z[on_thumb_front] = rim_plate_along[on_thumb_front] + RIM_THUMBS
main_z = main_rim_heights(thumb_z)
rim_z_by_rule = main_z + thumb_share * (thumb_z - main_z)
# the least height of the thumbs' edge, blended the same way
floor_z = thumb_plates[blended] + RIM_THUMBS
rim_z_by_rule[blended] += thumb_share[blended] * np.maximum(floor_z - rim_z_by_rule[blended], 0)


# ---------------------------------------------------------------- the rim between the openings
# Where the two openings are less than DIP_HOLD apart, the rim dips to the level of the keys. At
# both ends of the dip, a ramp leads back up.
DIP_HOLD = setting('JHOLD', 15.0)
DIP_RAMP = setting('JRAMP', 8.0)  # length of the ramp
DIP_RAMP_ROUND = setting('JRND', 0.25)  # share of the ramp that is rounded, at each end


def ramp_down(t):
    """Goes from 1 at t = 0 to 0 at t = 1, with rounded ends."""
    t = np.clip(t, 0, 1)
    c = 1.0 / (2 * DIP_RAMP_ROUND * (1 - DIP_RAMP_ROUND))
    straight = (t - DIP_RAMP_ROUND / 2) / (1 - DIP_RAMP_ROUND)
    return 1 - np.where(
        t < DIP_RAMP_ROUND,
        c * t * t,
        np.where(t > 1 - DIP_RAMP_ROUND, 1 - c * (1 - t) ** 2, straight),
    )


def key_plane(points):
    """The level of the keys around a point.

    That is the average plate of the near main keys, or of the near thumb keys: the lower one close
    to the keys, the higher one farther away.
    """
    main_plane, to_main = blended_plate(points, [KEY[i] for i in MAIN_IDS])
    thumb_plane, to_thumbs = blended_plate(points, THUMB_KEYS)
    main_lower = main_plane < thumb_plane
    lower = np.where(main_lower, main_plane, thumb_plane)
    higher = np.where(main_lower, thumb_plane, main_plane)
    to_lower = np.where(main_lower, to_main, to_thumbs)
    u = np.clip((to_lower - setting('JNEAR', 4.5)) / setting('JBL', 6.0), 0, 1)
    return lower + smoothstep(u) * (higher - lower)


def carry_dip_onto_ramps(dip, dip_share):
    """On the ramps, use the dip of the nearest point that dips fully. Changes the dip in place."""
    n = len(rim_points)
    held = np.nonzero(dip_share >= 1)[0]
    ramp = np.nonzero((dip_share > 0) & (dip_share < 1))[0]
    if len(held) and len(ramp):
        k = np.searchsorted(held, ramp) % len(held)
        after, before = held[k], held[k - 1]
        is_after_nearer = (after - ramp) % n < (ramp - before) % n
        dip[ramp] = dip[np.where(is_after_nearer, after, before)]


dip_share = ramp_down((np.maximum(to_well, to_hull) - DIP_HOLD) / DIP_RAMP)
dipped = dip_share > 0
dip = np.zeros(len(rim_points))
dip_target = key_plane(rim_points[dipped]) + RIM_THUMBS
thumb_lip = thumb_plate(rim_points[dipped]) + RIM_THUMBS
dip[dipped] = rim_z_by_rule[dipped] - np.minimum(dip_target, np.maximum(rim_z_by_rule[dipped], thumb_lip))
carry_dip_onto_ramps(dip, dip_share)
dip[dipped] = np.maximum(dip[dipped], np.minimum(0.0, rim_z_by_rule[dipped] - thumb_lip))
rim_z_by_rule[dipped] -= dip_share[dipped] * dip[dipped]

# the thumbs' edge that faces the palm, as the palm takes it (PALM_THUMB_EDGE), for thumb_rim_excess
faces_palm = (on_thumb_edge | on_new_edge) & (rim_points[:, 1] < -28)
front_rim = rim_points[faces_palm][::10]
front_rim_z = thumb_edge_height(front_rim, PALM_THUMB_EDGE, surface=palm_deck)

# ---------------------------------------------------------------- the palm's heights
# The settings are the heights of the finished palm. The hill above doesn't have those heights: the thumbs' edge raises
# all of it. So its heights are measured, and palm_change adds what is missing. Changing the hill itself instead would
# change the raise too, and move the rest of the palm the other way.


def find_palm_spots():
    """Where the heights are measured: near the apex, and 3 mm inside the front and the front pinky corner, that one
    where palm_side_x has it.
    """
    ridge = LineString([(APEX_X, -1e3), (APEX_X, CREST_Y)])
    front_y = case_outline.intersection(ridge).bounds[1]
    edge, sharp_corner = case_outline.exterior, np.array(case_outline.bounds[:2])
    corner = edge.interpolate(edge.project(Point(sharp_corner)))
    inward = np.array([corner.x, corner.y]) - sharp_corner
    inward = inward / max(np.linalg.norm(inward), 1e-9)
    return {
        'apex': (APEX_X, CREST_Y - 4),
        'front': (APEX_X, front_y + 3),
        'pinky': (corner.x + 3 * inward[0] + past_palm_side, corner.y + 3 * inward[1]),
    }


palm_spots = find_palm_spots()
apex_spot, front_spot, pinky_spot = palm_spots.values()
apex_change = front_change = pinky_change = extra_fall = 0.0  # until the hill has been measured


def forward_share(y):
    """0 at the apex, 1 at the front."""
    fallen, start, end = (
        hinge(CREST_Y - np.asarray(v, float), CREST_ROUND / 2) for v in (y, apex_spot[1], front_spot[1])
    )
    return (fallen - start) / (end - start)


def palm_change(x, y):
    """How much the height settings raise the palm. At the crest that is most at the apex and nothing at both sides. At
    the front it goes smoothly from that of the pinky corner to that of the ridge.
    """

    def across(a, b):
        return smoothstep(np.clip((np.asarray(x, float) - a) / (b - a), 0, 1))

    at_crest = apex_change * across(PALM_WELL_X, APEX_X) * (1 - across(APEX_X, thumb_opening.bounds[2]))
    at_front = pinky_change + (front_change - pinky_change) * across(pinky_spot[0], APEX_X)
    return at_crest + (at_front - at_crest) * forward_share(y) - slope_change(x, y)


def slope_change(x, y):
    """How much lower palm_inner_slope makes the palm. At the thumbs' edge that is nothing: the palm must meet it."""
    from_thumbs = shapely.distance(thumb_opening, shapely.points(x, y))
    share = smoothstep(np.clip(from_thumbs / SLOPE_FADE, 0, 1))
    return extra_fall * share * hinge(np.asarray(x, float) - APEX_X - RIDGE_ROUND / 2, RIDGE_ROUND / 2)


def missing_fall():
    """How much steeper the inner side must be. Its slope now is rounded to 0.1 degrees, like the setting's default."""
    x, y = APEX_X + RIDGE_ROUND, apex_spot[1] + 0.65 * (front_spot[1] - apex_spot[1])
    fall = float(palm_height(x - 1, y, plain=True) - palm_height(x + 1, y, plain=True)) / 2
    slope = round(np.degrees(np.arctan(fall)), 1)
    return np.tan(np.radians(PALM_INNER_SLOPE)) - np.tan(np.radians(slope))


def missing_height(spot, wanted, edge=0.0):
    """How much higher a spot must be. Its height now is rounded to 0.1 mm, like the settings' defaults (which don't
    count KEY_LIFT). edge: how much further out the case's edge is than where the setting has it: the height counts the
    palm's roll there.
    """
    x, y = spot
    height = float(palm_height(x, y, plain=True)) + float(edge_roll(x, y) - edge_roll(x - edge, y))
    return wanted - KEY_LIFT - round(height - KEY_LIFT, 1)


def apex_height():
    """The apex's height: APEX_ABOVE_EDGE above the thumbs' edge right behind it. Lower, that edge would be a ridge.
    Higher than the thumbs' keycaps begin, the apex would be in the thumb's way: it stops there, and says so.
    """
    edge = rim_points[rim_tree.query([APEX_X, peak_y])[1]][None]
    edge_z = thumb_edge_height(edge, PALM_THUMB_EDGE, surface=palm_deck)[0]
    low = np.ceil(round((edge_z - KEY_LIFT) * 10, 6)) / 10  # to 0.1 mm, without the lift
    high = max(np.floor(round((thumb_cap_limit(edge)[0] - KEY_LIFT) * 10, 6)) / 10, low)
    wanted = round(low + APEX_ABOVE_EDGE, 6)
    if wanted > high:
        print(
            'palm_apex_height %g: the thumb keycaps begin %.1f mm above the edge in front of them, so the apex is'
            ' there' % (APEX_ABOVE_EDGE, high - low)
        )
    return min(wanted, high) + KEY_LIFT


apex_change, front_change, pinky_change = (
    missing_height(apex_spot, apex_height()),
    missing_height(front_spot, PALM_FRONT_HEIGHT),
    missing_height(pinky_spot, PALM_PINKY_HEIGHT, past_palm_side) / forward_share(pinky_spot[1]),
)
extra_fall = missing_fall()

# ---------------------------------------------------------------- the thumb flank
# The flank starts at the back of the thumbs, at the shelf's height or a little below the keycaps.
# It falls forward as steeply as it can without going below the least height of the edge. It can
# only raise the surface, and that raise fades out in front of the thumbs, behind them and inside their opening. So the
# edge behind them is the shelf's, also where the shelf rises less than the flank.
FLANK_LEAST_SLOPE = 0.08
FLANK_FADE_ENDS = setting('FLANKF', 30.0)  # in front of the thumbs and behind them
FLANK_FADE_INSIDE = setting('FLANKX', 12.0)
FLANK_FADE_START = setting('FLTR', 0.25)  # share of FLANK_FADE_ENDS in which the fade begins
back_shelf_z = shelf(flank_back_x, flank_back_y)


# Upper keys far above the lower ones need a higher start, or the flank would not fall enough to pass the lower ones.
flank_top = setting(
    'FLZT',
    max(
        min(max(float(back_shelf_z), lowest_flank_top(FLANK_LEAST_SLOPE)), back_cap_limit - FLANK_CAP_GAP),
        lowest_flank_top(0),
    ),
)


def steepest_flank():
    k = forward > 1.0
    return float(np.min((flank_top - edge_floor[k] - FLANK_ROUND / 2) / forward[k]))


flank_slope = setting('FLG', steepest_flank())


def flank_height(y):
    return flank_top + flank_slope * (np.asarray(y, float) - flank_back_y)


def end_fade(distance):
    """How much of the flank is left at a distance in front of the thumbs or behind them, from 1 down to 0.

    Not a smoothstep: that starts slowly, and the flank would stick out where the palm already
    falls.
    """
    s = np.clip(distance / FLANK_FADE_ENDS, 0, 1)
    u = np.where(s < FLANK_FADE_START, s * s / (2 * FLANK_FADE_START), s - FLANK_FADE_START / 2) / (
        1 - FLANK_FADE_START / 2
    )
    return (1 - u) ** 2


def flank(points, z):
    """Heights at some points, raised to the flank where it is higher."""
    points, z = np.atleast_2d(points), np.asarray(z, float)
    outward = np.clip(
        (points @ thumb_side_normal - (outer_edge - 1.0 - FLANK_FADE_INSIDE)) / FLANK_FADE_INSIDE,
        0,
        1,
    )
    past_end = np.maximum(flank_front_y - points[:, 1], points[:, 1] - flank_back_y)
    weight = smoothstep(outward) * end_fade(past_end)
    return z + weight * hinge(flank_height(points[:, 1]) - z, FLANK_ROUND / 2)


rim_z = flank(rim_points, rim_z_by_rule)


# ---------------------------------------------------------------- the inner front: the fill
# The fill is solved on a grid. Around it, heights are fixed to those of the palm. Inside the thumb
# opening, where there is no palm, they are the palm's mirrored across the edge. At the outline
# nothing is fixed: the grid goes on FILL_EXTEND past it.
# the region starts at this x: the same distance from the ridge wherever that is, but not in front of the main well
FILL_X = max(setting('IPXW', 44.0) + APEX_OFFSET - DEFAULT_APEX_OFFSET, thumb_opening.bounds[0])
FILL_GRID = setting('IPH', 0.5)
# the fill blends into the palm over this width
FILL_MARGIN = setting('IPM', 2.0)
FILL_EXTEND = setting('IPEXT', 3.0)
FILL_ROLL_FADE = setting('IPRF', 36.0)


def fill_region_within(area):
    """The part of an area in front of the thumb opening."""
    edge_point = (outer_edge - 1.0) * thumb_side_normal
    inside_edge = Polygon(
        [
            edge_point + 1e3 * thumb_side_dir,
            edge_point - 1e3 * thumb_side_dir,
            edge_point - 1e3 * thumb_side_dir - 1e3 * thumb_side_normal,
            edge_point + 1e3 * thumb_side_dir - 1e3 * thumb_side_normal,
        ]
    )
    in_front_of_flank = shapely.box(-1e3, -1e3, 1e3, flank_front_y)
    inner_front = area.difference(joined_opening).intersection(
        shapely.box(FILL_X, -1e3, 1e3, -30.0)
    )
    return inner_front.intersection(unary_union([in_front_of_flank, inside_edge]))


fill_region = fill_region_within(case_outline)


def fill_share(x, y):
    """How much the fill counts at a point: 1 inside its region, falling to 0 within FILL_MARGIN."""
    distance = shapely.distance(fill_region, shapely.points(x, y))
    return smoothstep(np.clip(1 - distance / FILL_MARGIN, 0, 1))


def unrolled_palm(x, y):
    """The palm's height around the fill."""
    rule = palm_triangle(x, y) + thumb_rim_excess(x, y) + palm_change(x, y) - edge_roll(x, y)
    return flank(np.c_[x, y], rule) + fill_edge_roll(x, y)


def reflected_palm(points):
    """The palm's height for points inside the opening, mirrored across its edge."""
    edge, xy = joined_opening.exterior, shapely.points(points[:, 0], points[:, 1])
    foot = shapely.line_interpolate_point(edge, shapely.line_locate_point(edge, xy))
    foot = np.c_[shapely.get_x(foot), shapely.get_y(foot)]
    mirrored = 2 * foot - points
    return 2 * unrolled_palm(foot[:, 0], foot[:, 1]) - unrolled_palm(mirrored[:, 0], mirrored[:, 1])


def fill_bending_matrix(in_domain):
    """Equations that measure how much the surface bends at each grid point. Solving for the least
    sum of their squares gives the smoothest surface.
    """
    everything, first, middle, last = slice(None), slice(0, -2), slice(1, -1), slice(2, None)
    here, following = slice(0, -1), slice(1, None)
    r2 = np.sqrt(2)
    stencils = (
        (((everything, first), 1.0), ((everything, middle), -2.0), ((everything, last), 1.0)),
        (((first, everything), 1.0), ((middle, everything), -2.0), ((last, everything), 1.0)),
        (
            ((here, here), r2),
            ((here, following), -r2),
            ((following, here), -r2),
            ((following, following), r2),
        ),
    )
    index = np.arange(in_domain.size).reshape(in_domain.shape)
    rows, columns, values = [], [], []
    row_count = 0
    for stencil in stencils:
        complete = np.logical_and.reduce([in_domain[nodes] for nodes, _ in stencil])
        n = int(complete.sum())
        for nodes, coefficient in stencil:
            rows.append(row_count + np.arange(n))
            columns.append(index[nodes][complete])
            values.append(np.full(n, coefficient))
        row_count += n
    entries = np.concatenate(values), (np.concatenate(rows), np.concatenate(columns))
    return sparse.csr_matrix(entries, shape=(row_count, in_domain.size))


def solve_fill():
    """The fill as a spline."""
    xs = world_axis(FILL_X - 6, case_outline.bounds[2] + 3, FILL_GRID)
    ys = world_axis(case_outline.bounds[1] - 3, -24.0, FILL_GRID)
    grid_x, grid_y = np.meshgrid(xs, ys)
    x, y = grid_x.ravel(), grid_y.ravel()
    nodes = shapely.points(x, y)
    extended = case_outline.buffer(FILL_EXTEND, quad_segs=32)
    in_opening = shapely.contains(joined_opening, nodes)
    edge_row = in_opening & (shapely.distance(joined_opening.exterior, nodes) <= 2.5 * FILL_GRID)
    in_domain = shapely.contains(extended, nodes) & (~in_opening | edge_row)
    free = in_domain & shapely.contains(fill_region_within(extended), nodes)
    fixed = in_domain & ~free

    rule = unrolled_palm(x, y)
    rule[edge_row] = reflected_palm(np.c_[x, y][edge_row])
    bending = fill_bending_matrix(in_domain.reshape(grid_x.shape))
    a_free, a_fixed = bending[:, free], bending[:, fixed]
    z = rule.copy()
    z[free] = spsolve((a_free.T @ a_free).tocsc(), -(a_free.T @ (a_fixed @ rule[fixed])))

    return RectBivariateSpline(ys, xs, z.reshape(grid_x.shape), kx=3, ky=3)


fill_spline = solve_fill()


# ---------------------------------------------------------------- heights along the outline
# The height at the back comes from the back lip, at the inner side from the deck, in front from the
# palm, and on the pinky side it is a little below the rim. These blend at the corners.
OUTER_KEYS = [KEY['c%dr%d' % (OUTER_COL, row)] for row in range(5)]  # the outer column, from the number row on
c6_back_corner_x = max(p[0] for p, _ in c6_lip_points if p[1] > shelf_level_y - 1)


BACK_SHELF_REACH = setting('SHBREACH', 10.0)  # max distance past c6_back_corner_x for the back edge to reach the shelf


def back_outline_height(x, y):
    """Height of the back edge: the back lip's line, continued with the same slope until the shelf
    is lower. When the innermost back key sits low relative to the shelf so that continuation would
    run past where the shelf begins, a smooth cubic climbs from back_lip_end_x onto the shelf by
    c6_back_corner_x + BACK_SHELF_REACH instead, avoiding a drop-off behind the held shelf.
    """
    x = np.asarray(x, float)
    shelf_z = shelf(x, np.maximum(y, shelf_level_y - SHELF_LEVEL_ROUND))
    sh_ramp = setting('SHRAMP', 8)
    ds = max(back_lip_end_slope - SHELF_PLANE[1], 1e-3)
    shelf_at_end = float(shelf(back_lip_end_x, shelf_level_y))
    dz = back_lip_end_z - shelf_at_end
    x_cross = back_lip_end_x - dz / ds
    x_meet = c6_back_corner_x + BACK_SHELF_REACH
    if dz < 0 and x_cross + 0.5 * sh_ramp > x_meet and x_meet > back_lip_end_x + 1.0 and ds * (x_meet - back_lip_end_x) < 3.0 * (-dz):
        curve = CubicHermiteSpline([back_lip_end_x, x_meet], [dz, 0.0], [ds, 0.0])
        u = np.clip(x, back_lip_end_x, x_meet)
        return np.where(x <= back_lip_end_x, back_lip_z(x), np.where(x >= x_meet, shelf_z, shelf_z + curve(u)))
    lip = np.where(
        x > back_lip_end_x,
        back_lip_end_z + back_lip_end_slope * (x - back_lip_end_x),
        back_lip_z(x),
    )
    # the blend between the two is SHRAMP mm long
    width = 0.5 * sh_ramp * ds
    return soft_min(lip, shelf_z, width)


def pinky_outline_height(points, palm):
    """Height of the pinky side: a little below the rim beside the keys, and the palm's in front of them. From one to
    the other, between the home row and slope_end_y, the edge has its own line (pinky_edge_line, below).
    """
    y = points[:, 1]
    fade = np.clip((back_pinky_y - y) / setting('DROPFADE', 25), 0, 1)
    rim = rim_z[rim_tree.query(points)[1]]
    rim = rim - setting('DROP', 6) * fade**2 * (3 - 2 * fade)
    return np.where(y > OUTER_KEYS[4]['M'][1, 3], rim, palm)


def outline_heights(points):
    """Height of the case's top edge at points on the outline.

    Each of the six sides has a rule of its own. At a point, all are averaged, each side weighted by
    how near it is, so that the height passes smoothly from one rule to the next at the corners.
    """
    x, y = points[:, 0], points[:, 1]
    corners = list(sharp_outline.exterior.coords)[:6]
    sides = [LineString([corners[i], corners[(i + 1) % 6]]) for i in range(6)]
    xy = shapely.points(x, y)
    distance = np.array([shapely.distance(side, xy) for side in sides])
    deck_z, palm = deck(x, y), palm_height(x, y, plain=True)
    back = back_outline_height(x, y)
    diagonal_share = smoothstep(np.clip((thumb_back_y - y) / setting('PDIAGF', 30), 0, 1))
    diagonal = deck_z + (palm - deck_z) * diagonal_share
    pinky = pinky_outline_height(points, palm)
    rules = np.array([back, back, deck_z, diagonal, palm, pinky])  # one per side, in order
    weight = np.exp(-((distance / setting('CBLEND', 8)) ** 2)) + 1e-12
    z = (weight * rules).sum(0) / weight.sum(0)
    z = gaussian_filter1d(z, 6.0, mode='wrap')
    # the smoothing also blurred the back's own shape: restore it
    back_share = (weight[0] + weight[1]) / weight.sum(0)
    z = z + back_share * (back - gaussian_filter1d(back, 6.0, mode='wrap'))
    z = flank(points, z)
    return z + fill_share(x, y) * (palm_height(x, y) - z)


outline_points = points_around(case_outline, 1.0)
outline_z = outline_heights(outline_points)


# ---------------------------------------------------------------- the raised sides
# The case at the left and right of the keys stands RIM_SIDES above the plates. The lip rules (stage 05) set it up to
# SIDE_RULE; SIDE_RISE is the rest. The back, the palm and the edges in front of the keys stay as they are.
#
# On the left, the lip beside the little finger becomes one arch, which starts and ends as the lip did. It is as
# close as it can be to the lip raised by PINKY_LIFT. The outline rises with it. In front of the Q row both follow the
# outer column's keys (pinky_front_lip, pinky_edge_line). On the right, the edge becomes one
# smooth slope: the shelf tilts up about its back, and from its front a single curve runs past the thumbs down to
# the palm's edge. The tilt is such that the edge rises by SIDE_RISE where it rises most, or 0 if the curve alone
# rises more.
SIDE_RISE = RIM_SIDES - SIDE_RULE
FRONT_RISE = RIM_FRONT - FRONT_RULE  # the raised front (below)
PINKY_LIFT = setting('PINKY_LIFT', SIDE_RISE)  # the same for the arch: the less, the deeper it dips
LIFT_FADE_FRONT = setting('LIFTFF', 30.0)  # lengths of the fades: behind the palm's crest,
LIFT_FADE_BACK = setting('LIFTFB', 24.0)  # at the back corners of the main well,
LIFT_FADE_SLOPE = setting('LIFTFS', 24.0)  # from the slope beside B (stage 07), which can't rise,
LIFT_FADE_THUMBS = setting('LIFTFT', 12.0)  # from the thumbs' outer edge inward
LIFT_MOST_TILT = 0.04  # the shelf can be tilted at least this much
LIFT_REACH_FRONT = setting('LIFTRF', 6.0)  # the slope on the right ends at most this far in front of the thumbs
lift_slope_corner = key_to_world(SLOPE_U2, np.array([[-9.0, 9.0, 0.0]]))[0, :2]


def outermost_edge():
    """The outer edge of the outermost column's opening (c0's, or c1's without the outer column): its corners, from
    front to back. It leans as the column's keys do (well.splay), so the lip beside every key of the column is on it,
    not only beside the key that reaches farthest out.
    """
    corners = np.asarray(column_openings[OUTER_COL].exterior.coords)
    a, b = corners[:-1], corners[1:]
    is_side = (np.abs(b - a)[:, 1] > np.abs(b - a)[:, 0]) & (a[:, 0] < column_openings[OUTER_COL].centroid.x)
    edge = np.vstack([a[is_side], b[is_side]])
    return edge[np.argsort(edge[:, 1])]


pinky_edge = outermost_edge()


def on_pinky_side(x, y):
    """Whether a point is on the lip beside the little finger, or outside it."""
    return x < np.interp(y, pinky_edge[:, 1], pinky_edge[:, 0]) + 0.25


def ramp_up(t):
    return smoothstep(np.clip(t, 0, 1))


def find_side_slope():
    """The slope on the right: y along the edge, its old height, the finished slope's height, how far the slope rises
    above the un-shelved flank/palm baseline, and the tilt of the shelf.
    """
    on_right = (outline_points[:, 0] > outer_edge - 15) & (outline_points[:, 1] < shelf_level_y)
    order = np.argsort(outline_points[on_right, 1])
    y, old_z = outline_points[on_right, 1][order], outline_z[on_right][order]
    start_y = float(thumb_opening.bounds[3]) + 10  # behind this, the edge is the shelf's
    start_z = np.interp(start_y, y, old_z)
    # When a high T column lifts the shelf above flank_top, outline_heights' diagonal rule rises prematurely above
    # flank_height(y) mid-flank. Compare against the flank itself along the thumbs so the smooth curve spans the whole
    # thumb flank from the front instead of starting mid-flank and double-tilting the shelf.
    base_z = np.where((y > flank_front_y + 5.0) & (y < flank_back_y), np.minimum(old_z, flank_height(y)), old_z)
    # The slope ends where the shelf, tilted as little as it can be to clear the edge, would touch it: beside the
    # front of the thumbs. The palm's edge farther in front, however high, has no part in it. When the untilted shelf
    # already clears the flank everywhere (tilts <= 0), take the front tangent from (start_y, start_z) onto the edge.
    below_shelf = base_z - (start_z - SHELF_SLOPE_Y * (start_y - y))
    beside_thumbs = (y < flank_back_y) & (y > flank_front_y - LIFT_REACH_FRONT)
    tilts = np.where(beside_thumbs, below_shelf / (shelf_level_y - y), -np.inf)
    touch = int(np.argmax(tilts))
    if tilts[touch] <= 0:
        chord_slope = np.where(beside_thumbs, (start_z - base_z) / (start_y - y), np.inf)
        touch = int(np.argmin(chord_slope))
    touch_slope = float(np.gradient(base_z, y)[touch])
    on_curve = (y > y[touch]) & (y < start_y)

    def slope_at_tilt(tilt):
        z = np.where(y > y[touch], old_z + tilt * (shelf_level_y - levelling_y(y)), old_z)
        curve = CubicHermiteSpline(
            [y[touch], start_y],
            [base_z[touch], start_z + tilt * (shelf_level_y - start_y)],
            [touch_slope, SHELF_SLOPE_Y - tilt],
        )
        z[on_curve] = curve(y[on_curve])
        return z

    def above(tilt):
        return np.where(y > y[touch], slope_at_tilt(tilt) - base_z, 0.0)

    # An edge far below the shelf needs no tilt to clear it. The edge rises with the tilt without end, so a larger
    # SIDE_RISE only needs the shelf tilted up more.
    most_tilt = max(4 * tilts[touch], LIFT_MOST_TILT)
    while above(most_tilt).max() <= SIDE_RISE and most_tilt < 1:
        most_tilt *= 2
    least, most = above(0).max(), above(most_tilt).max()
    if not SIDE_RISE < most:
        sys.exit(
            'rim_side is %g, but with these thumb options in [layout] it can be at most %.1f'
            % (RIM_SIDES, SIDE_RULE + most)
        )
    tilt = 0.0  # enough for a small SIDE_RISE: filling the edge's dip raises it by `least` already
    if SIDE_RISE > least:
        tilt = brentq(lambda t: above(t).max() - SIDE_RISE, 0, most_tilt)
    return y, old_z, slope_at_tilt(tilt), above(tilt), tilt


side_y, side_old_z, side_new_z, side_above, SHELF_TILT = find_side_slope()
side_peak = int(np.argmax(side_above))


def front_lift_share(y):
    return ramp_up((np.asarray(y, float) - peak_y) / LIFT_FADE_FRONT)


# ---- beside the keys of the outer column
def beside_middle(key, x, height):
    """y and z of the point at x that is beside the middle of a key and this high above its plate."""
    along, up, centre = key['M'][:3, 1], key['M'][:3, 2], key['M'][:3, 3]
    level = np.array([0.0, height]) - (x - centre[0]) * np.array([along[0], up[0]])
    return centre[1:] + np.linalg.solve(np.array([along[1:], up[1:]]), level)


def height_beside(key, x, y, z):
    """How high a line (y, rising, and z, at x) stands above a key's plate beside its middle."""
    from_key = np.c_[np.full(len(y), x), y, z] - key['M'][:3, 3]
    return float(np.interp(0, from_key @ key['M'][:3, 1], from_key @ key['M'][:3, 2]))


def slope_at(y, z, at):
    """The slope of a line at y = at, over 2 mm."""
    return float(np.interp(at + 1, y, z) - np.interp(at - 1, y, z)) / 2


def find_pinky_arch():
    """The arch: y along the lip, how far the arch is above the lip, and the arch's height."""
    on_lip = np.nonzero(on_pinky_side(*rim_points.T))[0]
    on_lip = on_lip[np.argsort(rim_points[on_lip, 1])]
    y, old_z = rim_points[on_lip, 1], rim_z[on_lip]
    length = y[-1] - y[0]
    t = (y - y[0]) / length
    end = y - y[0] < 2, y[-1] - y < 2
    slope0, slope1 = (np.polyfit(t[k], old_z[k], 1)[0] for k in end)
    # between the ends, a curve with their heights and slopes, plus two bulges that keep both
    ends = CubicHermiteSpline([0, 1], old_z[[0, -1]], [slope0, slope1])(t)
    bulges = (t * (1 - t))[:, None] ** 2 * np.c_[np.ones(len(t)), t]
    raised = old_z + PINKY_LIFT * front_lift_share(y) * ramp_up((y[-1] - y) / LIFT_FADE_BACK)
    arch = ends + bulges @ np.linalg.lstsq(bulges, raised - ends, rcond=None)[0]
    return y, arch - old_z, arch


def pinky_front_lip(y, above, arch):
    """How far the lip rises above the old one, with its front part: from between the Q row and the home row on, it
    stands as high above each key as beside the Q row's, and ends as the raised front begins (raised_front, which adds
    its share here too)."""
    upper, *front_keys = OUTER_KEYS[1:]
    height = height_beside(upper, pinky_lip_x(upper), y, arch)
    join = 0.5 * (upper['M'][1, 3] + front_keys[0]['M'][1, 3])
    points = [beside_middle(key, pinky_lip_x(key), height) for key in front_keys[::-1]]
    line = CubicSpline(
        [y[0], *(p[0] for p in points), join],
        [arch[0] + FRONT_RISE, *(p[1] for p in points), np.interp(join, y, arch)],
        bc_type=((1, slope_at(y, arch, y[0] + 1)), (1, slope_at(y, arch, join))),
    )
    rise = FRONT_RISE * (1 - front_lift_share(y))
    return np.where(y < join, line(y) - rise - (arch - above), above)


def pinky_lip_x(key):
    """x of the lip beside a key of the outer column."""
    return float(np.interp(key['M'][1, 3], pinky_edge[:, 1], pinky_edge[:, 0]))


pinky_y, pinky_arch_above, pinky_arch_z = find_pinky_arch()
pinky_above = pinky_front_lip(pinky_y, pinky_arch_above, pinky_arch_z)


def pinky_lift(y):
    return np.interp(y, pinky_y, pinky_above)


def pinky_side_lift(x, y):
    return np.where(on_pinky_side(x, y), pinky_lift(y), 0)


def thumb_side_share(points):
    """1 at the thumbs' outer edge and outside it, falling to 0 inward."""
    return ramp_up(1 + (points @ thumb_side_normal - outer_edge) / LIFT_FADE_THUMBS)


def side_lift(y):
    return np.interp(y, side_y, side_above)


def side_slope_z(y):
    """The height of the slope on the right at y."""
    return np.interp(y, side_y, side_new_z)


# ---- the thumbs' lip round their front corner
# The top falls from the thumbs' lip to the palm rest over the room it has (slope_end_y, below). At the corner outside N
# it has to come down the most, from two sides: over the lip in front, and along the lip beside N, which comes from the
# shelf. So the lip takes part in the fall there. Beside N it is one curve, from the height and slope of the case's side
# to the height and slope of the palm rest where the fall ends.
# In front of the thumbs the slope starts on one curve: from the lip's top at T3's corner, level as the lip is there, to
# the bottom of the lip's round at N's corner. The lip's round takes up what is left between that curve and the lip's
# edge: at T3 all of its depth, and less and less toward N (thumb_round_share). The lip keeps its height as long as the
# curve is not below its edge; from there on it comes down with the curve.
# N's corner lies between the palm rest and the case's side, so its height comes from them, whatever rim_thumb is. A lip
# that is lower than the corner (a small rim_thumb) climbs to it over the whole front: staying low as far as the corner,
# or climbing only in front of N, it would leave a dent there.
CORNER_KEY = 'N'
corner_cap = np.asarray(CAP_OUTLINES[CORNER_KEY].exterior.coords)
corner_left = float((corner_cap @ thumb_side_normal).min()) + CAP_CLEARANCE  # its cap's edge toward the other thumbs
thumb_corner = outer_edge * thumb_side_normal + (corner_cap @ thumb_side_dir).min() * thumb_side_dir  # before rounding


LIFT_SMOOTH = setting('LSM', 2.0)  # the lip's lift is smoothed along the rim over this (gaussian sigma, mm)


def thumb_corner_lip(points, old_z):
    """The lip there, at the rim points: its height, which of them it holds for, how steeply the slope outside it may
    fall there (stage 07): at the corner as the lip does beside it, and less and less in front of N, and how much of its
    round the lip has: all of it up to T3's corner, none beside N, and in front what the slope's curve leaves.
    """
    along = points @ thumb_side_normal
    # the curve beside N goes back from the corner's round by the depth of N's opening
    deep = np.ptp(corner_cap @ thumb_side_dir)
    back_y = float((thumb_corner + (CONVEX_ROUND + deep) * thumb_side_dir)[1])
    back_z, back_slope = float(side_slope_z(back_y)), float(side_slope_z(back_y + 0.5) - side_slope_z(back_y - 0.5))
    end_z, end_slope = palm_at_slope_end(thumb_corner[0])
    curve = CubicHermiteSpline([slope_end_y, back_y], [end_z + OPENING_ROUND, back_z], [end_slope, back_slope])
    corner_z, corner_slope = float(curve(thumb_corner[1])), float(curve(thumb_corner[1], 1))
    # the front, from T3's corner
    front = np.flatnonzero(on_thumb_front)
    front = front[np.argsort(along[front])]
    start, start_z = along[front[0]], old_z[front[0]]
    line = np.linspace(start, outer_edge, int((outer_edge - start) / rim_step) + 1)

    def to_corner(climb):
        """A curve along the front that starts level and has climbed this much at the corner, with the slope the lip has
        there. Without a turn on the way: 3 times its mean slope is the most that a cubic without one may have at its
        end."""
        most = 3 * climb / (outer_edge - start)
        end = np.clip(corner_slope * thumb_side_normal[1], min(most, 0), max(most, 0))
        return CubicHermiteSpline([start, outer_edge], [0, climb], [0, end])(line)

    slope_start = start_z + to_corner(corner_z - OPENING_ROUND - start_z)
    # the lip: up to the corner, if that is higher, and down by what the curve falls below its round. That is smoothed
    # along the line, or the lip would turn at once where it starts to come down. Carried on past both ends turned about
    # them, so the smoothing leaves the ends as they are.
    up = to_corner(max(corner_z - start_z, 0))
    level = np.interp(line, along[front], old_z[front]) + up
    past = int(5 * LIFT_SMOOTH / rim_step)
    lowered = np.pad(np.maximum(level - OPENING_ROUND - slope_start, 0), past, mode='reflect', reflect_type='odd')
    level -= gaussian_filter1d(lowered, LIFT_SMOOTH / rim_step)[past:-past]
    lip_z, slope_start = np.interp(along, line, level), np.interp(along, line, slope_start)
    on_corner = on_thumb_front | (along > corner_left) & (points[:, 1] < back_y) & ~on_main_edge
    left = np.clip((slope_start - lip_z) / max(OPENING_ROUND, 1e-6) + 1, 0, 1)
    round_share = np.where(on_corner, left, np.where(along > corner_left, 0.0, 1.0))
    # round the corner's arc, both: the front's height at the same place along it, and the climb beside N from there
    front_y = thumb_corner[1] + (along - outer_edge) * thumb_side_normal[1]
    climb = np.where(along > corner_left, curve(points[:, 1]) - curve(front_y), 0)
    share = np.clip((along - corner_left) / (outer_edge - corner_left), 0, 1)
    share = share**2 * (3 - 2 * share)
    may_fall = np.where(on_corner, corner_slope * share, 0)
    return np.where(on_corner, lip_z + climb, old_z), on_corner, may_fall, round_share


def rim_lift(points, old_z):
    """The rim's lift at the rim points (all of them, in order: the lift is smoothed along the rim)."""
    x, y = points.T
    from_slope = np.hypot(x - lift_slope_corner[0], y - lift_slope_corner[1])
    beside = ramp_up(from_slope / LIFT_FADE_SLOPE) * ramp_up((x - lift_slope_corner[0]) / 8)
    outer = thumb_side_share(points) * (y < thumb_opening.bounds[3])
    # Beside the upper thumbs, side_lift(y) = side_slope_z(y) - outline_old_z(y) can shrink toward 0 whenever a high
    # shelf raises outline_old_z above thumb_cap_limit; compare against old_z directly (capped at SIDE_RISE) so the
    # rim behind U2/U3 still rises smoothly to meet the side slope and arch_behind_thumbs stays active.
    rim_side_lift = np.maximum(side_lift(y), np.minimum(np.maximum(side_slope_z(y) - old_z, 0.0), SIDE_RISE))
    lift = np.where(
        y > side_y[side_peak],
        SIDE_RISE * ramp_up((shelf_level_y - y) / LIFT_FADE_BACK),
        rim_side_lift,
    )
    lift = beside * lift * np.maximum(outer, front_lift_share(y))
    # along the rim, smoothed: the side's lift goes with y, and where the rim turns from the thumbs' front onto their
    # outer side (N's corner) y turns too, so its slope along the rim would change within the corner's short arc
    lift = gaussian_filter1d(lift, LIFT_SMOOTH / rim_step, mode='wrap')
    # Beside the thumbs the edge is the side's slope itself: raised to the keycaps and pulled down onto the slope in
    # turns, it would rise, dip and rise again. At the front corner it is the curve above.
    to_slope = np.where(on_thumb_corner, thumb_corner_z, side_slope_z(y)) - old_z
    on_slope = np.where(on_thumb_corner, 1.0, outer * ramp_up((side_y[side_peak] + 6 - y) / 6))
    lift += blend_along_rim(on_slope, to_slope - lift)
    return lift + pinky_side_lift(x, y)


def blend_along_rim(share, step_to):
    """How far the rim moves toward another height along a ramp of share (0..1; the whole rim, in order): share *
    step_to where share is 0 or 1, and along each ramp the rim takes the other height's slope by its share, not its
    height. Where the other height runs below the rim and steeper, a blend of the heights first pulls the rim down,
    and its slope along the rim dips before it rises (beside N). Blending the slopes, the rim's slope runs from its own
    to the other's as the share grows; so it lands on share * step_to at the ramp's end, the rest goes in as
    share * (1 - share), which is 0 at both ends.
    """
    moved = share * step_to
    ramp = (share > 0) & (share < 1)
    if ramp.any() and not ramp.all():
        # from a rim point off every ramp, once around and back to it, so a ramp across the rim's first point is whole
        first = int(np.argmin(ramp))
        share, step_to, ramp, moved = (np.roll(v, -first) for v in (share, step_to, ramp, moved))
        share, step_to, ramp, moved = (np.r_[v, v[:1]] for v in (share, step_to, ramp, moved))
        edges = np.flatnonzero(np.diff(ramp.astype(int)))
        along = lambda f: np.r_[0, np.cumsum(f[1:] + f[:-1]) * rim_step / 2]
        for a, b in zip(edges[::2], edges[1::2] + 1):
            part = slice(a, b + 1)
            slope = along(share[part] * np.gradient(step_to[part], rim_step))
            rest = along(share[part] * (1 - share[part]))
            missing = moved[b] - moved[a] - slope[-1]
            moved[part] = moved[a] + slope + missing * rest / max(rest[-1], 1e-9)
        moved = np.roll(moved[:-1], first)
    return moved


def outline_lift(points):
    x, y = points.T
    # smoothed as in outline_heights, or the edge would keep the lip's waves
    arch_lift = np.where(on_pinky_side(x, y), np.interp(y, pinky_y, pinky_arch_above), 0)
    pinky = gaussian_filter1d(arch_lift, 6.0, mode='wrap')
    right_lift = np.interp(y, side_y, side_new_z - side_old_z)
    return np.where(x > lift_slope_corner[0], right_lift * thumb_side_share(points), pinky)


level_palm_height = palm_height


def palm_height(x, y, plain=False):
    """The palm's height, with the end of that slope beside the thumbs."""
    points = np.stack(np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float)), -1)
    raised = side_lift(points[..., 1]) * thumb_side_share(points)
    return level_palm_height(x, y, plain) + raised


# ---- where the slope in front of the thumbs ends
# From the thumbs' lip the top falls to the palm rest, and is the palm rest's own surface from slope_end_y on:
# SLOPE_LENGTH in front of the openings. It has nothing to do with where the palm rest is cut off (split_offset): the
# cut only divides this surface.
SLOPE_LENGTH = 8.0
slope_end_y = float(joined_opening.bounds[1] - SLOPE_LENGTH)


def palm_at_slope_end(x):
    """The palm rest's height at x where the slope ends, and its slope there along y."""
    z = [float(palm_height(x, slope_end_y + step)) for step in (-0.2, 0.0, 0.2)]
    return z[1], (z[2] - z[0]) / 0.4


# ---------------------------------------------------------------- the raised front
# The lip in front of the bottom row stands RIM_FRONT above the plates. The lip rules (stage 05) set it up to
# FRONT_RULE; FRONT_RISE is the rest. It is added along the main well's front from the pinky corner; up the pinky side
# it fades out as the arch fades in. Toward the thumbs the lip rules climb until the front meets the thumbs' lip, and
# from there on it is the thumbs' lip. The raised front runs onto it as one cubic curve along the rim: from the last
# point where the raised front's height and slope can still be carried onto the thumbs' lip, height and slope, by a
# cubic that only rises (Fritsch and Carlson: neither end's slope, as a share of the mean slope between them, may lie
# farther than MONOTONE_CUBIC from 0 together with the other's), to where the front meets it.
MONOTONE_CUBIC = 3.0


# When steeply pitched or tall bottom-row keys would push the front lip above the palm rest, the lip eases smoothly
# down toward the palm (staying at least OPENING_ROUND + FRONT_MIN_WALL above the plates so switches stay covered and
# the full opening round fits) and is smoothed along the front run so columns flow without sharp vertical steps.
FRONT_MIN_WALL = setting('FMINW', 0.2)
FRONT_PALM_MARGIN = setting('FPMARG', 1.2)
FRONT_LIP_SMOOTH = setting('FLSM', 3.5)


def plate_edge_z(key, p):
    """Height of the nearest point on a key's actual 18 x 18u mm switch plate (without extrapolating a steep
    plate plane into midair past the switch)."""
    M = key['M']
    pz = float(plate_z(key, p))
    rel = np.array([p[0] - M[0, 3], p[1] - M[1, 3], pz - M[2, 3]])
    lx = float(np.clip(rel @ M[:3, 0], -9.0, 9.0))
    ly = float(np.clip(rel @ M[:3, 1], -9.0 * key['u'], 9.0 * key['u']))
    return float(M[2, 3] + lx * M[2, 0] + ly * M[2, 1])


def plate_edge_z_and_dist(key, p):
    """Like plate_edge_z, also returning the in-plane distance (mm) outside the 18 x 18u mm switch plate."""
    M = key['M']
    pz = float(plate_z(key, p))
    rel = np.array([p[0] - M[0, 3], p[1] - M[1, 3], pz - M[2, 3]])
    raw_x, raw_y = float(rel @ M[:3, 0]), float(rel @ M[:3, 1])
    lx = float(np.clip(raw_x, -9.0, 9.0))
    ly = float(np.clip(raw_y, -9.0 * key['u'], 9.0 * key['u']))
    return float(M[2, 3] + lx * M[2, 0] + ly * M[2, 1]), float(np.hypot(raw_x - lx, raw_y - ly))


def raised_front(z):
    """For each rim point, how much the front-lip rule changes these heights: adds FRONT_RISE where the lip sits below
    the palm, eases overly tall front lips down toward the palm without violating Stage 05's plate/exposure floor, and
    blends smoothly onto the thumbs' lip and pinky side."""
    n = len(rim_points)
    on_pinky_lip = on_pinky_side(*rim_points.T)
    pinky_lip = np.nonzero(on_pinky_lip)[0]
    corner = int(pinky_lip[np.argmin(rim_points[pinky_lip, 1])])
    step = 1 if not on_pinky_lip[(corner + 1) % n] else -1
    front = []
    i = (corner + step) % n
    while not on_thumb_front[i] and not on_pinky_lip[i] and len(front) < n:
        front.append(i)
        i = (i + step) % n
    if not on_thumb_front[i]:
        sys.exit(
            'rim_front is %g, but with these [well] settings and thumb options in [layout] the main well\'s front'
            ' does not reach the thumbs: it can be at most %g' % (RIM_FRONT, FRONT_RULE)
        )
    front = np.array(front + [i])
    pts = rim_points[front]
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    rule = z[front]
    palm_f = palm_height(*pts.T)
    # Plate-cover floor along the front: take the lower of the clamped switch-plate edge (avoiding midair plane
    # extrapolation on steeply pitched keys) and key_plane (which blends smoothly down toward the thumbs at the
    # inner-front corner), keeping full opening round + FRONT_MIN_WALL away from the dip and never exceeding rule.
    main_keys = [KEY[k] for k in MAIN_IDS]
    own_plate = np.empty(len(pts))
    phys_plate = np.full(len(pts), -1e9)
    cover_h = (1.0 - dip_share[front]) * (OPENING_ROUND + FRONT_MIN_WALL)
    for k, p in enumerate(pts):
        pt = Point(p)
        near = [key for key in main_keys if CAP_OUTLINES[key['id']].distance(pt) < BESIDE_DISTANCE]
        if near:
            pairs = [plate_edge_z_and_dist(key, p) for key in near]
            own_plate[k] = max(z0 for z0, _ in pairs)
            # Only require full switch-plate height directly beside the 18x18u plate; taper smoothly as the rim turns
            # past the plate corner so the lip slants down into the thumbs without a bulbous nose.
            phys_plate[k] = max(z0 - 0.55 * max(d0 - 1.2, 0.0) for z0, d0 in pairs)
        else:
            own_plate[k] = plate_edge_z(nearest(main_keys, p), p)
    base_plate = np.minimum(own_plate, key_plane(pts))
    min_cover = np.minimum(base_plate + cover_h, rule)

    # Target: rule + FRONT_RISE, softly capped below palm_f - FRONT_PALM_MARGIN, never below min_cover.
    target = rule + FRONT_RISE
    ceiling = np.maximum(palm_f - FRONT_PALM_MARGIN, min_cover)
    raised = np.maximum(soft_min(target, ceiling, 1.5), min_cover)
    eased = (target - raised) > 1e-3
    if eased.any():
        # Smooth the eased regions directly (not just delta) so raw rule peaks/steps don't leak into rim_slope_bend.
        eased_w = gaussian_filter1d(eased.astype(float), FRONT_LIP_SMOOTH / max(rim_step, 1e-6), mode='nearest')
        eased_w = np.clip(eased_w * 2.0, 0.0, 1.0)
        raised_sm = gaussian_filter1d(raised, FRONT_LIP_SMOOTH / max(rim_step, 1e-6), mode='nearest')
        raised = np.maximum(raised + eased_w * (raised_sm - raised), min_cover)
    # Round sharp concave V-troughs (e.g. steep column-to-column pitch reversals where valley_sm - raised > 1.0 mm)
    # upward while leaving gentler corners like 1.4.2 strictly invariant.
    v_sigma = setting('FLVSM', 3.0) / max(rim_step, 1e-6)
    valley_sm = gaussian_filter1d(raised, v_sigma, mode='nearest')
    sharp_v = smoothstep(np.clip((valley_sm - raised - 1.0) / 0.4, 0.0, 1.0))
    if sharp_v.max() > 1e-3:
        v_weight = np.clip(gaussian_filter1d(sharp_v, v_sigma, mode='nearest') * 2.5, 0.0, 1.0)
        raised = np.maximum(raised, raised + v_weight * (np.minimum(valley_sm, ceiling) - raised))

    # Find where the front meets the thumbs' lip from the thumb end backward (never stopping early on a tall middle key
    # and never producing meets == 0 on a high-pinky/low-thumb well).
    thumb_end = thumb_share[front] > 0
    below_thumb = np.flatnonzero(~thumb_end | (rule < z[i]))
    meets = int(below_thumb[-1]) + 1 if len(below_thumb) and below_thumb[-1] < len(front) - 1 else len(front) - 1

    slopes = np.gradient(rule, along)
    raised_slope = np.gradient(raised, along)
    end_z, end_slope = rule[meets], slopes[meets]
    start = None
    curve = None
    for k in range(meets - 1, -1, -1):
        mean = (end_z - raised[k]) / (along[meets] - along[k])
        if mean > 0 and np.hypot(raised_slope[k], end_slope) <= MONOTONE_CUBIC * mean:
            cand = CubicHermiteSpline(along[[k, meets]], [raised[k], end_z], [raised_slope[k], end_slope])
            if np.all(cand(along[k:meets]) >= min_cover[k:meets] - 1e-6):
                start, curve = k, cand
                break
    if start is not None:
        lip = np.where(along < along[start], raised, np.where(along < along[meets], curve(along), rule))
    else:
        s_end = smoothstep(np.clip((along - along[meets] + 2 * FRONT_LIP_SMOOTH) / (2 * FRONT_LIP_SMOOTH), 0, 1))
        w_thumb = np.maximum(smoothstep(thumb_share[front]), s_end)
        lip = raised + w_thumb * (rule - raised)

    # Never let the front lip drop below an adjacent main key's physical switch plate (which would make the well floor
    # poke up through the opening edge). Where a tall inner key exceeds the eased lip, raise lip with a smooth broad
    # Gaussian upper envelope that fades cleanly into the thumbs' lip.
    need_plate = np.maximum(phys_plate + FRONT_MIN_WALL - lip, 0.0)
    if need_plate.max() > 1e-3:
        nz = np.flatnonzero(need_plate > 1e-3)
        sigma = setting('FPLW', 7.0)
        d = along[:, None] - along[None, nz]
        env = (need_plate[None, nz] * np.exp(-0.5 * (d / sigma) ** 2)).max(axis=1)
        env = np.maximum(gaussian_filter1d(env, 1.5 / max(rim_step, 1e-6), mode='nearest'), need_plate)
        span = max(along[-1] - along[nz[-1]], 1e-6)
        env *= 1.0 - smoothstep(np.clip((along - along[nz[-1]]) / span, 0.0, 1.0))
        lip = lip + env

    rise = np.zeros(n)
    rise[front] = lip - rule
    corner_rise = float(lip[0] - rule[0])
    # pinky_front_lip pre-subtracted FRONT_RISE * (1 - front_lift_share): restore FRONT_RISE up the side, while blending
    # cleanly to corner_rise right at the front pinky corner so there is no step or dip along the side lip.
    pinky_y_pts = rim_points[on_pinky_lip, 1]
    base_pinky = FRONT_RISE * (1 - front_lift_share(pinky_y_pts))
    corner_fade = smoothstep(np.clip((pinky_y_pts - rim_points[corner, 1]) / 10.0, 0, 1))
    rise[on_pinky_lip] = base_pinky + (1.0 - corner_fade) * (corner_rise - base_pinky)
    return rise


# ---------------------------------------------------------------- the edge behind the thumbs
# The deck, the dip between the openings, the flank and the raised side each run along this edge in their own way, and
# added up they make it wave. So there, as beside the little finger, the edge is one arch, from the top of the rise
# beside B to the back corner of the thumbs' outer side. It ends at the rules' heights. In between, and around the
# corner onto the outer side, it bends one way only, and is otherwise as close to the rules as it can be.
def arch_behind_thumbs(z):
    """The rim's heights, with that arch."""
    n = len(rim_points)
    outer_side = np.flatnonzero((rim_points @ thumb_side_normal > outer_edge - 1.0) & ~on_main_edge)
    corner = int(outer_side[np.argmax(rim_points[outer_side, 1])])
    step = 1 if rim_points[(corner + 1) % n, 1] > rim_points[corner - 1, 1] else -1
    behind = [corner]
    while thumb_share[(behind[-1] + step) % n] > 0.5 and len(behind) < n:
        behind.append((behind[-1] + step) % n)
    behind = np.array(behind[::-1])
    rule = z[behind]
    slopes = np.gradient(rule, rim_step)
    # Start the arch after any steep initial rise beside B (steeper than the secant to the edge's top); if B already
    # sits near the thumbs' height, arch the full run from the start instead of skipping U2's corner.
    top = int(np.argmax(rule))
    k = np.arange(0, top + 1)
    too_steep = slopes[k] * (top - k) * rim_step > rule[top] - rule[k]
    start = int(k[too_steep][-1]) + 1 if too_steep.any() else 0
    if start >= top:
        start = 0
    behind, rule = behind[start:], rule[start:]
    # How far the arch is below the corner's tangent, t from there back: the turn at the corner, then the bend, in
    # shares that are never negative (nnls), so it bends one way. The start's height is asked for far more strongly than
    # the others.
    t = np.linspace(1, 0, len(rule))
    tangent = rule[-1] - slopes[-1] * (len(rule) - 1) * rim_step * t
    sinks = np.stack([t] + [BPoly(share[:, None], [0, 1]).antiderivative(2)(t) for share in np.eye(3)], 1)
    weight = np.where(t == 1, 1e3, 1.0)
    shares = nnls(sinks * weight[:, None], (tangent - rule) * weight)[0]
    z = z.copy()
    z[behind] = tangent - sinks @ shares
    return z


SHELF_PLANE = SHELF_PLANE + np.array([SHELF_TILT * shelf_level_y, 0, -SHELF_TILT])
thumb_corner_z, on_thumb_corner, thumb_corner_fall, thumb_round_share = thumb_corner_lip(rim_points, rim_z)
rim_z = arch_behind_thumbs(rim_z + rim_lift(rim_points, rim_z))
front_rise_z = raised_front(rim_z)
rim_z = rim_z + front_rise_z
outline_z = outline_z + outline_lift(outline_points)


def pinky_edge_line(z):
    """The outline's heights with the pinky side's edge from the home row to slope_end_y: beside the Z row's and the
    bottom key it stands as high above the key as beside the home row's. It goes on with the bottom key's tilt until it
    meets the palm's edge, carried straight on from slope_end_y, and turns onto that as widely as the way from
    slope_end_y allows: as one parabola, from slope_end_y to as far behind the place where the two lines meet.
    Also the heights without that turn: the palm rest's edge is as if it were not there (stage 07)."""
    home, *front_keys = OUTER_KEYS[2:]
    side = np.flatnonzero(outline_points[:, 0] < pinky_side_x + 0.01)
    side = side[np.argsort(outline_points[side, 1])]
    y, old_z = outline_points[side, 1], z[side]
    height = height_beside(home, pinky_side_x, y, old_z)
    knots = np.array([beside_middle(key, pinky_side_x, height) for key in [*front_keys[::-1], home]])
    tilt = front_keys[-1]['M'][2, 1] / front_keys[-1]['M'][1, 1]
    keys_line = CubicSpline(*knots.T, bc_type=((1, tilt), (1, slope_at(y, old_z, knots[-1, 0]))))
    (key_y, key_z), end_z = knots[0], np.interp(slope_end_y, y, old_z)
    palm_slope = slope_at(y, old_z, slope_end_y - 1)
    beside_keys = np.where(y > key_y, keys_line(np.maximum(y, key_y)), key_z + tilt * (y - key_y))
    palm_edge = end_z + palm_slope * (y - slope_end_y)
    if palm_slope > tilt + 1e-6:
        meet = (key_z - tilt * key_y - end_z + palm_slope * slope_end_y) / (palm_slope - tilt)
        hw = (meet - slope_end_y) * (palm_slope - tilt)
    else:
        hw = -1.0
    if hw > 0.5:
        turned = palm_edge - hinge(palm_edge - beside_keys, hw)
    elif key_y > slope_end_y + 1.0:
        bridge = CubicHermiteSpline([slope_end_y, key_y], [end_z, key_z], [palm_slope, tilt])
        turned = np.where(y < key_y, bridge(np.clip(y, slope_end_y, key_y)), beside_keys)
    else:
        turned = beside_keys
    own = (y > slope_end_y) & (y < knots[-1, 0])
    turned_z, sharp_z = z.copy(), z.copy()
    turned_z[side[own]], sharp_z[side[own]] = turned[own], np.minimum(palm_edge, beside_keys)[own]
    return turned_z, sharp_z


outline_z, palm_outline_z = pinky_edge_line(outline_z)
