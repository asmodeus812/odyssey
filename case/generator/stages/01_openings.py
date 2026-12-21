"""Stage 01: the opening in the case for each key column, seen from above.

A column's opening is the outline of its keycaps, with nearly straight runs made exactly straight.
Stage 03 joins the columns into one opening.

Takes:    the keys and cap outlines of stage 00.
Provides: COLUMN_IDS                   key ids of each column 0..6
          column_openings              plan outline of each column's opening
          merge_straight_runs          merge a polygon's nearly straight runs
          cross2                       2D cross product
          round_poly                   round a polygon's corners
          round_shallow_bends          round a polygon's shallow bends with a large radius
          CONVEX_ROUND, CONCAVE_ROUND  corner radii
          MERGE_TOLERANCE              how far merged runs may be from straight
"""

# with a small clearance, a smaller radius: the rounded corners must not come closer to the caps
CONVEX_ROUND = setting('RCVX', min(1.5, 1.5 * CAP_CLEARANCE))
CONCAVE_ROUND = setting('RCCV', 1.5)
MERGE_TOLERANCE = setting('DPTOL', 0.5)


# ---------------------------------------------------------------- straight edges
cross2, merge_straight_runs = case_keys.cross2, case_keys.merge_straight_runs  # shared with the layout's steps


# ---------------------------------------------------------------- round corners
# A corner that turns by less than this is cut by points spaced evenly along the outline no more than a round of radius
# r is cut by points r apart: (r / 2) sin(turn / 2) = r (1 - cos 30 deg), 31 deg. Stage 07's EDGE_STEP is at most
# stage 03's SHARP_CORNER_ROUND, so the shell's wall follows such a corner as closely as it follows that round.
FOLLOWED_TURN = 2 * np.arcsin(2 * (1 - np.cos(np.radians(30))))


def sharp_convex_corners(polygon, turn):
    """The corners of a polygon's outline that turn by more than turn, convex ones only. The steps of less than 0.1
    micron that buffering leaves are not corners.
    """
    points = np.asarray(orient(polygon.simplify(1e-4), 1.0).exterior.coords[:-1])
    before, after = points - np.roll(points, 1, 0), np.roll(points, -1, 0) - points
    turns = np.arctan2(before[:, 0] * after[:, 1] - before[:, 1] * after[:, 0], (before * after).sum(1))
    return points[turns > turn]


def round_poly(poly, convex_r, concave_r, case=(), case_r=0.0):
    """Round a polygon's corners, its convex ones by convex_r and its concave ones by concave_r; straight edges stay
    where they are. case: regions outside the polygon that stay outside it, whose corners with it are rounded by
    case_r (<= concave_r) instead. That closing changes nothing else: what concave_r has rounded, a smaller radius
    leaves as it is. Where a case region's edge meets a round's arc, the corner it leaves sticks into the case; where
    it turns by more than FOLLOWED_TURN, it is rounded by case_r too.
    """

    def grown(region, distance):
        return region.buffer(distance, join_style=1, quad_segs=32)

    rounded = grown(grown(grown(poly, -convex_r), convex_r + concave_r), -concave_r)
    if case:
        case = unary_union(case)
        rounded = largest_polygon(grown(grown(rounded.difference(case), case_r), -case_r))
        tips = [
            Point(p).buffer(2 * case_r)
            for p in sharp_convex_corners(rounded, FOLLOWED_TURN)
            if case.distance(Point(p)) < case_r
        ]
        if tips:
            # the opened outline there, cut out across the round's arcs (the two outlines run together elsewhere)
            tips = unary_union(tips)
            opened = grown(grown(rounded, -case_r), case_r)
            rounded = unary_union([rounded.difference(tips), opened.intersection(tips)])
    return largest_polygon(rounded)


# Where an edge bends only slightly, the normal small corner radius would show as a streak in the
# surface. So a bend below MAX_BEND gets a much larger radius, limited by two rules: the arc stays
# within BENDDEV of the sharp corner, and takes up at most BENDFR of the shorter edge. If that gains
# almost nothing, the bend stays sharp.
MAX_BEND = np.radians(setting('BENDMAX', 25.0))
BEND_DEVIATION = setting('BENDDEV', 0.15)
BEND_EDGE_SHARE = setting('BENDFR', 0.4)
ARC_STEP = 0.5  # shorter than MIN_SEGMENT (stage 05), or an arc would count as a straight edge


def round_shallow_bends(poly):
    """Round a polygon's shallow bends."""
    corners = np.asarray(orient(poly, 1.0).exterior.coords[:-1])
    points = []
    for i, corner in enumerate(corners):
        before, after = corner - corners[i - 1], corners[(i + 1) % len(corners)] - corner
        length_in, length_out = np.linalg.norm(before), np.linalg.norm(after)
        dir_in, dir_out = before / length_in, after / length_out
        cross = cross2(dir_in, dir_out)
        turn = abs(np.arctan2(cross, dir_in @ dir_out))
        half = max(turn, 1e-3) / 2
        tangent = min(
            BEND_DEVIATION / (1 / np.cos(half) - 1) * np.tan(half),
            BEND_EDGE_SHARE * min(length_in, length_out),
        )
        radius = tangent / np.tan(half)
        deviation = radius * (1 / np.cos(turn / 2) - 1)
        if np.radians(0.5) < turn < MAX_BEND and deviation >= BEND_DEVIATION / 2:
            side = np.sign(cross)
            start = corner - tangent * dir_in
            centre = start + radius * side * np.array([-dir_in[1], dir_in[0]])
            start_angle = np.arctan2(*(start - centre)[::-1])
            n = max(2, int(np.ceil(radius * turn / ARC_STEP)))
            angle = start_angle + side * turn * np.arange(n + 1) / n
            points += list(centre + radius * np.c_[np.cos(angle), np.sin(angle)])
        else:
            points.append(corner)
    return orient(Polygon(points), 1.0)


# ---------------------------------------------------------------- columns
COLUMN_IDS = {c: [i for i in CAP_OUTLINES if i.startswith('c%d' % c)] for c in range(OUTER_COL, INNER_COL + 1)}
column_openings = {
    c: case_keys.column_opening([CAP_OUTLINES[i] for i in ids], MERGE_TOLERANCE) for c, ids in COLUMN_IDS.items()
}

# If the fronts of two neighbouring columns are nearly level, they are made one straight line, as a
# tiny step would look like a mistake. The wedge between the two is added to the opening.
MAX_FRONT_WEDGE = setting('FJOIN', 1.0)


def is_front_wedge(wedge, front_key_y):
    """Is this gap one that runs along in front of the front keys?"""
    left, front, right, back = wedge.bounds
    runs_along_front = right - left >= 3 * (back - front)
    return wedge.area >= 1e-4 and wedge.centroid.y <= front_key_y and runs_along_front


def join_fronts(column):
    """Give the small wedge between the fronts of a column and the next to one of them: the column
    whose front edge it lies against. Without that the opening would have a narrow notch there.
    """
    left, right = column_openings[column], column_openings[column + 1]
    both = unary_union([left, right])
    hull = both.convex_hull
    gaps = hull.difference(both)
    front_key_y = min(KEY[i]['M'][1, 3] for i in COLUMN_IDS[column] + COLUMN_IDS[column + 1])
    for wedge in getattr(gaps, 'geoms', [gaps]):
        if is_front_wedge(wedge, front_key_y):
            depth = max(hull.exterior.distance(Point(p)) for p in wedge.exterior.coords)
            touch_left = shapely.snap(left, wedge, 1e-6).exterior.intersection(wedge).length
            touch_right = shapely.snap(right, wedge, 1e-6).exterior.intersection(wedge).length
            in_front_of_left = wedge.distance(left.exterior) < 1e-6 and touch_left > touch_right
            owner = column if in_front_of_left else column + 1
            if depth <= MAX_FRONT_WEDGE:
                column_openings[owner] = orient(
                    add_touching([column_openings[owner]], wedge).buffer(0), 1.0
                )


for column in range(OUTER_COL, INNER_COL):
    join_fronts(column)
