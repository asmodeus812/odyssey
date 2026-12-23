"""Stage 19: finish the cover, report on the parts, and write their files.

Takes:    case and palm (18); cover (14); the rails (12) and the controller (04); the display module
          (16).
Provides: body  the finished case, for the checks of stage 20
Writes:   the parts and mocks listed in generator.py.
"""


def export_stl(solid, path):
    mesh_from_solid(solid, merge=True).export(path)
    print('  wrote', path)


def bodies_of(solid):
    """The separate pieces of a solid, without tiny ones."""
    return [piece for piece in solid.decompose() if piece.volume() > 1.0]


# ---------------------------------------------------------------- the cover halves
# the cover is cut at the seam; the rails are added to the case's half
case_cover = (cover ^ prism(seam_strip(COVER_CLEARANCE / 2, 300), -5, 50)) - screw_holes(case_seam_ears)
palm_cover = (cover ^ prism(seam_strip(-300, -COVER_CLEARANCE / 2), -5, 50)) - screw_holes(palm_seam_ears)
rails_across_seam = (controller_rails - prism(seam_strip(COVER_CLEARANCE / 2, 300), -5, 50)).volume()
if rails_across_seam > 1e-3:
    sys.exit(
        'case.split_offset is %g, but must be larger: the seam cuts through the controller rails'
        ' (the cover_*, usb_* and battery_slot options move the controller)' % SPLIT_OFFSET
    )


def report_rails():
    rails_plan, cover_plan = controller_rails.project(), case_cover.project()
    stop_zone = m3.Manifold.cube([RAIL_STOP_T + 0.01, 400.0, 400.0])
    stop_zone = stop_zone.translate(
        [-BOARD_HALF_L - RAIL_END_CLEARANCE - RAIL_STOP_T - 0.005, -200.0, -200.0]
    )
    stops_plan = (controller_rails ^ stop_zone.transform(controller_frame[:3, :])).project()
    print(
        'controller rails on the case cover: rails plan %.1f mm2, outside the cover plan %.4f mm2; front'
        ' end stops plan %.1f mm2, outside the cover %.4f mm2; rails embedded in the cover %.1f mm3'
        % (
            rails_plan.area(),
            (rails_plan - cover_plan).area(),
            stops_plan.area(),
            (stops_plan - cover_plan).area(),
            (controller_rails ^ case_cover).volume(),
        )
    )


report_rails()
case_cover = case_cover + controller_rails

# ---------------------------------------------------------------- fit check (see fit.py)
# before PARTS: a quick build (run.py, level 2) stops right after it
fit_check.begin()
fit_parts = {'case': case, 'palm': palm, 'cover_case': case_cover, 'cover_palm': palm_cover}
fit_part_names = list(fit_parts)
for fit_i, fit_a in enumerate(fit_part_names):
    for fit_b in fit_part_names[fit_i + 1 :]:
        fit_check.overlap(
            fit_a, fit_b, fit_check.volume_of(fit_parts[fit_a], fit_parts[fit_b]), 'cover_clearance, split_offset'
        )
for fit_name in ('case', 'palm'):
    fit_check.overlap(
        'controller (+0.5)',
        fit_name,
        fit_check.volume_of(grown_controller, fit_parts[fit_name]),
        'battery_slot, cover_thickness, usb_cable_bend_radius',
    )
fit_switch = frame_solid(shapely.box(-11.6, -3.75, 11.6, 3.75), -1.0, 8.0, switch_frame)
if HAS_DISPLAY:
    fit_display = display_module + display_wire_room
    fit_display_neighbours = {
        'case': case,
        'palm': palm,
        'cover (case half)': case_cover,
        'controller': controller,
        'rails': controller_rails,
        'USB-C extender': usb_extender,
        'power switch': fit_switch,
        'key PCBs': all_boards,
        'PCB connectors': fit_board_rooms[1][1],
        'PCB bends': fit_board_rooms[0][1],
        'FFC channels': fit_check.union(
            [prism(plan, COVER_T, COVER_T + CABLE_ROOM) for _, plan, _ in cable_channels]
        ),
    }
    for fit_name, fit_part in fit_display_neighbours.items():
        fit_check.overlap(
            'display and its wires',
            fit_name,
            fit_check.volume_of(fit_display, fit_part),
            'display_wall_margin, the c6 options in [layout]',
        )
fit_check.pair('rails', 'case', 0.3, fit_check.gap_of(controller_rails, case, 0.3), 'rail_clearance')
for fit_name, fit_part in (
    ('cover ears', fit_corner_ears + fit_seam_ears),
    ('USB-C extender', usb_extender),
    ('controller', controller),
):
    fit_check.pair(
        'power switch', fit_name, 0.5, fit_check.gap_of(fit_switch, fit_part, 0.5), 'switch_offset, usb_port_offset'
    )
fit_skirts = fit_check.union([fit_check.skirt_space(key, skirt_corners(key)) for key in KEYS])
for fit_name in ('case', 'palm'):
    fit_check.overlap(
        'pressed keycap skirts',
        fit_name,
        fit_check.volume_of(fit_skirts, fit_parts[fit_name]),
        'key_clearance, rim_side, rim_front, rim_back, rim_thumb',
    )
fit_check.stop_if_failed('19')
fit_parts = fit_display_neighbours = None  # so that stage 20 can free the palm

# ---------------------------------------------------------------- report: the parts
PARTS = {'case': case, 'palm': palm, 'cover_case': case_cover, 'cover_palm': palm_cover}
for part, ears in (
    ('case', case_corner_ears + case_seam_ears),
    ('palm', palm_corner_ears + palm_seam_ears),
):
    positions = ', '.join('%s (%.1f, %.1f)' % (name, *position) for name, position in ears)
    print('  %s posts: %s' % (part, positions))
for part, solid in PARTS.items():
    bounds = solid.bounding_box()
    print(
        '  %-10s status %s, solids %d, volume %.0f mm3, z %.1f..%.1f'
        % (part, solid.status(), len(bodies_of(solid)), solid.volume(), bounds[2], bounds[5])
    )
part_names = list(PARTS)
for i, a in enumerate(part_names):
    for b in part_names[i + 1 :]:
        print('  interference %s / %s: %.4f mm3' % (a, b, (PARTS[a] ^ PARTS[b]).volume()))
print(
    'controller check: board + parts grown 0.5 vs case %.4f, palm %.4f, PCB clearance (+0.5) %.4f,'
    ' cover_case less rails %.4f mm3; min gap rails -> case %.2f mm, controller -> case %.2f mm,'
    ' controller -> rails %.2f mm (board in the channel)'
    % (
        (grown_controller ^ case).volume(),
        (grown_controller ^ palm).volume(),
        (controller ^ flex_room).volume(),
        (controller ^ (case_cover - controller_rails)).volume(),
        case.min_gap(controller_rails, 5.0),
        case.min_gap(controller, 5.0),
        controller_rails.min_gap(controller, 5.0),
    )
)
base_path = output_prefix[:-5] if output_prefix.endswith('_case') else output_prefix
export_stl(left_controller, base_path + '_ctrl.stl')
export_stl(controller_rails, base_path + '_rails.stl')

# ---------------------------------------------------------------- report: the display
print(
    'OLED: mock (PCB + glass + header) vs case %.4f, palm %.4f, cover_case %.4f mm3; wire room vs case'
    ' %.4f mm3'
    % (
        (display_module ^ case).volume(),
        (display_module ^ palm).volume(),
        (display_module ^ case_cover).volume(),
        (display_wire_room ^ case).volume(),
    )
)


def report_display_gaps():
    # the power switch behind the back wall
    switch = frame_solid(shapely.box(-11.6, -3.75, 11.6, 3.75), -1.0, 8.0, switch_frame)
    channels = [prism(plan, COVER_T, COVER_T + CABLE_ROOM) for _, plan, _ in cable_channels]
    with_wires = display_module + display_wire_room
    neighbours = {
        'controller board + parts': controller,
        'rails': controller_rails,
        'USB-C extender': usb_extender,
        'slide switch (approx)': switch,
        'key PCBs': all_boards,
        'PCB connectors': m3.Manifold.batch_boolean(
            [room for *_, room in connector_rooms], m3.OpType.Add
        ),
        'PCB bends': m3.Manifold.batch_boolean([bend['m'] for bend in board_bends], m3.OpType.Add),
        'FFC channels': m3.Manifold.batch_boolean(channels, m3.OpType.Add),
        'cover (case half)': case_cover - controller_rails,
    }
    for name, solid in neighbours.items():
        print(
            'OLED: gap module+header -> %-26s %6.2f mm, module+header+wire room %6.2f mm, overlap %.4f'
            ' mm3'
            % (
                name,
                display_module.min_gap(solid, 60.0),
                with_wires.min_gap(solid, 60.0),
                (with_wires ^ solid).volume(),
            )
        )


def module_points(s, w):
    """Points on the shelf over the module, at its s and w."""
    return display_centre + np.multiply.outer(s, display_along) + np.multiply.outer(w, display_across)


def ring_points(half_l, half_w):
    """Points around a rectangle on the module."""
    t = np.linspace(-1, 1, 41)
    s = np.r_[t * half_l, t * half_l, np.full(41, half_l), np.full(41, -half_l)]
    w = np.r_[np.full(41, half_w), np.full(41, -half_w), t * half_w, t * half_w]
    return module_points(s, w)


def points_over_gap():
    """Points on the glass's edge and in the gap between the glass and its seat."""
    gap_middle = (WINDOW_HALF_L - GLASS_CLEARANCE / 2, WINDOW_HALF_W - GLASS_CLEARANCE / 2)
    return np.concatenate([ring_points(GLASS_LENGTH / 2, GLASS_WIDTH / 2), ring_points(*gap_middle)])


def points_around_seat():
    """Points on the flat top around the glass's seat."""
    return np.concatenate(
        [ring_points(WINDOW_HALF_L + d, WINDOW_HALF_W + d) for d in (WINDOW_CHAMFER / 2, WINDOW_CHAMFER)]
    )


def points_over_view():
    """Points on the viewing area, where it lies on the left half's display and where on the right one's."""
    view_end = GLASS_LENGTH / 2 + GLASS_START - VIEW_START
    s = np.linspace(view_end - VIEW_LENGTH, view_end, 13)
    across = np.linspace(-VIEW_WIDTH / 2, VIEW_WIDTH / 2, 7)
    w = np.r_[across - VIEW_OFFSET, across + VIEW_OFFSET]
    return module_points(*[grid.ravel() for grid in np.meshgrid(s, w)])


def report_display_window():
    """Shine rays down the window's normal on the finished case. Over the glass's edge and the gap around the glass,
    they must meet the case above the glass's top: the lip covers them, so no light from inside comes past the glass.
    Around the seat, they must meet the flat top LIP above the glass's top. Over the viewing area they must meet no
    case above the glass's top.
    """
    if not HAS_DISPLAY:
        print('OLED: window check: no display window')
        return
    surface = mesh_from_solid(case)

    def height_over_glass(points):
        """How far above the glass's top each ray first meets the case; -inf where it meets none."""
        start = points + (LIP + 3.0) * display_normal
        hits, rays, _ = surface.ray.intersects_location(
            start, np.tile(-display_normal, (len(points), 1)), multiple_hits=False
        )
        height = np.full(len(points), -np.inf)
        height[rays] = (hits - display_centre) @ display_normal - glass_top
        return height

    gap = height_over_glass(points_over_gap())
    around = height_over_glass(points_around_seat())
    view = height_over_glass(points_over_view())
    ok = (gap > 1e-3).all() and (np.abs(around - LIP) <= WINDOW_FLAT).all() and (view <= 1e-3).all()
    print(
        'OLED: window check: over the glass edge and the gap around it %d of %d rays meet no case above the glass'
        ' (lowest %.3f); the top around the seat stands %.3f .. %.3f above the glass top (%d rays, need %.2f +- %.2f);'
        ' over the viewing area %d of %d rays meet the case above the glass: %s'
        % (
            np.sum(gap <= 1e-3),
            len(gap),
            gap.min(),
            around.min(),
            around.max(),
            len(around),
            LIP,
            WINDOW_FLAT,
            np.sum(view > 1e-3),
            len(view),
            'OK' if ok else 'FAIL',
        )
    )


report_display_gaps()
report_display_window()
if HAS_DISPLAY:
    export_stl(display_module, base_path + '_display.stl')


# ---------------------------------------------------------------- report: the split
def keycap_space(key, above_plate):
    """The space of a key's cap, from a height above its plate."""
    space = m3.Manifold.hull_points(cap_corners(key, low=above_plate))
    above = m3.Manifold.cube([100.0, 100.0, 100.0]).translate([-50.0, -50.0, above_plate])
    return (space ^ above).transform(key['M'][:3, :4])


def keycap_spaces(above_plate):
    return m3.Manifold.batch_boolean(
        [keycap_space(key, above_plate) for key in KEYS], m3.OpType.Add
    )


rejoined = case + palm
print(
    '  reassembled vs original body: original - parts %.1f mm3 (bolt holes, nut pockets, chamfer), parts'
    ' - original %.1f mm3 (seam bands, new posts)'
    % ((uncut_body - rejoined).volume(), (rejoined - uncut_body).volume())
)
uncut_body = rejoined = None  # each as large as the case
print(
    '  palm material inside keycap footprints above plate + 1.0: %.3f mm3'
    % (palm ^ keycap_spaces(1.0)).volume()
)
for part in ('palm', 'cover_case', 'cover_palm'):
    export_stl(PARTS[part], base_path + '_' + part + '.stl')
if os.path.exists(cover_path + '.stl'):
    os.remove(cover_path + '.stl')  # the cover before it was cut, from stage 14
print('split done %.1fs' % (time.time() - split_start_time))

# ---------------------------------------------------------------- report: the case
body = case
pieces = sorted(body.decompose(), key=lambda piece: -piece.volume())
print('bodies', len(pieces), [round(piece.volume()) for piece in pieces[:3]], body.status())
print('case material inside keycap space: %.3f mm3' % (body ^ keycap_spaces(6.5)).volume())
print(
    'case material inside keycap footprints above plate + 1.0: %.3f mm3'
    % (body ^ keycap_spaces(1.0)).volume()
)
for key in KEYS:
    blocked = body ^ keycap_space(key, 1.0)
    if blocked.volume() > 1e-3:
        bounds = np.round(blocked.bounding_box(), 1)
        print('   %s: %.3f mm3, bbox %s' % (key['id'], blocked.volume(), bounds))


# The thumb keys' lip, and all of the top around their opening, stands beside their caps: key_clearance outside the
# real cap's outline, at every height that the cap passes when pressed (case_keys.cap_outline makes the opening so).
# Inside the opening, between two thumb keys, the floor only stays below the caps (stage 09, keycap_space above).
def thumb_cap_side(key):
    """The space that a thumb key's opening leaves beside its cap: key_clearance around the real cap's outline (its
    profile's bottom-row cap, keycaps.real_footprint), from the bottom of its skirt when pressed up to keycap_height.
    """
    keycaps = case_keys.keycaps
    footprint = MultiPoint(keycaps.real_footprint(WELL_PROFILE, case_keys.THUMB_ROW, key['u'])).convex_hull
    ring = np.asarray(footprint.buffer(CAP_CLEARANCE, quad_segs=64).exterior.coords[:-1])
    pressed = keycaps.skirt_heights(WELL_PROFILE)[1]
    corners = np.r_[np.c_[ring, np.full(len(ring), pressed)], np.c_[ring, np.full(len(ring), CAP_TOP)]]
    return m3.Manifold.hull_points(corners).transform(key['M'][:3, :4])


opening_space = prism(joined_opening, -100.0, 400.0)
beside_thumbs = {
    key['id']: ((body ^ thumb_cap_side(key)) - opening_space).volume() for key in KEYS if key['id'] in THUMB_IDS
}
print(
    'case top within key_clearance of the thumb keycaps, pressed or not: %.3f mm3 (%s)'
    % (sum(beside_thumbs.values()), ', '.join('%s %.3f' % item for item in sorted(beside_thumbs.items())))
)

solid_pieces = [piece for piece in pieces if piece.volume() > 1.0]
enclosed_voids = [piece.volume() for piece in pieces if piece.volume() < 0]
print(
    'solid parts %d, enclosed voids %d (the controller box, %.0f mm3)'
    % (len(solid_pieces), len(enclosed_voids), sum(enclosed_voids))
)
crumbs = [piece for piece in pieces if abs(piece.volume()) < 1e-3]
print('  export: %d zero-volume boolean crumbs dropped' % len(crumbs))

# ---------------------------------------------------------------- write the case
if len(solid_pieces) == 1:
    kept = [piece for piece in pieces if abs(piece.volume()) >= 1e-3]
    finished = m3.Manifold.compose(kept)
else:
    finished = pieces[0]
pieces = solid_pieces = crumbs = kept = None  # copies of the case: only the finished one is written
mesh_from_solid(finished, merge=True).export(output_prefix + '.stl')
print('wrote %s %.1fs' % (output_prefix + '.stl', time.time() - start_time))
