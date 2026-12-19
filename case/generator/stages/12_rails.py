"""Stage 12: the rails that hold the controller board, the cable channels, and the USB-C port's height.

The controller board, its place and the USB-C extender are in stage 04 (see there). With the cover off,
the board slides in from the back between two rails, up to a stop. The battery lies under it.

Takes:    the controller's place and its helpers (04); the top (07); the dimensions of stage 10.
Provides: controller_rails, rails_plan     the rails as a solid / in plan
          RAIL_END_CLEARANCE, RAIL_STOP_T  end clearance and thickness of the front stop
          cable_channels                   flat cable channels along the cover: (name, plan,
                                           length)
Stops:    if the USB port is too low for the cover's ledge or too high for the top.
"""

# ---- rails
RAIL_SIDE = setting('RAIL_SIDE', 0.4)  # clearance beside the board
RAIL_WALL = setting('RAIL_WALL', 1.6)  # wall thickness
RAIL_LEDGE = setting('RAIL_LEDGE', 2.0)  # width of the ledge under the board
RAIL_LIP_W = setting('RAIL_LIP_W', 1.5)  # the lip over the board: width, thickness
RAIL_LIP_T = setting('RAIL_LIP_T', 1.5)
RAIL_TOP_CLEARANCE = setting('RAIL_TOPCLR', 0.35)  # clearance between the board and the lip
RAIL_END_CLEARANCE = setting('RAIL_ENDCLR', 0.2)  # clearance at the front stop
RAIL_STOP_T = setting('RAIL_STOP_T', 1.6)  # thickness of the front stop
RAIL_EMBED = setting('RAIL_EMBED', 0.5)  # the rails sink this deep into the cover
RAIL_FLARE = setting('RAIL_FLARE', 0.8)  # the rails widen at the back: by this much, and over this length
RAIL_FLARE_L = setting('RAIL_FLARE_L', 0.8)

# ---------------------------------------------------------------- the USB port's height
PORT_HALF_H = 3.5  # half height of the USB port's plate


def check_port_height(x, half_w):
    """Stop if what is behind the port hits the ledge of the cover, or the top of the case."""
    ledge_top = COVER_T + LEDGE_HEIGHT + max(COVER_INSET + LEDGE_WIDTH - OUTER_WALL_T, 0.0)
    xs = np.linspace(x - half_w, x + half_w, 9)
    top = min(float(top_spline.ev(wall_y(q) - 2.0, q)) for q in xs) - TOP_T
    least, most = ledge_top + PORT_HALF_H - 0.2, top - PORT_HALF_H
    if not least - 1e-6 <= usb_z <= most:  # odyssey.py raises a low port to this least, summed in another order
        sys.exit(
            'case.usb_port_height is %g, but must be from %.1f to %.1f: between the ledge of the bottom'
            ' cover (cover_thickness, cover_ledge) and the top of the case' % (usb_z, least, most)
        )


check_port_height(usb_x, 16)

# ---------------------------------------------------------------- rails as solids
rail_outer_w = BOARD_HALF_W + RAIL_SIDE + RAIL_WALL
rail_front_u = -BOARD_HALF_L - RAIL_END_CLEARANCE - RAIL_STOP_T


def rails_solid():
    """The two rails that the controller board slides into, with stops at the front.

    Built in the board's own axes (u along the board, w across it, z up), then moved to its place.
    """
    u0, u1 = rail_front_u, BOARD_HALF_L
    z0 = COVER_T - RAIL_EMBED
    lip_z = controller_top_z + RAIL_TOP_CLEARANCE
    top_z = lip_z + RAIL_LIP_T
    inner_w = BOARD_HALF_W + RAIL_SIDE

    def rail(side):
        """One of the two rails. side: +1 or -1 in w."""
        profile = [
            (BOARD_HALF_W - RAIL_LEDGE, z0),
            (rail_outer_w, z0),
            (rail_outer_w, top_z),
            (BOARD_HALF_W - RAIL_LIP_W, top_z),
            (BOARD_HALF_W - RAIL_LIP_W, lip_z),
            (inner_w, lip_z),
            (inner_w, controller_bottom_z),
            (BOARD_HALF_W - RAIL_LEDGE, controller_bottom_z),
        ]
        profile = [(side * w, z) for w, z in profile]
        if side < 0:
            profile = profile[::-1]
        # extrude makes it upright: this matrix lays it down along u
        along_u = np.array([[0, 0, 1, u0], [1, 0, 0, 0], [0, 1, 0, 0]], float)
        return m3.Manifold.extrude(m3.CrossSection([profile]), u1 - u0).transform(along_u)

    def front_stop(side):
        near, far = BOARD_HALF_W - RAIL_LEDGE - 1.0, inner_w + 0.5 * RAIL_WALL
        w0, w1 = (near, far) if side > 0 else (-far, -near)
        return m3.Manifold.cube([RAIL_STOP_T, w1 - w0, (lip_z - 0.3) - z0]).translate([u0, w0, z0])

    def lead_in():
        """The cut that widens the rails at the back."""

        def mouth(u, grow_w, grow_z):
            height = (lip_z + grow_z) - (controller_bottom_z - grow_z)
            slab = m3.Manifold.cube([0.01, 2 * (inner_w + grow_w), height])
            return slab.translate([u, -(inner_w + grow_w), controller_bottom_z - grow_z])

        # half a mm longer, so that it cuts all the way through
        scale = (RAIL_FLARE_L + 0.5) / RAIL_FLARE_L
        start = mouth(u1 - RAIL_FLARE_L - 0.05, -0.05, -0.03)
        end = mouth(u1 + 0.5, RAIL_FLARE * scale, 0.7 * RAIL_FLARE * scale)
        return m3.Manifold.batch_hull([start, end])

    def rounded_plan():
        """Round the rails' outer corners, as the front ones are close to ears."""
        radius = RAIL_SIDE + RAIL_WALL
        plan = m3.CrossSection.square([u1 - u0 + 0.02, 2 * rail_outer_w + 0.02])
        plan = plan.translate([u0 - 0.01, -rail_outer_w - 0.01])
        plan = plan.offset(-radius, m3.JoinType.Round, circular_segments=48)
        plan = plan.offset(radius, m3.JoinType.Round, circular_segments=48)
        return m3.Manifold.extrude(plan, top_z - z0 + 2.0).translate([0.0, 0.0, z0 - 1.0])

    parts = [rail(1.0), front_stop(1.0), rail(-1.0), front_stop(-1.0)]
    rails = m3.Manifold.batch_boolean(parts, m3.OpType.Add) - lead_in()
    return (rails ^ rounded_plan()).transform(controller_frame[:3, :])


controller_rails = rails_solid()
rails_plan = Polygon(
    [
        controller_xy(u, w)
        for u, w in (
            (rail_front_u, -rail_outer_w),
            (BOARD_HALF_L, -rail_outer_w),
            (BOARD_HALF_L, rail_outer_w),
            (rail_front_u, rail_outer_w),
        )
    ]
)
rails_plan = rails_plan.buffer(-(RAIL_SIDE + RAIL_WALL), join_style=1).buffer(
    RAIL_SIDE + RAIL_WALL, join_style=1
)

# ---------------------------------------------------------------- flat cable channels
# A flat cable runs along the cover, from its connector on a key board to the rails, and there up
# over the rail. It needs a channel unless its connector is right above the rails. These are the (u,
# w) of the connectors J3 and J5 on the controller board: LAYOUT in pcb/controller/gen_controller.py,
# u = 43 - y and w = 22.5 - x.
CONTROLLER_FFC = {'well': (-9.0, -18.7), 'thumb': (-39.2, 1.5)}


def ribbon_channel(connector):
    """A connector's channel as (name, outline, length), or None."""
    local = np.array([connector.x, connector.y, -BOARD_HALF - connector.height, 1.0])
    start = (BOARD_KEYS[connector.kid]['T'] @ local)[:2]
    if connector.ffc_w <= 0 or rails_plan.contains(Point(start)):
        channel = None
    else:
        target = Point(controller_xy(*CONTROLLER_FFC[connector.name.split()[0]]))
        end = np.asarray(shapely.ops.nearest_points(rails_plan.exterior, target)[0].coords[0])
        path = LineString([start, end + connector.ffc_w * unit(end - start)])
        plan = path.buffer(connector.ffc_w / 2 + FLEX_CLEARANCE, cap_style=2).difference(rails_plan)
        channel = connector.name, largest_polygon(plan.buffer(0)), np.linalg.norm(end - start)
    return channel


cable_channels = [channel for channel in map(ribbon_channel, connectors) if channel]

# ---------------------------------------------------------------- report
with_channel = [name for name, _, _ in cable_channels]
without_channel = [c.name for c in connectors if c.ffc_w > 0 and c.name not in with_channel]
print(
    'FFC channels: %s; none for %s (J1 over the controller rails)'
    % (
        ', '.join('%s %.1f mm to the rails' % (name, length) for name, _, length in cable_channels),
        ', '.join(without_channel) or 'nothing',
    )
)
print(
    'controller vs PCB clearance (CFLEX, already +%.1f): %.4f mm3; rails vs the controller %.4f mm3;'
    ' rails %.0f mm3'
    % (
        FLEX_CLEARANCE,
        (controller ^ flex_room).volume(),
        (controller ^ controller_rails).volume(),
        controller_rails.volume(),
    )
)
