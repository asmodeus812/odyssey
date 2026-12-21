"""Stage 16: a window in the shelf for the display.

The display is a 0.91 inch 128 x 32 OLED module (SSD1306, Hansheng HS91L02W2C01): a small circuit
board with a glass panel on it. Its sizes below are from the datasheet, +-0.2 mm. It lies along the
inner side wall, pins to the back. Its glass sits in a seat under a lip of the top, skin_min thick:
the opening in the lip shows only the glass's viewing area, so no light from inside the case comes
past the glass's edges. A pocket under the seat holds its board.

Coordinates on the module: s along it, to the back; w across it; n up, out of the shelf. The origin
is the middle of the window, on the shelf: the glass's top is LIP lower.

Takes:    the shelf; the top on the fine grid, and the place and size of the glass's seat (07);
          SKIN_MIN (02); the interior's top (13); body.
Provides: body                               with the window and the pocket cut
          display_centre, display_along, display_across, display_normal
                                             the window's middle on the shelf; the module's s, w and n
          LIP, glass_top                     the lip's thickness; n of the glass's top
          VIEW_LENGTH ... VIEW_OFFSET        the viewing area on the glass
          display_module, display_wire_room  the module as a solid; the room for its wires
"""

# The module, in mm.
# case/scripts/display_plate.py reads the lines down to PIN_ROW, and that of DISPLAY_PCB_CLEARANCE, from
# this file as text.
DISPLAY_PCB_SIZE = (38.0, 12.0)  # length and width of its circuit board
DISPLAY_PCB_T = 1.2  # thickness
GLASS_LENGTH = 30.0
GLASS_WIDTH = 11.56
GLASS_HEIGHT = 1.4  # above the PCB
GLASS_START = 5.5  # from the pin end
# The viewing area, the black frame round the pixels. Across, the drawing does not give its place: drawn, it lies
# 0.83 off the glass's middle, toward the SDA pin.
VIEW_LENGTH = 24.38
VIEW_WIDTH = 7.58
VIEW_START = 6.6  # from the pin end
VIEW_OFFSET = 0.83
TOLERANCE = 0.2  # of every size and place on the drawing
PIN_ROW = 1.5  # the pins are this far from the module's end
DISPLAY_PCB_CLEARANCE = setting('OLED_PC', 0.3)  # clearance around the PCB


# ---------------------------------------------------------------- placing the module
centre_x, centre_y = window_centre
centre_column = int(np.argmin(np.abs(fine_x - centre_x)))

display_centre = np.array([centre_x, centre_y, float(shelf(centre_x, centre_y))])
display_normal = unit([-SHELF_PLANE[1], -SHELF_PLANE[2], 1.0])
display_along = unit([0.0, 1.0, SHELF_PLANE[2]])
display_across = np.cross(display_normal, display_along)
module_to_world = np.c_[display_along, display_across, display_normal, display_centre]


def module_box(s0, s1, w0, w1, n0, n1, world=True):
    """A box on the module, as a solid in the world (world=False: in the module's own axes)."""
    box = m3.Manifold.cube([s1 - s0, w1 - w0, n1 - n0]).translate([s0, w0, n0])
    return box.transform(module_to_world) if world else box


# s of the board's two ends
pcb_far = -GLASS_LENGTH / 2 - (DISPLAY_PCB_SIZE[0] - GLASS_START - GLASS_LENGTH)
pcb_pins = GLASS_LENGTH / 2 + GLASS_START
pcb_half_w = DISPLAY_PCB_SIZE[1] / 2


# ---------------------------------------------------------------- lip, seat and pocket
# The glass's seat is the size of the window in stage 07: the glass and its clearance. Over it, the top is a lip, as
# thick as the thinnest top may be. The opening in the lip shows the viewing area wherever the glass may lie: in its
# place on the glass (TOLERANCE) and in the seat (GLASS_CLEARANCE). The right half is the left one mirrored, but its
# display is not, so the opening is as wide on both sides of the middle, for the 0.83 that the viewing area lies off
# it. The lip covers the glass's edge all around, and with it the gap between the glass and the seat.
LIP = SKIN_MIN
LIP_EDGE = 0.4  # the lip's edge stands straight this high over the glass, then the opening widens at 45 degrees
opening_margin = TOLERANCE + GLASS_CLEARANCE
opening_far = pcb_pins - VIEW_START - VIEW_LENGTH - opening_margin  # s of its ends
opening_pins = pcb_pins - VIEW_START + opening_margin
opening_half_w = VIEW_WIDTH / 2 + VIEW_OFFSET + opening_margin
LIP_CHAMFER = LIP - LIP_EDGE


def window_cut():
    """What to cut out for the window: the seat for the glass, and over it the opening in the lip, with a bevel
    around its top.
    """
    length, width = WINDOW_HALF_L, WINDOW_HALF_W
    seat = module_box(-length, length, -width, width, -LIP - GLASS_HEIGHT - 0.01, -LIP)
    opening = module_box(opening_far, opening_pins, -opening_half_w, opening_half_w, -LIP - 0.01, 0.51)
    chamfer_foot = module_box(
        opening_far, opening_pins, -opening_half_w, opening_half_w, -LIP_CHAMFER - 0.01, -LIP_CHAMFER
    )
    chamfer_top = module_box(
        opening_far - LIP_CHAMFER - 0.5,
        opening_pins + LIP_CHAMFER + 0.5,
        -opening_half_w - LIP_CHAMFER - 0.5,
        opening_half_w + LIP_CHAMFER + 0.5,
        0.5,
        0.51,
    )
    chamfer = m3.Manifold.batch_hull([chamfer_foot, chamfer_top])
    return m3.Manifold.batch_boolean([seat, opening, chamfer], m3.OpType.Add)


def pocket_cut():
    """The pocket for the board, from inside the case up to the board's top."""
    return module_box(
        pcb_far - DISPLAY_PCB_CLEARANCE,
        pcb_pins + DISPLAY_PCB_CLEARANCE,
        -DISPLAY_PCB_SIZE[1] / 2 - DISPLAY_PCB_CLEARANCE,
        DISPLAY_PCB_SIZE[1] / 2 + DISPLAY_PCB_CLEARANCE,
        -LIP - TOP_T - 3.0,
        -LIP - GLASS_HEIGHT,
    )


# Don't join these lines into one expression: the library would combine the solids in another order
# and make different triangles.
volume_before = body.volume()
window, pocket = window_cut(), pocket_cut()
if HAS_DISPLAY:
    body = body - (window + pocket)
print(
    'OLED: inner wall x %.2f, round start %.2f; window wall-side edge margin %.1f from the round (%.2f'
    ' from the outline); centre x %.2f, y %.2f;'
    ' centre z %.2f; normal (%.4f %.4f %.4f), along (%.4f %.4f %.4f); removed %.1f mm3'
    % (
        window_wall_x,
        window_wall_x - OUTER_ROUND,
        WINDOW_TO_EDGE,
        window_wall_x - (centre_x + WINDOW_HALF_W),
        centre_x,
        centre_y,
        display_centre[2],
        *display_normal,
        *display_along,
        volume_before - body.volume(),
    )
)
print(
    'OLED: seat %.2f x %.2f, glass top %.2f below the shelf; opening %.2f x %.2f, %.2f toward the pin end (+%.2f'
    ' chamfer over a %.2f edge); lip over the glass edge: sides %.2f, far end %.2f, pin end %.2f; pocket %.2f x %.2f,'
    ' PCB top plane %.2f below the shelf'
    % (
        2 * WINDOW_HALF_L,
        2 * WINDOW_HALF_W,
        LIP,
        opening_pins - opening_far,
        2 * opening_half_w,
        (opening_pins + opening_far) / 2,
        LIP_CHAMFER,
        LIP_EDGE,
        GLASS_WIDTH / 2 - opening_half_w,
        opening_far + GLASS_LENGTH / 2,
        GLASS_LENGTH / 2 - opening_pins,
        pcb_pins - pcb_far + 2 * DISPLAY_PCB_CLEARANCE,
        DISPLAY_PCB_SIZE[1] + 2 * DISPLAY_PCB_CLEARANCE,
        LIP + GLASS_HEIGHT,
    )
)
centre_row = int(np.argmin(np.abs(fine_y - centre_y)))
inner_z, outer_z = interior_top[centre_row, centre_column], visible_top[centre_row, centre_column]
print(
    'OLED: interior top at the centre z %.2f (top %.2f): skin %.2f vertical, %.2f normal'
    % (inner_z, outer_z, outer_z - inner_z, (outer_z - inner_z) * display_normal[2])
)


# ---------------------------------------------------------------- the module as a solid
glass_top = -LIP
pcb_bottom = glass_top - GLASS_HEIGHT - DISPLAY_PCB_T
pin_s = pcb_pins - PIN_ROW


def header_solid():
    """The pin strip under the board, in the module's own axes."""
    strip = module_box(pin_s - 1.27, pin_s + 1.27, -5.08, 5.08, pcb_bottom - 2.5, pcb_bottom, world=False)
    pin_bottom, pin_top = pcb_bottom - 5.5, pcb_bottom + 0.01
    pins = [
        module_box(pin_s - 0.32, pin_s + 0.32, w - 0.32, w + 0.32, pin_bottom, pin_top, world=False)
        for w in (-3.81, -1.27, 1.27, 3.81)
    ]
    return strip + m3.Manifold.batch_boolean(pins, m3.OpType.Add)


# joined in the module's own axes, where the touching faces are exactly level, then placed in the world
pcb = module_box(pcb_far, pcb_pins, -pcb_half_w, pcb_half_w, pcb_bottom, glass_top - GLASS_HEIGHT, world=False)
glass = module_box(
    -GLASS_LENGTH / 2,
    GLASS_LENGTH / 2,
    -GLASS_WIDTH / 2,
    GLASS_WIDTH / 2,
    glass_top - GLASS_HEIGHT,
    glass_top,
    world=False,
)
header = header_solid()
display_module = m3.Manifold.batch_boolean([pcb, glass, header], m3.OpType.Add).transform(module_to_world)
# four soldered wires, with 10 mm of room to bend
display_wire_room = module_box(
    pin_s - 1.6, pin_s + 1.6, -5.4, 5.4, pcb_bottom - 15.5, pcb_bottom - 5.5
)
