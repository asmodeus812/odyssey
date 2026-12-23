"""gen_controller.py: make the controller boards. Runs in KiCad's python.

    python3 gen_controller.py [left] [right]  -> {left/controller_L,right/controller_R}.kicad_pcb
    python3 gen_controller.py pour <pcb>      fill the free area with ground copper, after routing

The board holds the nice!nano, a power switch, a reset button, sockets for the battery (J7) and for
a power switch in the case (J8), and three flat-cable connectors: to the key-well board (16 pins),
to the thumb board (10) and for add-ons (8). Each has a pin header with the same connections beside it, in
line with it: add-on and key well down the edge that their cables leave over, the thumbs across the front.

Based on a controller board licensed under CC BY 4.0 (see LICENSE).
"""

import json
import math
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lib'))
import parts  # noqa: E402

NANO_3D = '${KIPRJMOD}/../lib/nice_nano_v2.wrl'

SIDES = ('left', 'right')
RIGHT_ANGLES = (0, 90, 180, 270)

# ---------------------------------------------------------------- nets
# The key matrix: lines for columns c0 (outer) to c6 (inner), and for rows r0 to r6. Rows r5 and r6 are
# the lower and upper thumb row. See firmware/CROSSCHECK.md.
COLUMN_NETS = ['COL_0', 'COL_1', 'COL_2', 'COL_3', 'COL_4', 'COL_5', 'COL_6']
ROW_NETS = ['ROW_0', 'ROW_1', 'ROW_2', 'ROW_3', 'ROW_4', 'ROW_5', 'ROW_6']

# Pins 5 to 16 of the key-well connector. They must match WELL_PINS in pcb/well/gen_well.py.
WELL_MATRIX = ['c0', 'c1', 'c2', 'r4', 'r3', 'r2', 'r1', 'r0', 'c3', 'c4', 'c5', 'c6']
# Pins 6 to 10 of the thumb connector. They must match THUMB_PINS in pcb/thumbs/gen_thumbs.py.
THUMB_MATRIX = ['r6', 'r5', 'c3', 'c4', 'c5']

# the nice!nano's pins: 1 to 12 down one side, 13 to 24 up the other
NANO_PINS = {
    1: 'D1',
    2: 'D0',
    3: 'GND',
    4: 'GND',
    5: 'D2',
    6: 'D3',
    7: 'D4',
    8: 'D5',
    9: 'D6',
    10: 'D7',
    11: 'D8',
    12: 'D9',
    13: 'D10',
    14: 'D16',
    15: 'D14',
    16: 'D15',
    17: 'D18',
    18: 'D19',
    19: 'D20',
    20: 'D21',
    21: 'VCC',
    22: 'RST',
    23: 'GND',
    24: 'B+',
}
NANO_POWER = ('GND', 'VCC', 'B+', 'RST')

# What each pin is for, the same on both halves. The chip's maker recommends the pins marked * for
# slow signals only, so they all go to the key matrix. Fast signals use P0.06, P0.08, P0.17 and
# P0.20.
NANO_ROLES = {
    13: 'c0',  # P0.09 *
    14: 'c1',  # P0.10 *
    15: 'c2',  # P1.11 *
    16: 'c3',  # P1.13 *
    17: 'c4',  # P1.15 *
    18: 'c5',  # P0.02 *
    19: 'c6',  # P0.29 *
    20: 'r0',  # P0.31 *
    12: 'r1',  # P1.06 *
    11: 'r2',  # P1.04 *
    10: 'r3',  # P0.11
    9: 'r4',  # P1.00
    8: 'r5',  # P0.24
    7: 'r6',  # P0.22
    1: 'RGB_DIN',  # P0.06
    2: 'ADD_IO1',  # P0.08
    5: 'ADD_IO2',  # P0.17
    6: 'ADD_IO3',  # P0.20
}

# ---------------------------------------------------------------- placement
# mm: x from the outer edge, y from the top
WIDTH, HEIGHT = 32.0, 70.6
CORNER_RADIUS = 1.5
# where the boards are on the KiCad page
PAGE_X = {'left': 100.0, 'right': 155.0}
PAGE_Y = 50.0

# The middle of each part's pins. No pad is nearer than 2.4 mm to a long edge: the case's rails hold those.
LAYOUT = {
    'nano': (10.9, 29.0),  # covers x 2 to 19.8, y 12.5 to 45.5; the USB plug is over the board behind it
    'reset': (21.5, 5.3),  # beside the USB plug
    # for an M3 screw: room for a head 6.9 mm wide on both faces, clear of the rails and under the USB plug
    'hole': (5.85, 5.85),  # as far from the side as from the back edge
    # one column down the inner edge
    'addon': (27.9, 7.0),
    'addon_header': (27.43, 17.87),
    'well': (27.9, 32.76),
    'well_header': (27.43, 52.71),
    # in front of the nano
    'power': (10.9, 49.0),
    'battery': (14.9, 56.9),
    'power_button': (7.1, 56.9),
    # across the front
    'thumb': (24.4, 66.45),
    'thumb_header': (11.25, 66.45),
    'label': (13.4, 3.0),
}

# pin count, names of connector and header, direction of the pin rows, printed name
CONNECTORS = {
    'addon': (8, 'J1', 'J2', 'y', 'ADD-ON'),
    'well': (16, 'J3', 'J4', 'y', 'KEY WELL'),
    'thumb': (10, 'J5', 'J6', 'x', 'THUMBS'),
}

# Where pin 1 of each connector is. Pin 1 is the LED data line on every board. For J3 and J5 the end
# follows from how the cables lie in the case.
PIN1_END = {
    'left': {'addon': 'top', 'well': 'top', 'thumb': 'inner'},
    'right': {'addon': 'bottom', 'well': 'top', 'thumb': 'outer'},
}

mm = pcbnew.FromMM


def point(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def role_net(role):
    kind, number = role[0], role[1:]
    if kind == 'c' and number.isdigit():
        net = COLUMN_NETS[int(number)]
    elif kind == 'r' and number.isdigit():
        net = ROW_NETS[int(number)]
    else:
        net = role
    return net


def connector_nets():
    """The lines on each connector, from pin 1 on. All start with LED data, ground and power."""
    matrix = [role_net(role) for role in WELL_MATRIX]
    thumb_matrix = [role_net(role) for role in THUMB_MATRIX]
    # the LED data goes from the nano to the thumb board, the key-well board, then the add-on
    # connector
    return {
        'thumb': ['RGB_DIN', 'GND', 'VCC', 'THUMB_RET', 'T_SPARE', *thumb_matrix],
        'well': ['THUMB_RET', 'GND', 'VCC', 'WELL_RET', *matrix],
        'addon': ['WELL_RET', 'GND', 'VCC', 'A_SPARE2', 'A_SPARE1', 'ADD_IO3', 'ADD_IO2', 'ADD_IO1'],
    }


# ---------------------------------------------------------------- footprints
def set_model(footprint, path):
    model = pcbnew.FP_3DMODEL()
    model.m_Filename = path
    footprint.Models().clear()
    footprint.Add3DModel(model)


def draw_polygon(footprint, layer, points, width=0.12):
    for start, end in zip(points, points[1:] + points[:1]):
        line = pcbnew.PCB_SHAPE(footprint, pcbnew.SHAPE_T_SEGMENT)
        line.SetStart(point(*start))
        line.SetEnd(point(*end))
        line.SetLayer(layer)
        line.SetWidth(mm(width))
        footprint.Add(line)


def draw_rectangle(footprint, layer, x, y0, y1, width=0.12):
    draw_polygon(footprint, layer, [(-x, y0), (x, y0), (x, y1), (-x, y1)], width)


def add_nano_pin(footprint, number):
    """One pin of the controller module: its hole and its label. Pins 1 to 12 run down the left row, 13 to
    24 up the right one.
    """
    left = number <= 12
    place_in_row = number - 1 if left else 24 - number
    y = -13.97 + place_in_row * 2.54

    pad = pcbnew.PAD(footprint)
    pad.SetNumber(str(number))
    pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
    pad.SetLayerSet(pcbnew.PAD.PTHMask())
    shape = pcbnew.PAD_SHAPE_RECT if number == 1 else pcbnew.PAD_SHAPE_CIRCLE
    pad.SetShape(pcbnew.F_Cu, shape)
    pad.SetSize(pcbnew.F_Cu, point(1.75, 1.75))
    pad.SetDrillSize(point(1.1, 1.1))
    pad.SetPosition(point(-7.62 if left else 7.62, y))
    footprint.Add(pad)

    label = pcbnew.PCB_TEXT(footprint)
    label.SetText(NANO_PINS[number])
    label.SetLayer(pcbnew.F_SilkS)
    label.SetTextSize(point(0.8, 0.8))
    label.SetTextThickness(mm(0.12))
    label.SetPosition(point(-5.5 if left else 5.5, y))
    footprint.Add(label)


def make_nano():
    """The footprint of a nice!nano. Its USB port is at -y."""
    footprint = pcbnew.FOOTPRINT(None)
    footprint.SetFPID(pcbnew.LIB_ID('', 'nice_nano_v2'))
    footprint.SetValue('nice!nano v2')
    for number in NANO_PINS:
        add_nano_pin(footprint, number)
    draw_rectangle(footprint, pcbnew.F_SilkS, 8.89, -16.5, 16.5)
    draw_rectangle(footprint, pcbnew.F_SilkS, 4.5, -16.2, -14.8)  # USB
    draw_rectangle(footprint, pcbnew.F_Fab, 8.89, -16.5, 16.5, 0.1)
    draw_rectangle(footprint, pcbnew.F_CrtYd, 9.15, -16.75, 16.75, 0.05)
    return footprint


# ---------------------------------------------------------------- pad geometry
def pad_xy(footprint, number):
    """Position of a pad, in mm."""
    for pad in footprint.Pads():
        if pad.GetNumber() == str(number):
            position = pad.GetPosition()
            break
    else:
        raise KeyError(number)
    return pcbnew.ToMM(position.x), pcbnew.ToMM(position.y)


def pin_vector(footprint, start, end):
    (x0, y0), (x1, y1) = pad_xy(footprint, start), pad_xy(footprint, end)
    return x1 - x0, y1 - y0


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def runs_along(vector, axis):
    x, y = vector
    return (axis == 'y') == (abs(y) > abs(x))


def turn_until(footprint, fits):
    """Turn a footprint in steps of 90 degrees until fits() is true."""
    for angle in RIGHT_ANGLES:
        footprint.SetOrientationDegrees(angle)
        if fits():
            break
    else:
        raise RuntimeError(f'{footprint.GetReference()}: no orientation fits')


def centre_pins(footprint, x, y):
    """Move a footprint until the middle of its pins is at (x, y)."""
    pins = [(pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y)) for pad in footprint.Pads()]
    middle_x = sum(pin[0] for pin in pins) / len(pins)
    middle_y = sum(pin[1] for pin in pins) / len(pins)
    footprint.SetPosition(point(x - middle_x, y - middle_y))


# ---------------------------------------------------------------- the board
class ControllerBoard:
    def __init__(self, side):
        self.side = side
        self.inward = 1 if side == 'left' else -1  # direction of the inner edge on the KiCad page
        self.board = pcbnew.BOARD()
        self.nets = {}
        self.folder = os.path.join(HERE, side)

    def to_page(self, name):
        """Where on the KiCad page a part in LAYOUT is, in mm."""
        x, y = LAYOUT[name]
        if self.side == 'left':
            page_x = PAGE_X['left'] + x
        else:
            page_x = PAGE_X['right'] + WIDTH - x
        return page_x, PAGE_Y + y

    def net(self, name):
        if name not in self.nets:
            self.nets[name] = pcbnew.NETINFO_ITEM(self.board, name)
            self.board.Add(self.nets[name])
        return self.nets[name]

    def set_nets(self, footprint, nets):
        """Connect pads. nets: {pad number: net}."""
        for pad in footprint.Pads():
            number = int(pad.GetNumber())
            if number in nets:
                pad.SetNet(self.net(nets[number]))

    def place(self, footprint, reference, x, y, rotation=0.0, back=True):
        footprint.SetReference(reference)
        self.board.Add(footprint)
        footprint.SetOrientationDegrees(0)
        footprint.SetPosition(point(x, y))
        if back:
            footprint.Flip(footprint.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        footprint.SetOrientationDegrees(rotation)
        footprint.Reference().SetVisible(False)
        footprint.Value().SetVisible(False)
        return footprint

    def add_text(self, message, x, y, size, rotation=0):
        """Print text on the back, where the parts are."""
        text = pcbnew.PCB_TEXT(self.board)
        text.SetText(message)
        text.SetLayer(pcbnew.B_SilkS)
        text.SetMirrored(True)
        text.SetTextSize(point(size, size))
        text.SetTextThickness(mm(max(0.12, size * 0.15)))
        text.SetPosition(point(x, y))
        text.SetTextAngleDegrees(rotation)
        self.board.Add(text)

    # ---- parts
    def add_nano(self):
        x, y = self.to_page('nano')
        nano = self.place(make_nano(), 'U1', x, y, 180)
        set_model(nano, NANO_3D)
        if min(pad_xy(nano, 1)[1], pad_xy(nano, 24)[1]) > y - 10:
            raise RuntimeError('nice!nano USB end is not at the top')
        nets = {number: role_net(role) for number, role in NANO_ROLES.items()}
        nets.update({number: pin for number, pin in NANO_PINS.items() if pin in NANO_POWER})
        self.set_nets(nano, nets)

    def add_cable_connector(self, name):
        pin_count, reference, _, axis, _ = CONNECTORS[name]
        towards_end = {
            'top': (0, -1),
            'bottom': (0, 1),
            'outer': (-self.inward, 0),
            'inner': (self.inward, 0),
        }[PIN1_END[self.side][name]]
        cable = self.place(parts.load(f'cable_{pin_count}', self.folder), reference, 0, 0)

        def fits():
            to_pin1 = pin_vector(cable, pin_count, 1)
            return runs_along(to_pin1, axis) and dot(to_pin1, towards_end) > 0

        turn_until(cable, fits)
        centre_pins(cable, *self.to_page(name))
        return cable

    def add_header(self, name, cable):
        """Add the pin header of a connector, with pin 1 at the same end."""
        pin_count, _, reference, axis, _ = CONNECTORS[name]
        header = self.place(parts.load_header(pin_count), reference, 0, 0)

        def fits():
            along = pin_vector(header, 1, pin_count - 1)
            same_end = dot(along, pin_vector(cable, 1, pin_count - 1)) > 0
            same_side = dot(pin_vector(header, 1, 2), pin_vector(cable, 1, 2)) > 0
            return same_end and same_side and runs_along(along, axis)

        turn_until(header, fits)
        centre_pins(header, *self.to_page(name + '_header'))
        return header

    def label_pins(self, place, footprint, pin_count, name, name_offset, mark_offsets):
        """Print a name beside a connector or header, and a "1" beside its pin 1, on the side of pin 1's row.

        The offsets are from its middle, toward the inner edge or, for those across the front, toward the front.
        mark_offsets: where the "1" goes if pin 1 is in the outer or back row, and in the inner or front one.
        """
        x, y = self.to_page(place)
        x1, y1 = pad_xy(footprint, 1)
        if runs_along(pin_vector(footprint, 1, pin_count - 1), 'y'):
            mark = mark_offsets[(x1 - x) * self.inward > 0]
            self.add_text('1', x + mark * self.inward, y1, 0.8)
            if name:
                self.add_text(name, x + name_offset * self.inward, y, 0.8, 90 * self.inward)
        else:
            self.add_text('1', x1, y + mark_offsets[y1 > y], 0.8)
            self.add_text(name, x - math.copysign(1.2, x1 - x), y + name_offset, 0.8)

    def add_connector(self, name, nets):
        pin_count, reference, header_reference, _, label = CONNECTORS[name]
        cable = self.add_cable_connector(name)
        header = self.add_header(name, cable)
        for footprint in (cable, header):
            self.set_nets(footprint, dict(enumerate(nets, 1)))
        if name == 'addon':  # the reset button is beside the connector, so its name is with the header's
            cable_name, header_name = '', f'{label} {reference}/{header_reference}'
        else:
            cable_name, header_name = f'{label} {reference}', f'{label} {header_reference}'
        if name == 'thumb':
            self.label_pins(name, cable, pin_count, cable_name, 3.2, (3.2, 3.2))
            self.label_pins(name + '_header', header, pin_count, header_name, -3.8, (-3.8, 3.4))
        else:
            self.label_pins(name, cable, pin_count, cable_name, -4.05, (-2.65, -2.65))
            self.label_pins(name + '_header', header, pin_count, header_name, -5.0, (-3.6, 3.15))

    def add_reset(self):
        button = self.place(parts.load('reset', self.folder), 'SW1', 0, 0, 90)
        centre_pins(button, *self.to_page('reset'))
        self.set_nets(button, {1: 'RST', 2: 'GND'})

    def add_power_switch(self):
        """Add a place for a slide switch. Pin 2 is common, 1 is on, 3 is unused."""
        switch = self.place(parts.load('slide_switch', self.folder), 'SW2', *self.to_page('power'), 180)
        for pad in switch.Pads():  # the pads without a number only hold the switch
            if pad.GetNumber() == '2':
                pad.SetNet(self.net('B+'))
            elif pad.GetNumber() == '1':
                pad.SetNet(self.net('BAT+'))

    def add_jst(self, reference, name, nets):
        """Add a JST-PH socket with two pins. Pin 1 is toward the inner edge."""
        jst = self.place(parts.load('jst', self.folder), reference, 0, 0)
        pin1_outside = pin_vector(jst, 1, 2)[0] * self.inward >= 0
        jst.SetOrientationDegrees(180 if pin1_outside else 0)
        centre_pins(jst, *self.to_page(name))
        self.set_nets(jst, nets)
        return jst

    def add_parts(self):
        self.add_nano()
        nets = connector_nets()
        for name in CONNECTORS:
            self.add_connector(name, nets[name])
        self.add_reset()
        self.add_power_switch()
        self.add_jst('J7', 'battery', {1: 'BAT+', 2: 'GND'})
        # parallel to the slide switch SW2, so SW2 must be off for this one to work
        self.add_jst('J8', 'power_button', {1: 'BAT+', 2: 'B+'})
        self.place(parts.load_footprint(parts.OWN_LIB, 'ScrewHole_M3'), 'H1', *self.to_page('hole'), back=False)

    # ---- outline and printed text
    def new_edge(self, shape_type):
        edge = pcbnew.PCB_SHAPE(self.board, shape_type)
        edge.SetLayer(pcbnew.Edge_Cuts)
        edge.SetWidth(mm(0.1))
        return edge

    def add_outline(self):
        """The board's edge: four lines and four rounded corners."""
        x0, y0, r = PAGE_X[self.side], PAGE_Y, CORNER_RADIUS
        x1, y1 = x0 + WIDTH, y0 + HEIGHT
        lines = [
            ((x0 + r, y0), (x1 - r, y0)),
            ((x1, y0 + r), (x1, y1 - r)),
            ((x1 - r, y1), (x0 + r, y1)),
            ((x0, y1 - r), (x0, y0 + r)),
        ]
        corners = [  # centre, start
            ((x1 - r, y0 + r), (x1 - r, y0)),
            ((x1 - r, y1 - r), (x1, y1 - r)),
            ((x0 + r, y1 - r), (x0 + r, y1)),
            ((x0 + r, y0 + r), (x0, y0 + r)),
        ]
        for start, end in lines:
            line = self.new_edge(pcbnew.SHAPE_T_SEGMENT)
            line.SetStart(point(*start))
            line.SetEnd(point(*end))
            self.board.Add(line)
        for centre, start in corners:
            arc = self.new_edge(pcbnew.SHAPE_T_ARC)
            arc.SetCenter(point(*centre))
            arc.SetStart(point(*start))
            arc.SetArcAngleAndEnd(pcbnew.EDA_ANGLE(90, pcbnew.DEGREES_T))
            self.board.Add(arc)

    def add_labels(self):
        """Print the names of the other parts: beside each (dx toward the inner edge, dy to the front)."""
        labels = [
            ('label', self.side.upper(), 0, 0, 1.0),
            ('reset', 'RST', 0, 5.9, 0.9),
            ('power', 'PWR', 8.6, 0, 0.9),
            ('battery', 'BAT', 0, 4.2, 0.8),
            ('power_button', 'BTN', 0, 4.2, 0.8),
            # behind each socket's pins: "+" is the battery, "S" the switched side
            ('battery', '+', 1.0, -3.9, 0.8),
            ('battery', '-', -1.0, -3.9, 0.8),
            ('power_button', '+', 1.0, -3.9, 0.8),
            ('power_button', 'S', -1.0, -3.9, 0.8),
        ]
        for place, text, dx, dy, size in labels:
            x, y = self.to_page(place)
            self.add_text(text, x + dx * self.inward, y + dy, size)

    def save(self):
        path = os.path.join(self.folder, f'controller_{self.side[0].upper()}.kicad_pcb')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.board.SetFileName(path)
        pcbnew.SaveBoard(path, self.board)
        write_project(path)
        print('wrote', path)


def set_design_rules(board):
    settings = board.GetDesignSettings()
    settings.m_MinClearance = mm(0.2)
    settings.m_TrackMinWidth = mm(0.2)
    settings.m_ViasMinSize = mm(0.6)
    settings.m_MinThroughDrill = mm(0.3)
    settings.m_CopperEdgeClearance = mm(0.3)
    net_class = settings.m_NetSettings.GetDefaultNetclass()
    net_class.SetClearance(mm(0.2))
    net_class.SetTrackWidth(mm(0.2))
    net_class.SetViaDiameter(mm(0.6))
    net_class.SetViaDrill(mm(0.3))


def write_project(board_path):
    """Write the .kicad_pro file, with the design rules: about what JLCPCB can make."""
    with open(os.path.join(HERE, 'lib', 'template.kicad_pro')) as f:
        project = json.load(f)
    project['board']['design_settings']['rules'].update(
        min_clearance=0.2,
        min_copper_edge_clearance=0.3,
        min_track_width=0.2,
        min_via_diameter=0.6,
        min_through_hole_diameter=0.3,
        min_hole_clearance=0.25,
    )
    path = board_path.replace('.kicad_pcb', '.kicad_pro')
    project['meta']['filename'] = os.path.basename(path)
    with open(path, 'w') as f:
        json.dump(project, f, indent=2)


def build(side):
    controller = ControllerBoard(side)
    set_design_rules(controller.board)
    controller.add_parts()
    controller.add_outline()
    controller.add_labels()
    controller.save()


# ---------------------------------------------------------------- GND pour
def add_gnd_zone(board, layer):
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNet(board.FindNet('GND'))
    zone.SetLocalClearance(mm(0.3))
    zone.SetMinThickness(mm(0.25))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    zone.SetThermalReliefGap(mm(0.3))
    zone.SetThermalReliefSpokeWidth(mm(0.35))
    zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    box = board.GetBoardEdgesBoundingBox()
    outline = zone.Outline()
    outline.NewOutline()
    outline.Append(box.GetLeft(), box.GetTop())
    outline.Append(box.GetRight(), box.GetTop())
    outline.Append(box.GetRight(), box.GetBottom())
    outline.Append(box.GetLeft(), box.GetBottom())
    board.Add(zone)


def pour(path):
    board = pcbnew.LoadBoard(path)
    for zone in list(board.Zones()):
        board.Delete(zone)
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        add_gnd_zone(board, layer)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(path, board)
    print('poured', path)


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == 'pour':
        pour(sys.argv[2])
    else:
        for side in sys.argv[1:] or SIDES:
            build(side)
