"""make_footprints.py [OUT_ROOT]: the footprints that KiCad doesn't have -> pcb/lib/parts.pretty (or the same folder
in OUT_ROOT).

A footprint is a part's pads and outline on a circuit board. lib/parts.py says which part uses which. This draws, from
the makers' drawings (mm, y down):
  Hotswap_MX_CPG151101S11-16   HanElectricity's switch socket, with the holes of a 5-pin MX switch
  HDGC_1.0-B-{8,10,16}P        flat-cable connectors, with contacts on both sides and legs through the board
  SW_Slide_SS-12F44-G5         Dealon's slide switch
  ScrewHole_M3                 a hole for an M3 screw, with room for its head or nut on both sides
and makes SK6812MINI-E_RM_W2, an LED, from KiCad's footprint in upstream/, with its pads moved out by 0.075 mm.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
UPSTREAM = os.path.join(HERE, 'upstream')
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
LIBRARY = os.path.join('pcb', 'lib', 'parts.pretty')

CABLE_PIN_COUNTS = (8, 10, 16)
LINE_WIDTHS = {'SilkS': 0.12, 'Fab': 0.1, 'CrtYd': 0.05}


# ---------------------------------------------------------------- drawing
def points_text(points):
    return ' '.join(f'(xy {x:g} {y:g})' for x, y in points)


def polygon(points, layer, filled=False):
    """A closed outline."""
    fill = 'yes' if filled else 'none'
    width = LINE_WIDTHS[layer.split('.')[1]]
    return (
        f'\t(fp_poly (pts {points_text(points)}) (stroke (width {width}) (type solid)) (fill {fill})'
        f' (layer "{layer}"))\n'
    )


def path(points, layer):
    """Lines from point to point."""
    width = LINE_WIDTHS[layer.split('.')[1]]
    return ''.join(
        f'\t(fp_line (start {x0:g} {y0:g}) (end {x1:g} {y1:g}) (stroke (width {width}) (type solid))'
        f' (layer "{layer}"))\n'
        for (x0, y0), (x1, y1) in zip(points, points[1:])
    )


def rectangle(half_x, half_y, layer):
    return polygon([(-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)], layer)


def circle(radius, layer):
    width = LINE_WIDTHS[layer.split('.')[1]]
    return (
        f'\t(fp_circle (center 0 0) (end {radius:g} 0) (stroke (width {width}) (type solid)) (fill none)'
        f' (layer "{layer}"))\n'
    )


def keep_out(points):
    """An area without copper, on both sides."""
    rules = '(tracks not_allowed) (vias not_allowed) (copperpour not_allowed) (pads allowed) (footprints allowed)'
    return (
        '\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (hatch edge 0.5) (connect_pads (clearance 0))\n'
        f'\t\t(min_thickness 0.25) (keepout {rules}) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
        f'\t\t(polygon (pts {points_text(points)})))\n'
    )


def smd_pad(number, x, y, width, height, side='F'):
    return (
        f'\t(pad "{number}" smd rect (at {x:g} {y:g}) (size {width:g} {height:g})'
        f' (layers "{side}.Cu" "{side}.Paste" "{side}.Mask"))\n'
    )


def plated_hole(number, x, y, size, drill, shape='circle'):
    return (
        f'\t(pad "{number}" thru_hole {shape} (at {x:g} {y:g}) (size {size:g} {size:g}) (drill {drill:g})'
        ' (layers "*.Cu" "*.Mask"))\n'
    )


def plain_hole(x, y, drill):
    return (
        f'\t(pad "" np_thru_hole circle (at {x:g} {y:g}) (size {drill:g} {drill:g}) (drill {drill:g})'
        ' (layers "*.Cu" "*.Mask"))\n'
    )


def footprint(name, description, kind, body, label_y, side='F'):
    mirror = ' (justify mirror)' if side == 'B' else ''
    effects = f'(effects (font (size 0.8 0.8) (thickness 0.12)){mirror})'
    return (
        f'(footprint "{name}" (version 20240108) (generator "make_footprints") (layer "F.Cu")\n'
        f'\t(descr "{description}")\n'
        f'\t(attr {kind})\n'
        f'\t(property "Reference" "REF**" (at 0 {-label_y:g}) (layer "{side}.SilkS") {effects})\n'
        f'\t(property "Value" "{name}" (at 0 {label_y:g}) (layer "{side}.Fab") {effects})\n'
        f'{body})\n'
    )


# ---------------------------------------------------------------- the parts
def make_socket():
    """Seen from the switch, with the socket and its pads below the board. The pads start at the ends of the 10.9 mm
    body, level with the posts."""
    posts = {'1': (-3.81, -2.54), '2': (2.54, -5.08)}  # where the switch's pins go in
    body = [(-6.085, -0.87), (-6.085, -4.5), (-4.0, -6.76), (4.815, -6.76), (4.815, -2.755)]
    body += [(-0.4, -2.755), (-2.4, -0.87)]
    pad_half = 2.55 / 2
    text = plain_hole(0, 0, 4.0) + plain_hole(-5.08, 0, 1.7) + plain_hole(5.08, 0, 1.7)
    for x, y in posts.values():
        text += plain_hole(x, y, 3.0)
    for (number, (_, y)), x in zip(posts.items(), (-6.085 - pad_half, 4.815 + pad_half)):
        text += smd_pad(number, x, y, 2.55, 2.5, 'B')
    text += polygon([(-7, -7), (7, -7), (7, 7), (-7, 7)], 'F.Fab')
    text += polygon(body, 'B.Fab')
    text += path(body[1:4], 'B.SilkS') + path(body[4:], 'B.SilkS')
    # 0.25 mm outside, but 0.12 at the board's edge, where the clips' areas start
    courtyard = [(-8.9, -0.6), (-8.9, -4.6), (-6.4, -4.6), (-4.15, -6.88), (7.65, -6.88), (7.65, -2.35)]
    text += polygon(courtyard + [(-0.3, -2.35), (-2.3, -0.6)], 'B.CrtYd')
    description = 'MX switch in a HanElectricity CPG151101S11-16 socket (drawing CPG151101S11-16, rev. A)'
    return footprint('Hotswap_MX_CPG151101S11-16', description, 'smd', text, 8.6, 'B')


def make_cable_connector(pin_count):
    """The legs are in two rows, 2 mm apart. Pin 1 is on the right, seen from the connector's side."""
    half_x, back, front = (pin_count + 2) / 2, -1.27, 1.58  # the body: the legs aren't in its middle
    text = ''
    for number in range(1, pin_count + 1):
        y = -1.0 if number % 2 else 1.0
        shape = 'rect' if number == 1 else 'circle'
        text += plated_hole(number, (pin_count + 1) / 2 - number, y, 1.4, 0.75, shape)
    text += polygon([(-half_x, back), (half_x, back), (half_x, front), (-half_x, front)], 'F.Fab')
    text += rectangle(half_x + 0.25, 1.95, 'F.CrtYd')
    silk_x = half_x + 0.15
    text += rectangle(silk_x, 1.9, 'F.SilkS')  # outside the pads
    text += polygon([(silk_x, -1.0), (silk_x + 0.25, -1.45), (silk_x + 0.25, -0.55)], 'F.SilkS', True)  # at pin 1
    description = f'HDGC 1.0-B-{pin_count}P, a 1.0 mm flat-cable connector (drawing 1.0-B-nP, A001)'
    return footprint(f'HDGC_1.0-B-{pin_count}P', description, 'through_hole', text, 3.0)


def make_slide_switch():
    """The pin holes are 0.1 mm wider than in the drawing, and the pads are large, to solder by hand."""
    text = ''
    for number, x in ((1, -3.0), (2, 0.0), (3, 3.0)):
        text += plated_hole(number, x, 0, 2.0, 1.0, 'rect' if number == 1 else 'circle')
    for x in (-5.85, 5.85):
        text += plated_hole('', x, 0, 2.5, 1.5)  # the frame's legs
    half_x, half_y = 12.2 / 2, 5.9 / 2
    text += rectangle(half_x, half_y, 'F.Fab')
    text += rectangle(7.35, half_y + 0.25, 'F.CrtYd')
    silk_x, silk_y = half_x + 0.12, half_y + 0.12
    for sign in (-1, 1):  # the legs' pads are across the ends
        corners = [(-silk_x, 1.5), (-silk_x, silk_y), (silk_x, silk_y), (silk_x, 1.5)]
        text += path([(x, sign * y) for x, y in corners], 'F.SilkS')
    description = 'Dealon SS-12F44-G5 slide switch, pins 3 mm apart (drawing SS-12F44-Gxx, rev. A)'
    return footprint('SW_Slide_SS-12F44-G5', description, 'through_hole', text, 4.2)


def make_screw_hole():
    """The case's sizes (odyssey.toml): screw_hole, screw_head_diameter. No copper and no part may be under the head."""
    hole, head = 3.4, 6.9
    text = plain_hole(0, 0, hole)
    text += ''.join(circle(head / 2, layer) for layer in ('F.CrtYd', 'B.CrtYd'))
    corners = [(head / 2 * math.cos(math.pi * i / 24), head / 2 * math.sin(math.pi * i / 24)) for i in range(48)]
    text += keep_out(corners)
    return footprint('ScrewHole_M3', 'A hole for an M3 screw', 'exclude_from_pos_files exclude_from_bom', text, 4.5)


def replace_one(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)


def make_led():
    name = 'LED_SK6812MINI-E_3.2x2.8mm_P1.5mm_ReverseMount'
    with open(os.path.join(UPSTREAM, name + '.kicad_mod')) as f:
        text = f.read()
    text = replace_one(text, f'(footprint "{name}"', '(footprint "SK6812MINI-E_RM_W2"')
    for x in ('-2.725', '2.725'):
        for y in ('0.75', '-0.75'):
            moved = x.replace('2.725', '2.8')
            text = replace_one(text, f'\t\t(at {x} {y})\n', f'\t\t(at {moved} {y})\n')
    return text


def main():
    folder = os.path.join(os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else REPO, LIBRARY)
    os.makedirs(folder, exist_ok=True)
    footprints = {
        'Hotswap_MX_CPG151101S11-16': make_socket(),
        'SK6812MINI-E_RM_W2': make_led(),
        'SW_Slide_SS-12F44-G5': make_slide_switch(),
        'ScrewHole_M3': make_screw_hole(),
        **{f'HDGC_1.0-B-{n}P': make_cable_connector(n) for n in CABLE_PIN_COUNTS},
    }
    for name, text in footprints.items():
        path_out = os.path.join(folder, name + '.kicad_mod')
        with open(path_out, 'w') as f:
            f.write(text)
        print('wrote', path_out)


if __name__ == '__main__':
    main()
