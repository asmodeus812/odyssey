"""The parts on the boards: the one place with each part's JLC number, footprint, 3D model and place in
JLC's library. The scripts that make the boards load their parts here, and assembly.py writes JLC's lists
from it.

Sources:
  the makers' drawings, at https://jlcpcb.com/partdetail/<number>
  JLC's own footprints (jlc_pads) and the 3D models in parts.3dshapes, from
  https://easyeda.com/api/products/<number>/components
"""

import os
from collections import namedtuple

from flex_layout import PCB_T

HERE = os.path.dirname(os.path.abspath(__file__))
OWN_LIB = os.path.join(HERE, 'parts.pretty')  # made by footprints/make_footprints.py
OWN_MODELS = os.path.join(HERE, 'parts.3dshapes')
KICAD_LIB = '/app/extensions/Library/footprints'
KICAD_MODELS = '${KICAD10_3DMODEL_DIR}'

# name       what the parts list calls it
# jlc        JLC's and LCSC's number
# library    a KiCad library, or None for OWN_LIB
# model      in KICAD_MODELS, or a file in OWN_MODELS
# jlc_pads   x, y in mm (y down) of each of our pads in JLC's footprint of the part, seen from the part's side.
#            JLC places a part by that footprint, which may be turned or numbered unlike ours. None: JLC doesn't
#            place this part, you solder it.
# offset     mm (z up), and turn, degrees about x, y, z: how the model stands on our footprint
Part = namedtuple(
    'Part', 'name jlc library footprint model jlc_pads offset turn', defaults=((0, 0, 0), (0, 0, 0))
)


def cable_connector(jlc, pin_count):
    """HDGC 1.0-B-nP: its legs go through the board, the odd pins in one row and the even ones in the other."""
    name = f'HDGC_1.0-B-{pin_count}P'
    pads = [(str(n), (pin_count + 1) / 2 - n, -1.0 if n % 2 else 1.0) for n in range(1, pin_count + 1)]
    # puts the model's legs in the holes, and its body on the board
    return Part(f'HDGC 1.0-B-{pin_count}P', jlc, None, name, name + '.step', pads, (0, -0.16, -0.96))


PARTS = {
    # The footprint is seen from the switch, and the socket is below the board. Its zero is the switch's middle, that
    # of the socket is halfway between the two posts.
    'socket': Part(
        'CPG151101S11-16 MX hot-swap socket',
        'C41430893',
        None,
        'Hotswap_MX_CPG151101S11-16',
        'CPG151101S11-16.step',
        [('1', -6.725, -1.27), ('2', 6.725, 1.27)],
        (-0.635, 3.81, -PCB_T),
        (180, 0, 0),
    ),
    # JLC numbers the pads 1 GND, 2 DIN, 3 VDD, 4 DOUT
    'led': Part(
        'SK6812MINI-E',
        'C5149201',
        None,
        'SK6812MINI-E_RM_W2',
        KICAD_MODELS + '/LED_SMD.3dshapes/LED_SK6812MINI-E_3.2x2.8mm_P1.5mm_ReverseMount.step',
        [('1', 2.7, -0.725), ('2', 2.7, 0.725), ('3', -2.7, 0.725), ('4', -2.7, -0.725)],
    ),
    'diode': Part(
        '1N4148W',
        'C81598',
        'Diode_SMD',
        'D_SOD-123',
        KICAD_MODELS + '/Diode_SMD.3dshapes/D_SOD-123.step',
        [('1', -1.735, 0), ('2', 1.735, 0)],  # 1 is the cathode
    ),
    'capacitor': Part(
        '100nF 50V X7R',
        'C24497',
        'Capacitor_SMD',
        'C_1206_3216Metric',
        KICAD_MODELS + '/Capacitor_SMD.3dshapes/C_1206_3216Metric.step',
        [('1', -1.593, 0), ('2', 1.593, 0)],
    ),
    'cable_16': cable_connector('C2915479', 16),
    'cable_10': cable_connector('C2915475', 10),
    'cable_8': cable_connector('C2915473', 8),
    'jst': Part(
        'JST B2B-PH-K-S',
        'C131337',
        'Connector_JST',
        'JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical',
        KICAD_MODELS + '/Connector_JST.3dshapes/JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical.step',
        [('1', 1.0, 0), ('2', -1.0, 0)],
    ),
    'reset': Part(
        'XKB TS-1187A-B-A-B',
        'C318884',
        'Button_Switch_SMD',
        'SW_Push_1P1T_XKB_TS-1187A',
        'TS-1187A-B-A-B.step',  # KiCad has no model of it
        [('1', -3.0, -1.85), ('1', 3.0, -1.85), ('2', -3.0, 1.85), ('2', 3.0, 1.85)],
        (0, 0, 0.05),
    ),
    'slide_switch': Part(
        'SS-12F44-G5',
        'C2998807',  # or C136718, the same switch by another maker
        None,
        'SW_Slide_SS-12F44-G5',
        'SS-12F44-G5.step',
        None,
        (0, 0, 5.6),  # its legs are 3 mm long
    ),
}


def library_path(part):
    return f'{KICAD_LIB}/{part.library}.pretty' if part.library else OWN_LIB


def model_path(part, board_folder):
    """The 3D model's path in a board file: in KiCad's folder, or relative to the board's."""
    if part.model.startswith(KICAD_MODELS):
        path = part.model
    else:
        path = '${KIPRJMOD}/' + os.path.relpath(os.path.join(OWN_MODELS, part.model), board_folder)
    return path


def load_footprint(library, name):
    import pcbnew  # only in KiCad's python

    footprint = pcbnew.FootprintLoad(library, name)
    if footprint is None:
        raise RuntimeError(f'footprint {name} not found in {library}')
    return footprint


def load_header(pin_count):
    """A 2.54 mm pin header in two rows. It's for hand wiring, so it isn't in PARTS."""
    rows = pin_count // 2
    library = f'{KICAD_LIB}/Connector_PinHeader_2.54mm.pretty'
    footprint = load_footprint(library, f'PinHeader_2x{rows:02d}_P2.54mm_Vertical')
    footprint.SetValue(f'2x{rows} 2.54 mm')
    return footprint


def load(name, board_folder):
    """A part's footprint, for a board in this folder."""
    import pcbnew

    part = PARTS[name]
    footprint = load_footprint(library_path(part), part.footprint)
    footprint.SetValue(part.name)
    footprint.SetField('LCSC', part.jlc)
    footprint.GetField('LCSC').SetVisible(False)
    footprint.SetExcludedFromBOM(part.jlc_pads is None)
    footprint.SetExcludedFromPosFiles(part.jlc_pads is None)
    model = pcbnew.FP_3DMODEL()
    model.m_Filename = model_path(part, board_folder)
    model.m_Offset = pcbnew.VECTOR3D(*part.offset)
    model.m_Rotation = pcbnew.VECTOR3D(*part.turn)
    footprint.Models().clear()
    footprint.Add3DModel(model)
    return footprint
