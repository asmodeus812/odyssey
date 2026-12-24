"""Odyssey build command.

    python -m odyssey build STAGE... [options]

Stages:
  pcb       the circuit boards: files to order, and 3D models (about half an hour; --no-route: a few minutes)
  case      the case around the boards in pcb/: files to print (about 5 min, up to 10 GB of memory)
  assembly  the parts lists for JLCPCB to solder the parts, from the boards in pcb/ (`pcb` makes them too)
  firmware  the firmware files to copy onto the keyboard, for each controller (needs Docker or Podman)
  renders   pictures of the keyboard, from the case files in the output folder
  all       all of these
  rig       a test rig to try the layout before you build it: the keys on printed arches and a stand (a minute;
            10 to 40 more if the keys must first be placed for these settings; not part of all)
  fit       a Blender scene of your hand on the keys, reaching for each row and to the sides (a minute; 10 to 40 more
            if the keys must first be placed for these settings; not part of all)

pcb, case and renders also remake the 3D models of the left half, in bin/case/.

Finished files go to a folder per stage in bin/ (or --out DIR). Logs and half-finished files go to out/.

`check case` tests the last case that was built, and exits with 1 if a test fails. `build case` runs it too.
"""
import argparse
import concurrent.futures
import glob
import importlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
import tomllib
import zipfile

REPO = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(REPO, 'out')  # logs and intermediate files
STAGES = ['pcb', 'case', 'assembly', 'firmware', 'renders']  # the case is made for the boards that pcb leaves in pcb/
TEST_STAGES = ['rig', 'fit']  # only when asked for: not part of all
FORMATS = ('3mf', 'stl', 'obj', 'ply')
HALVES = ('L', 'R')  # the right half is the left one mirrored in x
# the controllers the firmware is built for, and how firmware/bin/build.sh starts the names of their files
CONTROLLERS = {'nice_nano': 'odyssey-', 'puchi_ble': 'odyssey-puchi-'}
BOARDS = [
    'pcb/well/well_L.kicad_pcb',
    'pcb/well/well_R.kicad_pcb',
    'pcb/thumbs/thumbs_L.kicad_pcb',
    'pcb/thumbs/thumbs_R.kicad_pcb',
    'pcb/controller/left/controller_L.kicad_pcb',
    'pcb/controller/right/controller_R.kicad_pcb',
]

# [case] in odyssey.toml: its name -> the generator's setting, setting('NAME', default) in
# case/generator/stages
CASE = {
    'key_clearance': 'CLR',
    'keycap_height': 'CAPZ',
    'rim_side': 'RIM_S',
    'rim_front': 'RIM_F',
    'rim_back': 'RIM_B',
    'rim_thumb': 'RIM_T',
    'outer_column': 'OUTER',
    'inner_column': 'INNER',
    'back_margin': 'BACKM',
    'pinky_margin': 'WALL',
    'thumb_margin': 'THOFF',
    'corner_radius': 'CORNER',
    'palm_corner_radius': 'RFL',
    'top_edge_round': 'RB',
    'opening_edge_round': 'RL',
    'palm_length': 'PALM',
    'palm_apex_height': 'PALM_ZA',
    'palm_apex_offset': 'PALM_DX',
    'palm_inner_slope': 'PALM_IN',
    'palm_front_height': 'PALM_ZFT',
    'palm_front_pinky_height': 'PALM_ZLOW',
    'split_offset': 'SPL_OFF',
    'split_chamfer': 'SPL_CH',
    'nut_width': 'SPL_AF',
    'top_skin': 'SKIN',
    'skin_min': 'SKIN_MIN',
    'board_clearance': 'SKIN_CLR',
    'wall_thickness': 'WALLT',
    'cover_thickness': 'COV_T',
    'cover_clearance': 'COV_CLR',
    'cover_ledge': 'BLEDGE',
    'insert_diameter': 'INS_OD',
    'insert_length': 'INS_L',
    'ear_diameter': 'EAR_D',
    'screw_hole': 'CS_HOLE',
    'screw_head_diameter': 'CS_D',
    'usb_port_height': 'USB_Z',
    'usb_port_offset': 'USB_PORTDX',
    'switch_offset': 'SW_GAP',
    'switch_clearance': 'SW_CL',
    'battery_slot': 'RAIL_BATT',
    'rail_clearance': 'RAIL_TOPCLR',
    'reserve_header_space': 'J2_ON',
    'usb_cable_bend_radius': 'USB_BEND_R',
    'display_window': 'OLED',
    'display_wall_margin': 'OLED_WM',
    'surface_resolution': 'RES',
    'skin_map': 'SKINMAP',
    'flex_renders': 'FLEXRENDER',
}
# The least and the greatest value of each number in [case]. A limit that depends on other settings is in
# check_settings instead, with its reason. Within these, the generator may still find that the parts don't fit together.
RANGES = {
    'key_clearance': (0.5, 1.1),  # the thumb keys are placed for it (thumbs.py); check_openings, check_steps
    'keycap_height': (10, 18),
    'rim_side': (0, 10.5),
    'rim_front': (0, 6.5),  # more stands above the palm's crest in front of the bottom row: a ridge
    'rim_back': (0, 8),
    'rim_thumb': (0, 6),  # more: behind the thumbs, where the top climbs to the shelf, a groove behind the lip. The
    # keycaps set no limit: the lip is key_clearance outside their outlines (cap_outline), so a pressed cap passes it
    'back_margin': (7, 30),
    'pinky_margin': (3, 30),
    'thumb_margin': (8, 13),  # less is too short for corner_radius 38; more makes a second hump on the palm
    'corner_radius': (1, 38),
    'palm_corner_radius': (1, 40),
    'top_edge_round': (0, 6),
    'opening_edge_round': (0.5, 2.5),
    'palm_length': (70, 100),
    'palm_apex_height': (0, 3.9),  # above the thumbs' edge; their keycaps begin 3.9 to 4 mm above it
    'palm_apex_offset': (-25, 10),  # less makes a trough beside the ridge; more has little effect
    'palm_inner_slope': (3, 12),  # more makes a gutter: the palm must still meet the edge at the thumbs
    'palm_front_height': (20, 40),  # less leaves no room over the inner front cover insert; more is above the apex
    'palm_front_pinky_height': (12, 40),  # less leaves no room over the pinky-side front cover insert
    'split_offset': (0, 20),  # more: no room for the palm rest's cover screws at palm_length 70, palm_corner_radius 40
    'split_chamfer': (0, 2),
    'nut_width': (5.5, 5.95),  # an M3 nut is 5.5 across flats, and turns in a pocket wider than 5.95
    'top_skin': (2, 3.5),
    'skin_min': (0.8, 1.3),  # more: the default keys' boards are closer than that to the top; lowered to top_skin when more
    # skin_min + board_clearance: at most what the steps allow (check_steps), 1.4 with the default layout
    'board_clearance': (0, 1),
    'wall_thickness': (2, 3),
    'cover_thickness': (2.2, 4.75),  # less: the countersink goes through; more: the M3x8 screws grip less than 3 mm
    'cover_clearance': (0.05, 1),
    'cover_ledge': (1.5, 4),
    'insert_diameter': (3.15, 6),  # M3 inserts; the hole is 0.15 smaller and at least 3
    'insert_length': (3, 8),  # it must hold 3 mm of the screw
    'ear_diameter': (9.05, 11),  # less: the post around the widest insert breaks; more: the seam cuts the posts beside it
    'screw_hole': (3.05, 3.6),  # M3 clearance
    'screw_head_diameter': (6.82, 7.0),  # an ISO 10642 M3 head is at most 6.72 wide; more sinks through the thinnest cover
    'usb_port_height': (9, 24),  # raised to just above the ledge when lower: see usb_port_least; more: the switch beside
    # the port runs into the top with some [layout]s
    'usb_port_offset': (16, 30),  # where the back wall curves into the corner, the port moves on (stage 04); more: the
    # port's cable boot leaves the board's path, and the board slides back into the parts behind it
    'switch_offset': (0.8, 30),  # less: the switch's recess cuts into the port's plate
    'switch_clearance': (0, 1.65),  # more: the slot is as high as the switch, and does not hold it
    'battery_slot': (5, 8),
    'rail_clearance': (0.1, 1),  # less: the board does not slide in; more: the rails run into the walls
    'usb_cable_bend_radius': (5, 15),
    'display_wall_margin': (6, 14),  # less: the window reaches the rounded top edge; more: the slope beside c6 (some
    # [layout]s)
    # less: the finer grid needs more than 20 GB of memory (stage 20's check that the boards can be reached)
    'surface_resolution': (0.15, 0.5),
}
SWITCHES = {'J2_ON', 'OLED', 'OUTER', 'INNER', 'SKINMAP', 'FLEXRENDER'}  # true / false; all others are numbers
TEXT_SWITCHES = {'SKINMAP', 'FLEXRENDER'}  # the generator wants these as text, '1' or '0'
# [layout]: its name -> the environment variable of case/source/layout/shape.py, and its default
THUMB_KEY_SIZES = (1, 1.25, 1.5)
OUTER_KEY_SIZES = (1, 1.25)
LAYOUT = {
    # name: variable of the layout scripts, default, range
    # with too little roll, c3's keycaps can hold the step to c3 back, closer than skin_min over c4's board: check_steps
    # refuses those
    'roll_c4': ('ROLL_C4', 5.0, (0, 8)),
    'roll_c5': ('ROLL_C5', 10.0, (4, 14)),  # with a high tightness, rows of c5 or c6 touch: the layout refuses those
    # c5 and c6 meet without a step in the case; less: they would differ by one, and it has no room
    'c6_counter_roll': ('C6_COUNTER', 0.0, (-2, 15)),
    'pinky_stagger': ('PINKY_STAGGER', 5.0, (-2, 10)),
    # at most level with c2r0, which depends on [hand] and the stagger: shape.py refuses more
    'pinky_number_row_back': ('PINKY_NUMBER_ROW_BACK', 0.0, (0, 21.88)),
    # 0: as measured; else the least gap between two keycaps of a column, at least the profile's least_gap (layout_env).
    # A layout that cannot move its rows that far apart is refused by shape.py, which names the most it allows
    'well_row_gap': ('WELL_ROW_GAP', 0.6, (0, 1.2)),
    # 0: as measured; else the least gap between two keycaps of neighbouring columns. Its default and the least it can be
    # are the keycap profile's column_gap (layout_env)
    'well_column_gap': ('WELL_COLUMN_GAP', None, (0, 2.2)),
    'thumb_key_size': ('THUMB_SIZE', 1.0, (1, 1.5)),
    'outer_key_size': ('OUTER_SIZE', 1.25, (1, 1.25)),  # how wide the outer column's keycaps are, in units
    # the least gap between the caps of two neighbouring thumb keys, in 3D as they end up (curve, tilt); N stays where
    # the measured layout puts it (thumbs.py ANCHOR_HOLDER_GAP)
    'thumb_spacing': ('THUMB_SPACING', 0.3, (0.3, 4)),
    'thumb_curve': ('THUMB_CURVE', 0.0, (0, 8)),
    'upper_thumb_tilt': ('UPPER_THUMB_TILT', 4.0, (0, 15)),
    'upper_thumb_height': ('UPPER_THUMB_HEIGHT', 3.0, (0, 4)),
    'thumb_distance': ('THUMB_DISTANCE', 0.0, (0, 10)),
    # below -8 the thumbs' side runs so straight back that it never meets the side beside the controller (stage 04);
    # above 15 the turned T3 brings the case against the key-well board under the R column's bottom key
    'thumb_turn': ('THUMB_TURN', 3.0, (-8, 15)),
}
# [hand]: its name -> the environment variable of case/source/layout/shape.py and hand.py, its default and range.
HAND = {
    'tightness': ('TIGHTNESS', 0.75, (0, 1)),
}
# a finger: its three bones, from the knuckle out, and how thick it is at the knuckle, the two joints and the nail
FINGERS = {
    'index': ('HAND_INDEX', ((42.0, 22.0, 21.0), (17.8, 17.6, 15.7, 14.0))),
    'middle': ('HAND_MIDDLE', ((49.0, 28.0, 22.0), (17.8, 17.8, 15.7, 15.0))),
    'ring': ('HAND_RING', ((44.0, 26.0, 23.0), (18.7, 17.5, 15.8, 14.0))),
    'pinky': ('HAND_PINKY', ((29.0, 15.0, 21.0), (17.0, 15.3, 14.9, 11.0))),
}
# the thumb, of the same form. It moves no key: only `build fit` reads it
THUMB = ('HAND_THUMB', ((48.0, 29.0, 31.0), (24.0, 20.0, 17.5, 14.0)))
THUMB_PARTS = (
    ('lengths', ('wrist to knuckle', 'knuckle to joint', 'joint to tip'), ((30, 70), (18, 50), (18, 45))),
    ('thicknesses', ('wrist', 'knuckle', 'joint', 'nail'), ((8, 35), (8, 30), (8, 26), (7, 24))),
)
FINGER_PARTS = (  # what a finger's two lists hold, and the range of each number
    (
        'lengths',
        ('knuckle to middle joint', 'middle to end joint', 'end joint to fingertip'),
        ((20, 70), (10, 45), (14, 35)),
    ),
    ('thicknesses', ('knuckle', 'middle joint', 'end joint', 'nail'), ((8, 28), (8, 26), (8, 24), (7, 22))),
)
# [layout] well_keycap_profile: the keycaps of the key well, a profile of case/source/layout/keycaps.py
WELL_KEYCAP_PROFILE = 'WELL_KEYCAP_PROFILE'  # its environment variable
KNOWN_SETTINGS = {
    'output': {'format', 'halves', 'controllers'},
    'case': set(CASE) | {'advanced', 'board_bend'},
    'hand': set(HAND) | set(FINGERS) | {'thumb'},
    'layout': set(LAYOUT) | {'well_keycap_profile'},
}

# file that the generator writes to out/case/: its name in bin/case/, without the extension
CASE_PARTS = {
    'left_case.stl': 'case_L',
    'left_palm.stl': 'palm_L',
    'left_cover_case.stl': 'cover_case_L',
    'left_cover_palm.stl': 'cover_palm_L',
}
MODELS = ('odyssey_assembled_L.glb', 'odyssey_exploded_L.glb')
CASE_MOCKS = {'left_ctrl.stl': 'controller_L.stl', 'left_display.stl': 'display_L.stl'}  # in mocks/

BUILD_SETTINGS = {'STEPDUMP', 'FLEXDUMP', 'PORTSDUMP'}  # the generator's settings that the build itself sets
LAYOUT_USED = os.path.join(REPO, 'case', 'generator', 'data', 'layout.json')  # the settings of the files beside it

PY_MODULES = [
    'numpy',
    'scipy',
    'shapely',
    'trimesh',
    'manifold3d',
    'build123d',
    'matplotlib',
    'networkx',
    'rtree',
]
PYTHON_ENV = {'PYTHONDONTWRITEBYTECODE': '1', 'PYTHONUNBUFFERED': '1'}


class BuildError(Exception):
    pass


def say(msg):
    print(msg, flush=True)


def say_written(path):
    say('  -> %s' % os.path.relpath(path))


# ---------------------------------------------------------------- settings
def is_number(value, least=-1e9, greatest=1e9):
    """Is it a number in this range? nan never is."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and least <= value <= greatest


def number_in_range(name, value, limits):
    if not is_number(value, *limits):
        shown = str(value) if not isinstance(value, int) or is_number(value) else 'a huge number'
        raise BuildError('%s is %s, but must be a number from %g to %g' % (name, shown, *limits))
    return float(value)


def finger_in_range(name, value, parts=FINGER_PARTS):
    """A finger of [hand]: its two lists (parts), as the layout scripts read it."""
    numbers = []
    if not isinstance(value, (list, tuple)) or len(value) != len(parts):
        raise BuildError('%s must be two lists: [[3 lengths], [4 thicknesses]]' % name)
    for part, (what, places, ranges) in zip(value, parts):
        if not isinstance(part, (list, tuple)) or len(part) != len(places):
            raise BuildError('%s: its %s must be %d numbers: [%s]' % (name, what, len(places), ', '.join(places)))
        numbers += [number_in_range('%s: %s' % (name, place), v, r) for place, v, r in zip(places, part, ranges)]
    return ','.join(map(repr, numbers))


def load_config(path):
    """Read and check the settings file."""
    try:
        with open(path, encoding='utf-8-sig') as f:  # -sig: Windows editors may put a mark at the start
            cfg = tomllib.loads(f.read())
    except OSError as e:
        raise BuildError('cannot read the config file %s: %s' % (path, e.strerror))
    except ValueError as e:  # not TOML, or not UTF-8
        raise BuildError('%s: %s' % (path, e))
    for section, values in cfg.items():
        if section not in KNOWN_SETTINGS:
            known = ', '.join(KNOWN_SETTINGS)
            raise BuildError('%s: unknown section [%s] (known: %s)' % (path, section, known))
        if not isinstance(values, dict):
            raise BuildError('%s: [%s] must be a section, not a value' % (path, section))
        for name in values:
            if name not in KNOWN_SETTINGS[section]:
                raise BuildError(
                    '%s: unknown setting %s.%s (see odyssey.toml for the list)' % (path, section, name)
                )
    if not isinstance(cfg.get('case', {}).get('advanced', {}), dict):
        raise BuildError('%s: [case.advanced] must be a section, not a value' % path)
    if output_format(cfg) not in FORMATS:
        raise BuildError('%s: output.format must be one of %s' % (path, ', '.join(FORMATS)))
    halves = output_halves(cfg)
    if not isinstance(halves, list) or not halves or any(half not in HALVES for half in halves):
        raise BuildError('%s: output.halves must be a non-empty list of "L" and "R"' % path)
    controllers = output_controllers(cfg)
    if not isinstance(controllers, list) or not controllers or any(c not in CONTROLLERS for c in controllers):
        raise BuildError('%s: output.controllers must be a non-empty list of "nice_nano" and "puchi_ble"' % path)
    return cfg


def output_format(cfg):
    return cfg.get('output', {}).get('format', '3mf')


def output_halves(cfg):
    return cfg.get('output', {}).get('halves', list(HALVES))


def output_controllers(cfg):
    return cfg.get('output', {}).get('controllers', list(CONTROLLERS))


def stage_sources():
    """The text of all the stages of the generator, and of the modules they share (case_steps reads settings too)."""
    source = ''
    generator = os.path.join(REPO, 'case', 'generator')
    paths = glob.glob(os.path.join(generator, 'stages', '*.py')) + glob.glob(os.path.join(generator, '*.py'))
    for path in sorted(paths):
        with open(path, encoding='utf-8') as f:
            source += f.read()
    return source


def advanced_settings(section):
    """Check [case.advanced]: each name must be one that a stage of the generator reads."""
    source = stage_sources()
    numbers = set(re.findall(r"\bsetting\(\s*'(\w+)'", source))
    texts = set(re.findall(r"\bSETTINGS\.get\(\s*'(\w+)'", source))
    public = {setting: name for name, setting in CASE.items()}
    for name, value in section.items():
        if name in CASE or name in public:
            raise BuildError('case.advanced.%s: set %s in [case] instead' % (name, public.get(name, name)))
        elif name in BUILD_SETTINGS:
            raise BuildError('case.advanced.%s: the build sets this itself' % name)
        elif name in numbers:
            if not is_number(value):
                raise BuildError('case.advanced.%s must be a number' % name)
        elif name in texts:
            if not isinstance(value, str):
                raise BuildError('case.advanced.%s must be text' % name)
        else:
            raise BuildError('case.advanced.%s: no file in case/generator/ has this setting' % name)
    return dict(section)


def generator_defaults():
    """The default of each number setting('NAME', default) of the generator."""
    found = re.findall(r"\bsetting\(\s*'(\w+)',\s*(-?[\d.]+)\s*\)", stage_sources())
    return {name: float(value) for name, value in found}


# Bought parts (see the bill of materials in the README)
SCREW_L = 8.0  # cover screw: M3 x 8 ISO 10642, length from the top of its head
SCREW_L_TOL = 0.29  # its length tolerance, either way
SCREW_HEAD_D = 6.72  # its head's largest width
MIN_THREAD = 3.0  # thread that a screw must grip in an insert
KEYFRAMES = os.path.join(REPO, 'case', 'generator', 'data', 'keyframes.json')  # where the layout put the keys
HOLDERS_META = os.path.join(REPO, 'case', 'generator', 'data', 'holders_L.meta.json')  # how far the keys went up
THUMB_KEYS = ('T3', 'T2', 'N', 'U2', 'U3')


def generator_module(name):
    """A module of the case generator (case/generator/), the one its stages use."""
    sys.path.insert(0, os.path.join(REPO, 'case', 'generator'))
    return importlib.import_module(name)


def case_keys():
    """The keys of the applied layout, in the case's axes, as the generator reads them (case_keys.load_keys)."""
    with open(HOLDERS_META) as f:
        meta = json.load(f)
    return generator_module('case_keys').load_keys(KEYFRAMES, meta)


def opening_outline(key, clearance, cap_top):
    """The plan outline of a key's opening, as the generator makes it (case_keys.cap_outline): a key-well cap is one
    of the applied layout's well_keycap_profile, a thumb key's cap a block keycap_height high on the footprint of that
    profile's bottom-row cap.
    """
    return generator_module('case_keys').cap_outline(key, layout_used()[WELL_KEYCAP_PROFILE], cap_top, clearance)


def openings_gap(keys, clearance, cap_top):
    """The least plan distance between the opening of a thumb key and that of a key-well key, and the two keys
    (case_keys.thumb_fin, as thumbs.py measures it).
    """
    return generator_module('case_keys').thumb_fin(keys, layout_used()[WELL_KEYCAP_PROFILE], cap_top, clearance)


def columns_gap(keys, clearance, cap_top, tolerance):
    """The largest plan distance between the openings of two neighbouring key-well columns, and the left one. A
    column's opening is the one case/generator/stages/01_openings.py makes (case_keys.column_opening): the hull of its
    keys' openings, its nearly straight runs made straight to within tolerance (its DPTOL), which only grows it; the
    well's opening is one only if each meets the next.
    """
    shared = generator_module('case_keys')
    openings = [
        shared.column_opening(
            [opening_outline(key, clearance, cap_top) for key in keys if key['id'][:2] == 'c%d' % c], tolerance
        )
        for c in range(7)
    ]
    return max((openings[c].distance(openings[c + 1]), c) for c in range(6))


def check_openings(v):
    """Refuse a key_clearance that leaves too little case between the thumb keys and the key well, or too little
    room for the openings of neighbouring key-well columns to meet (with a large well_column_gap).
    """
    keys = case_keys()
    fin_min = generator_module('case_keys').FIN_MIN
    gap, thumb, other = openings_gap(keys, v['CLR'], v['CAPZ'])
    if gap < fin_min - 1e-9:
        least, most = 0.0, v['CLR']  # the most that fits is between these
        for _ in range(20):
            middle = (least + most) / 2
            if openings_gap(keys, middle, v['CAPZ'])[0] >= fin_min:
                least = middle
            else:
                most = middle
        used = layout_used()
        placed = (used.get('CLR'), used.get('CAPZ')) == (repr(float(v['CLR'])), repr(float(v['CAPZ'])))
        raise BuildError(
            'case.key_clearance is %g (with keycap_height %g), but must be at most %.2f with this [layout]: the'
            ' openings of %s and %s would be less than %g mm apart%s'
            % (v['CLR'], v['CAPZ'], math.floor(least * 100) / 100, thumb, other, fin_min, '' if placed else
               '. Or place the keys for this key_clearance and keycap_height: python tools/assets.py inputs (the thumb'
               ' keys move out as far as the case between them and the key well needs; it says if the boards must be'
               ' made again)')
        )
    apart, column = columns_gap(keys, v['CLR'], v['CAPZ'], v['DPTOL'])
    if apart > 1e-9:
        least, most = v['CLR'], v['CLR'] + apart  # the least that is enough is between these
        for _ in range(20):
            middle = (least + most) / 2
            if columns_gap(keys, middle, v['CAPZ'], v['DPTOL'])[0] > 1e-9:
                least = middle
            else:
                most = middle
        raise BuildError(
            'case.key_clearance is %g, but must be at least %.2f with this [layout], or layout.well_column_gap smaller:'
            ' the openings of c%d and c%d would not meet' % (v['CLR'], math.ceil(most * 100) / 100, column, column + 1)
        )


def check_board_bends(keyframes, cfg, env):
    """Stop, in a few seconds and before anything is replaced, if a neck or a bridge of the key-well boards bends more
    than board_bend allows (pcb/lib/flex_layout.py, BOARD_BENDS); one line about the tightest strip if it bends more
    than "safe" allows.
    """
    sys.path.insert(0, os.path.join(REPO, 'pcb', 'well'))
    import geom

    case = cfg.get('case', {})
    columns = range(0 if case.get('outer_column', True) else 1, 7 if case.get('inner_column', False) else 6)
    settings = {name: float(env[variable]) for name, (variable, *_) in (LAYOUT | HAND).items()}
    bend = board_bend(cfg)
    problems, note = geom.layout_bend_problems(keyframes, columns, settings, bend)
    hints = []
    if problems and bend == 'safe':
        left = len(geom.layout_bend_problems(keyframes, columns, settings, 'tight')[0])
        if left < len(problems):
            enough = 'all of these' if not left else '%d of these' % (len(problems) - left)
            hints.append(
                'Set board_bend = "tight" in [case], the default: it lets the boards bend to a radius of %.1f mm, which'
                ' a printed board takes, and is enough for %s' % (1 / geom.BOARD_BENDS['tight'], enough)
            )
    if problems and float(env['WELL_ROW_GAP']) > 0:  # the rows moved together: the board has less room to bend
        hints.append(
            'These values are for well_row_gap %g (well_keycap_profile %s); 0, the measured spacing, or a larger gap'
            ' leaves the board more room' % (float(env['WELL_ROW_GAP']), env['WELL_KEYCAP_PROFILE'])
        )
    problems += hints
    if problems:
        raise BuildError('\n'.join(problems))
    if note:
        say('    ' + note)


def layout_keys(bld, target, log, env):
    """Run the layout scripts with these settings (layout_env) into the folder target, and stop as `inputs` does if
    the boards cannot take the layout. Returns the path of its keyframes.json.
    """
    job = bld.heavy(['sh', 'case/source/layout/layout.sh', target])
    run(job, log, 2400, dict(bld.env, **env))
    with open(log) as f:  # with well_row_gap or well_column_gap: how far the rows and columns moved, what holds them
        for line in f:
            if line.startswith(('well_row_gap:', 'well_column_gap:')):
                say('    ' + line.strip())
    keyframes = os.path.join(target, 'keyframes.json')
    check_board_bends(keyframes, bld.cfg, env)
    return keyframes


def check_slope(v):
    """Refuse upper thumb keys so low beside B that the slope from them would not fall toward B: the case there would
    come down onto the end of B's board. Stage 07 stops there too, by the same rule (case/generator/thumb_slope.py).
    """
    slope = generator_module('thumb_slope')
    keys = {key['id']: key for key in case_keys()}
    b = keys['c5r3']['M']
    u2 = slope.u2_beside_b(b, keys['U2']['M'])[0]
    edge = slope.slope_edge(u2, v['BSKO'], v['BSZO'], v['BSZY'])
    landing = slope.landing_line(b, opening_outline(keys['c5r3'], v['CLR'], v['CAPZ']), v['BSF'])
    rise, gradient = slope.rise_at_u2(edge, landing, b, u2)
    if gradient < 0:
        raise BuildError(
            'the upper thumb keys are too low beside the key well (the case between them and B would come down onto'
            ' B\'s board): raise layout.upper_thumb_height%s, or set a larger upper_thumb_tilt or a smaller roll_c5'
            % (' by at least %.2f' % (math.ceil(-rise * 100) / 100) if rise < 0 else '')
        )


def check_steps(v):
    """Refuse a [layout], key_clearance and cover over the boards where the face of a step between two columns can't be
    placed: the low column's keycaps keep it from going out far enough to keep skin_min and board_clearance over the
    high column's boards, or case_steps.MIN_WALL around its switches, or no face that far out turns little enough. The
    step is placed as stage 03 places it (case/generator/case_steps.py), on the boards made for this layout: their
    islands cut back beside the steps for the default settings (geom.planned_boards; the boards in pcb/ once build pcb
    has made them for it), so a cover thicker than the defaults' may not fit. Where a thinner cover lets every step be
    placed, the message says the most it may be.
    """
    sys.path.insert(0, os.path.join(REPO, 'pcb', 'well'))
    import geom

    steps = generator_module('case_steps')
    keys = [key for key in case_keys() if key['id'] not in THUMB_KEYS]
    profile = layout_used()[WELL_KEYCAP_PROFILE]
    cover = v['SKIN_MIN'] + v['SKIN_CLR']  # the case's top over the boards (case_steps.rule's BOARD_COVER)
    thinnest = RANGES['skin_min'][0] + RANGES['board_clearance'][0]

    def refused(c, board_cover):
        """What refuses the face of the step between c and c + 1 (case_steps.place_face) with this cover over the
        boards, or None; and the step.
        """
        left, right = ([key for key in keys if key['id'][:2] == 'c%d' % n] for n in (c, c + 1))
        rule = steps.rule({**v, 'SKIN_CLR': board_cover - v['SKIN_MIN']})
        step = steps.layout_rooms(rule, left, right, profile, geom.planned_boards, cut=False)
        return (None, None) if step is None else (step[3]['refused'], step[1])

    def most(c):
        """The most cover over the boards, in 0.01 mm, with which the step between c and c + 1 is placed, or None."""
        least, greatest = math.ceil(thinnest * 100 - 1e-6), math.ceil(cover * 100 - 1e-6)  # in 0.01 mm
        works = refused(c, least / 100)[0] is None
        while works and greatest - least > 1:  # the most that works is least or more, and less than greatest
            middle = (least + greatest) // 2
            least, greatest = (middle, greatest) if refused(c, middle / 100)[0] is None else (least, middle)
        return least / 100 if works else None

    # no step beside a column that is left out: the outer one (c0) or the inner one (c6)
    steps_after = range(0 if v['OUTER'] else 1, 6 if v['INNER'] else 5)
    found = [(c,) + refused(c, cover) for c in steps_after]
    found = [(most(c), c, what, S) for c, what, S in found if what is not None]
    if found:
        fits = [step for step in found if step[0] is not None]
        limit, c, what, S = min(fits) if len(fits) == len(found) else next(s for s in found if s[0] is None)
        movers = {mover for n in (S['hi'], S['lo']) for mover in steps.PART_MOVERS['c%d' % n].split(', ')}
        layout = (
            'layout.%s closer to their defaults, or a larger layout.well_column_gap (or 0 for the measured spacing)'
            % ', '.join(sorted(movers))
        )
        leaves = {
            'parts': 'the skin over c%d\'s board thinner than case.skin_min + case.board_clearance' % S['hi'],
            'rim': 'less than %g mm of case around c%d\'s switches' % (steps.MIN_WALL, S['hi']),
            'turn': 'a face that turns more than %g degrees every %g mm' % (steps.MAX_TURN, steps.TURN_LENGTH),
        }[what]
        if limit is not None:
            raise BuildError(
                'case.skin_min + case.board_clearance is %g (%g + %g), but with this [layout] and key_clearance it must'
                ' be at most %.2f: more, the step from c%d down to c%d would leave %s, as c%d\'s keycaps keep the'
                ' step\'s face from going out (the boards are cut back beside the steps for the default settings). Or'
                ' set case.key_clearance, %s'
                % (cover, v['SKIN_MIN'], v['SKIN_CLR'], limit, S['hi'], S['lo'], leaves, S['lo'], layout)
            )
        raise BuildError(
            'the step from c%d down to c%d would leave %s, as c%d\'s keycaps keep the step\'s face from going out:'
            ' set %s' % (S['hi'], S['lo'], leaves, S['lo'], layout)
        )


def screw_clear_depth(v):
    """The least insert hole depth at which the longest M3x8 cover screw does not reach the end of the hole."""
    return (v['CS_D'] - SCREW_HEAD_D) / 2 + SCREW_L + SCREW_L_TOL + 0.2 - v['COV_T']


def usb_port_least(v):
    """The lowest USB port centre whose 3.5 mm high port, less 0.2, clears the ledge of the bottom cover."""
    return v['COV_T'] + v['LEDGE_H'] + max(v['BWALL'] + v['BLEDGE'] - v['WALLT'], 0.0) + 3.5 - 0.2


def check_settings(settings, advanced):
    """Refuse settings that can't work, or don't fit each other, before anything is built.

    settings: {generator setting: value} of [case] and [case.advanced]; advanced: the names set in [case.advanced].
    """
    v = {**generator_defaults(), 'SPL_AF': 5.5 + 0.2, **settings}
    v.setdefault('INSERT_HOLE', v['INS_OD'] - 0.15)
    v.setdefault('INS_DEEP', v['INS_L'] + 1.0)
    public = {setting: name for name, setting in CASE.items()}

    def shown(setting):
        """How the user writes a setting."""
        if setting in advanced or setting not in public:
            name = 'case.advanced.' + setting
        else:
            name = 'case.' + public[setting]
        return name

    sink = (v['CS_D'] - v['CS_HOLE']) / 2  # depth of the countersink
    head_below = (v['CS_D'] - SCREW_HEAD_D) / 2  # how far a screw head sits below the cover's outer face
    under_caps = 'keycap_height - 0.05, or the lip stands above the keycaps'
    # what (shown), its value, its least value, its greatest value (None: any), and the reason
    for what, value, least, most, why in (
        (shown('COV_CLR'), v['COV_CLR'], 0.05, None, 'or the cover does not go into its recess'),
        (
            shown('BLEDGE'),
            v['BLEDGE'],
            v['COV_CLR'] + 0.5,
            None,
            'cover_clearance + 0.5, or the cover falls through',
        ),
        (shown('CS_HOLE'), v['CS_HOLE'], 3.05, None, 'or no M3 screw goes through'),
        (
            shown('CS_D'),
            v['CS_D'],
            SCREW_HEAD_D + 0.1,
            None,
            'or the ISO 10642 head, %g wide, stands out of the cover' % SCREW_HEAD_D,
        ),
        (shown('INS_OD'), v['INS_OD'], 3.0, None, 'M3 inserts are wider than that'),
        (shown('INS_L'), v['INS_L'], MIN_THREAD, None, 'or the insert holds less than 3 mm of the screw'),
        (
            shown('INSERT_HOLE'),
            v['INSERT_HOLE'],
            3.0,
            v['INS_OD'] - 0.05,
            'or the insert (insert_diameter %g) does not hold in it' % v['INS_OD'],
        ),
        (shown('INS_DEEP'), v['INS_DEEP'], v['INS_L'], None, 'insert_length, or the insert stands out'),
        (
            shown('EAR_D'),
            v['EAR_D'],
            v['INSERT_HOLE'] + 3.2,
            None,
            'the insert hole (%g) + 3.2, or the post around the insert breaks' % v['INSERT_HOLE'],
        ),
        (shown('EAR_D'), v['EAR_D'], None, 11.0, 'or the seam cuts the posts beside it more than it may'),
        (
            shown('COV_T'),
            v['COV_T'],
            sink + 0.2,
            None,
            'or the screw heads (screw_head_diameter, screw_hole) go through it',
        ),
        (
            shown('COV_T'),
            v['COV_T'],
            None,
            head_below + SCREW_L - SCREW_L_TOL - MIN_THREAD,
            'or the M3x8 screws grip less than 3 mm of thread (with screw_head_diameter %g)' % v['CS_D'],
        ),
        (
            shown('INS_DEEP'),
            v['INS_DEEP'],
            screw_clear_depth(v),
            None,
            'with cover_thickness %g, or the M3x8 screws bottom in the insert holes' % v['COV_T'],
        ),
        (shown('SPL_AF'), v['SPL_AF'], 5.5, 5.95, 'or an M3 nut does not go in, or turns in it'),
        (shown('SPL_NT'), v['SPL_NT'], 2.4, None, 'or the M3 nut, 2.4 high, stands out of its pocket'),
        (shown('RAIL_TOPCLR'), v['RAIL_TOPCLR'], 0.1, None, 'or the controller board does not slide in'),
        (shown('RAIL_TOPCLR'), v['RAIL_TOPCLR'], None, 1.0, 'or the rails run into the walls'),
        (
            shown('SW_CL'),
            v['SW_CL'],
            0.0,
            1.65,
            'or the slot is as high as the switch, and does not hold it',
        ),
        (shown('RIM_S'), v['RIM_S'], None, v['CAPZ'] - 0.05, under_caps),
        (shown('RIM_F'), v['RIM_F'], None, v['CAPZ'] - 0.05, under_caps),
        (shown('RIM_B'), v['RIM_B'], None, v['CAPZ'] - 0.05, under_caps),
        (shown('RIM_T'), v['RIM_T'], None, v['CAPZ'] - 0.05, under_caps),
    ):
        if least is not None and value < least - 1e-9:
            raise BuildError('%s is %g, but must be at least %g: %s' % (what, value, least, why))
        elif most is not None and value > most + 1e-9:
            raise BuildError('%s is %g, but must be at most %g: %s' % (what, value, most, why))
    check_openings(v)
    check_slope(v)
    check_steps(v)


def case_settings(cfg):
    """The [case] section as {generator setting: value}. The generator has defaults for the rest."""
    section = dict(cfg.get('case', {}))
    advanced = section.pop('advanced', {})
    section.pop('board_bend', None)  # the boards', not the generator's: board_bend
    settings = advanced_settings(advanced)
    for name, value in section.items():
        setting = CASE[name]
        if setting in SWITCHES:
            if not isinstance(value, bool):
                raise BuildError('case.%s must be true or false' % name)
            if setting in TEXT_SWITCHES:
                settings[setting] = '1' if value else '0'
            else:
                settings[setting] = float(value)
        else:
            settings[setting] = number_in_range('case.' + name, value, RANGES[name])
    v = {**generator_defaults(), **settings}
    deep = math.ceil(screw_clear_depth(v) * 100 - 1e-6) / 100
    if 'INS_DEEP' not in settings and deep > v['INS_L'] + 1.0:  # the screws would reach the end of the usual hole
        settings['INS_DEEP'] = deep
    least = math.ceil(usb_port_least(v) * 100 - 1e-6) / 100
    if v['USB_Z'] < least - 1e-9:  # the port would hit the ledge of the bottom cover: raise it to just above it
        say('case.usb_port_height %g is below the ledge of the bottom cover: raised to %g' % (v['USB_Z'], least))
        settings['USB_Z'] = least
    if v['SKIN_MIN'] > v['SKIN'] + 1e-9:  # the top can't thin to more than its full thickness
        say('case.skin_min %g is more than top_skin %g: lowered to %g' % (v['SKIN_MIN'], v['SKIN'], v['SKIN']))
        settings['SKIN_MIN'] = v['SKIN']
    check_settings(settings, advanced)
    if not settings.get('OLED', 1.0):  # without a window its margin means nothing
        settings.pop('OLED_WM', None)
    return settings


def board_bend(cfg):
    """[case] board_bend: how tightly the boards may bend between the keys, one of pcb/lib/flex_layout.py BOARD_BENDS.
    The key layout doesn't depend on it, only which layouts the boards can be made for: inputs and build pcb read it.
    """
    sys.path.insert(0, os.path.join(REPO, 'pcb', 'lib'))
    import flex_layout

    bend, bends = cfg.get('case', {}).get('board_bend', flex_layout.BOARD_BEND_DEFAULT), flex_layout.BOARD_BENDS
    if not isinstance(bend, str) or bend not in bends:
        raise BuildError('case.board_bend is %s, but must be one of: %s' % (bend, ', '.join('"%s"' % b for b in bends)))
    return bend


def keycaps():
    """The keycap profiles (case/source/layout/keycaps.py)."""
    sys.path.insert(0, os.path.join(REPO, 'case', 'source', 'layout'))
    import keycaps as module

    return module


def layout_env(cfg):
    """From the [hand] and [layout] sections: the environment variables for the layout scripts."""
    section = cfg.get('layout', {})
    env = {}
    profiles = keycaps().PROFILES
    profile = section.get('well_keycap_profile', keycaps().DEFAULT)
    if not isinstance(profile, str) or profile not in profiles:
        raise BuildError(
            'layout.well_keycap_profile is %s, but must be one of: %s' % (profile, ', '.join('"%s"' % p for p in profiles))
        )
    env[WELL_KEYCAP_PROFILE] = profile
    least_column_gap, column_gap = profiles[profile]['column_gap']
    defaults = {name: default for name, (_, default, _) in LAYOUT.items()} | {'well_column_gap': column_gap}
    for name, (variable, _, limits) in LAYOUT.items():
        value = section.get(name, defaults[name])
        env[variable] = repr(number_in_range('layout.' + name, value, limits))
    hand = cfg.get('hand', {})
    for name, (variable, default, limits) in HAND.items():
        env[variable] = repr(number_in_range('hand.' + name, hand.get(name, default), limits))
    for name, (variable, default) in FINGERS.items():
        env[variable] = finger_in_range('hand.' + name, hand.get(name, default))
    for name, least in (('well_row_gap', profiles[profile]['least_gap']), ('well_column_gap', least_column_gap)):
        variable, _, (_, most) = LAYOUT[name]
        gap = float(env[variable])
        if 0 < gap < least - 1e-9:
            raise BuildError(
                'layout.%s is %g, but with layout.well_keycap_profile "%s" it must be 0 (the measured spacing) or from'
                ' %g to %g' % (name, gap, profile, least, most)
            )
    case = cfg.get('case', {})
    # the columns left out take no part in the layout's gaps and checks (geom.LEFT_OUT)
    for name, variable, default in (('outer_column', 'OUTER', True), ('inner_column', 'INNER', False)):
        env[variable] = '1' if case.get(name, default) else '0'
    cover = case.get('cover_thickness', 3.0)  # the keys rise with the cover
    env['COVER_T'] = repr(number_in_range('case.cover_thickness', cover, RANGES['cover_thickness']))
    # the thumb keys move out where the case between their openings and the key well's would be too thin (thumbs.py)
    for name, variable, default in (('key_clearance', 'CLR', 1.0), ('keycap_height', 'CAPZ', 16.0)):
        env[variable] = repr(number_in_range('case.' + name, case.get(name, default), RANGES[name]))
    size = float(env['THUMB_SIZE'])
    if size not in THUMB_KEY_SIZES:
        raise BuildError('layout.thumb_key_size is %g, but must be 1, 1.25 or 1.5' % size)
    size = float(env['OUTER_SIZE'])
    if size not in OUTER_KEY_SIZES:
        raise BuildError('layout.outer_key_size is %g, but must be 1 or 1.25' % size)
    return env


def thumb_env(cfg):
    """From the [hand] section: the environment variable of the thumb, for tools/fit.py."""
    variable, default = THUMB
    return {variable: finger_in_range('hand.thumb', cfg.get('hand', {}).get('thumb', default), THUMB_PARTS)}


def layout_used():
    """The settings that the files the build reads were made with: layout_env when they were made."""
    with open(LAYOUT_USED) as f:
        return json.load(f)


def layout_applied(cfg):
    """Were the files that the build reads made with this [hand] and [layout]?"""
    used, env = layout_used(), layout_env(cfg)
    for name in ('COVER_T', 'CLR', 'CAPZ'):  # checked on their own: check_cover_applied, check_openings
        used.pop(name, None)
        env.pop(name)
    return used == env


def check_cover_applied(cfg):
    """Stop if the keys were placed for another cover_thickness: they rise with the cover."""
    placed, cover = layout_used().get('COVER_T'), layout_env(cfg)['COVER_T']
    if placed != cover:
        raise BuildError(
            'case.cover_thickness is %g, but the keys were placed for %s: run python tools/assets.py inputs'
            % (float(cover), 'another cover' if placed is None else '%g' % float(placed))
        )


# ---------------------------------------------------------------- running
def short_command(cmd):
    """The start of a command, for an error message."""
    words = [os.path.relpath(word, REPO) if word.startswith(REPO) else word for word in cmd[:3]]
    return ' '.join(words)


def last_lines(path, n):
    with open(path) as f:
        return ''.join(f.readlines()[-n:])


def stream_output(process, log, echo):
    """Copy a process's output to a log file. Lines that start with `echo` also go to the console, and
    without a log file, all of them do.
    """
    for line in process.stdout:
        if log:
            log.write(line)
            log.flush()
        if not log or (echo and line.startswith(echo)):
            sys.stdout.write('    ' + line)
            sys.stdout.flush()


def run(cmd, log=None, timeout=None, env=None, cwd=REPO, echo=None, check=True):
    """Run a command and return its exit code. For log and echo, see stream_output.

    Raises BuildError after `timeout` seconds and, with `check`, if the command fails.
    """
    full_cmd = ['timeout', str(timeout)] + cmd if timeout else cmd
    log_file = open(log, 'a') if log else None
    try:
        process = subprocess.Popen(
            full_cmd,
            cwd=cwd,
            env=dict(os.environ, **(env or {})),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors='replace',
        )
        try:
            stream_output(process, log_file, echo)
            rc = process.wait()
        except KeyboardInterrupt:  # Ctrl-C does not reach what runs under `timeout`
            process.terminate()
            raise
    finally:
        if log_file:
            log_file.close()
    if timeout and rc == 124:  # exit code of `timeout`
        where = ' (log: %s)' % log if log else ''
        raise BuildError(
            '%s: timed out after %d s%s' % (os.path.basename(cmd[-1]), timeout, where)
        )
    if check and rc != 0:
        where = ', log: %s' % log if log else ''
        tail = last_lines(log, 15) if log else ''
        raise BuildError('%s failed (exit %d)%s\n%s' % (short_command(cmd), rc, where, tail))
    return rc


# ---------------------------------------------------------------- files
def make_folder(*path):
    folder = os.path.join(*path)
    os.makedirs(folder, exist_ok=True)
    return folder


def make_empty(path):
    open(path, 'w').close()
    return path


def remove_if_there(path):
    if os.path.exists(path):
        os.remove(path)


# ---------------------------------------------------------------- case parts
# A part is an array of triangles of shape (n, 3, 3): n triangles, 3 corners, x y z.
def stl_record():
    """The layout of one triangle in a binary STL file: normal, corners, an unused field."""
    import numpy as np

    return np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])


def stl_triangles(path):
    """The triangles of a binary STL file."""
    import numpy as np

    with open(path, 'rb') as f:
        f.seek(80)
        n = int(np.frombuffer(f.read(4), '<u4')[0])
        records = np.frombuffer(f.read(50 * n), stl_record(), count=n)
    return records['v']


def mirror_x(tri):
    """The mirror image. Mirroring turns triangles inside out, so their corners are also reordered."""
    import numpy as np

    mirrored = tri[:, [0, 2, 1]].copy()
    mirrored[..., 0] = -mirrored[..., 0] + np.float32(0.0)  # + 0: turns -0.0 into 0.0
    return mirrored


FLAKE_VOLUME = 1e-3  # mm3: a loose piece smaller than this is a flake


def without_flakes(tri):
    """A part without its flakes: pieces of no thickness, left where rounding to float32 flattened a
    sliver. Print services take each for a separate body.
    """
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    vertices, faces = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    faces = faces.reshape(-1, 3)
    a, b, c = faces.T
    sound = (a != b) & (b != c) & (a != c)
    tri, faces = tri[sound], faces[sound]

    # Split the part into pieces. Two triangles are in the same piece if they alone share an edge.
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    edge_ids = edges[:, 0].astype(np.int64) * len(vertices) + edges[:, 1]
    order = np.argsort(edge_ids, kind='stable')
    _, first, count = np.unique(edge_ids[order], return_index=True, return_counts=True)
    owner = np.tile(np.arange(len(faces)), 3)[order]
    pairs = first[count == 2]
    joined = coo_matrix(
        (np.ones(len(pairs)), (owner[pairs], owner[pairs + 1])), shape=(len(faces), len(faces))
    )
    _, piece = connected_components(joined, directed=False)

    corners = tri.astype(np.float64)
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    origin = np.zeros((len(faces), 3))  # a corner of each piece: less rounding error than (0, 0, 0)
    origin[piece] = corners[:, 0]
    volume = np.bincount(piece, np.einsum('ij,ij->i', corners[:, 0] - origin[piece], normals) / 6)
    return tri[np.abs(volume)[piece] > FLAKE_VOLUME]


def write_stl(tri, path):
    import numpy as np

    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]).astype(np.float64)
    normals /= np.maximum(np.linalg.norm(normals, axis=1), 1e-30)[:, None]
    records = np.zeros(len(tri), stl_record())
    records['n'], records['v'] = normals, tri
    with open(path, 'wb') as f:
        f.write(b'binary STL'.ljust(80, b' '))
        f.write(np.uint32(len(tri)).tobytes())
        f.write(records.tobytes())


XML = '<?xml version="1.0" encoding="UTF-8"?>\n'
OPC = 'http://schemas.openxmlformats.org/package/2006/'
OPC_TYPE = 'application/vnd.openxmlformats-package.'
MF = 'http://schemas.microsoft.com/3dmanufacturing/'
MF_CONTENT_TYPES = (
    XML + '<Types xmlns="' + OPC + 'content-types">'
    '<Default Extension="rels" ContentType="' + OPC_TYPE + 'relationships+xml"/>'
    '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
    '</Types>\n'
)
MF_RELATIONSHIPS = (
    XML + '<Relationships xmlns="' + OPC + 'relationships">'
    '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="' + MF + '2013/01/3dmodel"/>'
    '</Relationships>\n'
)
MF_MODEL = (
    XML + '<model unit="millimeter" xml:lang="en-US" xmlns="' + MF + 'core/2015/02">'
    '<resources><object id="1" name="%s" type="model">'
    '<mesh><vertices>%s</vertices><triangles>%s</triangles></mesh>'
    '</object></resources><build><item objectid="1"/></build></model>\n'
)
ZIP_DATE = (1980, 1, 1, 0, 0, 0)  # fixed, so that the same part always gives the same file


def write_3mf(tri, path, name):
    """Write a part as 3MF. Leaves out triangles with a repeated corner, which 3MF does not allow."""
    import numpy as np

    vertices, faces = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    faces = faces.reshape(-1, 3)
    a, b, c = faces.T
    faces = faces[(a != b) & (b != c) & (a != c)]
    vertex_text = vertices.astype(str)  # the shortest text that reads back as the same float32
    model = MF_MODEL % (
        name,
        ''.join('<vertex x="%s" y="%s" z="%s"/>' % tuple(v) for v in vertex_text),
        ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(f) for f in faces.tolist()),
    )
    files = {
        '[Content_Types].xml': MF_CONTENT_TYPES,
        '_rels/.rels': MF_RELATIONSHIPS,
        '3D/3dmodel.model': model,
    }
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        for file_name, text in files.items():
            z.writestr(zipfile.ZipInfo(file_name, ZIP_DATE), text, zipfile.ZIP_DEFLATED)


def half_name(name, half):
    """The file name for a half: case_L is case_R on the right."""
    if half == 'L':
        result = name
    elif '_L' in name:
        result = name.replace('_L', '_R')
    else:
        result = name + '_R'
    return result


def write_part(stl, tri, half, path, name, fmt):
    """Write one half of a part, given the generator's STL file and the triangles in it."""
    half_tri = tri if half == 'L' else mirror_x(tri)
    if fmt == '3mf':
        write_3mf(half_tri, path, name)
    elif fmt == 'stl' and half == 'L':
        shutil.copy(stl, path)
    elif fmt == 'stl':
        write_stl(half_tri, path)
    else:
        import numpy as np
        import trimesh

        vertices, faces = np.unique(half_tri.reshape(-1, 3), axis=0, return_inverse=True)
        trimesh.Trimesh(vertices, faces.reshape(-1, 3), process=False).export(path)


# ---------------------------------------------------------------- case checks
def check_case(py, env):
    """Test the last case that was built. Returns how many tests failed."""
    folder = os.path.join(WORK, 'case')
    inputs = [os.path.join(folder, f) for f in ('build.log', 'left_case.stl', 'steps.pkl')]
    if not all(os.path.exists(f) for f in inputs):
        raise BuildError('no case build in out/case/ (run `build case` first)')
    say('  checks')
    log = make_empty(os.path.join(folder, 'gates.txt'))
    rc = run([py, 'case/checks/gates.py'] + inputs, log, 600, env, check=False)
    with open(log) as f:
        lines = f.readlines()
    failed = sum(line.startswith('FAIL') for line in lines)
    passed = sum(line.startswith('PASS') for line in lines)
    if not any(line.startswith('GATES:') for line in lines):  # its last line
        raise BuildError(
            'case checks did not run to the end (exit %d), see %s' % (rc, os.path.relpath(log))
        )
    say('  checks: %d passed, %d failed (%s)' % (passed, failed, os.path.relpath(log)))
    return failed


# ---------------------------------------------------------------- what the stages need installed
def has_flatpak(app):
    found = bool(shutil.which('flatpak'))
    if found:
        found = subprocess.run(['flatpak', 'info', app], capture_output=True).returncode == 0
    return found


def missing_modules(names):
    missing = []
    for name in names:
        try:
            __import__(name)
        except ImportError:
            missing.append(name)
    return missing


INSTALL = 'run .venv/bin/python; to make it, see "Set up the build" in the README'
BLENDER = 'Blender flatpak (flatpak install flathub org.blender.Blender)'


def missing_requirements(stages, py, low_memory):
    """What the stages need that isn't installed."""
    missing = []

    def need(ok, what):
        if not ok:
            missing.append(what)

    has = shutil.which
    if 'models' in stages:
        modules = ', '.join(missing_modules(PY_MODULES))
        hint = 'Python packages %s for %s (%s)' % (modules, py, INSTALL)
        need(not modules, hint)
    if 'renders' in stages:
        hint = 'Python package pillow for %s (%s)' % (py, INSTALL)
        need(not missing_modules(['PIL']), hint)
    if {'models', 'fit'} & set(stages):
        need(has_flatpak('org.blender.Blender'), BLENDER)
    if {'pcb', 'assembly'} & set(stages):
        need(has_flatpak('org.kicad.KiCad'), 'KiCad 10 flatpak (flatpak install flathub org.kicad.KiCad)')
        need(has('flock'), 'flock (util-linux)')
    if 'pcb' in stages:
        need(has('gcc'), 'gcc (the board router compiles pcb/lib/router/astar.c)')
        need(has('convert'), 'ImageMagick convert (controller board PNGs)')
        need(has('zip'), 'zip')
    if 'firmware' in stages:
        need(has('make'), 'make')
        need(has('docker') or has('podman'), 'Docker or Podman (the firmware builds in a container)')
    if low_memory:
        need(has('systemd-run'), 'systemd-run (--low-memory needs systemd)')
    return missing


# ---------------------------------------------------------------- stages
class Builder:
    """Runs the stages. args is the parsed command line."""

    def __init__(self, args, cfg):
        self.args, self.cfg = args, cfg
        self.out = os.path.abspath(args.out)
        self.py = sys.executable
        self.env = {'PY': self.py, **PYTHON_ENV}
        if args.low_memory:
            self.env['ODYSSEY_LOW_MEMORY'] = '1'

    def heavy(self, cmd):
        """The command of a heavy job: with --low-memory, in a systemd scope capped at 12 GB."""
        scope = []
        if self.args.low_memory:
            limits = ['-p', 'MemoryMax=12G', '-p', 'MemorySwapMax=0']
            scope = ['systemd-run', '--user', '--scope', '--quiet', *limits, '--']
        return scope + cmd

    def preflight(self, stages):
        """Stop if something that the stages need isn't installed."""
        missing = missing_requirements(stages, self.py, self.args.low_memory)
        if missing:
            raise BuildError('missing:\n  - ' + '\n  - '.join(missing))

    def blender(self, shot, work, case_dir, log):
        """Run tools/render/render.py: one picture, or the 3D models ('glb'), into the folder `work`."""
        options = [shot, '--out', work, '--case', case_dir]
        for column, by_default in (('outer', True), ('inner', False)):
            if not self.cfg.get('case', {}).get(column + '_column', by_default):
                options.append('--no-%s-column' % column)
        self.blender_script('render.py', options, log)

    def blender_script(self, name, options, log):
        """Run a script of tools/render/ in Blender."""
        blender = ['flatpak', 'run', 'org.blender.Blender', '-b', '--factory-startup']
        # without the exit code, Blender ignores an error in the script
        script = ['--python-exit-code', '1', '--python', os.path.join(REPO, 'tools', 'render', name)]
        run(self.heavy(blender + script + ['--', *options]), log, 1800, self.env)

    # ------------------------------------------------ case
    def stage_case(self):
        work = make_folder(WORK, 'case')
        log = make_empty(os.path.join(work, 'build.log'))
        self.generate_case(work, log)
        # A failed test doesn't stop the build: the tests are strict about the standard case, and one with
        # other settings may fail some and still be fine.
        check_case(self.py, self.env)
        target = make_folder(self.out, 'case')
        self.export_parts(work, target)
        self.export_mocks(work, make_folder(target, 'mocks'))
        self.export_plates(work, target, log)
        if 'L' not in output_halves(self.cfg):  # stage_models doesn't replace them then
            for name in MODELS:
                remove_if_there(os.path.join(target, name))

    def generate_case(self, work, log):
        flex = make_folder(work, 'flex')
        for name in [*CASE_PARTS, *CASE_MOCKS]:  # some are optional: leave none from an earlier build
            remove_if_there(os.path.join(work, name))
        settings = case_settings(self.cfg)
        settings.update(
            STEPDUMP=os.path.join(work, 'steps.pkl'),
            FLEXDUMP=flex,
            PORTSDUMP=os.path.join(work, 'ports.json'),
        )
        settings_path = os.path.join(work, 'settings.json')
        with open(settings_path, 'w') as f:
            json.dump(settings, f, indent=1, sort_keys=True)
        say('  generator (about 3 min, up to 10 GB RAM; log %s)' % os.path.relpath(log))
        prefix = os.path.join(work, 'left_case')
        generator = [self.py, 'case/generator/generator.py', prefix, settings_path]
        run(self.heavy(generator), log, 1200, self.env, echo='[case')

    def export_parts(self, work, target):
        """Write the case parts of the chosen halves, and delete those of a half that isn't chosen."""
        formats = {'3mf', self.args.format or output_format(self.cfg)}
        halves = output_halves(self.cfg)
        for source, base in CASE_PARTS.items():
            stl = os.path.join(work, source)
            tri = without_flakes(stl_triangles(stl))
            if not len(tri):
                raise BuildError('the part %s is empty' % base)
            write_stl(tri, stl)
            for half in HALVES:
                name = half_name(base, half)
                for fmt in FORMATS:
                    path = os.path.join(target, name + '.' + fmt)
                    if half not in halves:
                        remove_if_there(path)
                    elif fmt in formats or os.path.exists(path):  # an old file must not stay: it could get printed
                        write_part(stl, tri, half, path, name, fmt)
                        say_written(path)

    def export_mocks(self, work, target):
        """Write the models of the controller board and, if there is a window for it, the display."""
        halves = output_halves(self.cfg)
        for source, base in CASE_MOCKS.items():
            stl = os.path.join(work, source)
            for half in HALVES:
                path = os.path.join(target, half_name(base, half))
                if half in halves and os.path.exists(stl):
                    if half == 'L':
                        shutil.copy(stl, path)
                    else:
                        write_stl(mirror_x(stl_triangles(stl)), path)
                    say_written(path)
                else:
                    remove_if_there(path)

    def export_plates(self, work, target, log):
        """Write the logo plates of the chosen halves, if there is a window for them."""
        halves = output_halves(self.cfg) if self.cfg.get('case', {}).get('display_window', True) else []
        if halves:
            say('  logo plates')
            settings = os.path.join(work, 'settings.json')
            run([self.py, 'case/scripts/display_plate.py', target, settings], log, 300, self.env)
        for half in HALVES:
            if half not in halves:
                for fmt in ('stl', '3mf'):
                    remove_if_there(os.path.join(target, 'display_plate_%s.%s' % (half, fmt)))

    # ------------------------------------------------ pcb
    def stage_pcb(self):
        log = make_empty(os.path.join(make_folder(WORK, 'pcb'), 'pcb.log'))
        target = os.path.join(self.out, 'pcb')
        env = dict(self.env, RENDERS=os.path.join(target, 'renders'))
        settings = {**generator_defaults(), **case_settings(self.cfg)}
        env.update({name: '%g' % settings[name] for name in ('OUTER', 'INNER')})  # the columns the key-well board has
        env['BOARD_BEND'] = board_bend(self.cfg)
        no_route = self.args.no_route
        if no_route:
            env['NOROUTE'] = '1'
        # the boards don't depend on each other, so they are made at the same time, each with a log of its own
        # (KiCad itself runs one job at a time: kicad.sh)
        shown = ('WARNING', 'the tightest strip')
        jobs = []
        with concurrent.futures.ThreadPoolExecutor(3) as pool:
            for what, name, timeout in (
                ('key-well boards', 'well', 24000),
                ('thumb boards', 'thumbs', 7200),
                ('controller boards', 'controller', 3600),
            ):
                board_log = make_empty(os.path.join(WORK, 'pcb', name + '.log'))
                note = ', no routing' if no_route else ''
                say('  %s%s (log %s)' % (what, note, os.path.relpath(board_log)))
                jobs.append(pool.submit(run, ['sh', 'pcb/%s/build.sh' % name], board_log, timeout, env, echo=shown))
        for job in jobs:  # the first that failed, if one did
            job.result()
        if no_route:
            say('  no files to order: the boards in pcb/ now have no copper tracks')
            say('  if you moved keys, do not order the files in %s: they are for the old places' % os.path.relpath(target))
            say('  to get the finished boards of the standard layout back: git restore "pcb/*.kicad_pcb" "pcb/*.glb" bin/pcb')
        else:
            say('  fab files -> %s' % os.path.relpath(target))
            env = dict(self.env, OUT=target, WORK=os.path.join(WORK, 'gerbers'))
            run(['sh', 'pcb/export_gerbers.sh'], log, 3600, env)
            self.write_assembly(replace=True)
        say('  board models -> %s (log %s)' % (os.path.relpath(target), os.path.relpath(log)))
        boards = ['well_L', 'thumbs_L', 'controller_L', 'controller_R']
        run(['sh', 'pcb/render3d/render.sh', *boards], log, 3600, dict(self.env, OUT=target))
        for half in HALVES:  # the case is made around these
            name = 'controller_%s.glb' % half
            shutil.copy(os.path.join(target, name), 'pcb/render3d/' + name)

    # ------------------------------------------------ assembly
    def stage_assembly(self):
        self.write_assembly(self.args.replace)

    def write_assembly(self, replace):
        target = make_folder(self.out, 'pcb')
        log = make_empty(os.path.join(make_folder(WORK, 'pcb'), 'assembly.log'))
        say('  parts lists for JLCPCB -> %s' % os.path.relpath(target))
        options = ['--replace'] if replace else []
        boards = [os.path.join(REPO, board) for board in BOARDS]
        script = os.path.join(REPO, 'pcb', 'assembly.py')
        job = ['sh', 'pcb/kicad.sh', 'python3', '-I', script, *options, target, *boards]
        run(job, log, 900, dict(self.env, KICAD_DIR=target))

    # ------------------------------------------------ models
    def stage_models(self):
        """The 3D models of the left half. Runs by itself after any stage that changes what is in them."""
        case = os.path.join(self.out, 'case')
        if 'L' not in output_halves(self.cfg) or not os.path.exists(os.path.join(case, 'case_L.3mf')):
            say('  skipped (no left half in %s)' % os.path.relpath(case))
        else:
            work = make_folder(WORK, 'models')
            log = make_empty(os.path.join(work, 'models.log'))
            self.place_components(work, case, log)
            say('  3D models (Blender; log %s)' % os.path.relpath(log))
            self.blender('glb', work, case, log)
            for name in MODELS:
                path = os.path.join(case, name)
                shutil.copy(os.path.join(work, name), path)
                say_written(path)

    def place_components(self, work, case_dir, log):
        """Place the parts in the back wall, and bend the boards, to fit the last case that was built, whose
        parts are in `case_dir`."""
        case = os.path.join(WORK, 'case')
        ports = os.path.join(case, 'ports.json')
        fold = os.path.join(case, 'flex', 'fold.pkl')
        if os.path.exists(ports) and os.path.exists(fold):
            say('  placing the parts and boards in the case (log %s)' % os.path.relpath(log))
            shutil.copy(ports, 'components/source/ports_L.json')
            for script in ('mocks.py', 'keys.py'):
                run(self.heavy([self.py, 'components/source/' + script, 'components']), log, 600, self.env)
            boards = os.path.join(self.out, 'pcb')
            if not os.path.exists(os.path.join(boards, 'well_L.glb')):
                boards = os.path.join(REPO, 'bin', 'pcb')
            prefix = os.path.join(work, 'pcb_L')
            mock = os.path.join(case_dir, 'mocks', 'controller_L.stl')
            parts = [os.path.join(case, name) for name in ('left_case.stl', 'left_palm.stl')]
            job = [self.py, 'case/scripts/place_pcb.py', fold, boards, mock, prefix, *parts]
            run(self.heavy(job), log, 1200, self.env)
            for board in ('well', 'thumbs'):
                shutil.copy('%s_%s.glb' % (prefix, board), 'components/pcb_%s_L.glb' % board)
        else:
            say('  parts and boards stay in place (the case was not built here)')

    # ------------------------------------------------ renders
    def stage_renders(self):
        case = os.path.join(self.out, 'case')
        if not os.path.exists(os.path.join(case, 'case_L.3mf')):
            raise BuildError('no left half in %s (run `build case` first)' % os.path.relpath(case))
        work = make_folder(WORK, 'render')
        target = make_folder(self.out, 'renders')
        log = make_empty(os.path.join(work, 'render.log'))
        for shot in ('hero', 'three_quarter', 'closeup', 'exploded'):
            say('  %s (log %s)' % (shot, os.path.relpath(log)))
            self.blender(shot, work, case, log)
        label = [
            self.py,
            'tools/render/label.py',
            os.path.join(work, 'exploded_L.png'),
            os.path.join(work, 'exploded_L_anchors.json'),
            os.path.join(target, 'exploded_L_labelled.png'),
        ]
        run(label, log, 300, self.env)
        for name in ('hero.png', 'three_quarter_L.png', 'closeup_L.png', 'exploded_L.png'):
            shutil.copy(os.path.join(work, name), os.path.join(target, name))
        say_written(target)

    # ------------------------------------------------ test rig
    def stage_rig(self):
        """The test rig of tools/rig.py, for the keys where these settings put them: the layout in
        case/generator/data/ if it was made with them, else one made for them here, in out/rig/."""
        work = make_folder(WORK, 'rig')
        log = make_empty(os.path.join(work, 'rig.log'))
        env = layout_env(self.cfg)
        keyframes = KEYFRAMES
        if layout_used() != env:
            say('  key layout for these settings, in %s (log %s)' % (os.path.relpath(work), os.path.relpath(log)))
            keyframes = layout_keys(self, os.path.join(work, 'layout'), log, env)
        target = os.path.join(self.out, 'rig')
        rig = [self.py, 'tools/rig.py', '--keys', keyframes, '--config', self.args.config, '--out', target]
        say('  arches and stand (log %s)' % os.path.relpath(log))
        run(self.heavy(rig + ['--halves', *output_halves(self.cfg)]), log, 1200, self.env)
        say_written(target)

    # ------------------------------------------------ hand on the keys
    def stage_fit(self):
        """A Blender scene of the hand of these settings on the keys where they put them, in many poses (tools/fit.py).
        The last case built is around them if the layout in case/generator/data/ was made with these settings."""
        work = make_folder(WORK, 'fit')
        log = make_empty(os.path.join(work, 'fit.log'))
        env = layout_env(self.cfg)
        case = os.path.join(self.out, 'case')
        if layout_used() == env:
            keyframes = KEYFRAMES
        else:
            say('  key layout for these settings, in %s (log %s)' % (os.path.relpath(work), os.path.relpath(log)))
            keyframes, case = layout_keys(self, os.path.join(work, 'layout'), log, env), None
        say('  the hand in each pose (log %s)' % os.path.relpath(log))
        fit = [self.py, 'tools/fit.py', '--keys', keyframes, '--config', self.args.config, '--out', work]
        run(self.heavy(fit), log, 600, self.env, echo='fit: ')
        path = os.path.join(make_folder(self.out, 'fit'), 'fit.blend')
        with_case = case and os.path.exists(os.path.join(case, 'case_L.3mf'))
        say('  scene, %s' % ('with the case' if with_case else 'without a case: none is built for these keys'))
        self.blender_script('fit.py', ['--data', work, '--out', path, *(['--case', case] if with_case else [])], log)
        say_written(path)

    # ------------------------------------------------ firmware
    def stage_firmware(self):
        """Build the firmware for the chosen controllers, and delete that of a controller that isn't chosen."""
        target = os.path.join(self.out, 'firmware')
        controllers = output_controllers(self.cfg)
        for controller in controllers:
            run(['make', '-C', 'firmware', 'BIN=' + target, 'CONTROLLER=' + controller], None, 7200, self.env)
        for name in glob.glob(os.path.join(target, '*.uf2')):
            puchi = os.path.basename(name).startswith(CONTROLLERS['puchi_ble'])
            made_by = 'puchi_ble' if puchi else 'nice_nano'
            if made_by not in controllers:
                os.remove(name)
        say_written(target)


# ---------------------------------------------------------------- command line
def parse_args(argv):
    stage_help = __doc__.split('\n', 3)[3]
    raw = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(
        prog='python -m odyssey',
        description='Build the Odyssey keyboard: case, boards, firmware, renders.',
        formatter_class=raw,
        epilog=stage_help,
    )
    commands = parser.add_subparsers(dest='cmd', required=True)
    build = commands.add_parser(
        'build', help='build one or more stages', formatter_class=raw, description=stage_help
    )
    build.add_argument(
        'stages',
        nargs='+',
        choices=STAGES + ['all'] + TEST_STAGES,
        metavar='STAGE',
        help=' | '.join(STAGES + ['all'] + TEST_STAGES),
    )
    build.add_argument(
        '--config',
        default=os.path.join(REPO, 'odyssey.toml'),
        help='settings file (default: odyssey.toml)',
    )
    build.add_argument(
        '--out',
        default=os.path.join(REPO, 'bin'),
        help='folder for the finished files (default: bin/)',
    )
    build.add_argument(
        '--format',
        choices=FORMATS,
        help='case: write the parts in this format as well as 3MF',
    )
    build.add_argument(
        '--no-route',
        action='store_true',
        help='pcb: leave out the copper tracks, which take long; replaces the finished boards in pcb/',
    )
    build.add_argument(
        '--replace',
        action='store_true',
        help='assembly: write the parts lists again if they are already there',
    )
    build.add_argument(
        '--low-memory',
        action='store_true',
        help='stop a job that uses too much memory (12 GB for the case); needs Linux with systemd',
    )
    check = commands.add_parser(
        'check',
        help='test the last case that was built',
        description='Test the last case that was built. Writes out/case/gates.txt; exits with 1 if a test fails.',
    )
    check.add_argument('what', choices=['case'], help='case')
    return parser.parse_args(argv)


def build_stages(args):
    cfg = load_config(args.config)
    # only to find mistakes in the settings before anything runs
    case_settings(cfg)
    layout_env(cfg)
    thumb_env(cfg)
    board_bend(cfg)
    stages = [stage for stage in STAGES if stage in args.stages or 'all' in args.stages]
    stages += [stage for stage in TEST_STAGES if stage in args.stages]
    if 'pcb' in stages and 'assembly' in stages:  # pcb makes the lists for its new boards itself
        stages.remove('assembly')
    if {'case', 'pcb', 'renders'} & set(stages):  # what the 3D models are made from; the pictures come last
        stages.insert(len(stages) - ('renders' in stages), 'models')
    builder = Builder(args, cfg)
    builder.preflight(stages)
    os.makedirs(builder.out, exist_ok=True)
    if not os.access(builder.out, os.W_OK):
        raise BuildError('cannot write to the folder %s' % builder.out)
    if 'case' in stages:
        check_cover_applied(cfg)
    if {'case', 'pcb'} & set(stages) and not layout_applied(cfg):
        say('WARNING: this [hand] and [layout] are not applied yet, so the keys stay where they are. See [layout] in'
            ' odyssey.toml.')
    start = time.time()
    for n, stage in enumerate(stages, 1):
        stage_start = time.time()
        say('[%d/%d] %s' % (n, len(stages), stage))
        getattr(builder, 'stage_' + stage)()
        seconds = time.time() - stage_start
        say('[%d/%d] %s done in %.0f s' % (n, len(stages), stage, seconds))
    say('done: %s in %.0f s' % (' '.join(stages), time.time() - start))


def main(argv=None):
    args = parse_args(argv)
    if not os.path.isdir(os.path.join(REPO, 'case', 'generator')):
        sys.exit(
            'odyssey: error: %s is not an Odyssey checkout (install with pip install -e . from the clone)'
            % REPO
        )
    if args.cmd == 'build' and not args.out:
        sys.exit('odyssey: error: --out needs a folder')
    if args.cmd == 'build':  # relative to where the user is
        args.config, args.out = os.path.abspath(args.config), os.path.abspath(args.out)
    os.chdir(REPO)
    try:
        if args.cmd == 'check':
            sys.exit(1 if check_case(sys.executable, PYTHON_ENV) else 0)
        else:
            build_stages(args)
    except (BuildError, OSError) as e:  # OSError: a file or folder that can't be read or written
        sys.exit('odyssey: error: %s' % e)
    except KeyboardInterrupt:
        sys.exit('odyssey: interrupted')


if __name__ == '__main__':
    main()
