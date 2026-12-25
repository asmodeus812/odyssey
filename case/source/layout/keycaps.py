"""Keycap profiles, as data: the space that the keycaps of the key well take (layout.well_keycap_profile).

The layout keeps a plain block for the thumb keys (envelopes.py). The case leaves each thumb key the footprint of the
profile's bottom-row cap (skirt), as long as the key, up to keycap_height (case_keys.cap_corners).

A profile gives each of its rows, in the cap's own axes (x across, y to the back, z up from the bottom of its skirt),
in mm: its rings, sections of the cap from the bottom of its skirt up, each as its height, half its width, and how far
it reaches back and forward from the middle; and the corners of its top: half its width, how far its back edge is
behind the middle and how high, how far its front edge is in front of the middle and how high. The cap is the hull of
these. A skirt rounds in at its bottom edge, OEM's up to about 0.9 mm high, so an OEM cap has a second ring where its
straight walls start; a wall that bows out has rings up it, as DSA's. The numbers are fitted to every point of the
3D model of the cap (the maker's, if it has one) and rounded outward:
the hull holds all of the real cap, and is at most about 0.1 mm larger where the caps of two keys are nearest.

The cap stands on the switch's slider. A Cherry MX switch (its datasheet) is 11.6 mm tall from the bottom of its
housing to the top of the housing and 15.2 to the top of its stem, and its plate's top is 5.0 above that bottom: the
slider's top, where the cap's stem stands, is SLIDER_TOP above the plate's top when not pressed, with the stem's cross
3.6 above it, and TRAVEL lower when pressed. The cap's stem ends stem_inset above the bottom of its skirt; its cross
socket is deeper than the cross is tall, so the cap stands on the slider, not on the cross. The bottom of an OEM cap's
skirt is then 6.6 - 1.2 = 5.4 above the plate, and 1.4 when pressed.

dish: the hollow in the top, for the pictures (components/source/keys.py): how deep it is in the middle, its radius,
and how far its round bottom runs front and back of the middle: far for a cylinder across the cap, 0 for a sphere. It
is as tilted as the top. OEM's and Cherry's are measured on the same models as the rows, one for all rows; DSA's goes
through the corners of its top.

least_gap: the least gap between two keycaps that the profile allows, for the tolerances of the caps.
least_gaps: the least that well_row_gap and well_column_gap can be (between the caps of a column, of neighbouring
columns), above 0.

The rings and the top are the space that the case leaves for a cap: they hold all of it. Two keys' caps are kept apart
by the real caps: the hull of the maker's model of each row's cap, in keycaps_<profile>.npz (SHAPES), which
keycap_hulls.py makes from the model; 'model' says which of its solids is the cap of which row, and how far (degrees)
it is turned about z to have the cap's back toward +y.
"""

import functools
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SHAPES = 'keycaps_%s.npz'  # the real caps of a profile, here (keycap_hulls.py)

SLIDER_TOP, TRAVEL = 6.6, 4.0  # Cherry MX: the slider's top above the plate's top, not pressed; how far it goes down

PROFILES = {
    # Keychron's OEM set (Keychron-Keyboards-Hardware-Design, Keycap Profiles, oem_profile_20260410.stp), measured.
    # Rows as on any OEM board, from the bottom up: R1 the bottom row and ZXCV, R2 ASDF, R3 QWERTY, R4 the number row
    'oem': {
        'stem_inset': 1.2,
        'dish': (0.89, 22.0, 15.0),
        'least_gap': 0.3,
        'least_gaps': {'well_row_gap': 0.3, 'well_column_gap': 0.3},
        'rows': {
            'R4': {'rings': ((0, 9.11, 9.11, 9.1), (0.92, 9.0, 8.99, 8.87)), 'top': (6.21, 7.64, 11.78, 6.24, 11.06)},
            'R3': {'rings': ((0, 9.1, 9.11, 9.11), (0.88, 8.98, 8.99, 9.0)), 'top': (6.14, 7.92, 9.4, 5.95, 9.7)},
            'R2': {'rings': ((0, 9.11, 9.11, 9.11), (0.91, 8.97, 8.99, 8.98)), 'top': (6.21, 8.11, 8.07, 5.91, 9.54)},
            'R1': {'rings': ((0, 9.11, 9.11, 9.11), (0.9, 8.98, 8.99, 8.98)), 'top': (6.21, 8.14, 7.79, 5.53, 10.54)},
        },
        'well_rows': ('R4', 'R3', 'R2', 'R1', 'R1'),  # by our row: r0 the number row ... r4 the bottom row
        'model': {'solids': {'R4': 3, 'R3': 20, 'R2': 18, 'R1': 9}, 'turn': -90},
    },
    # Keychron's Cherry set (cherry_profile_20260410.stp, the same folder), measured. Its rows count from the top down:
    # R1 the number row, R2 QWERTY, R3 ASDF, R4 ZXCV and the bottom row. Its skirts are straight down to the bottom
    'cherry': {
        'stem_inset': 0.5,
        'dish': (0.75, 24.5, 15.0),
        'least_gap': 0.3,
        'least_gaps': {'well_row_gap': 0.3, 'well_column_gap': 0.3},
        'rows': {
            'R1': {'rings': ((0, 9.11, 9.11, 9.11),), 'top': (6.16, 7.91, 10.16, 6.06, 10.17)},
            'R2': {'rings': ((0, 9.11, 9.11, 9.11),), 'top': (6.16, 8.08, 7.58, 5.92, 8.28)},
            'R3': {'rings': ((0, 9.1, 9.11, 9.11),), 'top': (6.15, 8.09, 6.46, 5.92, 7.76)},
            'R4': {'rings': ((0, 9.11, 9.11, 9.11),), 'top': (6.16, 8.09, 6.65, 5.91, 9.33)},
        },
        'well_rows': ('R1', 'R2', 'R3', 'R4', 'R4'),
        'model': {'solids': {'R1': 2, 'R2': 6, 'R3': 34, 'R4': 17}, 'turn': 0},
    },
    # Signature Plastics' DSA: the same cap on every row. SP publishes no 3D model, so the model is built from its DSA
    # Family drawing: 0.725 in (18.415) square at the bottom, 0.5 in (12.7) at the top, 0.291 in (7.39) high at the
    # top's edge, with a spherical dish. Not on the drawing as numbers, so estimated: the corners' radii (0.61 at the
    # bottom, 1.9 at the top), the straight skirt 0.72 high and the wall that bows out above it, traced from the drawing;
    # the dish 1.0 deep; and the stem, level with the bottom of the skirt (both as in hobby models of it)
    'dsa': {
        'stem_inset': 0.0,
        'dish': (1.0, 34.0, 0.0),
        'least_gap': 0.3,
        # its caps are wider at the top: closer, the T column would hold the inner one
        'least_gaps': {'well_row_gap': 0.3, 'well_column_gap': 0.9},
        'rows': {
            'R3': {
                'rings': (
                    (0, 9.21, 9.21, 9.21),
                    (0.72, 9.21, 9.21, 9.21),
                    (2.39, 8.71, 8.71, 8.71),
                    (5.72, 7.28, 7.28, 7.28),
                ),
                'top': (6.35, 6.35, 7.4, 6.35, 7.4),
            },
        },
        'well_rows': ('R3', 'R3', 'R3', 'R3', 'R3'),
        'model': {'solids': {'R3': 0}, 'turn': 0},
    },
}
DEFAULT = 'oem'


def cap_corners(profile, row, margin=0.0, low=None, width=1.0):
    """The corners of the space of a key-well cap of a row (0 the number row .. 4), from pressed to not pressed, in the
    key's axes (z = 0: the top of its plate). margin: added to each side, across and along the key; low: if lower than
    the pressed skirt, the space goes down to it, as wide as the skirt's bottom; width: the
    cap's, in units (stretched).
    """
    data = PROFILES[profile]
    cap = data['rows'][data['well_rows'][row]]
    rest = SLIDER_TOP - data['stem_inset']
    half_w, back, z_back, front, z_front = cap['top']
    corners = []
    for skirt in (rest - TRAVEL, rest):
        bottom = skirt if low is None or skirt == rest else min(low, skirt)
        for z, ring_w, ring_back, ring_front in cap['rings']:
            for y in (ring_back + margin, -ring_front - margin):
                corners += [(sx * (ring_w + margin), y, bottom if z == 0 else skirt + z) for sx in (-1, 1)]
        for y, z in ((back + margin, z_back), (-front - margin, z_front)):
            corners += [(sx * (half_w + margin), y, skirt + z) for sx in (-1, 1)]
    return stretched(np.array(corners, float), width, 0)


@functools.cache
def real_caps(profile):
    with np.load(os.path.join(HERE, SHAPES % profile)) as shapes:
        return {row: shapes[row] for row in shapes.files}


def cap_points(profile, row, u=1.0, width=1.0):
    """The corners of the real cap of a key-well row (0 the number row .. 4), for a key u units long and width units
    wide, from pressed to not pressed, in the key's axes (z = 0: the top of its plate): their hull is the space the cap
    sweeps. A longer or wider cap is the same cap with a straight middle (stretched), as real_footprint.
    """
    data = PROFILES[profile]
    cap = stretched(stretched(real_caps(profile)[data['well_rows'][row]], u, 1), width, 0)
    rest = SLIDER_TOP - data['stem_inset']
    return np.r_[cap + (0, 0, rest - TRAVEL), cap + (0, 0, rest)]


# A cap one unit longer or wider is this much more: Keychron's OEM 1.25u bottom-row cap is 22.95 long, its 1u one 18.2
UNIT_LENGTH = 19.0


def half_extra(units):
    """How much further a cap that many units long or wide reaches than a 1u cap, on each of the two sides."""
    return (units - 1) * UNIT_LENGTH / 2


def skirt(profile, row, u=1.0):
    """The footprint of a key-well row's cap (0 the number row .. 4), where it is widest, for a key u units long: half
    its width, how far it reaches back and how far forward from the middle.
    """
    data = PROFILES[profile]
    rings = data['rows'][data['well_rows'][row]]['rings']
    longer = half_extra(u)
    return (
        max(ring[1] for ring in rings),
        max(ring[2] for ring in rings) + longer,
        max(ring[3] for ring in rings) + longer,
    )


def real_footprint(profile, row, u=1.0):
    """The plan outline of a key-well row's real cap (real_caps), for a key u units long, in the key's axes: the points
    whose hull it is. A longer cap is the same cap with a straight middle (UNIT_LENGTH per unit).
    """
    return stretched(real_caps(profile)[PROFILES[profile]['well_rows'][row]], u, 1)[:, :2]


def stretched(cap, units, axis):
    """The points of a 1u cap, in its axes, moved out along one of them for a cap that many units long there (axis 1,
    along the key: longer; axis 0, across it: wider): the same cap with a straight middle, UNIT_LENGTH per unit.
    """
    out = np.zeros(cap.shape[1])
    out[axis] = half_extra(units)
    return cap + np.sign(cap[:, axis : axis + 1]) * out


def skirt_heights(profile):
    """How high the bottom of a cap's skirt is above the plate: not pressed, and pressed."""
    rest = SLIDER_TOP - PROFILES[profile]['stem_inset']
    return rest, rest - TRAVEL


def cap_top(profile, row):
    """How high a key-well cap of a row reaches above the plate, not pressed."""
    return max(z for _, _, z in cap_corners(profile, row))
