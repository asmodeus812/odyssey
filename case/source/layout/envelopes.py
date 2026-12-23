"""The space that a key takes up, as solids, to measure the gaps between keys.

In a key's own axes, x runs across the key, y along it, and z = 0 is the top of its plate.

The caps of the key well are the real caps of a keycap profile (keycaps.py cap_points), WELL_KEYCAP_PROFILE in the
environment (odyssey.toml [layout] well_keycap_profile), and their gaps are the real ones, at any key travel. Two of
them stay the profile's least gap apart, two of the same column WELL_ROW_GAP (well_row_gap) and two of neighbouring
columns WELL_COLUMN_GAP (well_column_gap) if that is more. The thumb keys have the same real caps, of the bottom row and
as long as the key (thumb_key); thumbs.py keeps them THUMB_SPACING (thumb_spacing) apart.

The caps of the outer column are OUTER_SIZE (odyssey.toml [layout] outer_key_size) wide: key_width. This is the only
place that says so: shape.py writes it into the layout's file with the key, where all that is built reads it.
"""

import functools
import os

import keycaps
import manifold3d as m3
import numpy as np

UNIT = 19.05  # mm: distance between two keys
HALF_1U = 9.0
HOLDER_DEPTH = 4.7  # mm: the switch holder (case/source/holders/holder.step) is HALF_1U a side, this deep,
HOLDER_HOLE = 7.0  # and its hole for the switch (the plate's hole) this much a side
# Below its holder the case leaves a key's switch and the parts under it a room SWITCH_DEPTH below the plate, ROOM_INSET
# inside the key's HALF_1U (so that two neighbours' rooms don't touch)
SWITCH_DEPTH, ROOM_INSET = 13.0, 0.02
FAR = 8.0  # gaps are not measured beyond this

# a cap when pressed, when not pressed, and its top
CAP_PRESSED_Z, CAP_REST_Z, CAP_TOP_Z = 0.5, 4.5, 12.0
CAP_TOP_INSET = 2.0
MIN_CAP_GAP, MIN_SOCKET_GAP = 0.5, 0.3  # least gaps between two keys: the blocks of their caps; the parts below
WELL_PROFILE = os.environ.get('WELL_KEYCAP_PROFILE') or keycaps.DEFAULT
WELL_LEAST_GAP = keycaps.PROFILES[WELL_PROFILE]['least_gap']
WELL_ROW_GAP_SET = float(os.environ.get('WELL_ROW_GAP') or 0.0)  # the settings: 0 keeps the measured spacing,
WELL_COLUMN_GAP_SET = float(os.environ.get('WELL_COLUMN_GAP') or 0.0)  # where caps stay the least gap apart
WELL_ROW_GAP = WELL_ROW_GAP_SET or WELL_LEAST_GAP
WELL_COLUMN_GAP = WELL_COLUMN_GAP_SET or WELL_LEAST_GAP
OUTER_WIDTH = float(os.environ.get('OUTER_SIZE') or 1.25)  # units: how wide the outer column's caps are
CAP_REACH = 1.0  # mm: two caps further apart than the least gap asked and this count as this far (measuring is slow)


def hull(points, frame):
    return m3.Manifold.hull_points(np.asarray(points, float) @ frame[:3, :3].T + frame[:3, 3])


def box(frame, low, high):
    corners = [
        (x, y, z) for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])
    ]
    return hull(corners, frame)


def rectangle(half_x, half_y, z):
    return [(sx * half_x, sy * half_y, z) for sx in (-1, 1) for sy in (-1, 1)]


def cavity_boxes(half_y):
    """What the case removes for a key (case/generator stage 09), in its axes: the holder's hole for the switch, and the
    room below the holder, as boxes (low corner, high corner).
    """
    room_x, room_y = HALF_1U - ROOM_INSET, half_y - ROOM_INSET
    return [
        ((-HOLDER_HOLE, -HOLDER_HOLE, -HOLDER_DEPTH), (HOLDER_HOLE, HOLDER_HOLE, 0.0)),
        ((-room_x, -room_y, -SWITCH_DEPTH), (room_x, room_y, -HOLDER_DEPTH)),
    ]


def gap(a, b, limit=FAR):
    """Distance between two solids, up to a limit. If they overlap, minus the volume they share."""
    overlap = (a ^ b).volume()
    return -overlap if overlap > 1e-6 else a.min_gap(b, limit)


class KeySolids:
    """The solids of one key.

    cap       the keycap, from pressed to not pressed: a block, or the solid given in the key's axes; width: of the
              key's cap, in units (all but the cap and its room are 1u wide)
    switch    the hole in the plate, and the switch below it
    cell      the key's part of the plate
    holder    the printed frame that holds the switch
    room      the space for the socket below the holder
    column    holder and room
    cap_room  the space that the case leaves for the cap
    """

    def __init__(self, frame, half_y=HALF_1U, cap=None, width=1.0):
        self.frame, self.half_y = frame, half_y
        extra = half_y - HALF_1U
        half_x = self.half_x = HALF_1U + keycaps.half_extra(width)
        inset = CAP_TOP_INSET
        if cap is None:
            corners = (
                rectangle(half_x, half_y, CAP_PRESSED_Z)
                + rectangle(half_x, half_y, CAP_REST_Z)
                + rectangle(half_x - inset, half_y - inset, CAP_TOP_Z)
            )
            self.cap = hull(corners, frame)
        else:
            self.cap = cap.transform(frame[:3])
        hole = box(frame, (-7.8, -7.8, -4.7), (7.8, 7.8, 0))
        self.switch = hole + box(frame, (-7, -7, -9), (7, 7, -4.6))
        self.cell = box(frame, (-9.7, -9.7 - extra, -4.6), (9.7, 9.7 + extra, 0))
        self.holder = box(frame, (-HALF_1U, -half_y, -HOLDER_DEPTH), (HALF_1U, half_y, 0))
        room_y = 8.8 * half_y / 9.0
        self.room = box(frame, (-8.8, -room_y, -12.0), (8.8, room_y, -4.8))
        self.column = box(frame, (-9, -half_y, -13.0), (9, half_y, 0))
        cap_y = half_y + 0.5 if extra > 0.01 else 9
        self.cap_room = box(frame, (-half_x, -cap_y, 0.02), (half_x, cap_y, 20.0))

    def opening(self, height):
        """The hole in the case for the cap."""
        x, y = self.half_x + 0.5, self.half_y + 0.5
        return box(self.frame, (-x, -y, 0.0), (x, y, height))


def sockets_gap(a, b):
    """The smallest gap between anything below two keys' caps."""
    return min(
        gap(a.cell, b.switch),
        gap(b.cell, a.switch),
        gap(a.switch, b.switch),
        gap(a.holder, b.room),
        gap(a.room, b.holder),
        gap(a.cap_room, b.holder),
        gap(a.holder, b.cap_room),
    )


def clearances(a, b, cap_far=30.0):
    """The gap between two keys' caps, measured up to cap_far, and the smallest gap between anything below them."""
    return gap(a.cap, b.cap, cap_far), sockets_gap(a, b)


@functools.cache
def real_cap(row, u=1.0, width=1.0):
    """The real cap of a key-well row, u units long and width units wide, as it sweeps from pressed to not pressed, in
    the key's axes.
    """
    return m3.Manifold.hull_points(keycaps.cap_points(WELL_PROFILE, row, u, width))


def key_width(key):
    """How wide the cap of a key is, in units, by the key's name: the outer column's is OUTER_WIDTH."""
    return OUTER_WIDTH if key.startswith('c0') else 1.0


def well_cap(key):
    """The real cap of a key of the well (real_cap), by its name c<column>r<row>."""
    return real_cap(int(key[3]), width=key_width(key))


def well_key(key, frame):
    """The solids of a key of the well, by its name, with its real cap."""
    return KeySolids(frame, cap=well_cap(key), width=key_width(key))


def thumb_key(frame, row, u):
    """The solids of a thumb key, u units long, with the real cap of a key-well row: case_keys.THUMB_ROW, the case's."""
    return KeySolids(frame, HALF_1U + (u - 1) * UNIT / 2, cap=real_cap(row, u))


def well_caps_gap(a, b, frame_a, frame_b, least):
    """The gap between the real caps of two keys of the well, by their names and frames, measured up to least +
    CAP_REACH.
    """
    cap_a, cap_b = (well_cap(key).transform(frame[:3]) for key, frame in ((a, frame_a), (b, frame_b)))
    return gap(cap_a, cap_b, least + CAP_REACH)


def well_cap_gap(a, b):
    """The least gap between the caps of two keys of the well, by their names: WELL_ROW_GAP in the same column,
    WELL_COLUMN_GAP in neighbouring columns.
    """
    columns = sorted((int(a[1]), int(b[1])))
    if columns[0] == columns[1]:
        least = WELL_ROW_GAP
    elif columns[1] - columns[0] == 1:
        least = WELL_COLUMN_GAP
    else:
        least = WELL_LEAST_GAP
    return least


def touch_room(a, b, cap_gap=MIN_CAP_GAP):
    """How much further apart two keys are than touching: their caps cap_gap (well_cap_gap for two keys of the well),
    the parts below their plates MIN_SOCKET_GAP. Below 0, they touch.
    """
    cap, socket = clearances(a, b, cap_gap + CAP_REACH)
    return min(cap - cap_gap, socket - MIN_SOCKET_GAP)


def far_enough(a, b, cap_gap=MIN_CAP_GAP):
    """Can two keys be this close? cap_gap: well_cap_gap for two keys of the well."""
    return touch_room(a, b, cap_gap) >= 0
