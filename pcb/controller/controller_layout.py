"""The controller board's size and where its parts are: for gen_controller.py, which makes the board, and for the case
(stage 04 on, and tools/render/ctrl_pose.py), which holds it.
"""

# mm: x from the outer edge, y from the top
WIDTH, HEIGHT = 32.0, 70.6
CORNER_RADIUS = 1.5
# where the boards are on the KiCad page, and in their 3D models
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
