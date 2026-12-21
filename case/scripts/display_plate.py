"""display_plate.py [OUTDIR [SETTINGS.json]]: the logo plate, which closes the display window if you fit no display.

Writes OUTDIR/display_plate_{L,R}.stl and .3mf (default: bin/case). A plate is a block that fills
the glass's seat, with a step on it that fills the opening in the window's lip, and the word ODYSSEY
engraved in that; under it, a wider flange that is glued in from below. The longer end of the flange
goes to the back of the case. SETTINGS.json is the generator's: the flange fits the pocket, and the
step the lip, that the case was made with.
"""

import json
import os
import re
import sys

import manifold3d as m3
import numpy as np
import shapely
import shapely.affinity

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, REPO)
from odyssey import write_3mf, write_stl  # noqa: E402

WORDMARK = os.path.join(REPO, 'case', 'scripts', 'wordmark.json')
DISPLAY_STAGE = os.path.join(REPO, 'case', 'generator', 'stages', '16_display.py')
SKIN_STAGE = os.path.join(REPO, 'case', 'generator', 'stages', '02_flex_board.py')

# mm
FLANGE_THICKNESS = 1.8
FLANGE_GAP = 0.2  # between the flange and the pocket's walls, on each side
ENGRAVING_DEPTH = 0.6
TEXT_MARGIN = 2.0  # text to the ends of the block
BOLD = 0.08  # the letters are made this much bolder, so that they print
CHAMFER = 0.2  # on the block's top edges

LETTER_SPACE = 0.13  # extra space between letters, share of the letter height
CURVE_STEPS = 32  # points per curve of a letter


def read_display():
    """The sizes of the display and its window, read from the generator's stages: the display, the pocket's
    clearance, and the lip's thickness (skin_min).
    """
    with open(DISPLAY_STAGE) as f:
        source = f.read()
    dimensions = {}
    exec(source[source.index('\nDISPLAY_PCB_SIZE =') : source.index('\nPIN_ROW =')], dimensions)
    clearance = float(re.search(r"setting\('OLED_PC', ([\d.]+)\)", source).group(1))
    with open(SKIN_STAGE) as f:
        lip = float(re.search(r"setting\('SKIN_MIN', ([\d.]+)\)", f.read()).group(1))
    return dimensions, clearance, lip


display, pocket_clearance, default_lip = read_display()
board_length, board_width = display['DISPLAY_PCB_SIZE'][:2]
glass_start = display['GLASS_START']  # from the board's pin end
# the block is as big as the display's glass, and as high as the glass is above its board
BLOCK_LENGTH, BLOCK_WIDTH = display['GLASS_LENGTH'], display['GLASS_WIDTH']
BLOCK_HEIGHT = display['GLASS_HEIGHT']
BLOCK_TOP = FLANGE_THICKNESS + BLOCK_HEIGHT
# On the left plate the text runs from back to front, so the back is at -x.
BOARD_BACK = -BLOCK_LENGTH / 2 - glass_start
BOARD_FRONT = board_length - glass_start - BLOCK_LENGTH / 2
# The step is as big as the opening in the lip, less the glass's clearance that the block also leaves: the viewing
# area where it may lie on the glass (TOLERANCE), as wide on both sides of the middle (stage 16).
STEP_BACK = BOARD_BACK + display['VIEW_START'] - display['TOLERANCE']
STEP_FRONT = STEP_BACK + display['VIEW_LENGTH'] + 2 * display['TOLERANCE']
STEP_WIDTH = display['VIEW_WIDTH'] + 2 * (display['VIEW_OFFSET'] + display['TOLERANCE'])
STEP_LENGTH, STEP_MIDDLE = STEP_FRONT - STEP_BACK, (STEP_BACK + STEP_FRONT) / 2


def box(length, width, z0, z1):
    """A box centred in x and y."""
    return m3.Manifold.cube([length, width, z1 - z0]).translate([-length / 2, -width / 2, z0])


def make_body(clearance, lip):
    """The plate without its text, for a pocket with this clearance around the board, under a lip this thick. The
    order of the solids must stay: it decides the triangles.
    """
    block = box(BLOCK_LENGTH, BLOCK_WIDTH, 0.0, BLOCK_TOP)
    top = BLOCK_TOP + lip
    full = box(STEP_LENGTH, STEP_WIDTH, 0.0, top - CHAMFER)
    inset = box(STEP_LENGTH - 2 * CHAMFER, STEP_WIDTH - 2 * CHAMFER, 0.0, top)
    step = m3.Manifold.batch_hull([full, inset]).translate([STEP_MIDDLE, 0, 0])
    overhang = clearance - FLANGE_GAP  # how far the flange reaches past the size of the display's board
    back, front = BOARD_BACK - overhang, BOARD_FRONT + overhang
    flange = box(front - back, board_width + 2 * overhang, 0.0, FLANGE_THICKNESS)
    flange = flange.translate([(back + front) / 2, 0, 0])
    return flange + block + step


def flatten(ring):
    """A closed Bezier curve as points. In the file, each point comes between its two handles."""
    t = np.linspace(0, 1, CURVE_STEPS + 1)[:-1, None]
    knots = np.array(ring).reshape(-1, 3, 2)
    points = []
    for (_, start, handle_out), (handle_in, end, _) in zip(knots, np.roll(knots, -1, 0)):
        points.append(
            (1 - t) ** 3 * start
            + 3 * (1 - t) ** 2 * t * handle_out
            + 3 * (1 - t) * t**2 * handle_in
            + t**3 * end
        )
    return shapely.make_valid(shapely.Polygon(np.concatenate(points)))


def read_wordmark():
    """The letters from the file."""
    with open(WORDMARK) as f:
        rings = json.load(f)
    word = shapely.Polygon()
    for ring in rings:  # a ring inside another one is a hole
        word = word.symmetric_difference(flatten(ring))
    return sorted(word.geoms, key=lambda letter: letter.bounds[0])


def size(shape):
    x0, y0, x1, y1 = shape.bounds
    return x1 - x0, y1 - y0


def make_text():
    """The word, centred on the step and as large as fits."""
    letters = read_wordmark()
    space = LETTER_SPACE * size(shapely.union_all(letters))[1]
    letters = [shapely.affinity.translate(g, i * space) for i, g in enumerate(letters)]
    text = shapely.union_all(letters).simplify(1e-4)
    centre = shapely.box(*text.bounds).centroid
    scale = (STEP_LENGTH - 2 * TEXT_MARGIN - 2 * BOLD) / size(text)[0]
    text = shapely.affinity.translate(text, -centre.x, -centre.y)
    text = shapely.affinity.scale(text, scale, scale, origin=(0, 0))
    return text.buffer(BOLD, join_style='mitre')


def engrave(body, text, top):
    rings = [
        np.asarray(ring.coords[:-1])
        for letter in text.geoms
        for ring in (letter.exterior, *letter.interiors)
    ]
    outline = m3.CrossSection(rings, m3.FillRule.EvenOdd)
    cutter = m3.Manifold.extrude(outline, ENGRAVING_DEPTH + 1)
    return body - cutter.translate([STEP_MIDDLE, 0, top - ENGRAVING_DEPTH])


def export(plate, outdir, name):
    mesh = plate.to_mesh()
    vertices = np.asarray(mesh.vert_properties)[:, :3]
    triangles = vertices[np.asarray(mesh.tri_verts)].astype(np.float32)
    write_stl(triangles, os.path.join(outdir, name + '.stl'))
    write_3mf(triangles, os.path.join(outdir, name + '.3mf'), name)


def describe(plate, text, lip):
    text_length, text_width = size(text)
    x0, y0, _, x1, y1, _ = plate.bounding_box()
    return (
        f'{x1 - x0:.2f} x {y1 - y0:.2f} x {BLOCK_TOP + lip:.2f} mm'
        f' (block {BLOCK_LENGTH:.2f} x {BLOCK_WIDTH:.2f} x {BLOCK_HEIGHT:.2f},'
        f' step {STEP_LENGTH:.2f} x {STEP_WIDTH:.2f} x {lip:.2f}, {-STEP_MIDDLE:.2f} toward the back),'
        f' text {text_length:.2f} x {text_width:.2f}, {len(text.geoms)} letters,'
        f' volume {plate.volume():.0f} mm3'
    )


def main():
    outdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, 'bin', 'case')
    settings = {}
    if len(sys.argv) > 2:
        with open(sys.argv[2]) as f:
            settings = json.load(f)
    lip = settings.get('SKIN_MIN', default_lip)
    body = make_body(settings.get('OLED_PC', pocket_clearance), lip)
    # on the right half the keys are on the other side, so the text is turned round
    for half, turn in (('L', 0), ('R', 180)):
        text = shapely.affinity.rotate(make_text(), turn, origin=(0, 0))
        plate = engrave(body, text, BLOCK_TOP + lip)
        name = 'display_plate_' + half
        export(plate, outdir, name)
        print(name, describe(plate, text, lip))


if __name__ == '__main__':
    main()
