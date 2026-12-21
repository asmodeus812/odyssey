"""The thumb board's upper row on its way into the case.

The lower row of the thumb board goes in first. The upper row goes in after it, tilted and squeezed SQUEEZE toward it,
and turns up past the two hooks behind it (case stage 14), which reach HOOK_REACH under it. On the way its back edge goes
down by TUCK_PATH, and its front edge by up to a front drop. The key layout (case/source/layout/thumbs.py) puts the upper
keys where the rows don't go into each other on the way with the front edge WAY_IN_DROP down; the case checks that
(stage 02) and that it leaves that way free of itself (stage 14).

ThumbRows measures it for the boards' layouts (pcb/thumbs layout_<side>.json, the right one mirrored) and the frames
of the keys' pieces of board: their local axes (z = 0 in the middle of the board) to the world. The case has room for
either board (both rows of both), but a board's rows only meet each other: they are measured board by board.
"""

import manifold3d as m3
import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

from board_layouts import flat_to_local

HOOK_REACH = 1.0  # the hooks reach this far under the thumb board
PARTS_DEPTH = 2.7  # depth of the parts under the board
SQUEEZE = HOOK_REACH + 0.2  # how far the rows of keys are squeezed together
MAX_TUCK_OVERLAP = 0.5  # mm3 that may be in the way of the thumb board: thin enough to bend past
MAX_ROWS_OVERLAP = 0.01  # mm3 of the rows in each other, and of the case in the way, that the case's test allows

# The upper row's way in, as (how far its back edge is below its place, how far squeezed). At the first, the back
# edge is below the hooks.
TUCK_PATH = [(drop, 1) for drop in (4.5, 3.75, 3, 2.25, 1.5, 0.75)]
TUCK_PATH += [(0.75, 0.85), (0.75, 0.7), (0.75, 0.4), (0.6, 0.35), (0.45, 0.3), (0.3, 0.2), (0.15, 0.1), (0, 0)]
TUCK_HOOK_DROP = 0.75  # the back edge is this far below its place when it goes back over the hooks
TUCK_FRONT_DROPS = np.arange(0, 3.01, 0.25)  # its front edge may be this far below its place until then
# The way in that the key layout keeps free: the front edge fully down, away from the case above the upper row
WAY_IN_DROP = float(TUCK_FRONT_DROPS[-1])
UPPER, LOWER = ('U2', 'U3'), ('N', 'T2', 'T3')


def island_of(layout, kid):
    return Polygon(layout['keys'][kid].get('island', layout.get('island')))


def union_island(layouts, kid):
    """A key's island on all the boards (the case is made once and mirrored), in its local axes."""
    return orient(unary_union([island_of(layout, kid) for layout in layouts]).buffer(0), 1.0)


def polygons_of(region):
    if region.geom_type == 'Polygon':
        polygons = [region]
    else:
        polygons = [q for q in getattr(region, 'geoms', []) if q.geom_type == 'Polygon']
    return polygons


def slab(frame, region, z0, z1):
    """A region on a key's piece of board as a solid in the world, between two local heights."""
    slabs = []
    for polygon in polygons_of(region):
        if polygon.area > 1e-3:
            polygon = orient(polygon, 1.0)
            rings = [polygon.exterior, *polygon.interiors]
            section = m3.CrossSection([np.asarray(ring.coords[:-1], float) for ring in rings])
            slabs.append(m3.Manifold.extrude(section, z1 - z0).translate([0, 0, z0]))
    if slabs:
        solid = m3.Manifold.batch_boolean(slabs, m3.OpType.Add).transform(np.asarray(frame, float)[:3, :4])
    else:
        solid = m3.Manifold()
    return solid


class ThumbRows:
    """The thumb board's rows and the upper row's way in. layouts: the thumb boards' layouts, the right one mirrored;
    frames: by key, its piece of board's local axes to the world; half: half the board's thickness.
    """

    def __init__(self, layouts, frames, half):
        self.layouts, self.frames, self.half = layouts, frames, half
        self.rows = {}

    def back_edge(self):
        """The straight back edge of the thumb board: x of its ends, and y, in U2's local coordinates.

        Only the part that the boards share.
        """
        zones = [np.array(layout['zone']['poly']) for layout in self.layouts]
        y = max(zone[:, 1].max() for zone in zones)
        ends = [zone[zone[:, 1] > y - 0.01, 0] for zone in zones]
        return max(x.min() for x in ends), min(x.max() for x in ends), y

    def stiff_piece(self, kid, layouts):
        """The part of the thumb boards that moves with a key, in the key's local coordinates: not the arm, which
        bends, or the ends of other keys' lips.
        """
        polygons = []
        for layout in layouts:
            pose = layout['keys'][kid]['pose']
            for owner, owned in layout['owner']:
                if owner == kid:
                    polygons += [Polygon(flat_to_local(pose, outer)) for outer, *_ in owned]
        return unary_union([polygon.buffer(0) for polygon in polygons])

    def row(self, kids, board=None):
        """The pieces of the boards (or of one, by its index) under a row of thumb keys, and the parts on them,
        without clearance.
        """
        if (kids, board) not in self.rows:
            layouts = self.layouts if board is None else [self.layouts[board]]
            solids = []
            for kid in kids:
                frame = self.frames[kid]
                solids.append(slab(frame, self.stiff_piece(kid, layouts), -self.half, self.half))
                island = union_island(layouts, kid)
                solids.append(slab(frame, island.buffer(-0.5), -self.half - PARTS_DEPTH, 0))
            self.rows[kids, board] = m3.Manifold.batch_boolean(solids, m3.OpType.Add)
        return self.rows[kids, board]

    def tilted_in(self, front, back, front_drop, back_drop, squeezed):
        """How the upper row moves from its place if its front and back edges (y in U2's axes) go down by these
        drops, and the row goes forward.
        """
        angle = np.arctan2(back_drop - front_drop, back - front)
        turn = trimesh.transformations.rotation_matrix(-angle, [1, 0, 0], [0, front, 0])
        shift = trimesh.transformations.translation_matrix([0, -squeezed, -front_drop])
        frame = np.asarray(self.frames['U2'], float)
        return frame @ shift @ turn @ np.linalg.inv(frame)

    def moves(self, front_drop):
        """The upper row's moves from its place on its way in, with its front edge at most front_drop below its
        place.
        """
        front = union_island(self.layouts, 'U2').bounds[1]
        back = self.back_edge()[2]
        result = []
        for drop, squeezed in TUCK_PATH:
            front_now = front_drop * min(1.0, drop / TUCK_HOOK_DROP)
            result.append(self.tilted_in(front, back, front_now, drop, SQUEEZE * squeezed)[:3, :4])
        return result

    def in_each_other(self, front_drop=WAY_IN_DROP):
        """How much a board's upper row goes into its lower one on its way in, at most, beyond how much they are in
        each other in their places (mm3): of the board where it is most.
        """
        worst = 0.0
        for board in range(len(self.layouts)):
            upper, lower = self.row(UPPER, board), self.row(LOWER, board)
            at_rest = (upper ^ lower).volume()
            for move in self.moves(front_drop):
                worst = max(worst, (upper.transform(move) ^ lower).volume() - at_rest)
        return worst
