"""check.py BOARD.kicad_pcb: count the pads that are outside a board, or nearer its edge than the board's own copper to
edge clearance (its Board Setup, in the .kicad_pro), measured as KiCad's DRC measures it: from the pad's shape to the
edge. Runs in KiCad's python.
"""

import sys

import pcbnew


def board_edges(board):
    """The board's outline, and each of its rings as an open line: closed, a ring collides as a filled area."""
    outline = pcbnew.SHAPE_POLY_SET()
    assert board.GetBoardPolygonOutlines(outline, False)
    edges = []
    for i in range(outline.OutlineCount()):
        for ring in [outline.Outline(i)] + [outline.Hole(i, j) for j in range(outline.HoleCount(i))]:
            edge = pcbnew.SHAPE_LINE_CHAIN(ring)
            edge.SetClosed(False)
            edge.Append(ring.CPoint(0))
            edges.append(edge)
    return outline, edges


def is_inside(pad, outline, edges, gap):
    """Is this pad inside the outline, and at least gap from its edges?"""
    layer = pcbnew.F_Cu if pad.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu
    shape = pad.GetEffectiveShape(layer)
    return outline.Contains(pad.GetPosition()) and not any(shape.Collide(edge, gap) for edge in edges)


def main():
    board = pcbnew.LoadBoard(sys.argv[1])
    gap = board.GetDesignSettings().m_CopperEdgeClearance
    outline, edges = board_edges(board)
    outside = 0
    for footprint in board.GetFootprints():
        for pad in footprint.Pads():
            if pad.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH and not is_inside(pad, outline, edges, gap):
                outside += 1
                centre = pad.GetPosition()
                place = round(pcbnew.ToMM(centre.x), 2), round(pcbnew.ToMM(centre.y), 2)
                print('OFF-BOARD', footprint.GetReference(), pad.GetNumber(), *place)
    print(f'pads off board or within {pcbnew.ToMM(gap):.2f} mm of its edge:', outside)


if __name__ == '__main__':
    main()
