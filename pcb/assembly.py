"""assembly.py OUT BOARD.kicad_pcb...: the two lists JLC needs to put the parts on the boards -> in the folder OUT

    <board>_bom.csv   which parts: name, references, footprint, JLC's part number
    <board>_cpl.csv   where each one goes: x, y, side, rotation, in the coordinates of the Gerber files

Runs in KiCad's python. lib/parts.py says which parts JLC places. The rest you solder: the controller and its
sockets, the pin headers and the slide switch.

JLC places a part by its own footprint of it. So a part's middle and rotation are worked out by laying JLC's
pads (jlc_pads in lib/parts.py) on those of the board, seen from the part's side, as JLC counts rotations.

It checks all boards before it writes anything, and stops if a file is already there, unless --replace is given.
"""

import argparse
import csv
import math
import os
import re
import sys
from collections import Counter, namedtuple

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'lib'))
from parts import PARTS  # noqa: E402

MAX_OFFSET = 0.15  # mm: how far JLC's pads may be from ours, as the two footprints' pads differ a little
BOM_HEADER = ('Comment', 'Designator', 'Footprint', 'JLCPCB Part #')
CPL_HEADER = ('Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation')

Placed = namedtuple('Placed', 'reference part x y side rotation')
PART_BY_NUMBER = {part.jlc: part for part in PARTS.values()}


class ListError(Exception):
    """Something about a board that has to be fixed first."""


def part_side(footprint):
    """Which side the part is on. A socket's footprint counts as on the front, but its pads are on the back."""
    smd = [pad for pad in footprint.Pads() if pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
    on_back = smd[0].IsOnLayer(pcbnew.B_Cu) if smd else footprint.IsFlipped()
    return 'Bottom' if on_back else 'Top'


def mean(points):
    return sum(points) / len(points)


def pad_middles(pads):
    """Pad number -> its place, as x + iy. The middle, if several pads have that number."""
    numbers = {number for number, _ in pads}
    return {number: mean([place for other, place in pads if other == number]) for number in numbers}


def place(footprint, part):
    """Where JLC has to put the part: x, y (y up), side and rotation (counter-clockwise, seen from that side)."""
    side = part_side(footprint)
    mirror = -1 if side == 'Bottom' else 1  # seen from the back, left and right are swapped
    ours = []
    for pad in footprint.Pads():
        at = pad.GetPosition()
        ours.append((pad.GetNumber(), complex(mirror * pcbnew.ToMM(at.x), pcbnew.ToMM(at.y))))
    ours = pad_middles(ours)
    theirs = pad_middles([(number, complex(x, y)) for number, x, y in part.jlc_pads])
    if not set(theirs) <= set(ours):
        raise ListError(f'{footprint.GetReference()} has no pad {", ".join(sorted(set(theirs) - set(ours)))}')
    our_middle = mean([ours[number] for number in theirs])
    their_middle = mean(list(theirs.values()))
    turn = sum((ours[n] - our_middle) * (theirs[n] - their_middle).conjugate() for n in theirs)
    turn /= abs(turn)
    middle = our_middle - turn * their_middle
    offset = max(abs(middle + turn * theirs[n] - ours[n]) for n in theirs)
    if offset > MAX_OFFSET:
        raise ListError(f"{footprint.GetReference()}: JLC's pads of {part.jlc} are {offset:.2f} mm off ours")
    rotation = round(-math.degrees(math.atan2(turn.imag, turn.real)), 2) % 360  # y is down in KiCad
    return Placed(footprint.GetReference(), part, mirror * middle.real, -middle.imag, side, rotation)


def read_board(path):
    """The parts JLC places on a board, and the references of those it doesn't."""
    board = pcbnew.LoadBoard(path)
    if not len(board.GetTracks()):
        raise ListError('it has no copper tracks: run `build pcb` first')
    placed, left_out = [], []
    for footprint in board.GetFootprints():
        number = footprint.GetFieldText('LCSC') if footprint.HasField('LCSC') else None
        if number and number not in PART_BY_NUMBER:
            reference = footprint.GetReference()
            raise ListError(f'{reference} is {number}, which is not in lib/parts.py: run `build pcb` first')
        part = PART_BY_NUMBER.get(number)
        if part is None or part.jlc_pads is None:
            left_out.append(footprint.GetReference())
        elif footprint.GetFPIDAsString().split(':')[-1] != part.footprint:
            reference = footprint.GetReference()
            raise ListError(f'{reference} is not on the footprint {part.footprint}: run `build pcb` first')
        else:
            placed.append(place(footprint, part))
    if not placed:
        raise ListError('it has no parts from lib/parts.py: run `build pcb` first')
    return sorted(placed, key=lambda p: by_number(p.reference)), sorted(left_out, key=by_number)


def by_number(reference):
    """Sort D2 before D10."""
    letters, digits = re.fullmatch(r'(\D*)(\d*)', reference).groups()
    return letters, int(digits or 0)


def bom_rows(placed):
    references = {}
    for p in placed:
        references.setdefault(p.part.jlc, []).append(p.reference)
    parts = [(PART_BY_NUMBER[number], refs) for number, refs in references.items()]
    return [(part.name, ','.join(refs), part.footprint, part.jlc) for part, refs in parts]


def cpl_rows(placed):
    return [(p.reference, f'{p.x:.4f}mm', f'{p.y:.4f}mm', p.side, f'{p.rotation:g}') for p in placed]


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        csv.writer(f).writerows([header, *rows])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('out')
    parser.add_argument('boards', nargs='+')
    parser.add_argument('--replace', action='store_true')
    args = parser.parse_args()

    problems, lists, files = [], {}, {}
    if not os.path.isdir(args.out):
        problems.append(f'{args.out} is not a folder')
    for path in args.boards:
        name = os.path.splitext(os.path.basename(path))[0]
        try:
            if not os.path.isfile(path):
                raise ListError('there is no such board')
            lists[name] = read_board(path)
        except ListError as error:
            problems.append(f'{name}: {error}')
        files[name] = [os.path.join(args.out, f'{name}_{kind}.csv') for kind in ('bom', 'cpl')]
        if not args.replace:
            there = [file for file in files[name] if os.path.exists(file)]
            problems += [f'{file} is already there (--replace writes it again)' for file in there]
    if problems:
        sys.exit('assembly.py: nothing written\n' + '\n'.join('  ' + problem for problem in problems))

    for name, (placed, left_out) in lists.items():
        bom, cpl = files[name]
        write_csv(bom, BOM_HEADER, bom_rows(placed))
        write_csv(cpl, CPL_HEADER, cpl_rows(placed))
        sides = ', '.join(f'{side} {count}' for side, count in sorted(Counter(p.side for p in placed).items()))
        print(f'{name}: {len(placed)} parts ({sides})')
        print(f'  not placed by JLC: {", ".join(left_out)}')


if __name__ == '__main__':
    main()
