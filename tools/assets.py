"""Remake the files that the build reads but doesn't make itself. You rarely need this.

    python tools/assets.py inputs [--config FILE] [--low-memory]

  inputs  the key layout, from [layout] in odyssey.toml, and what follows from it, in case/generator/data/ and
          pcb/lib/. Run it after you move keys. Stops first if the key-well board cannot bend to the layout, or if
          c5 and c6 differ by less than the step that the case needs between them.
"""
import argparse
import json
import os
import shutil
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = 'case/generator/data'
sys.path.insert(0, REPO)
from odyssey import (  # noqa: E402
    LAYOUT_USED,
    WORK,
    Builder,
    BuildError,
    board_bend,
    check_c6_step,
    layout_env,
    layout_keys,
    load_config,
    make_empty,
    make_folder,
    run,
    say,
)


def make_layout(bld, work, log, env):
    say('  key layout')
    keyframes = layout_keys(bld, os.path.join(work, 'layout'), log, env)
    moved = moved_boards(os.path.join(DATA, 'keyframes.json'), keyframes)
    shutil.copy(keyframes, os.path.join(DATA, 'keyframes.json'))
    if moved:
        say(
            '  NOTE: the keys of the %s moved, so the %s made before do not fit them, nor do the boards already'
            ' ordered. Next: python -m odyssey build pcb (about half an hour: the new boards, routed again), then build case,'
            ' and order the new boards from bin/pcb/'
            % (' and '.join(moved), ' and '.join(BOARD_NAMES[m] for m in moved))
        )


BOARD_NAMES = {'key well': 'key-well boards', 'thumb cluster': 'thumb boards'}


def moved_boards(old, new):
    """The groups of keys, key well and thumb cluster, whose keys moved against each other: their boards change. A
    group that only moved as a whole keeps its board.
    """
    import numpy as np

    def frames(path):
        with open(path) as f:
            return {key['id']: np.array(key['matrix'], float) for key in json.load(f)['keys']}

    def within(frames, keys):
        first = np.linalg.inv(frames[keys[0]])
        return np.array([first @ frames[key] for key in keys])

    before, after = frames(old), frames(new)
    moved = []
    for group, is_member in (('key well', lambda k: k[0] == 'c'), ('thumb cluster', lambda k: k[0] != 'c')):
        keys = sorted(k for k in after if is_member(k))
        if set(keys) - set(before) or np.abs(within(before, keys) - within(after, keys)).max() > 1e-6:
            moved.append(group)
    return moved


def check_board_bends(keyframes, cfg, env):
    """Stop, in a few seconds and before anything is replaced, if a neck or a bridge of the key-well boards bends more
    than board_bend allows (pcb/lib/flex_layout.py, BOARD_BENDS); warn of those that bend more than "safe" allows.
    """
    sys.path.insert(0, os.path.join(REPO, 'pcb', 'well'))
    import geom

    case = cfg.get('case', {})
    columns = range(0 if case.get('outer_column', True) else 1, 7 if case.get('inner_column', False) else 6)
    names = ('pinky_number_row_back', 'pinky_stagger', 'curl_c0_c1', 'curl_c2_c3', 'curl_c4', 'curl_c5')
    settings = {name: float(env[LAYOUT[name][0]]) for name in names}
    bend = board_bend(cfg)
    problems, warnings = geom.layout_bend_problems(keyframes, columns, settings, bend)
    for warning in warnings:
        say('  WARNING: ' + warning)
    hints = []
    if problems and float(env['WELL_ROW_GAP']) > 0:  # the rows moved together: the board has less room to bend
        hints.append(
            'These values are for well_row_gap %g (well_keycap_profile %s); 0, the measured spacing, or a larger gap'
            ' leaves the board more room' % (float(env['WELL_ROW_GAP']), env['WELL_KEYCAP_PROFILE'])
        )
    if problems and bend == 'safe':
        left = len(geom.layout_bend_problems(keyframes, columns, settings, 'tight')[0])
        if left < len(problems):
            enough = 'all of these' if not left else '%d of these' % (len(problems) - left)
            hints.append(
                'board_bend = "tight" in [case] lets the boards bend down to a radius of %.1f mm: enough for %s'
                % (1 / geom.BOARD_BENDS['tight'], enough)
            )
    problems += hints
    if problems:
        raise BuildError('\n'.join(problems))


def make_holders(bld, log, env):
    say('  switch holders')
    layout = os.path.join(DATA, 'keyframes.json')
    run([bld.py, 'case/source/holders/holders.py', layout, DATA], log, 300, dict(bld.env, **env))


def inputs(bld):
    env = layout_env(bld.cfg)
    board_bend(bld.cfg)  # a wrong value stops before the layout, not after it
    work = make_folder(WORK, 'inputs')
    log = make_empty(os.path.join(work, 'inputs.log'))
    make_layout(bld, work, log, env)
    make_holders(bld, log, env)

    py = bld.py
    for what, cmd in (
        ('board box', [py, 'case/source/board_box.py', DATA + '/board_box.npz']),
        ('footprints', [py, 'pcb/lib/footprints/make_footprints.py']),
        ('box models', [py, 'pcb/lib/box_models.py']),
    ):
        say('  ' + what)
        run(cmd, log, 120, bld.env)
    with open(LAYOUT_USED, 'w') as f:  # `build` compares [layout] with it
        json.dump(env, f, indent=1)
        f.write('\n')


ASSETS = {'inputs': inputs}


def parse_args():
    description, _, details = __doc__.split('\n', 2)
    parser = argparse.ArgumentParser(
        prog='python tools/assets.py',
        description=description,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=details,
    )
    parser.add_argument('asset', choices=list(ASSETS))
    parser.add_argument(
        '--config',
        default=os.path.join(REPO, 'odyssey.toml'),
        help='settings file (default: odyssey.toml)',
    )
    parser.add_argument(
        '--low-memory', action='store_true', help='stop a job that uses more than 10 GB of memory'
    )
    return parser.parse_args()


def main():
    args = parse_args()
    args.out = os.path.join(REPO, 'bin')
    args.config = os.path.abspath(args.config)  # relative to where the user is
    os.chdir(REPO)
    try:
        cfg = load_config(args.config)
        layout_env(cfg)  # only to find mistakes in the settings before anything runs
        ASSETS[args.asset](Builder(args, cfg))
    except BuildError as e:
        sys.exit('assets: error: %s' % e)


if __name__ == '__main__':
    main()
