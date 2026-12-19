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
    check_c6_step,
    layout_env,
    load_config,
    make_empty,
    make_folder,
    run,
    say,
)


def make_layout(bld, work, log, env):
    say('  key layout')
    target = os.path.join(work, 'layout')
    job = bld.heavy(['sh', 'case/source/layout/layout.sh', target])
    run(job, log, 1200, dict(bld.env, **env))
    with open(log) as f:  # with well_row_gap or well_column_gap: how far the rows and columns moved, what holds them
        for line in f:
            if line.startswith(('well_row_gap:', 'well_column_gap:')):
                say('    ' + line.strip())
    check_board_bends(os.path.join(target, 'keyframes.json'), env)
    check_c6_step(os.path.join(target, 'keyframes.json'), bld.cfg)
    moved = moved_boards(os.path.join(DATA, 'keyframes.json'), os.path.join(target, 'keyframes.json'))
    shutil.copy(os.path.join(target, 'keyframes.json'), os.path.join(DATA, 'keyframes.json'))
    if moved:
        say(
            '  NOTE: the keys of the %s moved, so the %s made before do not fit them, nor do the boards already'
            ' ordered. Next: python -m odyssey build pcb (about 2 h: the new boards, routed again), then build case,'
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


def check_board_bends(keyframes, env):
    """Stop, in about a second and before anything is replaced, if the key-well board cannot bend to the pinky's
    number row: pinky_number_row_back takes c0r0 and c1r0 off their column's arc.
    """
    sys.path.insert(0, os.path.join(REPO, 'pcb', 'well'))
    import geom

    settings = [float(env[name]) for name in ('PINKY_NUMBER_ROW_BACK', 'PINKY_STAGGER', 'CURL_C0C1')]
    problems = geom.number_row_problems(keyframes, *settings)
    if problems and float(env['WELL_ROW_GAP']) > 0:  # the rows moved together: the board has less room to bend
        problems.append(
            'These values are for well_row_gap %g (well_keycap_profile %s); 0, the measured spacing, or a larger gap'
            ' leaves the board more room' % (float(env['WELL_ROW_GAP']), env['WELL_KEYCAP_PROFILE'])
        )
    if problems:
        raise BuildError('\n'.join(problems))


def make_holders(bld, log, env):
    say('  switch holders')
    layout = os.path.join(DATA, 'keyframes.json')
    run([bld.py, 'case/source/holders/holders.py', layout, DATA], log, 300, dict(bld.env, **env))


def inputs(bld):
    env = layout_env(bld.cfg)
    work = make_folder(WORK, 'inputs')
    log = make_empty(os.path.join(work, 'inputs.log'))
    make_layout(bld, work, log, env)
    make_holders(bld, log, env)

    py = bld.py
    lib = os.path.join(REPO, 'pcb/lib')
    lib3d, lib_hdgc = os.path.join(lib, 'lib3d'), os.path.join(lib, 'lib_hdgc')
    model_16p = bld.heavy([py, 'make16p_model.py'])
    for what, cmd, folder, timeout in (
        ('board box', [py, 'case/source/board_box.py', DATA + '/board_box.npz'], REPO, 120),
        ('footprints', [py, 'pcb/lib/footprints/make_footprints.py'], REPO, 120),
        ('box models', [py, 'pcb/lib/box_models.py'], REPO, 120),
        ('socket models', [py, 'gen_models.py'], lib3d, 300),
        ('connector library', [py, '-I', 'make_lib.py'], lib_hdgc, 300),
        ('16-pin connector model', model_16p, lib_hdgc, 1200),
    ):
        say('  ' + what)
        run(cmd, log, timeout, bld.env, folder)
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
