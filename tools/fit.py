"""Your hand on the keys of a layout: where each finger is as it rests on the home row and as it presses other keys.

    python tools/fit.py [--keys FILE] [--config FILE] [--out DIR]

--keys: the key layout (default case/generator/data/keyframes.json, which tools/assets.py inputs makes).
--config: the settings: the hand, the keycap profile and the columns (default odyssey.toml).
--out: the folder for the files (default out/fit/).
It writes fit.json, the hand in each pose (poses), and the models of the keycaps and the switch. tools/render/fit.py
makes the Blender scene of them; `python -m odyssey build fit` runs both.

The hand is that of the hand model that shapes the key well (case/source/layout/hand.py), in 3D: fingers as round as
they are thick, each over its home key as it rests. The hand stays there in every pose: a finger only bends or stretches
to press its key, in the middle of the cap or, if it is too short for that, nearer to the user. If it cannot press
the key all the way, it goes as far as it can, and the pose says how far that is or how much is missing.
"""

import argparse
import json
import os
import sys

import manifold3d as m3
import numpy as np
from scipy.optimize import brentq, minimize

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SOURCE = os.path.join(REPO, 'case', 'source')
sys.path[:0] = [REPO, *(os.path.join(SOURCE, part) for part in ('layout', 'holders')),
                os.path.join(REPO, 'components', 'source')]
import hand  # noqa: E402
import holders  # noqa: E402
import keycaps  # noqa: E402
import keys as models  # noqa: E402
from odyssey import BuildError, layout_env, load_config, thumb_env  # noqa: E402

THUMB_HOME = 'T3'  # the key that the thumb rests on
THUMB_KEYS = {'T3': 'Backspace', 'T2': 'Delete', 'N': 'Keypad', 'U2': 'Ctrl', 'U3': 'Alt'}
UPPER_THUMB_KEYS = {'U2', 'U3'}  # with the number row's cap, as in the pictures (tools/render/render.py)
# Where the thumb starts, from the index finger's knuckle, as shares of the middle finger's length: to the side, back
# to the wrist and down. And the way its two joints stand out as it bends: to the side, back and up
THUMB_BASE, THUMB_OUT = (0.08, -0.83, -0.33), (1.0, 0.0, 0.35)
THUMB_BENT = 60.0  # deg, the most that each of its two joints bends here
HOME = {'pinky': 1, 'ring': 2, 'middle': 3, 'index': 4}  # the column of each finger's home key
KEY_NAMES = (  # by column and row, as in the keymap (firmware/config/)
    ('=', 'Tab', 'Esc', 'Shift', 'Fn'),
    ('1', 'Q', 'A', 'Z', '`'),
    ('2', 'W', 'S', 'X', 'Caps'),
    ('3', 'E', 'D', 'C', 'Left'),
    ('4', 'R', 'F', 'V', 'Right'),
    ('5', 'T', 'G', 'B'),
)
FAR = 10.0  # mm: room is not looked for further than this
SIDES = 32  # of a round finger


def key_name(kid):
    if kid in THUMB_KEYS:
        return THUMB_KEYS[kid]
    column, row = int(kid[1]), int(kid[3])
    return KEY_NAMES[column][row] if column < len(KEY_NAMES) else 'inner column %d' % (row + 1)


def thumb_row(kid):
    """The row of the key well whose cap a thumb key has."""
    return 0 if kid in UPPER_THUMB_KEYS else models.THUMB_ROW


def cap_solid(profile, key, frame):
    """A key's real cap, not pressed, without its dish."""
    if key['id'] in THUMB_KEYS:
        size = 1.0 if key['id'] in UPPER_THUMB_KEYS else float(key['size'].rstrip('u'))
        corners = keycaps.cap_points(profile, thumb_row(key['id']), u=size)
        if size > 1:
            corners = corners @ models.QUARTER_TURN
    else:
        corners = keycaps.cap_points(profile, key['row'], width=float(key.get('width', '1u').rstrip('u')))
    corners = corners[len(corners) // 2:]
    return m3.Manifold.hull_points(corners @ frame[:3, :3].T + frame[:3, 3])


class PlacedFinger:
    """A finger of the hand model over its home key in the layout, as it rests on it. Its knuckle may stand to the side
    (place_knuckles): the finger leans then, bent as before."""

    def __init__(self, name, frames, profile):
        self.name, self.frames, self.column = name, frames, HOME[name]
        self.finger = hand.Finger(*hand.measured(name))
        self.radii, self.home, self.length = self.finger.radii, 'c%dr2' % self.column, self.finger.bones.sum()
        self.caps = [hand.Cap(profile, row) for row in range(5)]
        x = frames['c%dr2' % self.column][:3, 0]
        self.back = np.array([0.0, 1.0, 0.0]) - x[1] * x
        self.back /= np.linalg.norm(self.back)
        self.across = x
        self.lean(0.0)

    def lean(self, angle):
        """Lean the finger sideways about its tip, + to the right."""
        up = np.cross(self.across, self.back)
        self.x = np.cos(angle) * self.across - np.sin(angle) * up
        ahead, high = self.finger.tip_at_rest
        self.knuckle = self.ball(self.home, 0.0) - ahead * self.back - high * np.cross(self.x, self.back)

    def cap(self, kid):
        return self.caps[int(kid[3])]

    def ball(self, kid, down, nearer=0.0):
        """The middle of the fingertip's ball on a key that is down so far, and so far nearer to the user than the
        middle of its cap."""
        cap, frame = self.cap(kid), self.frames[kid]
        y, z = cap.top - (0, down) + self.radii[3] * cap.faces - nearer * np.array([cap.faces[1], -cap.faces[0]])
        return frame[:3, :3] @ (0, y, z) + frame[:3, 3]

    def reach(self, tip):
        """The knuckle, the two joints and the middle of the ball at tip; None if the finger is too short. It bends in
        the plane through its knuckle and the tip that leans least from its own."""
        way = tip - self.knuckle
        far = np.linalg.norm(way)
        if not self.finger.table[1].min() <= far <= hand.STRAIGHT * self.length:
            return None
        side = self.x - (self.x @ way) / far**2 * way
        side /= np.linalg.norm(side)
        back = self.back - (self.back @ side) * side
        back /= np.linalg.norm(back)
        axes = np.array([back, np.cross(side, back)])
        return self.knuckle + self.finger.joints(self.finger.reach(axes @ way)) @ axes

    def press(self, kid):
        """The joints as the finger presses a key as far down as it can, how far that is, and how many mm it is too short
        to press it all the way: 0 if it does."""
        most = self.cap(kid).front - hand.EDGE
        for nearer in np.arange(0.0, most, 0.5):
            joints = self.reach(self.ball(kid, keycaps.TRAVEL, nearer))
            if joints is not None:
                return joints, keycaps.TRAVEL, 0.0
        longest = 0.9999 * hand.STRAIGHT * self.length

        def missing(down):
            return np.linalg.norm(self.ball(kid, down, most) - self.knuckle) - longest
        if missing(keycaps.TRAVEL) <= 0:
            return self.reach(self.ball(kid, keycaps.TRAVEL, most)), keycaps.TRAVEL, 0.0
        if missing(0.0) < 0:
            down = brentq(missing, 0.0, keycaps.TRAVEL)
            return self.reach(self.ball(kid, down, most)), down, missing(keycaps.TRAVEL)
        way = self.ball(kid, 0.0, most) - self.knuckle  # over the key, which stays up
        return self.reach(self.knuckle + way * longest / np.linalg.norm(way)), 0.0, missing(keycaps.TRAVEL)

    def near(self, kid, caps):
        """The caps that it may touch as it presses a key."""
        column, row = int(kid[1]), int(kid[3])
        return {k: cap for k, cap in caps.items() if k != kid and k[0] == 'c'
                and abs(int(k[1]) - column) <= 1 and abs(int(k[3]) - row) <= 2}

    def room(self, joints, caps):
        """The least room from the finger to these caps, and the cap: below 0, how far the finger is into it."""
        balls = [m3.Manifold.sphere(r, SIDES).translate(list(p)) for r, p in zip(self.radii, joints)]
        body = m3.Manifold.batch_boolean([m3.Manifold.batch_hull(balls[i:i + 2]) for i in range(3)], m3.OpType.Add)
        nearest = FAR, None
        for kid, cap in caps.items():
            gap = body.min_gap(cap, FAR)
            if gap <= 0:
                gap = -((body ^ cap).volume() ** (1 / 3))
            nearest = min(nearest, (gap, kid), key=lambda found: found[0])
        return nearest


class PlacedThumb(PlacedFinger):
    """The thumb: three bones from the wrist, beside the index finger. Its two joints bend alike, as much as the way to
    its key asks."""

    def __init__(self, frames, profile, fingers):
        self.name, self.frames, self.home = 'thumb', frames, THUMB_HOME
        bones, thick = hand.measured('thumb')
        self.radii = np.array(thick) / 2
        self.bones = np.array(bones) - (0, 0, self.radii[3])
        self.length = self.bones.sum()
        self.caps = {kid: hand.Cap(profile, thumb_row(kid)) for kid in THUMB_KEYS}
        by_name = {finger.name: finger for finger in fingers}
        length = sum(hand.measured('middle')[0])
        self.knuckle = by_name['index'].knuckle + np.array(THUMB_BASE) * length

    def cap(self, kid):
        return self.caps[kid]

    def bent(self, angle):
        """The joints with both bent so far, in their plane."""
        a = np.radians([0.0, -angle, -2 * angle])
        return np.r_[[[0, 0]], np.cumsum(self.bones[:, None] * np.c_[np.cos(a), np.sin(a)], 0)]

    def reach(self, tip):
        way = tip - self.knuckle
        far = np.linalg.norm(way)
        if not np.linalg.norm(self.bent(THUMB_BENT)[3]) <= far <= hand.STRAIGHT * self.length:
            return None
        points = self.bent(brentq(lambda angle: np.linalg.norm(self.bent(angle)[3]) - far, 0.0, THUMB_BENT))
        along = way / far
        out = THUMB_OUT - (THUMB_OUT @ along) * along
        out /= np.linalg.norm(out)
        c, s = points[3] / far
        return self.knuckle + points @ np.array([[c, -s], [s, c]]) @ np.array([along, out])

    def near(self, kid, caps):
        return {k: cap for k, cap in caps.items() if k != kid and (k in THUMB_KEYS or k[:2] in ('c4', 'c5', 'c6'))}


def place_knuckles(fingers):
    """Lean the fingers as little as keeps two neighbours' knuckles from being in each other: the columns turn toward
    each other, and straight above them the knuckles would be nearer than the fingers are thick."""

    def apart(angles):
        for finger, angle in zip(fingers, angles):
            finger.lean(angle)
        return [np.linalg.norm(a.knuckle - b.knuckle) - a.finger.radii[0] - b.finger.radii[0]
                for a, b in zip(fingers, fingers[1:])]

    limits = {'type': 'ineq', 'fun': apart}
    found = minimize(lambda angles: (angles**2).sum(), np.linspace(-0.2, 0.2, len(fingers)), constraints=limits)
    if not found.success:
        sys.exit('fit: the four fingers have no room beside each other on their home keys')
    apart(found.x)


def poses(keys):
    """The poses, in the order they stand: {name: {finger: the key it presses}}. The other fingers rest."""
    rows = {'Q row': 1, 'number row': 0, 'Z row': 3, 'bottom row': 4}
    found = {'home': {}}
    found |= {name: {finger: 'c%dr%d' % (c, row) for finger, c in HOME.items()} for name, row in rows.items()}
    for finger, column in (('index', 5), ('pinky', 0)):
        for row in (1, 0, 2, 3):
            kid = 'c%dr%d' % (column, row)
            if kid in keys:
                found['%s to %s' % (finger, key_name(kid))] = {finger: kid}
    found |= {'thumb to %s' % name: {'thumb': kid} for kid, name in THUMB_KEYS.items()}
    return found


def pose_of(fingers, pressed, caps):
    """The fingers in a pose: {finger: its key, joints, how far it presses, how much it is too short, its room to the
    nearest other cap}."""
    pose = {}
    for finger in fingers:
        kid = pressed.get(finger.name, finger.home)
        rest = None if finger.name in pressed else finger.reach(finger.ball(kid, 0.0))
        joints, down, short = (rest, 0.0, 0.0) if rest is not None else finger.press(kid)
        room, nearest = finger.room(joints, finger.near(kid, caps))
        pose[finger.name] = {'key': kid, 'joints': joints.tolist(), 'down': down, 'short': short,
                             'room': room, 'nearest': nearest}
    return pose


def finger_text(finger, at):
    key = key_name(at['key'])
    if at['short']:
        if at['down']:
            return '%s on %s: only %.1f of %g mm down' % (finger, key, at['down'], keycaps.TRAVEL)
        return '%s: %.0f mm too short for %s' % (finger, at['short'], key)
    if at['nearest'] is None:
        return '%s on %s: more than %g mm of room' % (finger, key, FAR)
    nearest = key_name(at['nearest'])
    room = '%.1f mm to %s' % (at['room'], nearest) if at['room'] > 0 else 'touches %s' % nearest
    return '%s on %s: %s' % (finger, key, room)


def read_keys(path, cfg):
    """The keys of a layout, without the columns that the settings leave out."""
    case = cfg.get('case', {})
    out = [c for c, has in (('c0', case.get('outer_column', True)), ('c6', case.get('inner_column', False))) if not has]
    with open(path) as f:
        return {key['id']: key for key in json.load(f)['keys'] if key['id'][:2] not in out}


def main():
    parser = argparse.ArgumentParser(prog='python tools/fit.py', description=__doc__.split('\n')[0])
    parser.add_argument('--keys', default=os.path.join(REPO, 'case', 'generator', 'data', 'keyframes.json'),
                        help='key layout (default: case/generator/data/keyframes.json)')
    parser.add_argument('--config', default=os.path.join(REPO, 'odyssey.toml'),
                        help='settings: the hand, the keycap profile, the columns (default: odyssey.toml)')
    parser.add_argument('--out', default=os.path.join(REPO, 'out', 'fit'),
                        help='folder for the files (default: out/fit/)')
    args = parser.parse_args()
    if not os.path.isfile(args.keys):
        sys.exit('no key layout %s' % args.keys)
    try:
        cfg = load_config(args.config)
        os.environ.update(layout_env(cfg) | thumb_env(cfg))
    except BuildError as error:
        sys.exit('fit: %s' % error)
    profile = os.environ['WELL_KEYCAP_PROFILE']
    keys = read_keys(args.keys, cfg)
    frames = {kid: np.array(key['matrix'], float) for kid, key in keys.items()}
    lift = holders.key_lift([holders.holder_frame(key) for key in keys.values()], float(os.environ['COVER_T']))
    for kid, frame in frames.items():  # as the case puts them: its height 0 is the desk
        frame[2, 3] += lift - holders.FLOOR_Z
        keys[kid]['matrix'] = frame.tolist()
    caps = {kid: cap_solid(profile, key, frames[kid]) for kid, key in keys.items()}
    fingers = [PlacedFinger(name, frames, profile) for name in HOME]
    place_knuckles(fingers)
    fingers.append(PlacedThumb(frames, profile, fingers))
    found = {}
    for name, pressed in poses(keys).items():
        pose = pose_of(fingers, pressed, caps)
        text = [name[0].upper() + name[1:], *(finger_text(finger, at) for finger, at in pose.items())]
        print('fit: ' + '; '.join(text))
        found[name] = {'pressed': sorted(pressed.values()), 'text': text, 'fingers': pose}
    os.makedirs(args.out, exist_ok=True)
    models.write_models(os.path.join(args.out, 'models'), profile)
    radii = {finger.name: finger.radii.tolist() for finger in fingers}
    with open(os.path.join(args.out, 'fit.json'), 'w') as f:
        json.dump({'keys': list(keys.values()), 'travel': keycaps.TRAVEL, 'radii': radii, 'poses': found}, f, indent=1)


if __name__ == '__main__':
    main()
