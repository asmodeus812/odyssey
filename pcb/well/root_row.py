"""root_row.py: Solid next-row root carrier below W & E (holding stacked J1 + J2) with a flexing R
extension and a direct straight bridge off the ` key (c1r4).

Architecture:
  1. One bigger solid flat piece ('strip', 29 x 14.5 mm) right below the W and E bottom keys,
     connected by short normal inter-row necks (~4-12 mm) and carrying J1 (16P FFC, 18 x 2.85 mm)
     and J2 (2x8 angled header, 20.4 x 5.1 mm) stacked cleanly in parallel rows.
  2. One direct straight bridge (5.5 mm wide) leaving the ` key's (c1r4) inner side straight into
     the west end of the root piece — no extra Q-column flap/tab, lining up naturally because `
     sits forward of W/E.
  3. One R-column landing extension ('rtab', 9 x 9.5 mm) right below R's bottom key (c4r4), joined
     to the east edge of the root piece by a 5.5 mm horizontal flex waist so R's higher Z-step
     never twists or pushes the W-E carrier down.
  4. Front clips pushed as high as possible right under the palm crest so the PCB floats cleanly in
     open cavity where there are no keys, relieving tension on the ` column and its bridge.
"""

import itertools
import math
import os
import sys

import numpy as np
import shapely
from scipy.optimize import minimize
from shapely.geometry import Polygon
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'lib'))
import flex_layout as fl  # noqa: E402
import geom  # noqa: E402

ROOT = geom.STRIP   # 'strip' — bigger solid flat W-E root carrier holding stacked J1 + J2
RTAB = 'rtab'       # R-column landing extension joined via E->R horizontal flex waist

# Bigger solid W-E piece (31 x 17.0 mm) — holds J1 (18 x 2.85) + J2 (20.4 x 5.1) stacked with generous routing lanes!
ROOT_DEPTH = 17.0
X_WE_L = -25.5
X_WE_R = 5.5
ROOT_RELIEF = 1.5       # subtle west-end relief cut to keep Q-bridge span clean
W_NECK_SHIFT = 2.0      # shift W neck +2 mm toward E inside c2r4's bare zone [-6, +6]

# Stacked connector centers in ROOT local coordinates (generous >=3.5 mm routing lanes above & between J1/J2, >=5.5 mm at ends)
CONN_X = -10.0          # pads span [-19.74, -0.26], >=5.7 mm from both X_WE_L (-25.5) and X_WE_R (+5.5)
J1_Y = -5.5             # J1 pads (16.4 x 3.4) span y in [-7.2, -3.8] -> 3.8 mm routing highway to back edge (y=0)
J2_Y = -12.8            # J2 pads (19.48 x 4.24) span y in [-14.92, -10.68] -> 3.5 mm lane between J1 & J2, 2.08 mm to front

# R-column landing extension
RTAB_W = 10.0
RTAB_D = 10.5
RTAB_WAIST_Y = -5.2

# Strip widths (generous 2-layer routing channels matching Odyssey's proven bridge/neck widths)
NECK_W_WE = 10.0        # W and E necks into root (up to 16 nets)
NECK_W_R = 8.0          # R neck into rtab (8 nets)
ER_WAIST_W = 6.5        # E->R horizontal flex waist (8 nets)
Q_BRIDGE_W = 7.5        # direct straight bridge from ` (c1r4) into root (11 nets -> matches legacy 8 mm bridges!)


def make_frame(origin, pitch_deg, roll_deg, yaw_deg=0.0):
    """Build 4x4 frame in Odyssey key axes (+x inner/up-rolled, +y back, -y forward pitched up by pitch_deg)."""
    p, r, w = map(math.radians, (pitch_deg, roll_deg, yaw_deg))
    Rx = np.array([[1, 0, 0], [0, math.cos(p), math.sin(p)], [0, -math.sin(p), math.cos(p)]])
    Ry = np.array([[math.cos(r), 0, -math.sin(r)], [0, 1, 0], [math.sin(r), 0, math.cos(r)]])
    Rz = np.array([[math.cos(w), -math.sin(w), 0], [math.sin(w), math.cos(w), 0], [0, 0, 1]])
    M = np.eye(4)
    M[:3, :3] = Rz @ Ry @ Rx
    M[:3, 3] = origin
    return M


def fast_beam(rel, pa, pb, along, width, along_b=None):
    """Fast cubic-beam estimate of surface_kappa, length, and twist (deg) for optimization screening."""
    along_b = along if along_b is None else along_b
    a3, ab3 = np.array([*along, 0.0]), np.array([*along_b, 0.0])
    s3, sb3 = np.array([-along[1], along[0], 0.0]), np.array([-along_b[1], along_b[0], 0.0])
    end = (rel @ np.array([*pb, 0.0, 1.0]))[:3] - np.array([*pa, 0.0])
    u = float(math.hypot(end @ a3, end @ s3))
    v = float(end[2])
    if u < 1.0 or (end @ a3) < 0.5:
        return 999.0, max(u, 0.5), 0.0
    h = rel[:3, :3] @ ab3
    turn = math.atan2(h[2], h @ a3)
    side = rel[:3, :3] @ sb3
    twist = math.atan2(side[2], side @ s3)
    straight = math.hypot(u, v)
    extra, (b0, ch) = fl.beam_shape((u, v), turn, straight)
    kappa = max(abs(b0), abs(b0 + ch * straight))
    L = straight + max(extra, 0.0)
    rate = abs(twist) / max(L, 1e-6)
    st = kappa * fl.PCB_T / 2 + rate**2 * width**2 / 12
    sh = rate * fl.PCB_T
    g = st / 2 + math.hypot(st / 2, sh / 2)
    return 2 * g / fl.PCB_T, L, math.degrees(twist)


def nearest_to_plate(key_dict, points):
    """Distance from a key's 18 mm x (18*u) mm plate to nearest point (matches 02_flex_board.py)."""
    M = key_dict['M']
    local = (np.c_[points, np.ones(len(points))] @ np.linalg.inv(M).T)[:, :3]
    half = np.array([9.0, 9.0 * key_dict['u']])
    beyond = np.maximum(np.abs(local[:, :2]) - half, 0.0)
    return float(np.sqrt((beyond**2).sum(1) + local[:, 2] ** 2).min())


def palm_ceiling_proxy(x, y, plates, lift):
    """Standalone conservative case top ceiling z_case(x, y) in front of the well, derived from 06_palm.py's
    key-well-invariant palm crest + bottom-row rim (needs no case STL)."""
    dlift = lift - 5.47
    crest = 45.0 + 0.075 * x - 0.16 * np.maximum(0.0, -32.0 - y) + dlift
    rim_pts = []
    for c in (1, 2, 3, 4):
        P = plates[f'c{c}r4']
        p_rim = (P @ np.array([0.0, -9.0, 5.0, 1.0]))[:3]
        p_rim[2] += lift
        rim_pts.append((p_rim[0], p_rim[1], p_rim[2]))
    rx = np.array([p[0] for p in rim_pts])
    ry = np.array([p[1] for p in rim_pts])
    rz = np.array([p[2] for p in rim_pts])
    rim_y = np.interp(x, rx, ry)
    rim_z = np.interp(x, rx, rz)
    t = np.clip((rim_y - y) / 14.0, 0.0, 1.0)
    return (1.0 - t) * rim_z + t * crest


def _precompute_col_rel(frames):
    """Precompute intra-column relative 2D poses (from r4 up to r0) for fast exact flat-gap evaluation."""
    back, front = geom.neck_ends('L')
    isl = geom.island_outline()
    col_rel = {}
    for col in (1, 2, 3, 4):
        cur = fl.Pose()
        rel_polys = [cur.place(isl)]
        for r in (4, 3, 2, 1):
            ka, kb = f'c{col}r{r}', f'c{col}r{r-1}'
            sb = fl.strip_bend(np.linalg.inv(frames[ka]) @ frames[kb], (0.0, back), (0.0, front), (0.0, 1.0), geom.NECK_WIDTH)
            cur, _ = fl.lay_apart(cur, frames[ka], frames[kb], (0.0, back), (0.0, front), sb.length)
            rel_polys.append(cur.place(isl))
        col_rel[col] = rel_polys
    return col_rel


def _flat_col_gaps(frames, T, TR, col_rel, xl_W, L_W, xl_E, L_E, L_R, y_er, L_ER, by_c1, y_q, L_Q, front_held, fq):
    """Exact minimum flat-pattern distance between columns (c1-c2, c2-c3, c3-c4) across all 5 rows."""
    p_we = fl.Pose()
    p_c2, _ = fl.lay_apart(p_we, T, frames['c2r4'], (xl_W, 0.0), (W_NECK_SHIFT, front_held), L_W)
    p_c3, _ = fl.lay_apart(p_we, T, frames['c3r4'], (xl_E, 0.0), (0.0, front_held), L_E)
    p_c1, _ = fl.lay_apart(p_we, T, frames['c1r4'], (X_WE_L + ROOT_RELIEF, y_q), (geom.ISLAND_EAST - fq, by_c1), L_Q)
    p_tr, _ = fl.lay_apart(p_we, T, TR, (X_WE_R, y_er), (-RTAB_W / 2.0, RTAB_WAIST_Y), L_ER)
    p_c4, _ = fl.lay_apart(p_tr, TR, frames['c4r4'], (0.0, 0.0), (0.0, front_held), L_R)
    u1 = shapely.MultiPolygon([p_c1.place(p) for p in col_rel[1]])
    u2 = shapely.MultiPolygon([p_c2.place(p) for p in col_rel[2]])
    u3 = shapely.MultiPolygon([p_c3.place(p) for p in col_rel[3]])
    u4 = shapely.MultiPolygon([p_c4.place(p) for p in col_rel[4]])
    return float(u1.distance(u2)), float(u2.distance(u3)), float(u3.distance(u4))


def solve_root(plates, thumbs, lift, top_fn=None):
    """Solve the bigger solid W-E root carrier + flexing R extension + direct straight `-key bridge.
    Clips are pushed as high as possible under the palm ceiling so necks stay short and ` bridge tension is relieved.
    """
    frames = {k: fl.pcb_frame(m, 'L') for k, m in plates.items()}
    _, fh_L = geom.neck_ends('L')
    _, fh_R = geom.neck_ends('R')
    front_held = max(fh_L, fh_R)
    c1, c2, c3, c4 = frames['c1r4'], frames['c2r4'], frames['c3r4'], frames['c4r4']
    x_e, x_r = float(c3[0, 3]), float(c4[0, 3])
    c4_roll = math.degrees(math.asin(np.clip(c4[2, 0], -1.0, 1.0)))
    col_rel = _precompute_col_rel(frames)

    def ceil_z(pts_c):
        if top_fn is not None:
            return top_fn(pts_c)
        return palm_ceiling_proxy(pts_c[:, 0], pts_c[:, 1], plates, lift)

    def eval_sys(params, exact=False):
        yb, zb, p, r, yw, by_c1, ryb, rzb, rp, rrl = params
        if yb < -36.0 or yb > -14.0 or ryb < -38.0 or ryb > -14.0:
            return None
        if abs(yw) > 8.0 or p < -10.0 or p > 48.0 or r < -5.0 or r > 28.0:
            return None
        if rp < -25.0 or rp > 35.0 or rrl < -5.0 or rrl > 40.0 or abs(by_c1) > 6.5:
            return None
        T = make_frame(np.array([x_e, yb, zb]), p, r, yw)
        Tinv = np.linalg.inv(T)
        TR = make_frame(np.array([x_r, ryb, rzb]), rp, rrl, 0.0)
        TRinv = np.linalg.inv(TR)

        # W and E necks into W-E carrier (y = 0)
        necks, x_lands = {}, {}
        for col, fk, xsh in ((2, c2, W_NECK_SHIFT), (3, c3, 0.0)):
            pA = (fk @ [xsh, front_held, 0.0, 1.0])[:3]
            loc = Tinv @ np.r_[pA, 1.0]
            if loc[1] < 2.2:
                return None
            xl = float(np.clip(loc[0], X_WE_L + NECK_W_WE / 2.0 + 0.5, X_WE_R - NECK_W_WE / 2.0 - 0.5))
            x_lands[col] = xl
            rel = np.linalg.inv(fk) @ T
            if exact:
                sb = fl.strip_bend(rel, (xsh, front_held), (xl, 0.0), (0.0, -1.0), NECK_W_WE, along_b=(0.0, -1.0))
                necks[col] = (sb.surface_kappa(), sb.length, math.degrees(sb.twist), sb, float(loc[1]))
            else:
                kap, L, tw = fast_beam(rel, (xsh, front_held), (xl, 0.0), (0.0, -1.0), NECK_W_WE, along_b=(0.0, -1.0))
                necks[col] = (kap, L, tw, None, float(loc[1]))

        # R neck into RTAB (y = 0)
        pR = (c4 @ [0.0, front_held, 0.0, 1.0])[:3]
        locR = TRinv @ np.r_[pR, 1.0]
        if locR[1] < 2.2:
            return None
        relR = np.linalg.inv(c4) @ TR
        if exact:
            sb = fl.strip_bend(relR, (0.0, front_held), (0.0, 0.0), (0.0, -1.0), NECK_W_R, along_b=(0.0, -1.0))
            necks[4] = (sb.surface_kappa(), sb.length, math.degrees(sb.twist), sb, float(locR[1]))
        else:
            kap, L, tw = fast_beam(relR, (0.0, front_held), (0.0, 0.0), (0.0, -1.0), NECK_W_R, along_b=(0.0, -1.0))
            necks[4] = (kap, L, tw, None, float(locR[1]))

        # E->R horizontal flex waist between WE east edge (X_WE_R, y_er) and RTAB west edge (-RTAB_W/2, RTAB_WAIST_Y)
        relER = Tinv @ TR
        p_er_b = (relER @ [-RTAB_W / 2.0, RTAB_WAIST_Y, 0.0, 1.0])[:3]
        er_gap = float(p_er_b[0] - X_WE_R)
        if er_gap < 3.0:
            return None
        y_er = float(np.clip(p_er_b[1], -ROOT_DEPTH + ER_WAIST_W / 2.0 + 0.5, -ER_WAIST_W / 2.0 - 0.5))
        er_skew = abs(float(p_er_b[1] - y_er))
        if exact:
            sb = fl.strip_bend(relER, (X_WE_R, y_er), (-RTAB_W / 2.0, RTAB_WAIST_Y), (1.0, 0.0), ER_WAIST_W, along_b=(1.0, 0.0))
            er = (sb.surface_kappa(), sb.length, math.degrees(sb.twist), sb)
        else:
            kap, L, tw = fast_beam(relER, (X_WE_R, y_er), (-RTAB_W / 2.0, RTAB_WAIST_Y), (1.0, 0.0), ER_WAIST_W, along_b=(1.0, 0.0))
            er = (kap, L, tw, None)

        # Direct straight Q bridge from c1r4 inner edge (+x) -> WE west edge (X_WE_L + ROOT_RELIEF, y_q)
        x_br_held = X_WE_L + ROOT_RELIEF
        oh = geom.overhang(by_c1, Q_BRIDGE_W)
        _, fql = geom.bridge_root('L', 1.0, by_c1, Q_BRIDGE_W / 2.0)
        _, fqr = geom.bridge_root('R', -1.0, by_c1, Q_BRIDGE_W / 2.0)
        fq = min(fql, fqr)
        pQ = (c1 @ [geom.ISLAND_EAST - fq, by_c1, 0.0, 1.0])[:3]
        locQ = Tinv @ np.r_[pQ, 1.0]
        q_gap = float(x_br_held - locQ[0])
        if q_gap < 3.5:
            return None
        y_q = float(np.clip(locQ[1], -ROOT_DEPTH + Q_BRIDGE_W / 2.0 + 0.5, -Q_BRIDGE_W / 2.0 - 0.5))
        q_skew = abs(float(locQ[1] - y_q))
        relQ = np.linalg.inv(c1) @ T
        if exact:
            sb = fl.strip_bend(relQ, (geom.ISLAND_EAST - fq, by_c1), (x_br_held, y_q), (1.0, 0.0), Q_BRIDGE_W, along_b=(1.0, 0.0))
            qbr = (sb.surface_kappa(), sb.length, math.degrees(sb.twist), sb)
        else:
            kap, L, tw = fast_beam(relQ, (geom.ISLAND_EAST - fq, by_c1), (x_br_held, y_q), (1.0, 0.0), Q_BRIDGE_W, along_b=(1.0, 0.0))
            qbr = (kap, L, tw, None)

        # Ceiling, connector-stub, bottom-cover, thumb clearances, and front clip post heights
        pts_we = np.array([(T @ [x, y, 0.0, 1.0])[:3] for x in np.linspace(X_WE_L, X_WE_R, 5) for y in (-ROOT_DEPTH, -ROOT_DEPTH / 2.0, 0.0)])
        pts_r = np.array([(TR @ [x, y, 0.0, 1.0])[:3] for x in (-RTAB_W / 2.0, 0.0, RTAB_W / 2.0) for y in (-RTAB_D, -RTAB_D / 2.0, 0.0)])
        all_pts = np.vstack([pts_we, pts_r])
        all_c = all_pts.copy()
        all_c[:, 2] += lift
        plain_top = float(np.min(ceil_z(all_c) - all_c[:, 2]))
        min_bot = float(np.min(all_c[:, 2] - 3.0))

        # Stacked J1 + J2 solder stub clearance on top of W-E carrier
        spts = np.array([(T @ [x, y, 0.0, 1.0])[:3] for x in (CONN_X - 9.5, CONN_X, CONN_X + 9.5) for y in (J2_Y, J1_Y)])
        spts_c = spts.copy()
        spts_c[:, 2] += lift
        stub_top = float(np.min(ceil_z(spts_c) - spts_c[:, 2]))
        j2_bot = float(np.min(spts_c[:, 2] - 3.0))

        thumb_gap = min((nearest_to_plate(tk, all_pts) for tk in thumbs.values()), default=99.0)

        posts = []
        for frm, px, py in ((T, -19.0, -ROOT_DEPTH), (T, 0.0, -ROOT_DEPTH), (TR, 0.0, -RTAB_D)):
            fp = (frm @ [px, py, 0.0, 1.0])[:3]
            fp[2] += lift
            posts.append(float(ceil_z(fp[None, :])[0] - fp[2]))

        g12, g23, g34 = _flat_col_gaps(
            frames, T, TR, col_rel, x_lands[2], necks[2][1], x_lands[3], necks[3][1],
            necks[4][1], y_er, er[1], by_c1, y_q, qbr[1], front_held, fq
        )

        return dict(
            T=T, TR=TR, params=tuple(float(v) for v in params),
            necks=necks, er=er, qbr=qbr, x_lands=x_lands,
            y_er=y_er, er_skew=er_skew, er_gap=er_gap,
            by_c1=float(by_c1), y_q=y_q, q_skew=q_skew, q_gap=q_gap, oh=oh, fq=fq,
            x_br_held=x_br_held, plain_top=plain_top, stub_top=stub_top,
            min_bot=min(min_bot, j2_bot), thumb_gap=thumb_gap, posts=posts,
            flat_gaps=(g12, g23, g34),
        )

    def loss(params):
        r = eval_sys(params, exact=False)
        if r is None:
            return 1e7
        cost = 0.0
        for col in (2, 3, 4):
            kap, L, tw, _, ly = r['necks'][col]
            cost += 8e5 * max(kap - 1.0 / 12.5, 0.0) ** 2
            cost += 60.0 * max(L - 11.0, 0.0) ** 2
            cost += 400.0 * max(5.0 - L, 0.0) ** 2
            cost += 400.0 * max(4.2 - ly, 0.0) ** 2
            cost += 1.0 * L + 15.0 * kap
        for kap, skew, gap in ((r['er'][0], r['er_skew'], r['er_gap']), (r['qbr'][0], r['q_skew'], r['q_gap'])):
            cost += 8e5 * max(kap - 1.0 / 13.0, 0.0) ** 2
            cost += 1200.0 * skew ** 2
            cost += 300.0 * max(5.5 - gap, 0.0) ** 2
            cost += 30.0 * kap
        cost += 10.0 * max(abs(r['er'][2]) - 22.0, 0.0) ** 2
        cost += 1000.0 * max(r['oh'] - 0.5, 0.0) ** 2
        # Flat-pattern column separation (c1-c2, c2-c3, c3-c4 >= 1.6 mm -> comfortably above 1.2 mm slot!)
        for g in r['flat_gaps']:
            cost += 5000.0 * max(1.65 - g, 0.0) ** 2
        # Clearances: board >= 1.8 mm, connector stubs >= 3.0 mm, cover >= 9.0 mm, thumbs >= 2.2 mm
        cost += 5000.0 * max(1.8 - r['plain_top'], 0.0) ** 2
        cost += 5000.0 * max(3.0 - r['stub_top'], 0.0) ** 2
        cost += 2000.0 * max(9.0 - r['min_bot'], 0.0) ** 2
        cost += 2000.0 * max(2.2 - r['thumb_gap'], 0.0) ** 2
        # Push big solid root piece IN LINE with ` (c1r4):
        # 1) Line up Y along a straight horizontal line (by_c1 near 0, y_q near -ROOT_DEPTH/2)
        # 2) Lift the root piece vertically into c1r4's plane/pitch to relieve all tension on the ` bridge!
        pQ_ctr = (c1 @ [0.0, 0.0, 0.0, 1.0])[:3]
        locQ_ctr = np.linalg.inv(r['T']) @ np.r_[pQ_ctr, 1.0]
        q_y_align = abs(float(locQ_ctr[1] - (-ROOT_DEPTH / 2.0)))
        q_z_align = abs(float(locQ_ctr[2]))  # 0 => root plane passes straight through c1r4!
        q_tw = abs(r['qbr'][2])

        cost += 120.0 * r['by_c1'] ** 2
        cost += 80.0 * (r['y_q'] - (-ROOT_DEPTH / 2.0)) ** 2
        cost += 30.0 * q_y_align ** 2
        cost += 180.0 * q_z_align ** 2       # lift root vertically in line with ` col!
        cost += 8.0 * q_tw ** 2              # match ` pitch so bridge has near-zero twist!
        cost += 40.0 * max(abs(params[4]) - 3.0, 0.0) ** 2
        return cost

    best = None
    c1_p = math.degrees(math.asin(np.clip(-c1[2, 1], -1.0, 1.0)))
    c1_r = math.degrees(math.asin(np.clip(c1[2, 0], -1.0, 1.0)))
    # Seed ROOT directly on c1r4's plane & Y-line!
    q_y_seed = min(-20.0, float(c1[1, 3]) + ROOT_DEPTH / 2.0)
    q_z_seed = float(c1[2, 3]) + (x_e - float(c1[0, 3])) * math.tan(math.radians(max(c1_r, 10.0)))
    starts = (
        (q_y_seed, q_z_seed, min(c1_p, 38.0), max(c1_r, 10.0), 0.0, 0.0, q_y_seed - 1.0, 42.0 - lift, 8.0),
        (q_y_seed, q_z_seed + 2.0, min(c1_p - 6.0, 32.0), max(c1_r + 3.0, 12.0), 0.0, 0.0, q_y_seed - 2.0, 42.5 - lift, 0.0),
        (-21.0, 34.0 - lift, 24.0, 13.0, 0.0, -4.0, -23.0, 41.0 - lift, 10.0),
        (q_y_seed + 2.0, q_z_seed + 3.0, min(c1_p - 10.0, 26.0), 12.0, 0.0, 0.0, q_y_seed - 2.0, 42.5 - lift, -8.0),
    )
    for y0, z0, p0, r0, yw0, by0, ry0, rz0, rp0 in starts:
        x0 = np.array([y0, z0, p0, r0, yw0, by0, ry0, rz0, rp0, c4_roll], float)
        opt = minimize(loss, x0, method='Powell', options={'maxiter': 70, 'ftol': 1e-2})
        r = eval_sys(opt.x, exact=True)
        if r is None:
            continue
        k_max = max(r['qbr'][0], r['er'][0], *(r['necks'][c][0] for c in (2, 3, 4)))
        min_gap = min(r['flat_gaps'])
        feasible = (
            k_max <= geom.BEND_MAX
            and min_gap >= fl.SLOT + 0.05
            and r['plain_top'] >= 1.65
            and r['stub_top'] >= 2.85
            and r['thumb_gap'] >= 1.5
            and r['q_skew'] <= 0.6
            and r['er_skew'] <= 0.6
        )
        score = (0 if feasible else 1, opt.fun)
        if best is None or score < best[0]:
            best = (score, r)
    if best is None:
        raise RuntimeError('solve_root: no valid root pose found')
    return best[1]


_ROOT_CACHE = {}


def solve_root_cached(plates, thumbs, lift):
    """Cached wrapper around solve_root so L/R builds and inputs checks only solve once per layout."""
    key = (
        tuple((k, np.asarray(plates[k], float).round(5).tobytes()) for k in sorted(plates)),
        tuple((k, np.asarray(thumbs[k]['M'], float).round(5).tobytes()) for k in sorted(thumbs)),
        round(float(lift), 3),
    )
    if key not in _ROOT_CACHE:
        _ROOT_CACHE[key] = solve_root(plates, thumbs, lift)
    return _ROOT_CACHE[key]


def build_layout(side, plates, root_info, cut=None, bend_max=None):
    """Build a complete board_layouts-compatible layout_<side>.json dict using the solid W-E root carrier,
    R-column landing extension, and direct straight `-key bridge (zero qtab)."""
    bend_limit = geom.BEND_MAX if bend_max is None else bend_max
    M_mirror = fl.MIRROR_X if side == 'R' else np.eye(4)
    sgn = 1.0 if side == 'L' else -1.0
    cut = cut or {}
    frames = {k: fl.pcb_frame(m, side) for k, m in plates.items()}
    rows = {c: sorted(int(k[3]) for k in frames if k[1] == str(c)) for c in geom.COLUMNS}

    T_root = M_mirror @ root_info['T'] @ M_mirror
    T_rtab = M_mirror @ root_info['TR'] @ M_mirror
    frames[ROOT] = T_root
    frames[RTAB] = T_rtab

    poses = {geom.ROOT_KEY: fl.Pose()}
    joints = []
    relief_slots = []

    def island_of(key):
        return poses[key].place(geom.island_outline(cut.get(key)))

    def add_neck_keys(a, b):
        fa, fb = frames[a], frames[b]
        bend, a_frame = geom.neck_bend(side, fa, fb)
        back, front = geom.neck_ends(side)
        b_south = fl.position_in(fa, fb)[1] < 0
        ya, yb = (front, back) if b_south else (back, front)
        poses[b], unf = fl.lay_apart(poses[a], fa, fb, (0.0, ya), (0.0, yb), bend.length)
        sy_a, sy_b, inw = (geom.ISLAND_SOUTH, geom.ISLAND_NORTH, fl.OVERLAP) if b_south else (geom.ISLAND_NORTH, geom.ISLAND_SOUTH, -fl.OVERLAP)
        hw = geom.NECK_WIDTH / 2.0
        pts = np.r_[poses[a]([(-hw, sy_a + inw), (hw, sy_a + inw)]), poses[b]([(hw, sy_b - inw), (-hw, sy_b - inw)])]
        info = {
            'kind': 'neck', 'A': a, 'B': b,
            'h': float(unf[2, 3]), 'dihedral': fl.dihedral(fa, fb),
            'L': bend.length, 'kappa': bend.surface_kappa(), 'bend_kappa': bend.kappa,
            'twist': math.degrees(bend.twist), 'wid': geom.NECK_WIDTH,
            'strip': fl.strip_record(bend, a if np.array_equal(a_frame, np.eye(4)) else b, (0.0, back), (0.0, 1.0)),
        }
        joints.append((info, Polygon(pts).convex_hull))

    def add_col(col, start_row):
        rs = rows[col]
        for r in range(start_row, rs[-1]):
            add_neck_keys(f'c{col}r{r}', f'c{col}r{r+1}')
        for r in range(start_row, rs[0], -1):
            add_neck_keys(f'c{col}r{r}', f'c{col}r{r-1}')

    def add_bridge_keys(a, b):
        w = geom.bridge_width(a, b)
        place, _ = geom.bridge_place(side, plates, a, b)
        sign = 1.0 if fl.position_in(frames[a], frames[b])[0] > 0 else -1.0
        _, ya, yb, rel = geom.two_keys(frames).bridge_ends(a, b, place, w)
        free = geom.bridge_free(side, sign, ya, yb, w)
        bend = geom.bridge_bend(rel, sign, ya, yb, w, free)
        ha, hb = geom.bridge_held(sign, ya, yb, free)
        poses[b], unf = fl.lay_apart(poses[a], frames[a], frames[b], ha, hb, bend.length)
        ra, rb = geom.island_edge(sign) - fl.OVERLAP * sign, geom.island_edge(-sign) + fl.OVERLAP * sign
        hw = w / 2.0
        pts = np.r_[poses[a]([(ra, ya - hw), (ra, ya + hw)]), poses[b]([(rb, yb + hw), (rb, yb - hw)])]
        for pose, s, y in ((poses[a], sign, ya), (poses[b], -sign, yb)):
            relief_slots.extend(pose.place(sl) for sl in geom.bridge_root(side, s, y, hw)[0])
        info = {
            'kind': 'bridge', 'A': a, 'B': b,
            'h': float(unf[2, 3]), 'dihedral': fl.dihedral(frames[a], frames[b]),
            'ya': ya, 'yb': yb, 'sx': sign, 'L': bend.length, 'wid': w,
            'kappa': bend.surface_kappa(), 'bend_kappa': bend.kappa,
            'twist': math.degrees(bend.twist), 'free': free,
            'strip': fl.strip_record(bend, a, ha, (sign, 0.0)),
        }
        joints.append((info, Polygon(pts).convex_hull))

    # 1) c5 -> bridge c5r3-c4r3 -> c4
    add_col(5, 3)
    add_bridge_keys('c5r3', 'c4r3')
    add_col(4, 3)

    # 2) c4r4 -> RTAB -> E->R waist -> ROOT -> c3, c2
    _, front_held = geom.neck_ends(side)
    rel_r = np.linalg.inv(frames['c4r4']) @ T_rtab
    bend_r = fl.strip_bend(rel_r, (0.0, front_held), (0.0, 0.0), (0.0, -1.0), NECK_W_R, along_b=(0.0, -1.0))
    poses[RTAB], unf_r = fl.lay_apart(poses['c4r4'], frames['c4r4'], T_rtab, (0.0, front_held), (0.0, 0.0), bend_r.length)
    hwr = NECK_W_R / 2.0
    pts_r = np.r_[
        poses['c4r4']([(-hwr, geom.ISLAND_SOUTH + fl.OVERLAP), (hwr, geom.ISLAND_SOUTH + fl.OVERLAP)]),
        poses[RTAB]([(hwr, -fl.OVERLAP), (-hwr, -fl.OVERLAP)]),
    ]
    joints.append(({
        'kind': 'neck', 'A': 'c4r4', 'B': RTAB,
        'h': float(unf_r[2, 3]), 'dihedral': fl.dihedral(frames['c4r4'], T_rtab),
        'L': bend_r.length, 'kappa': bend_r.surface_kappa(), 'bend_kappa': bend_r.kappa,
        'twist': math.degrees(bend_r.twist), 'wid': NECK_W_R,
        'strip': fl.strip_record(bend_r, 'c4r4', (0.0, front_held), (0.0, -1.0)),
    }, Polygon(pts_r).convex_hull))

    # RTAB -> ROOT via E->R horizontal flex waist
    y_er = root_info['y_er']
    x_we_r = sgn * X_WE_R
    x_rt_w = -sgn * (RTAB_W / 2.0)
    rel_er = np.linalg.inv(T_root) @ T_rtab
    bend_er = fl.strip_bend(rel_er, (x_we_r, y_er), (x_rt_w, RTAB_WAIST_Y), (sgn, 0.0), ER_WAIST_W, along_b=(sgn, 0.0))
    poses[ROOT], unf_er = fl.lay_apart(poses[RTAB], T_rtab, T_root, (x_rt_w, RTAB_WAIST_Y), (x_we_r, y_er), bend_er.length)
    hwe = ER_WAIST_W / 2.0
    pts_er = np.r_[
        poses[ROOT]([(x_we_r - sgn * fl.OVERLAP, y_er - hwe), (x_we_r - sgn * fl.OVERLAP, y_er + hwe)]),
        poses[RTAB]([(x_rt_w + sgn * fl.OVERLAP, RTAB_WAIST_Y + hwe), (x_rt_w + sgn * fl.OVERLAP, RTAB_WAIST_Y - hwe)]),
    ]
    joints.append(({
        'kind': 'bridge', 'A': ROOT, 'B': RTAB,
        'h': float(unf_er[2, 3]), 'dihedral': fl.dihedral(T_root, T_rtab),
        'L': bend_er.length, 'kappa': bend_er.surface_kappa(), 'bend_kappa': bend_er.kappa,
        'twist': math.degrees(bend_er.twist), 'wid': ER_WAIST_W,
        'strip': fl.strip_record(bend_er, ROOT, (x_we_r, y_er), (sgn, 0.0)),
    }, Polygon(pts_er).convex_hull))

    # ROOT -> c3, c2 necks
    x_lands = {c: sgn * root_info['x_lands'][c] for c in (2, 3)}
    for col in (3, 2):
        kid = f'c{col}r4'
        xl = x_lands[col]
        x_off = sgn * W_NECK_SHIFT if col == 2 else 0.0
        rel = np.linalg.inv(frames[kid]) @ T_root
        bend = fl.strip_bend(rel, (x_off, front_held), (xl, 0.0), (0.0, -1.0), NECK_W_WE, along_b=(0.0, -1.0))
        poses[kid], unf = fl.lay_apart(poses[ROOT], T_root, frames[kid], (xl, 0.0), (x_off, front_held), bend.length)
        hw = NECK_W_WE / 2.0
        pts = np.r_[
            poses[kid]([(x_off - hw, geom.ISLAND_SOUTH + fl.OVERLAP), (x_off + hw, geom.ISLAND_SOUTH + fl.OVERLAP)]),
            poses[ROOT]([(xl + hw, -fl.OVERLAP), (xl - hw, -fl.OVERLAP)]),
        ]
        joints.append(({
            'kind': 'neck', 'A': kid, 'B': ROOT,
            'h': float(unf[2, 3]), 'dihedral': fl.dihedral(frames[kid], T_root),
            'L': bend.length, 'kappa': bend.surface_kappa(), 'bend_kappa': bend.kappa,
            'twist': math.degrees(bend.twist), 'wid': NECK_W_WE,
            'strip': fl.strip_record(bend, kid, (x_off, front_held), (0.0, -1.0)),
        }, Polygon(pts).convex_hull))
        add_col(col, 4)

    # 3) Direct straight bridge: ROOT west edge -> ` (c1r4) inner edge (ZERO qtab!)
    x_br_held = sgn * root_info['x_br_held']
    y_q = root_info['y_q']
    by_c1 = root_info['by_c1']
    q_edge = geom.island_edge(sgn)
    _, fq = geom.bridge_root(side, sgn, by_c1, Q_BRIDGE_W / 2.0)
    q_held_pt = (q_edge - sgn * fq, by_c1)
    rel_br = np.linalg.inv(T_root) @ frames['c1r4']
    br_bend = fl.strip_bend(rel_br, (x_br_held, y_q), q_held_pt, (-sgn, 0.0), Q_BRIDGE_W, along_b=(-sgn, 0.0))
    poses['c1r4'], unf_br = fl.lay_apart(poses[ROOT], T_root, frames['c1r4'], (x_br_held, y_q), q_held_pt, br_bend.length)

    hwq = Q_BRIDGE_W / 2.0
    xr_in = sgn * (X_WE_L + ROOT_RELIEF + fl.OVERLAP)
    xq_in = q_edge - sgn * fl.OVERLAP
    pts_br = np.r_[
        poses[ROOT]([(xr_in, y_q - hwq), (xr_in, y_q + hwq)]),
        poses['c1r4']([(xq_in, by_c1 + hwq), (xq_in, by_c1 - hwq)]),
    ]
    relief_slots.extend(poses['c1r4'].place(sl) for sl in geom.bridge_root(side, sgn, by_c1, hwq)[0])
    xs_sl = sorted((sgn * (X_WE_L - 0.6), sgn * (X_WE_L + ROOT_RELIEF)))
    relief_slots.append(poses[ROOT].place(shapely.box(xs_sl[0], -ROOT_DEPTH - 1.0, xs_sl[1], y_q - hwq)))
    relief_slots.append(poses[ROOT].place(shapely.box(xs_sl[0], y_q + hwq, xs_sl[1], 1.0)))
    joints.append(({
        'kind': 'bridge', 'A': ROOT, 'B': 'c1r4',
        'h': float(unf_br[2, 3]), 'dihedral': fl.dihedral(T_root, frames['c1r4']),
        'L': br_bend.length, 'kappa': br_bend.surface_kappa(), 'bend_kappa': br_bend.kappa,
        'twist': math.degrees(br_bend.twist), 'wid': Q_BRIDGE_W,
        'strip': fl.strip_record(br_bend, ROOT, (x_br_held, y_q), (-sgn, 0.0)),
    }, Polygon(pts_br).convex_hull))

    add_col(1, 4)
    if rows[0]:
        add_bridge_keys('c1r2', 'c0r2')
        add_col(0, 2)

    if rows[6]:
        mid = (frames['c5r1'][:3, 3] + frames['c6r1'][:3, 3]) / 2.0
        unf = fl.unfold(frames['c5r1'], frames['c6r1'], mid)
        poses['c6r1'] = poses['c5r1'].compose(fl.flat_angle(unf), unf[:2, 3].copy())
        add_col(6, 1)
        outwards = (poses['c5r1']([(1.0, 0.0)])[0] - poses['c5r1']([(0.0, 0.0)])[0]) * (
            1.0 if fl.position_in(frames['c5r1'], frames['c6r1'])[0] > 0 else -1.0
        )
        c5_u = unary_union([island_of(f'c5r{r}') for r in rows[5]])
        def c6_gap(off):
            return min(c5_u.distance(shapely.affinity.translate(island_of(f'c6r{r}'), *(off * outwards))) for r in rows[6])
        lo, hi = 0.0, 0.0
        if c6_gap(0.0) < fl.SLOT:
            hi = fl.SLOT
            while c6_gap(hi) < fl.SLOT:
                lo, hi = hi, 2.0 * hi
            while hi - lo > 1e-6:
                m = (lo + hi) / 2.0
                lo, hi = (m, hi) if c6_gap(m) < fl.SLOT else (lo, m)
        for r in rows[6]:
            poses[f'c6r{r}'].offset = poses[f'c6r{r}'].offset + hi * outwards
        sign56 = 1.0 if fl.position_in(frames['c5r3'], frames['c6r2'])[0] > 0 else -1.0
        outer6 = -(1.0 if fl.position_in(frames['c6r2'], frames[geom.ROOT_KEY])[0] > 0 else -1.0)
        lip_x6 = geom.island_edge(outer6) - outer6 * (fl.LIP_W / 2.0 + fl.LIP_KEEP)
        start = poses['c5r3']([(geom.island_edge(sign56) - fl.OVERLAP * sign56, geom.ARM_Y)])[0]
        end = poses['c6r2']([(lip_x6 - outer6 * (fl.LIP_W / 2.0 + fl.SLOT_BUFFER + geom.ARM_WIDTH / 2.0), geom.ISLAND_SOUTH + fl.OVERLAP)])[0]
        out_a = poses['c5r3']([(sign56, 0.0)])[0] - poses['c5r3']([(0.0, 0.0)])[0]
        out_b = poses['c6r2']([(0.0, -1.0)])[0] - poses['c6r2']([(0.0, 0.0)])[0]
        dist, _ = np.linalg.solve(np.array([out_a, -out_b]).T, end - start)
        path = np.array([start, start + dist * out_a, end])
        joints.append(({
            'kind': 'arm', 'A': 'c5r3', 'B': 'c6r2', 'h': 0.0,
            'dihedral': fl.dihedral(frames['c5r3'], frames['c6r2']),
            'path': path.tolist(), 'flat_len': float(shapely.LineString(path).length), 'wid': geom.ARM_WIDTH,
        }, geom.strip_along(path, geom.ARM_WIDTH)))

    # Solid polygons for W-E root carrier and R-column extension
    x0_r, x1_r = sorted((sgn * X_WE_L, sgn * X_WE_R))
    root_local_poly = [(x0_r, 0.0), (x1_r, 0.0), (x1_r, -ROOT_DEPTH), (x0_r, -ROOT_DEPTH)]
    root_poly = poses[ROOT].place(Polygon(root_local_poly))

    rtab_local_poly = [(-RTAB_W / 2.0, 0.0), (RTAB_W / 2.0, 0.0), (RTAB_W / 2.0, -RTAB_D), (-RTAB_W / 2.0, -RTAB_D)]
    rtab_poly = poses[RTAB].place(Polygon(rtab_local_poly))

    # Front & back clip lips
    lips = []
    def make_lip_entry(col, end, piece, x, y):
        sy = 1.0 if end == 'top' else -1.0
        w0, w1 = x - fl.LIP_W / 2.0, x + fl.LIP_W / 2.0
        i0, o0 = y - sy * fl.OVERLAP, y + sy * fl.LIP_OUT
        poly = Polygon([(w0, i0), (w1, i0), (w1, o0), (w0, o0)])
        kpoly = Polygon([(w0 - fl.LIP_KEEP, y - sy * fl.LIP_KEEP), (w1 + fl.LIP_KEEP, y - sy * fl.LIP_KEEP),
                         (w1 + fl.LIP_KEEP, y + sy * (fl.LIP_OUT + fl.LIP_KEEP)), (w0 - fl.LIP_KEEP, y + sy * (fl.LIP_OUT + fl.LIP_KEEP))])
        F = frames[piece]
        ctr = F @ np.array([x, y + sy * fl.LIP_OUT / 2.0, 0.0, 1.0])
        edg = F @ np.array([x, y + sy * fl.LIP_OUT, 0.0, 1.0])
        return {
            'col': col, 'end': end, 'key': piece, 'local': [float(x), float(y), sy],
            'flat': fl.float_points(poses[piece].place(poly).exterior.coords),
            'keep': fl.float_points(poses[piece].place(kpoly).exterior.coords),
            'centre': ctr[:3].tolist(),
            'out': (F[:3, :3] @ [0.0, sy, 0.0]).tolist(),
            'along': (F[:3, :3] @ [1.0, 0.0, 0.0]).tolist(),
            'normal': F[:3, 2].tolist(),
            'edge': edg[:3].tolist(),
        }

    for col in (c for c in geom.COLUMNS if rows[c]):
        lips.append(make_lip_entry(col, 'top', f'c{col}r{rows[col][0]}', 0.0, geom.ISLAND_NORTH))
        if col == 2:
            lips.append(make_lip_entry(2, 'bottom', ROOT, sgn * (-19.0), -ROOT_DEPTH))
        elif col == 3:
            lips.append(make_lip_entry(3, 'bottom', ROOT, 0.0, -ROOT_DEPTH))
        elif col == 4:
            lips.append(make_lip_entry(4, 'bottom', RTAB, 0.0, -RTAB_D))
        elif col == 6:
            outer6 = -(1.0 if fl.position_in(frames['c6r2'], frames[geom.ROOT_KEY])[0] > 0 else -1.0)
            lx6 = geom.island_edge(outer6) - outer6 * (fl.LIP_W / 2.0 + fl.LIP_KEEP)
            lips.append(make_lip_entry(6, 'bottom', f'c6r{rows[6][-1]}', lx6, geom.ISLAND_SOUTH))
        else:
            lips.append(make_lip_entry(col, 'bottom', f'c{col}r{rows[col][-1]}', 0.0, geom.ISLAND_SOUTH))

    islands = {k: island_of(k) for k in plates}
    lip_polys = [Polygon(l['flat']) for l in lips]
    parts = [*islands.values(), root_poly, rtab_poly, *(p for _, p in joints), *lip_polys]
    raw = unary_union(parts)
    if relief_slots:
        raw = raw.difference(unary_union(relief_slots))
    outline, outline_rings = fl.make_outline(raw)

    # Full checks
    problems = list(fl.check_outline(outline))
    joined_pairs = {frozenset((info['A'], info['B'])) for info, _ in joints}
    for a, b in itertools.combinations(islands, 2):
        if frozenset((a, b)) not in joined_pairs:
            d = islands[a].distance(islands[b])
            if d < fl.SLOT - 1e-3:
                problems.append(f'islands {a}-{b} gap {d:.2f} mm < {fl.SLOT}')
    for piece_name, piece_poly in ((ROOT, root_poly), (RTAB, rtab_poly)):
        for k, isl in islands.items():
            if piece_poly.distance(isl) < fl.SLOT - 1e-3:
                problems.append(f'{piece_name} vs island {k} gap {piece_poly.distance(isl):.2f} mm < {fl.SLOT}')
    if root_poly.distance(rtab_poly) < fl.SLOT - 1e-3:
        problems.append(f'ROOT vs RTAB gap {root_poly.distance(rtab_poly):.2f} mm < {fl.SLOT}')
    for info, jp in joints:
        for k, isl in islands.items():
            if k not in (info['A'], info['B']) and jp.distance(isl) < fl.SLOT - 1e-3:
                problems.append(f"{info['kind']} {info['A']}-{info['B']} vs island {k}: {jp.distance(isl):.2f} mm < {fl.SLOT}")
        if info.get('kappa', 0.0) > bend_limit:
            problems.append(f"{info['kind']} {info['A']}-{info['B']} bends to R={1/info['kappa']:.1f} mm < {1/bend_limit:.1f} mm")
    for lip in lips:
        kp = Polygon(lip['keep'])
        for k, isl in islands.items():
            if k != lip['key'] and kp.distance(isl) < geom.LIP_CLEARANCE:
                problems.append(f"lip {lip['key']} {lip['end']} vs island {k}: {kp.distance(isl):.2f} mm")
        for info, jp in joints:
            if lip['key'] not in (info['A'], info['B']) and kp.distance(jp) < geom.LIP_CLEARANCE:
                problems.append(f"lip {lip['key']} {lip['end']} vs {info['kind']} {info['A']}-{info['B']}: {kp.distance(jp):.2f} mm")
        for piece_name, piece_poly in ((ROOT, root_poly), (RTAB, rtab_poly)):
            if lip['key'] != piece_name and kp.distance(piece_poly) < geom.LIP_CLEARANCE:
                problems.append(f"lip {lip['key']} {lip['end']} vs {piece_name}: {kp.distance(piece_poly):.2f} mm")

    parts_xy = {
        'J1': [float(sgn * CONN_X), float(J1_Y)],
        'J2': [float(sgn * CONN_X), float(J2_Y)],
    }
    strip_doc = {
        'parent': geom.STRIP_KEY,
        'pose': poses[ROOT].tolist(),
        'poly': [list(map(float, pt)) for pt in root_local_poly],
        'parts': parts_xy,
        'x0': float(sgn * X_WE_L),
        'x1': float(sgn * X_WE_R),
        's4': float(sgn),
        'turn': (np.linalg.inv(frames[geom.STRIP_KEY]) @ T_root).tolist(),
        'yn': 0.0,
        'd': float(ROOT_DEPTH),
        'spine': [],
    }
    for cname, (cx, cy) in parts_xy.items():
        al, ac = geom.CONNECTOR_PADS[cname]
        pads = poses[ROOT].place(shapely.box(cx - al / 2.0, cy - ac / 2.0, cx + al / 2.0, cy + ac / 2.0))
        out_p = pads.difference(outline)
        inside = outline.boundary.distance(pads) if out_p.is_empty else -1.0
        if inside < geom.EDGE_GAP - 1e-3:
            problems.append(f'connector {cname} pad margin {inside:.2f} mm < {geom.EDGE_GAP}')

    novia = []
    for info, jp in joints:
        if info['kind'] == 'arm':
            bends = jp.difference(islands[info['A']]).difference(islands[info['B']])
        elif info['kind'] == 'bridge' or info.get('kappa', 0.0) > fl.BOARD_BENDS['safe']:
            bends = poses[info['strip']['key']].place(geom.strip_plan(info['strip']))
        else:
            continue
        novia.append([fl.rings(piece) for piece in shapely.get_parts(bends) if piece.area > 1e-6])

    doc = {
        'side': side,
        'z_mid': fl.Z_MID,
        'pcb_t': fl.PCB_T,
        'keys': {
            k: {'pose': poses[k].tolist(), 'M': frames[k].tolist(), 'parts': geom.PLACES}
            | ({'island': list(geom.island_outline(cut[k]).exterior.coords), 'rectangles': cut[k]} if k in cut else {})
            for k in plates
        },
        'island': list(geom.island_outline().exterior.coords),
        'outline': outline_rings,
        'joints': [info for info, _ in joints],
        'strip': strip_doc,
        'rtab': {
            'parent': 'c4r4',
            'pose': poses[RTAB].tolist(),
            'poly': [list(map(float, pt)) for pt in rtab_local_poly],
            'turn': (np.linalg.inv(frames['c4r4']) @ T_rtab).tolist(),
        },
        'lips': lips,
        'novia': novia,
        'problems': problems,
    }
    return doc, outline
