#!/usr/bin/env python3
"""Day 3 low-obstacle approach (robot drives 12.4 m straight at a row of low objects 2 m in front of the cement wall).
Per frame (all virtual-sensor clouds of the frame merged), per object:
    pts      points on the object (in its lateral window, above the floor, within its depth window)
    seen     pts >= MINPTS
    rng      object front = 10th percentile of forward x of its points; err = rng - true distance (mm)
True distance: tape at the end (M30 face -> black-box face, --end m) + wheel-odometry path still to go.
Control windows (no object, |y| ~ 0.95 m) give the floor false-positive rate per config.
Detection range per config/object: farthest 0.5 m bin from which every closer bin has seen >= 80 % of frames.
    python m30_lowobj_1209.py <run>:<end_m> ... [--csv out.csv] [--plot out.png]"""
import argparse, math, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from m30_compare import decode  # noqa: E402
TS = get_typestore(Stores.ROS2_JAZZY)
H = 0.345
# robot's view, + = left. Lateral = centre-to-centre 1 ft; heights approximate (top of object)
OBJ = {'bottle': (0.61, 0.30), 'kleenex': (0.305, 0.18), 'blackbox': (0.0, 0.11), 'shoe': (-0.305, 0.10),
       'powerbank': (-0.61, 0.025), 'ctrlL': (0.95, 0.30), 'ctrlR': (-0.95, 0.30)}
L_SENSOR = 0.13     # M30 ahead of base_link (nominal; only matters through heading changes)
HALFW = 0.12          # lateral half-window per object (objects 0.305 apart)
HMIN = 0.02          # above the floor plane
MINPTS = 2
BINS = np.arange(0.25, 13.76, 0.5)


def cfg_of(run):
    return run.split('_')[-1]


def load(run, end_m):
    d = HERE / 'runs' / run / 'pi_bag'
    frames, odom = {}, []
    with AnyReader([d], default_typestore=TS) as r:
        cs = [c for c in r.connections if 'pointcloud' in c.topic or c.topic == '/odom']
        for c, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/odom':
                p = m.pose.pose; q = p.orientation
                odom.append((t / 1e9, p.position.x, p.position.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)))
                continue
            P, _ = decode(m)
            P = P.reshape(-1, 3); P = P[np.isfinite(P[:, 0])]
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            vs = c.topic.split('_')[-2]                 # pointcloud_<vs>_0
            frames.setdefault(vs, []).append((st, t / 1e9, P))
    O = np.array(odom)
    s = np.r_[0, np.cumsum(np.hypot(np.diff(O[:, 1]), np.diff(O[:, 2])))]
    # the drive = the long move; ignore a nudge before it: start of drive = last time speed went from 0 to > 0
    v = np.r_[0, np.diff(s) / np.maximum(np.diff(O[:, 0]), 1e-3)]
    moving = v > 0.03
    seg = np.split(np.flatnonzero(moving), np.flatnonzero(np.diff(np.flatnonzero(moving)) > 50) + 1)
    seg = max(seg, key=lambda g: s[g[-1]] - s[g[0]])
    t0, t1 = O[seg[0], 0], O[seg[-1], 0]
    s_end = s[seg[-1]]
    # merge bands into frames by sensor stamp (VS of one frame are within ~0.15 s)
    base = frames['0']
    other = [frames[k] for k in sorted(frames) if k != '0']
    out = []
    for st, tb, P in base:
        parts = [P]
        for F in other:
            ts = np.array([f[0] for f in F]) if F else np.array([])
            if len(ts):
                j = int(np.argmin(np.abs(ts - st)))
                if abs(ts[j] - st) < 0.25:
                    parts.append(F[j][2])
        out.append(dict(t=tb, P=np.vstack(parts), phase='drive' if t0 <= tb <= t1 else ('before' if tb < t0 else 'after')))
    # poses in the start frame (base at t0, x along the start heading); sensor = base + L ahead
    U = np.unwrap(O[:, 3]); i0 = int(np.searchsorted(O[:, 0], t0))
    x0, y0, a0 = O[i0, 1], O[i0, 2], U[i0]
    c, sn = math.cos(-a0), math.sin(-a0)
    for f in out:
        bx, by = np.interp(f['t'], O[:, 0], O[:, 1]) - x0, np.interp(f['t'], O[:, 0], O[:, 2]) - y0
        yaw = np.interp(f['t'], O[:, 0], U) - a0
        X, Y = c * bx - sn * by, sn * bx + c * by
        f['pose'] = (X + L_SENSOR * math.cos(yaw), Y + L_SENSOR * math.sin(yaw), yaw)
    # the row line (x = D in the start frame): the sensor ended end_m in front of it, measured straight ahead
    xe, ye, ae = [f for f in out if f['phase'] != 'before'][-1]['pose'] if any(f['phase'] == 'after' for f in out) \
        else [f for f in out if f['phase'] == 'drive'][-1]['pose']
    D = xe + end_m * math.cos(ae)
    return out, D, O, (t0, t1)


def floor_fit(P):
    """plane z = a x + b y + c from low points well off the objects (|y| 1.2-3 m or x < 2 m)"""
    k = (P[:, 2] + H < 0.08) & (P[:, 0] > 0.5) & (P[:, 0] < 6)
    Q = P[k]
    if len(Q) < 200:
        return np.array([0, 0, -H])
    A = np.c_[Q[:, 0], Q[:, 1], np.ones(len(Q))]
    c = np.linalg.lstsq(A, Q[:, 2], rcond=None)[0]
    for _ in range(2):
        r = Q[:, 2] - A @ c
        g = np.abs(r) < 0.02
        c = np.linalg.lstsq(A[g], Q[g, 2], rcond=None)[0]
    return c


def obj_in_sensor(fr, D, yoff, y):
    sx, sy, yaw = fr['pose']
    dx, dy = D - sx, (y + yoff) - sy
    return dx * math.cos(-yaw) - dy * math.sin(-yaw), dx * math.sin(-yaw) + dy * math.cos(-yaw)


ROW_TO_WALL = 2.0


def wall_D(fr, D, plane):
    """row position from the wall seen in this frame (start-frame x of the row = sensor x + wall distance - 2 m)"""
    P = fr['P']; sx, sy, yaw = fr['pose']
    h = P[:, 2] - (plane[0] * P[:, 0] + plane[1] * P[:, 1] + plane[2])
    # points in the start frame
    X = sx + P[:, 0] * math.cos(yaw) - P[:, 1] * math.sin(yaw)
    Y = sy + P[:, 0] * math.sin(yaw) + P[:, 1] * math.cos(yaw)
    k = (h > 0.5) & (h < 2.0) & (np.abs(Y) < 1.0) & (np.abs(X - (D + ROW_TO_WALL)) < 0.6)
    if k.sum() < 15:
        return np.nan
    return float(np.median(X[k])) - ROW_TO_WALL


def per_frame(fr, D, yoff, plane):
    """detection in row coordinates (u = along the start heading relative to the row line, w = lateral), heights relative
    to the LOCAL floor in front of the row in this frame (the carpet isn't flat enough for one plane out to 13 m)"""
    P = fr['P']; sx, sy, yaw = fr['pose']
    h = P[:, 2] - (plane[0] * P[:, 0] + plane[1] * P[:, 1] + plane[2])
    u = sx + P[:, 0] * math.cos(yaw) - P[:, 1] * math.sin(yaw) - D
    w = sy + P[:, 0] * math.sin(yaw) + P[:, 1] * math.cos(yaw) - yoff
    fl = (u > -1.2) & (u < -0.25) & (np.abs(w) < 1.2) & (np.abs(h) < 0.06)
    h0 = float(np.median(h[fl])) if fl.sum() >= 5 else 0.0
    hl = h - h0
    res = {}
    for name, (y, ht) in OBJ.items():
        ox, oy = obj_in_sensor(fr, D, yoff, y)
        k = (np.abs(w - y) < HALFW) & (u > -0.12) & (u < 0.35) & (hl > HMIN) & (hl < ht + 0.08)
        n = int(k.sum())
        res[name] = (n, float(np.percentile(P[k, 0], 10)) if n else np.nan, ox)
    return res


def lateral_offset(frs, D, plane):
    """row's lateral offset in the start frame, from the bottle: the only object taller than 0.2 m. Median lateral
    position of points 0.2-0.33 m up on the row line (frames 1.5-6 m from the row, |w| < 1 m) minus its nominal +0.61 m"""
    W = []
    for f in [f for f in frs if f['phase'] == 'drive' and 1.5 < D - f['pose'][0] < 6][::2]:
        P = f['P']; sx, sy, yaw = f['pose']
        h = P[:, 2] - (plane[0] * P[:, 0] + plane[1] * P[:, 1] + plane[2])
        u = sx + P[:, 0] * math.cos(yaw) - P[:, 1] * math.sin(yaw) - D
        w = sy + P[:, 0] * math.sin(yaw) + P[:, 1] * math.cos(yaw)
        k = (h > 0.2) & (h < 0.33) & (u > -0.15) & (u < 0.4) & (np.abs(w) < 1.1)
        W.append(w[k])
    W = np.concatenate(W)
    if len(W) < 20:
        return 0.0
    # the bottle is the densest cluster: mode of a 2 cm histogram, then median around it
    hst, e = np.histogram(W, bins=np.arange(-1.1, 1.101, 0.02))
    m = e[np.argmax(hst)] + 0.01
    return float(np.median(W[np.abs(W - m) < 0.08])) - OBJ['bottle'][0]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--csv'); ap.add_argument('--plot')
    ap.add_argument('--heights', help='object heights in m for this set of runs, e.g. bottle=0.349,shoe=0.165 '
                                      '(12-09 d4_lo objects differ from d3_lo; see runs/d4_lo_objects.md)')
    a = ap.parse_args()
    for kv in (a.heights.split(',') if a.heights else []):
        name, ht = kv.split('='); OBJ[name] = (OBJ[name][0], float(ht))
    rows = []
    for spec in a.runs:
        run, end_m = spec.split(':'); end_m = float(end_m)
        frs, D, O, (t0, t1) = load(run, end_m)
        still = [f for f in frs if f['phase'] == 'before'][-30:] or frs[:30]
        plane = floor_fit(np.vstack([f['P'] for f in still]))
        # distance truth from the wall: per-frame row position, smoothed (running median) and used where available
        dr = [f for f in frs if f['phase'] == 'drive']
        Dw = np.array([wall_D(f, D, plane) for f in dr])
        ok = np.isfinite(Dw)
        odo_scale = np.nan
        if ok.sum() > 20:
            sx = np.array([f['pose'][0] for f in dr])
            # odometry says the row is at D; the wall says D_w(sx). Fit D_w = D + k*(sx_end - sx) -> scale error k
            b = np.polyfit(sx[ok][-1] - sx[ok], Dw[ok] - D, 1)
            odo_scale = b[0]
            for f in dr:
                f['pose'] = (f['pose'][0] - b[0] * (sx[-1] - f['pose'][0]) * 0 , f['pose'][1], f['pose'][2])
            # simplest consistent fix: rescale the distance travelled so the far end agrees with the wall
            for f, x in zip(dr, sx):
                f['pose'] = (D - (D - x) * (1 + b[0]) - b[1] * 0, f['pose'][1], f['pose'][2])
        yoff = lateral_offset(frs, D, plane)
        cfg = cfg_of(run)
        n_dr = 0
        for f in frs:
            if f['phase'] != 'drive':
                continue
            n_dr += 1
            for name, (n, rg, ox) in per_frame(f, D, yoff, plane).items():
                rows.append(dict(run=run, cfg=cfg, t=f['t'], true=ox, obj=name, pts=n, rng=rg,
                                 err=(rg - ox) * 1e3 if n else np.nan))
        hz = n_dr / (t1 - t0)
        fin = [f for f in frs if f['phase'] == 'drive'][-1]['pose']
        print(f'{run}: {n_dr} frames driving ({hz:.1f} Hz), row {D:.2f} m from start, end lateral {fin[1]:+.2f} m '
              f'heading {math.degrees(fin[2]):+.1f} deg, row offset {yoff:+.2f} m, floor pitch {math.degrees(math.atan(plane[0])):+.2f} deg, '
              f'sensor {-plane[2]:.3f} m up, odometry vs wall {odo_scale*100:+.1f} %', flush=True)
    R = rows
    cfgs = sorted({r['cfg'] for r in R}, key=['FAR', 'A', 'LOWFINE', 'LOWFOCUS3'].index if all(c in ['FAR', 'A', 'LOWFINE', 'LOWFOCUS3'] for c in {r['cfg'] for r in R}) else None)
    print(f"\ndetection range (farthest distance from which the object is seen in >= 80 % of frames all the way in), m")
    print(f"{'object':10s} " + ' '.join(f'{c:>7s}' for c in cfgs))
    for name in OBJ:
        line = []
        for c in cfgs:
            v = [r for r in R if r['cfg'] == c and r['obj'] == name]
            T = np.array([r['true'] for r in v]); S = np.array([r['pts'] >= MINPTS for r in v])
            best = np.nan
            for lo in BINS[:-1]:
                k = (T >= lo) & (T < lo + 0.5)
                if k.sum() < 3:
                    continue
                if S[k].mean() >= 0.8:
                    best = lo + 0.5
                else:
                    break
            line.append(best)
        print(f"{name:10s} " + ' '.join(f'{x:7.1f}' for x in line))
    print(f"\nblack box range error vs true distance (median, mm) / points per frame")
    edges = [0.3, 0.5, 0.7, 1.0, 1.5, 2, 3, 4, 6, 8, 10, 13.5]
    print(f"{'true m':10s} " + ' '.join(f'{c:>14s}' for c in cfgs))
    for lo, hi in zip(edges, edges[1:]):
        cells = []
        for c in cfgs:
            v = [r for r in R if r['cfg'] == c and r['obj'] == 'blackbox' and lo <= r['true'] < hi]
            e = [r['err'] for r in v if np.isfinite(r['err'])]
            cells.append(f"{np.median(e):+7.0f} / {np.mean([r['pts'] for r in v]):5.0f}" if len(e) >= 3 else '      -       ')
        print(f"{lo:4.1f}-{hi:<5.1f} " + ' '.join(f'{x:>14s}' for x in cells))
    if a.csv:
        import csv
        with open(a.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(R[0])); w.writeheader(); w.writerows(R)
    if a.plot:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        names = [n for n in OBJ if not n.startswith('ctrl')]
        fig, axs = plt.subplots(1, len(names), figsize=(4 * len(names), 4), sharey=True)
        col = {'FAR': '#2ca02c', 'A': '#d62728', 'LOWFINE': '#1f77b4', 'LOWFOCUS3': '#9467bd', 'LFSTEP': '#8c564b'}
        for ax, name in zip(axs, names):
            for c in cfgs:
                v = [r for r in R if r['cfg'] == c and r['obj'] == name]
                T = np.array([r['true'] for r in v]); S = np.array([r['pts'] >= MINPTS for r in v], float)
                mid = BINS[:-1] + 0.25
                y = [S[(T >= lo) & (T < lo + 0.5)].mean() * 100 if ((T >= lo) & (T < lo + 0.5)).sum() >= 3 else np.nan for lo in BINS[:-1]]
                ax.plot(mid, y, '-o', ms=3, color=col.get(c, 'k'), label=c)
            ax.set_title(f'{name} ({OBJ[name][1]*100:.0f} cm)'); ax.set_xlabel('distance to object (m)'); ax.grid(alpha=.3)
        axs[0].set_ylabel('frames with the object seen (%)'); axs[0].legend()
        fig.tight_layout(); fig.savefig(a.plot, dpi=80)


if __name__ == '__main__':
    main()
