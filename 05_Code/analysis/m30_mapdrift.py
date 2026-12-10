#!/usr/bin/env python3
"""Long-route mapping runs: the SLAM correction (map->odom) over time, final return-to-X error, and for D runs the
config switch times. Usage: python3 m30_mapdrift.py <run>... [--plot out.png]"""
import argparse, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from bagread import messages, Poses  # noqa: E402


def track(run):
    P = Poses(); T, M, O = [], [], []
    for _, m, t in messages(str(HERE / 'runs' / run / 'bag'), {'/tf'}):
        P.feed(m)
        if P.map is not None:
            T.append(t); M.append(P.map); O.append(P.odom)
    return np.array(T), np.array(M), np.array(O)


def switches(run):
    f = HERE / 'runs' / run / 'configs.log'
    out = []
    if f.exists():
        for ln in open(f):
            q = ln.split()
            if len(q) >= 3 and not ln.startswith('#'):
                try:
                    out.append((float(q[1]), q[2]))
                except ValueError:
                    pass
    return out


def cfg_at_t(sw, t):
    c = 'A'
    for ts, name in sw:
        if ts + 1.2 <= t:
            c = name
    return c


ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--plot'); a = ap.parse_args()
res = {}
for r in a.runs:
    T, M, O = track(r)
    corr = np.hypot(*(M[:, :2] - O[:, :2] - (M[0, :2] - O[0, :2])).T)   # how far SLAM has moved the robot off odometry
    path = np.r_[0, np.cumsum(np.hypot(*np.diff(O[:, :2], axis=0).T))]
    err_m = math.dist(M[0, :2], M[-1, :2]) * 100
    err_o = math.dist(O[0, :2], O[-1, :2]) * 100
    sw = switches(r)
    near = 0.0
    if sw:
        seq = [(t, c) for t, c in sw if T[0] <= t <= T[-1]]
        for (t0, c), (t1, _) in zip(seq, seq[1:] + [(T[-1], None)]):
            near += (t1 - t0) if c == 'D_NEAR' else 0
    res[r] = (T, M, O, path, sw)
    # largest single-step jump in the map pose (graph re-optimisations)
    jump = np.hypot(*np.diff(M[:, :2] - O[:, :2], axis=0).T)
    big = np.flatnonzero(jump > 0.05)
    print(f'{r:26s} path {path[-1]:5.1f} m  return SLAM {err_m:5.1f} cm  odom {err_o:5.1f} cm  '
          f'max SLAM correction {corr.max()*100:5.1f} cm  corrections >5 cm: {len(big)}'
          + (f'  switches {len(sw)}  near {100*near/(T[-1]-T[0]):.0f}%' if sw else ''))
    for i in big:
        print(f'    t+{T[i+1]-T[0]:6.1f}s ({cfg_at_t(sw, T[i+1])}) at path {path[i+1]:5.1f} m: map pose jumped {jump[i]*100:5.1f} cm')
if a.plot:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 6))
    for r, (T, M, O, path, sw) in res.items():
        l, = ax[0].plot(M[:, 0], M[:, 1], lw=1, label=r)
        ax[0].plot(M[-1, 0], M[-1, 1], 'o', color=l.get_color())
        c = np.hypot(*(M[:, :2] - O[:, :2] - (M[0, :2] - O[0, :2])).T) * 100
        ax[1].plot(path, c, color=l.get_color(), label=r)
    ax[0].plot(0, 0, 'kx', ms=12, mew=2); ax[0].set_aspect('equal'); ax[0].grid(alpha=.3); ax[0].legend(fontsize=8)
    ax[0].set_title('SLAM trajectory (map frame), dot = end, X = start')
    ax[1].set_xlabel('distance driven (m)'); ax[1].set_ylabel('SLAM correction vs wheel odometry (cm)'); ax[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(a.plot, dpi=80)
