#!/usr/bin/env python3
"""3D wall map of a mapping run from its rtabmap.db: every node's stored M30 scan cloud (10 cm voxels, with
normals) placed with RTAB-Map's final optimised poses; then a height slice above the furniture shows the bare walls.
    python3 m30_room3d.py <run>... [--zlo 1.6 --zhi 2.4] [--plot out.png] [--save]   (--save: runs/<run>/walls3d.npy)"""
import argparse, sqlite3, struct, zlib
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent


def mat(b, dt):
    r, c, t = struct.unpack('3i', b[-12:])
    return np.frombuffer(zlib.decompress(b[:-12]), dt)


def cloud(run):
    db = sqlite3.connect(f'file:{HERE / "runs" / run / "rtabmap.db"}?mode=ro', uri=True)
    ids, P = db.execute('select opt_ids, opt_poses from Admin').fetchone()
    ids = mat(ids, np.int32); P = mat(P, np.float32).reshape(-1, 3, 4)
    pose = dict(zip(ids.tolist(), P))
    out = []
    for i, s, si in db.execute('select id, scan, scan_info from Data where scan is not null'):
        if i not in pose:
            continue
        info = np.frombuffer(si, np.float32)
        L = info[-12:].reshape(3, 4)                      # local transform (base -> sensor-ish), here z = 0.345
        pts = mat(s, np.float32).reshape(-1, 6)[:, :3]
        pts = pts @ L[:, :3].T + L[:, 3]
        T = pose[i]
        out.append(pts @ T[:, :3].T + T[:, 3])
    return np.vstack(out), np.array([pose[i][:, 3] for i in ids])


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--zlo', type=float, default=1.6)
    ap.add_argument('--zhi', type=float, default=2.4); ap.add_argument('--plot'); ap.add_argument('--save', action='store_true')
    a = ap.parse_args()
    res = []
    for r in a.runs:
        X, traj = cloud(r)
        print(f'{r}: {len(X)} points, z range {np.percentile(X[:,2],1):.2f}..{np.percentile(X[:,2],99):.2f} m')
        if a.save:
            (HERE / 'derived').mkdir(exist_ok=True); np.save(HERE / 'derived' / f'{r}_walls3d.npy', X)
        res.append((r, X, traj))
    if a.plot:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, len(res), figsize=(6 * len(res), 6))
        for ax, (r, X, traj) in zip(np.atleast_1d(axs), res):
            k = (X[:, 2] > a.zlo) & (X[:, 2] < a.zhi)
            ax.scatter(X[k, 0], X[k, 1], s=0.3, c='k', alpha=0.4)
            ax.plot(traj[:, 0], traj[:, 1], 'r-', lw=0.6)
            ax.set_aspect('equal'); ax.set_xlim(-3, 11); ax.set_ylim(-10, 3); ax.grid(alpha=.3)
            ax.set_title(f'{r}: points {a.zlo}-{a.zhi} m above floor', fontsize=9)
        fig.tight_layout(); fig.savefig(a.plot, dpi=80)
