#!/usr/bin/env python3
"""3D render of an M30 mapping run: the RTAB-Map point cloud (every node's stored M30 scan placed with the final
optimised poses, from m30_room3d.py --save), ceiling cut off, coloured by height, with the robot's path.

    python render3d.py <run> --still out.png
    python render3d.py <run> --video out.mp4 [--seconds 15 --fps 24]

Needs derived/<run>_walls3d.npy (python m30_room3d.py <run> --save) and runs/<run>/rtabmap.db for the path.
Video needs imageio-ffmpeg (pip install imageio-ffmpeg)."""
import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS))
from m30_room3d import cloud  # noqa: E402

VOXEL = 0.05        # m, display downsampling
ZMAX = 2.3          # m, cut the ceiling so the room is visible from above
BG = '#101418'
ZOOM = 1.2


def load(run):
    X = np.load(WS / 'derived' / f'{run}_walls3d.npy')
    X = X[(X[:, 2] > -0.1) & (X[:, 2] < ZMAX)]
    lo, hi = np.percentile(X[:, :2], 1, axis=0) - 0.2, np.percentile(X[:, :2], 99, axis=0) + 0.2
    X = X[np.all((X[:, :2] > lo) & (X[:, :2] < hi), axis=1)]
    _, idx = np.unique(np.floor(X / VOXEL).astype(np.int32), axis=0, return_index=True)
    X = X[idx]
    _, traj = cloud(run)
    return X, traj


def scene(X, traj, title):
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
    ax = fig.add_axes([0, 0, 1, 1], projection='3d', facecolor=BG)
    sc = ax.scatter(X[:, 0], X[:, 1], X[:, 2], c=X[:, 2], cmap='viridis', vmin=0, vmax=ZMAX, s=0.6, alpha=0.95,
               linewidths=0, depthshade=False)
    ln, = ax.plot(traj[:, 0], traj[:, 1], np.full(len(traj), 0.05), color='#ff5a4e', lw=1.0, alpha=0.8)
    sc.set_clip_on(False); ln.set_clip_on(False)   # the 3D axes box is square; let the room spill past it
    lo, hi = X.min(0), X.max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(0, ZMAX)
    ax.set_box_aspect((hi[0] - lo[0], hi[1] - lo[1], ZMAX), zoom=ZOOM)
    ax.set_axis_off()
    fig.text(0.02, 0.95, title, color='#e8eaed', fontsize=15, ha='left', va='top')
    fig.text(0.02, 0.905, 'Lumotive M30 on a TurtleBot 4, default settings: 3D map, ceiling removed, colour = height; '
             'red = robot path', color='#9aa0a6', fontsize=10, ha='left', va='top')
    return fig, ax


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('run'); ap.add_argument('--still'); ap.add_argument('--video')
    ap.add_argument('--seconds', type=float, default=15); ap.add_argument('--fps', type=int, default=24)
    ap.add_argument('--title', default='The lab in 3D, mapped by one programmable LiDAR')
    a = ap.parse_args()
    X, traj = load(a.run)
    print(f'{a.run}: {len(X)} points after {VOXEL * 100:.0f} cm voxels, z < {ZMAX} m', flush=True)
    fig, ax = scene(X, traj, a.title)
    if a.still:
        ax.view_init(elev=38, azim=-60, roll=0)
        fig.savefig(a.still, facecolor=BG); print('wrote', a.still)
    if a.video:
        import imageio.v2 as imageio
        n = int(a.seconds * a.fps)
        with imageio.get_writer(a.video, fps=a.fps, codec='libx264', quality=8, macro_block_size=8) as w:
            for i in range(n):
                t = i / n
                ax.view_init(elev=55 - 25 * np.sin(np.pi * t), azim=-100 + 140 * t, roll=0)
                fig.canvas.draw()
                w.append_data(np.asarray(fig.canvas.buffer_rgba())[:, :, :3])
                if i % 24 == 0:
                    print(f'frame {i}/{n}', flush=True)
        print('wrote', a.video)
