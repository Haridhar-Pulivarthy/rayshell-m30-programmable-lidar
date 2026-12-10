#!/usr/bin/env python3
"""Room size from the 3D wall slice (m30_room3d.py --save first). Walls fitted as lines on points 1.6-2.4 m up.
  left  = sliding-door wall   (x ~ -0.6),  y -6.5..-1      right = far right wall (x ~ 8.8),  y -7.5..-4.8
  top   = TV wall face        (y ~ +0.5),  x  0.5..4.5, 2.4-3.2 m up         bottom = vent wall     (y ~ -7.9), x  0.5..7.5
Per wall: strip +-0.5 m around a first guess -> line fit -> inner face = 25th/75th percentile of the
perpendicular offsets on the room side (10 cm voxels: the face, not the voxel centres) ; thickness = p84-p16.
D = right - left (along the room's x), E = top - bottom; plus the angle between opposite walls (map bending)."""
import sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
TAPE = dict(E=828.8, D=933.2)
WALLS = dict(left=('x', -0.6, (-6.5, -1.0), +1), right=('x', 8.8, (-7.5, -4.8), -1),
             top=('y', 0.5, (0.5, 4.5), -1), bottom=('y', -7.9, (0.5, 7.5), +1))


def fit(X, axis, guess, span, inward):
    u = X[:, 0] if axis == 'x' else X[:, 1]      # across the wall
    v = X[:, 1] if axis == 'x' else X[:, 0]      # along the wall
    k = (np.abs(u - guess) < 0.5) & (v > span[0]) & (v < span[1])
    for w in (0.5, 0.25, 0.15):
        c = np.polyfit(v[k], u[k], 1)
        r = u - np.polyval(c, v)
        k = (np.abs(r) < w) & (v > span[0]) & (v < span[1])
    r = r[k]
    face = np.percentile(r, 75 if inward > 0 else 25)   # room-side face
    mid = np.mean(span)
    return np.polyval(c, mid) + face, np.degrees(np.arctan(c[0])), (np.percentile(r, 84) - np.percentile(r, 16)) / 2, k.sum()


print(f"{'run':24s} {'D cm':>6s} {'vs tape':>7s} {'E cm':>6s} {'vs tape':>7s} | {'L/R angle':>9s} {'T/B angle':>9s} {'corner':>7s} | thickness cm L R T B")
for run in sys.argv[1:]:
    X = np.load(HERE / 'derived' / f'{run}_walls3d.npy')
    # TV wall: the screens sit in a recess (face y ~ 1.0 at 0.8-2.4 m up); the wall face proper (y ~ 0.5) is
    # clear at 2.4-3.2 m. Other walls: 1.6-2.4 m (above desks and cabinets).
    Xall = X
    X = X[(X[:, 2] > 1.6) & (X[:, 2] < 2.4)]
    Xtv = Xall[(Xall[:, 2] > 2.4) & (Xall[:, 2] < 3.2)]
    # align: rotate the cloud so the left wall is exactly along y (one rotation for the whole map)
    _, a, _, _ = fit(X, *WALLS['left'])
    t = np.radians(a); R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
    X = np.c_[X[:, :2] @ R.T, X[:, 2]]
    Xtv = np.c_[Xtv[:, :2] @ R.T, Xtv[:, 2]]
    F = {w: fit(Xtv if w == 'top' else X, *WALLS[w]) for w in WALLS}
    D = (F['right'][0] - F['left'][0]) * 100
    E = (F['top'][0] - F['bottom'][0]) * 100
    print(f"{run:24s} {D:6.1f} {D-TAPE['D']:+7.1f} {E:6.1f} {E-TAPE['E']:+7.1f} | "
          f"{F['right'][1]-F['left'][1]:+8.2f}° {F['top'][1]-F['bottom'][1]:+8.2f}° {90+F['top'][1]-F['left'][1]:6.2f}° | "
          + ' '.join(f"{F[w][2]*100:4.1f}" for w in WALLS))
