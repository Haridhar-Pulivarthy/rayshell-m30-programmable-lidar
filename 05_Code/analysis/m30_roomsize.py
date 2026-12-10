#!/usr/bin/env python3
"""FlexLab room size from a saved 2D map (map.pgm/yaml) vs the tape (LAB_MEASUREMENTS.md):
  E = TV wall -> vent wall (828.8 cm), measured along the sliding-door side
  D = sliding-door wall -> far right wall (933.2 cm), measured across the straight part of the right wall
Method: free-space component of the room containing the start X; map rotated so the walls are axis-aligned
(best angle = sharpest row/column histograms of the room's edge cells); per row (or column) the room's inner
wall surface = outermost free cell + half a cell; robust line per wall (median), and the wall's straightness =
robust s.d. of the per-row positions after removing a straight-line fit.
    python3 m30_roomsize.py <run>... [--plot out.png]"""
import argparse, math
from pathlib import Path
import numpy as np
from scipy import ndimage as ndi
HERE = Path(__file__).resolve().parent
TAPE_E, TAPE_D = 828.8, 933.2


def load(run):
    d = HERE / 'runs' / run
    meta = dict(l.split(':', 1) for l in open(d / 'map.yaml') if ':' in l)
    res = float(meta['resolution']); ox, oy = [float(v) for v in meta['origin'].strip(' []\n').split(',')[:2]]
    f = open(d / 'map.pgm', 'rb'); f.readline(); w, h = map(int, f.readline().split()); f.readline()
    img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    return img, res, (int(round(-ox / res)), int(round(h - 1 + oy / res)))   # start X pixel (col, row)


def room(img, start):
    free = img >= 250
    lab, _ = ndi.label(free)
    r = lab == lab[start[1], start[0]]
    return ndi.binary_fill_holes(ndi.binary_closing(r, iterations=2))


def rotate(mask, ang):
    return ndi.rotate(mask.astype(float), ang, reshape=True, order=1) > 0.5


def sharp(mask):
    e = mask & ~ndi.binary_erosion(mask)
    return (np.bincount(np.nonzero(e)[0]) ** 2).sum() + (np.bincount(np.nonzero(e)[1]) ** 2).sum()


def rs(v):
    return (np.percentile(v, 84) - np.percentile(v, 16)) / 2


def edges(R, axis, lo, hi, side):
    """per line (rows if axis=0) in fraction band lo..hi of the room's extent, the outermost room cell on `side`"""
    rows = np.flatnonzero(R.any(1)) if axis == 0 else np.flatnonzero(R.any(0))
    a, b = rows[0], rows[-1]
    sel = range(int(a + lo * (b - a)), int(a + hi * (b - a)))
    out = []
    for i in sel:
        line = R[i] if axis == 0 else R[:, i]
        j = np.flatnonzero(line)
        if len(j):
            out.append((i, j[0] - 0.5 if side == 'min' else j[-1] + 0.5))
    return np.array(out)


def wall(E):
    i, p = E[:, 0], E[:, 1]
    med = np.median(p); k = np.abs(p - med) < 6       # drop rays through glass / doors (> 0.3 m off)
    c = np.polyfit(i[k], p[k], 1)
    return np.median(p[k]), rs(p[k] - np.polyval(c, i[k])), 100 * (1 - k.mean())


ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--plot'); a = ap.parse_args()
print(f"{'run':26s} {'rot':>5s} {'E cm':>6s} {'(tape 828.8)':>12s} {'D cm':>6s} {'(tape 933.2)':>12s} "
      f"{'wall waviness cm: left right top bottom':>40s} {'rays%':>6s}")
figs = []
for run in a.runs:
    img, res, st = load(run)
    R0 = room(img, st)
    angs = np.arange(-6, 6.01, 0.25)
    sc = [sharp(rotate(R0, t)) for t in angs]
    t0 = angs[int(np.argmax(sc))]
    angs = np.arange(t0 - 0.3, t0 + 0.31, 0.05)
    ang = angs[int(np.argmax([sharp(rotate(R0, t)) for t in angs]))]
    R = rotate(R0, ang)
    # E along the door side: columns in the left 10-45 % of the room; D across rows 70-95 % (straight right wall)
    top, bot = edges(R, 1, 0.10, 0.45, 'min'), edges(R, 1, 0.10, 0.45, 'max')
    left, right = edges(R, 0, 0.70, 0.95, 'min'), edges(R, 0, 0.70, 0.95, 'max')
    W = {k: wall(v) for k, v in dict(left=left, right=right, top=top, bot=bot).items()}
    E = (W['bot'][0] - W['top'][0]) * res * 100
    D = (W['right'][0] - W['left'][0]) * res * 100
    rays = np.mean([W[k][2] for k in W])
    print(f"{run:26s} {ang:+5.2f} {E:6.1f} {E-TAPE_E:+11.1f}  {D:6.1f} {D-TAPE_D:+11.1f}  "
          f"{W['left'][1]*res*100:9.1f} {W['right'][1]*res*100:5.1f} {W['top'][1]*res*100:5.1f} {W['bot'][1]*res*100:6.1f} {rays:6.0f}")
    figs.append((run, R, rotate(img < 50, ang), W, top, bot, left, right, E, D))
if a.plot:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(figs), figsize=(5.5 * len(figs), 5.5))
    for ax, (run, R, occ, W, top, bot, left, right, E, D) in zip(np.atleast_1d(axs), figs):
        ax.imshow(np.where(occ, 0, np.where(R, 1, 0.6)), cmap='gray', vmin=0, vmax=1)
        for e, c in ((top, 'r'), (bot, 'r')):
            ax.plot(e[:, 0], e[:, 1], '.', ms=2, color=c)
        for e, c in ((left, 'b'), (right, 'b')):
            ax.plot(e[:, 1], e[:, 0], '.', ms=2, color=c)
        ax.axhline(W['top'][0], color='r', lw=.6); ax.axhline(W['bot'][0], color='r', lw=.6)
        ax.axvline(W['left'][0], color='b', lw=.6); ax.axvline(W['right'][0], color='b', lw=.6)
        ax.set_title(f"{run}\nE {E:.0f} cm (tape 829), D {D:.0f} cm (tape 933)", fontsize=9)
        ys, xs = np.nonzero(R); ax.set_xlim(xs.min() - 30, xs.max() + 30); ax.set_ylim(ys.max() + 30, ys.min() - 30)
    fig.tight_layout(); fig.savefig(a.plot, dpi=80)
