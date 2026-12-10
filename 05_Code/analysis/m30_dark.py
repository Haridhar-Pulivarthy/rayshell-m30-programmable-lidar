#!/usr/bin/env python3
"""Day 3 dark/thin targets (robot parked; blackboard centred + black office-chair column ~2.5 cm wide beside it),
per config window of a sweep (first 2 s after each send dropped):
  3D cloud (Pi bag)
    board_fill %   of the pixels that look at the blackboard (direction box from the scene), share returning a point
                   on the board, averaged over frames
    board_m        median range of board points (forward x);  board_sd_mm  median per-pixel range s.d. over time
    col_pts        points on the chair column per frame (0.25-0.6 m above the floor, beside the board)
    col_seen %     frames with >= 2 column points
  2D navigation scan (/m30/scan, laptop bag: 0.2-0.7 m band, 0.5 deg bins)
    scan_board     beams hitting the board per scan, out of the beams that point at it
    scan_col %     scans with a beam on the chair column
    python m30_dark.py"""
import sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from m30_compare import CLOUD, decode  # noqa: E402
TS = get_typestore(Stores.ROS2_JAZZY)
H = 0.345
BOARD_Y, BOARD_H = (-0.42, 0.27), (0.08, 0.70)        # inner part of the board (edges trimmed) in y and height
COL_Y, COL_H = (0.45, 0.85), (0.25, 0.60)
RUNS = {'d3_dt_1p5m': 1.45, 'd3_dt_4p5m': 4.45}


def windows(run):
    W = []
    for ln in open(HERE / 'runs' / run / 'configs.log'):
        f = ln.split()
        if f and f[0] in ('round', 'end'):
            f = f[2:] if f[0] == 'round' else f[1:]
            W.append((float(f[1]), f[2]))
    return [(c, t0 + 2.0, t1) for (t0, c), (t1, _) in zip(W, W[1:])]


def fill_nan(a):
    """fill never-valid pixel angles from row neighbours"""
    out = a.copy()
    for r in out:
        ok = np.isfinite(r)
        if ok.sum() >= 2:
            r[~ok] = np.interp(np.flatnonzero(~ok), np.flatnonzero(ok), r[ok])
    return out


def cloud(run, d, c, t0, t1):
    R, X, Y, Z = [], [], [], []
    with AnyReader([HERE / 'runs' / run / 'pi_bag'], default_typestore=TS) as r:
        cs = [k for k in r.connections if k.topic == CLOUD]
        for k, t, raw in r.messages(connections=cs, start=int(t0 * 1e9), stop=int(t1 * 1e9)):
            P, _ = decode(r.deserialize(raw, k.msgtype))
            X.append(P[..., 0]); Y.append(P[..., 1]); Z.append(P[..., 2])
    shp = max({x.shape for x in X}, key=[x.shape for x in X].count)
    keep = [i for i, x in enumerate(X) if x.shape == shp]
    X, Y, Z = (np.array([v[i] for i in keep]) for v in (X, Y, Z))
    rng = np.sqrt(X ** 2 + Y ** 2 + Z ** 2)
    with np.errstate(invalid='ignore'):
        az = fill_nan(np.nanmedian(np.arctan2(Y, X), 0))
        el = fill_nan(np.nanmedian(np.arctan2(Z, np.hypot(X, Y)), 0))
        # pixels that look at the inner board (board plane at x = d)
        py, pz = d * np.tan(az), d * np.tan(el) / np.cos(az) + H
        look = (py > BOARD_Y[0]) & (py < BOARD_Y[1]) & (pz > BOARD_H[0]) & (pz < BOARD_H[1])
        on = (np.abs(X - d) < 0.25) & look
        h = Z + H
        col = (Y > COL_Y[0]) & (Y < COL_Y[1]) & (h > COL_H[0]) & (h < COL_H[1]) & (np.abs(X - d) < 0.4)
        sd = np.nanstd(np.where(on, rng, np.nan), 0)
        steady = on.mean(0) > 0.8
    ncol = col.reshape(len(X), -1).sum(1)
    return dict(frames=len(X), px=int(look.sum()), board_fill=100 * on[:, look].mean(),
                board_m=np.nanmedian(np.where(on, X, np.nan)),
                board_sd_mm=np.nanmedian(sd[steady]) * 1e3 if steady.any() else np.nan,
                col_pts=ncol.mean(), col_seen=100 * np.mean(ncol >= 2))


def scan(run, d, t0, t1):
    nb, nbeam, sc = [], [], []
    with AnyReader([HERE / 'runs' / run / 'bag'], default_typestore=TS) as r:
        cs = [k for k in r.connections if k.topic == '/m30/scan']
        for k, t, raw in r.messages(connections=cs, start=int(t0 * 1e9), stop=int(t1 * 1e9)):
            m = r.deserialize(raw, k.msgtype)
            rr = np.asarray(m.ranges, float); a = m.angle_min + m.angle_increment * np.arange(len(rr))
            x, y = rr * np.cos(a), rr * np.sin(a)
            aim = (d * np.tan(a) > BOARD_Y[0]) & (d * np.tan(a) < BOARD_Y[1])
            nb.append(np.sum(aim & (np.abs(x - d) < 0.25))); nbeam.append(aim.sum())
            sc.append(np.any((y > COL_Y[0]) & (y < COL_Y[1]) & (np.abs(x - d) < 0.4)))
    return dict(scans=len(nb), scan_board=f'{np.mean(nb):.1f}/{np.mean(nbeam):.0f}', scan_col=100 * np.mean(sc))


rows = []
print(f"{'run':11s} {'config':9s} {'fr':>4s} {'px':>5s} {'fill%':>6s} {'board_m':>8s} {'sd_mm':>6s} {'col_pts':>7s} "
      f"{'col%':>5s} | {'scan board':>10s} {'scan col%':>9s}")
for run, d in RUNS.items():
    for c, t0, t1 in windows(run):
        m = cloud(run, d, c, t0, t1); s = scan(run, d, t0, t1)
        rows.append(dict(run=run, config=c, **m, **s))
        print(f"{run:11s} {c:9s} {m['frames']:4d} {m['px']:5d} {m['board_fill']:6.1f} {m['board_m']:8.3f} "
              f"{m['board_sd_mm']:6.1f} {m['col_pts']:7.1f} {m['col_seen']:5.0f} | {s['scan_board']:>10s} {s['scan_col']:9.0f}",
              flush=True)
import csv
with open(HERE / 'runs' / 'viz_1202' / 'dark_targets.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
