#!/usr/bin/env python3
"""12-09 safety-stop test (classroom whiteboard, m30_approach.py --dist 4.5 --stop 0.7 run on the Pi): A vs D.
Left: where each run stopped (tape, M30 face -> board face) vs the commanded 0.70 m.
Right: what the stop rule saw while approaching: its reading (5th-nearest /m30/scan return in the +-0.3 m lane, as
m30_approach.py) minus the true distance (end tape + wheel odometry still to go, odometry scaled +1.4 %, the 12-09
wall-based rescale of d4_lo_*). D runs mark where m30_auto.py's D_NEAR send landed.
    python m30_safestop.py [--plot out.png] [--csv out.csv]"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

HERE = Path(__file__).resolve().parent
TS = get_typestore(Stores.ROS2_JAZZY)
RUNS = {'d4_stop_A1b': 0.805, 'd4_stop_A2': 0.785, 'd4_stop_A3': 0.795,      # end tape (m), from the user 12-09
        'd4_stop_D1': 0.720, 'd4_stop_D2': 0.720, 'd4_stop_D3': 0.730}
ODO_SCALE = 1.014
TARGET = 0.70
# reference palette slots 1-2 (dataviz palette.md, validated pair); text in text inks, not series colours
COL = {'A': '#257de0', 'D': '#f47230'}
MARK = {'A': 'o', 'D': 's'}
NAME = {'A': 'A (default settings)', 'D': 'D (switches to its near setting)'}
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'


def lane_reading(m):
    r = np.asarray(m.ranges, float)
    a = m.angle_min + m.angle_increment * np.arange(len(r))
    x, y = r * np.cos(a), r * np.sin(a)
    ok = np.isfinite(r) & (r > 0.30) & (np.abs(y) < 0.3) & (x > 0)
    xs = np.sort(x[ok])
    return float(xs[4]) if len(xs) >= 5 else math.nan


def load(run, tape):
    S, O, off = [], [], []
    with AnyReader([HERE / 'runs' / run / 'bag'], default_typestore=TS) as r:
        cs = [c for c in r.connections if c.topic in ('/m30/scan', '/odom')]
        for c, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/odom':
                O.append((t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
            else:
                S.append((t / 1e9, lane_reading(m)))
                off.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t / 1e9)
    O, S = np.array(O), np.array(S)
    odo = np.r_[0, np.cumsum(np.hypot(np.diff(O[:, 1]), np.diff(O[:, 2])))] * ODO_SCALE
    # the approach = the longest stretch of continuous motion; the tape was read right at its end. Anchoring at the end
    # of the bag instead is wrong when the robot was moved before Enter (d4_stop_A2: picked up, +4 cm of wheel odometry)
    mov = np.abs(O[:, 3]) > 0.02
    edges = np.flatnonzero(np.diff(np.r_[0, mov.astype(int), 0]))
    segs = list(zip(edges[::2], edges[1::2] - 1))
    i0, i1 = max(segs, key=lambda s: odo[s[1]] - odo[s[0]])
    t0, t1 = O[i0, 0], O[i1, 0] + 0.3
    odo_stop = float(np.interp(t1, O[:, 0], odo))
    true = tape + odo_stop - np.interp(S[:, 0], O[:, 0], odo)
    k = (S[:, 0] >= t0) & (S[:, 0] <= t1) & np.isfinite(S[:, 1])
    switch = None
    if '_D' in run:   # D_NEAR send (Pi clock, as the /m30/scan stamps) -> bag time -> true distance then
        pi_off = float(np.median(off))
        for line in open(HERE / 'runs' / run / 'configs.log'):
            p = line.split()
            if len(p) > 2 and p[2] == 'D_NEAR':
                switch = float(tape + odo_stop - np.interp(float(p[1]) - pi_off, O[:, 0], odo))
                break
    return true[k], S[k, 1], switch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--plot', default=str(HERE / 'runs' / 'viz_1209' / 'safety_stop.png'))
    ap.add_argument('--csv', default=str(HERE / 'runs' / 'viz_1209' / 'safety_stop.csv'))
    a = ap.parse_args()
    bins = np.arange(0.70, 4.81, 0.10)
    rows, traces = [], {}
    for run, tape in RUNS.items():
        cfg = 'A' if '_A' in run else 'D'
        T, R, sw = load(run, tape)
        mid, err = [], []
        for lo in bins[:-1]:
            k = (T >= lo) & (T < lo + 0.1)
            if k.sum() >= 2:
                mid.append(lo + 0.05)
                err.append(100 * float(np.median(R[k] - T[k])))
        traces[run] = (cfg, np.array(mid), np.array(err), sw)
        at_stop = [e for m_, e in zip(mid, err) if m_ < tape + 0.15]
        rows.append(dict(run=run, cfg=cfg, stop_m=tape, off_target_cm=round(100 * (tape - TARGET), 1),
                         switch_true_m=round(sw, 2) if sw else '',
                         err_cm_last_15cm=round(float(np.median(at_stop)), 1) if at_stop else '',
                         err_cm_2to3m=round(float(np.median([e for m_, e in zip(mid, err) if 2 <= m_ < 3])), 1)))
        print(f"{run:13s} stop {tape:.3f} m ({100 * (tape - TARGET):+.1f} cm)  reading error: 2-3 m "
              f"{rows[-1]['err_cm_2to3m']:+.1f} cm, last 15 cm before stop {rows[-1]['err_cm_last_15cm']:+.1f} cm"
              + (f", D_NEAR at {sw:.2f} m" if sw else ''))
    with open(a.csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                         'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.6), gridspec_kw={'width_ratios': [1, 1.6]})
    fig.suptitle('Safety stop at 0.70 m from a whiteboard: A stops ~10 cm early, D within 3 cm (3 runs each, 9 Dec)',
                 color=INK, fontsize=12, x=0.01, ha='left')

    # left: stop positions
    for i, cfg in enumerate(['A', 'D']):
        v = [r['stop_m'] for r in rows if r['cfg'] == cfg]
        yj = i + np.array([-0.08, 0.0, 0.08])[:len(v)]
        ax1.scatter(v, yj, s=70, marker=MARK[cfg], color=COL[cfg], edgecolor='white', linewidth=2, zorder=3)
        mu = float(np.mean(v))
        ax1.text(max(v) + 0.006, i, f'mean {mu:.3f} m ({100 * (mu - TARGET):+.1f} cm)', va='center',
                 color=INK, fontsize=9)
    ax1.axvline(TARGET, color=INK2, lw=1, ls='--', zorder=1)
    ax1.text(TARGET + 0.002, 1.45, 'commanded\nstop 0.70 m', color=INK2, fontsize=8, va='top')
    ax1.set_yticks([0, 1], [NAME['A'], NAME['D']])
    ax1.set_ylim(-0.5, 1.5)
    ax1.set_xlim(0.68, 0.87)
    ax1.set_xlabel('where the robot stopped: M30 to board, tape (m)')
    ax1.grid(axis='x', color=GRID, lw=0.8)
    ax1.set_title('Stop position', color=INK, fontsize=10, loc='left')

    # right: reading error vs true distance (approach reads left to right)
    ax2.axhline(0, color=INK2, lw=1)
    labelled = set()
    for run, (cfg, mid, err, sw) in traces.items():
        ax2.plot(mid, err, color=COL[cfg], lw=2, label=NAME[cfg] if cfg not in labelled else None, zorder=3)
        ax2.plot(mid[::4], err[::4], MARK[cfg], color=COL[cfg], ms=5, mec='white', mew=1.2, zorder=4)
        labelled.add(cfg)
        if sw:
            ax2.plot([sw], [np.interp(sw, mid, err)], marker='|', color=INK, ms=14, mew=1.5, zorder=5)
    sws = [t[3] for t in traces.values() if t[3]]
    if sws:
        ax2.annotate(f'D switches to its near setting\n(here at {min(sws):.1f}-{max(sws):.1f} m)',
                     xy=(float(np.mean(sws)), -4.5), xytext=(3.7, -13), color=INK2, fontsize=8,
                     arrowprops=dict(arrowstyle='-', color=INK2, lw=0.8))
    ax2.set_xlim(4.8, 0.55)
    ax2.set_xlabel('true distance to the board (m)   (robot approaching: left to right)')
    ax2.set_ylabel('stop-rule reading minus true distance (cm)')
    ax2.grid(color=GRID, lw=0.8)
    ax2.legend(loc='lower left', frameon=False, fontsize=9, labelcolor=INK)
    ax2.set_title('Reading error on the approach (negative = board seems nearer)',
                  color=INK, fontsize=10, loc='left')
    fig.text(0.01, 0.01, 'Both configs read 2-4 cm short at every distance (likely the board frame or the tape reference '
             'point, common to both): the difference that matters is below ~1 m.\nTicks on the D lines: where the '
             'switch to the near setting landed. Runs d4_stop_A1b/A2/A3, D1/D2/D3 (m30_safestop.py).',
             color=INK2, fontsize=7.5)
    fig.tight_layout(rect=(0, 0.06, 1, 0.93))
    fig.savefig(a.plot, dpi=150)
    print('->', a.plot, a.csv)


if __name__ == '__main__':
    main()
