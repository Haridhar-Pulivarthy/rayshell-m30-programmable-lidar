#!/usr/bin/env python3
"""Block 4 (driving approach to the whiteboard): board range error and smear vs distance, per config.

    python m30_board.py <run>... [--csv out.csv] [--plot out.png]

Per frame of the Pi bag:
  d        board front = median forward x of the board's points (|y| < 0.2 m, 0.45-1.4 m above the floor)
  smear    robust spread of those points along x, (p84 - p16)/2, mm; the board is flat and square-on, so this is
           depth noise + mixed pixels
  fly%     points between the board and the wall (|y| < 0.3 m, > 0.15 m behind the board, > 0.25 m in front of the
           wall), as % of the board's points
  wall_sd  robust spread of the wall beside the board (|y| 0.7-1.3 m), mm
Distance truth: wheel odometry s, calibrated per run by fitting d = a - b*s over frames with 1.5 < d < 4.5 m (all
configs agree there to ~1 cm), so a near-range bias shows up as d - (a - b*s). Config per frame from configs.log
(+1.2 s switch latency).
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from m30_compare import CLOUD, decode  # noqa: E402
from m30_person import cfg_at  # noqa: E402

H = 0.345
TS = get_typestore(Stores.ROS2_JAZZY)
BINS = [(4.0, 4.6), (3.0, 4.0), (2.0, 3.0), (1.5, 2.0), (1.0, 1.5), (0.8, 1.0), (0.6, 0.8), (0.45, 0.6), (0.3, 0.45)]


def rsd(v):
    return (np.percentile(v, 84) - np.percentile(v, 16)) / 2


def frames(run):
    out, odom = [], []
    with AnyReader([HERE / "runs" / run / "pi_bag"], default_typestore=TS) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in (CLOUD, "/odom")]):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == "/odom":
                p = m.pose.pose.position
                odom.append((t / 1e9, p.x, p.y))
                continue
            P, _ = decode(m)
            x, y, z = (P[..., k].ravel() for k in range(3))
            h = z + H
            with np.errstate(invalid="ignore"):
                bd = (np.abs(y) < 0.2) & (h > 0.45) & (h < 1.4) & (x > 0.2)
                if bd.sum() < 8:
                    continue
                d0 = np.percentile(x[bd], 20)
                b = bd & (np.abs(x - d0) < 0.15)
                d = np.median(x[b])
                b = bd & (np.abs(x - d) < 0.15)
                wall = d + 1.5
                fly = (np.abs(y) < 0.3) & (h > 0.45) & (h < 1.4) & (x > d + 0.15) & (x < wall - 0.25)
                w = (np.abs(y) > 0.7) & (np.abs(y) < 1.3) & (h > 0.45) & (h < 1.4) & (np.abs(x - wall) < 0.3)
            out.append(dict(t=t / 1e9, d=d, smear=rsd(x[b]) * 1e3, n=int(b.sum()), fly=100 * fly.sum() / max(b.sum(), 1),
                            wall_sd=rsd(x[w]) * 1e3 if w.sum() > 20 else np.nan, shape=P.shape[:2]))
    odom = np.array(odom)
    s = np.hypot(odom[:, 1] - odom[0, 1], odom[:, 2] - odom[0, 2])
    for f in out:
        f["s"] = float(np.interp(f["t"], odom[:, 0], s))
        f["cfg"] = cfg_at(run, f["t"])
    # only the run's own config(s): drops the parked A frames before a D run's first send and after the
    # switcher's stop (DEFAULT restore)
    fam = {"A": ("DEFAULT",), "S06": ("NEAR",), "D": ("D_FAR", "D_NEAR")}[run.rsplit("_", 1)[1]]
    out = [f for f in out if f["cfg"] in fam]
    S, D = np.array([f["s"] for f in out]), np.array([f["d"] for f in out])
    k = (D > 1.5) & (D < 4.5)
    b, a = np.polyfit(S[k], D[k], 1)
    for _ in range(3):   # refit without outliers (> 5 cm off the line)
        k = k & (np.abs(D - (a + b * S)) < 0.05)
        b, a = np.polyfit(S[k], D[k], 1)
    for f in out:
        f["true"] = a + b * f["s"]
        f["err"] = (f["d"] - f["true"]) * 1e3
    return out, a, -b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    ap.add_argument("--plot")
    a = ap.parse_args()
    allf = []
    for run in a.runs:
        fr, d0, scale = frames(run)
        print(f"{run}: {len(fr)} frames, start {d0:.3f} m, d per odom m {scale:.3f}, "
              f"closest {min(f['true'] for f in fr):.2f} m", flush=True)
        for f in fr:
            f["run"] = run
        allf += fr
    # config family: D_FAR = FAR, D_NEAR = NEAR, so report D by its active setting too
    print(f"\n{'true dist m':12s} {'config':10s} {'frames':>6s} {'err mm':>7s} {'smear mm':>8s} {'fly %':>6s} {'%>25mm':>7s}")
    cfgs = sorted({f["cfg"] for f in allf})
    for lo, hi in BINS:
        for c in cfgs:
            v = [f for f in allf if f["cfg"] == c and lo <= f["true"] < hi]
            if len(v) < 5:
                continue
            g = lambda k: np.nanmedian([f[k] for f in v])  # noqa: E731
            fl = np.mean([f["fly"] for f in v])
            bad = 100 * np.mean([f["smear"] > 25 for f in v])
            print(f"{lo:4.2f}-{hi:4.2f}    {c:10s} {len(v):6d} {g('err'):7.1f} {g('smear'):8.1f} {fl:6.2f} {bad:7.0f}")
        print()
    if a.csv:
        import csv
        keys = ["run", "cfg", "t", "s", "true", "d", "err", "smear", "n", "fly", "wall_sd"]
        with open(a.csv, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(keys)
            for f in allf:
                w.writerow([f[k] for k in keys])
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        col = {"DEFAULT": "#d62728", "NEAR": "#1f77b4", "D_FAR": "#2ca02c", "D_NEAR": "#9467bd"}
        fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
        for c in cfgs:
            v = [f for f in allf if f["cfg"] == c]
            T = np.array([f["true"] for f in v])
            for i, k in enumerate(("err", "smear")):
                ax[i].scatter(T, [f[k] for f in v], s=3, alpha=0.35, color=col.get(c, "k"), label=c)
        for i, (k, lab) in enumerate((("err", "range error (mm)"), ("smear", "board depth spread (mm)"))):
            ax[i].set_xlabel("distance to board (m)")
            ax[i].set_ylabel(lab)
            ax[i].set_xlim(0, 5)
            ax[i].grid(alpha=0.3)
        ax[0].set_ylim(-200, 100)
        ax[1].set_ylim(0, 60)
        ax[0].legend(markerscale=4)
        fig.suptitle("Block 4: driving up to the whiteboard (D shown by its active setting: D_FAR = FAR, D_NEAR = NEAR)")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=90)


if __name__ == "__main__":
    main()
