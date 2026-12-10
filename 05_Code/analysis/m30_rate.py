#!/usr/bin/env python3
"""Frame rate and frame regularity per config window of a run (configs.log windows, first --skip s dropped).

    python m30_rate.py <run> [--skip 2]

Per window: frames, median time between frames (from the frame header stamps and from bag arrival), Hz, the
10th/90th percentile interval, and "late" = intervals > 1.5x the median. A slower sensor shows up as a longer but
REGULAR interval (tight p10/p90, ~0 late). Dropped frames (Pi or network overloaded) show up as a normal median with
many late intervals.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m30_sweep import windows  # noqa: E402
from m30_wall import bag_of  # noqa: E402

CLOUD = "/m30/points_0"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--skip", type=float, default=2.0)
    a = ap.parse_args()
    W = windows(a.run, a.skip)
    H = [[] for _ in W]
    B = [[] for _ in W]
    with AnyReader([bag_of(a.run)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        cs = [c for c in r.connections if c.topic == CLOUD]
        for c, t, raw in r.messages(connections=cs):
            i = next((k for k, w in enumerate(W) if w[2] <= t < w[3]), None)
            if i is None:
                continue
            m = r.deserialize(raw, c.msgtype)
            H[i].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            B[i].append(t / 1e9)
    print(f"{'window':14s} {'frames':>6s} {'ms/frame':>8s} {'Hz':>5s} {'p10/p90 ms':>11s} {'late':>5s} {'arrival ms':>10s}")
    for w, h, b in zip(W, H, B):
        if len(h) < 10:
            continue
        dh, db = np.diff(h), np.diff(b)
        med = np.median(dh)
        print(f"{w[0]:14s} {len(h):6d} {med * 1e3:8.0f} {1 / med:5.1f} "
              f"{np.percentile(dh, 10) * 1e3:5.0f}/{np.percentile(dh, 90) * 1e3:<5.0f} {(dh > 1.5 * med).sum():5d} "
              f"{np.median(db) * 1e3:10.0f}")


if __name__ == "__main__":
    main()
