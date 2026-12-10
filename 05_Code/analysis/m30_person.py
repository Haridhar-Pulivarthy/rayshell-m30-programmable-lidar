#!/usr/bin/env python3
"""Block 5 (person walk-in): per standing period, how the person and the wall behind look in the full M30 cloud.

    python m30_person.py <run>... [--csv out.csv]

Stands are found in the laptop bag's /m30/scan (nearest thing in the lane < 0.7 m = "near" stand at the 4.5 m mark,
~4.08 m = "far" stand at the 1.0 m mark), held >= 3 s, 1 s trimmed off each end. The active config at each stand comes
from configs.log (+1.2 s switch latency). Then the Pi bag's clouds in that window are measured:
  person_m     median range of the person's front (2nd percentile forward x in the lane, 0.2-1.8 m above the floor)
  pix_sd_mm    median over person pixels of each pixel's range s.d. over time (includes the walker's sway)
  fly_pct      points floating between the person and the wall (lane, > 0.45 m behind the person's front,
               > 0.25 m in front of the wall), as % of the person's points: the smear/flying-pixel measure
  valid_pct    % of pixels in the central view (|az| < 20 deg, el -5..25 deg) that return anything
  wall_sd_mm   median per-pixel range s.d. of wall pixels (|y| 0.6-1.5 m beside the lane, i.e. next to the person)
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

H = 0.345            # M30 height above the floor (drive_m30.sh M30_Z)
LANE = 0.45
TS = get_typestore(Stores.ROS2_JAZZY)


def cfg_at(run, t):
    c = "DEFAULT"
    for ln in open(HERE / "runs" / run / "configs.log"):
        f = ln.split()
        if ln.startswith("#") or len(f) < 3:
            continue
        if f[0] in ("round", "end"):
            f = f[1:] if f[0] == "end" else f[2:]
        if float(f[1]) + 1.2 <= t:
            c = f[2]
    return c


def stands(run):
    T, D = [], []
    with AnyReader([HERE / "runs" / run / "bag"], default_typestore=TS) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic == "/m30/scan"]):
            m = r.deserialize(raw, c.msgtype)
            rr = np.asarray(m.ranges, float)
            a = m.angle_min + m.angle_increment * np.arange(len(rr))
            x, y = rr * np.cos(a), rr * np.sin(a)
            ok = np.isfinite(rr) & (rr > 0.35) & (np.abs(y) < 0.4) & (x > 0)
            xs = np.sort(x[ok])
            T.append(t / 1e9)
            D.append(xs[4] if len(xs) >= 5 else np.inf)
    T, D = np.array(T), np.array(D)
    out = []
    for name, on in (("near", D < 0.7), ("far", np.abs(D - 4.08) < 0.08)):
        idx = np.flatnonzero(on)
        if not len(idx):
            continue
        for s in np.split(idx, np.flatnonzero(np.diff(idx) > 2) + 1):
            t0, t1 = T[s[0]] + 1.0, T[s[-1]] - 1.0
            if t1 - t0 >= 2.0:
                out.append((name, t0, t1))
    return sorted(out, key=lambda s: s[1])


def measure(run, t0, t1):
    R, n_pers, n_fly, fronts, valid = [], [], [], [], []
    with AnyReader([HERE / "runs" / run / "pi_bag"], default_typestore=TS) as r:
        cs = [c for c in r.connections if c.topic == CLOUD]
        for c, t, raw in r.messages(connections=cs, start=int(t0 * 1e9), stop=int(t1 * 1e9)):
            P, _ = decode(r.deserialize(raw, c.msgtype))
            x, y, z = P[..., 0], P[..., 1], P[..., 2]
            h = z + H
            with np.errstate(invalid="ignore"):
                lane = (np.abs(y) < LANE) & (h > 0.2) & (h < 1.8) & (x > 0.3)
                if lane.sum() < 10:
                    continue
                d = np.nanpercentile(x[lane], 2)
                side = (np.abs(y) > 0.6) & (np.abs(y) < 1.5) & (x > 4.0)
                wall = np.nanmedian(x[side]) if side.sum() > 20 else 5.0
                pers = lane & (x < d + 0.45)
                fly = lane & (x >= d + 0.45) & (x < wall - 0.25)
                az = np.degrees(np.arctan2(y, x))
                el = np.degrees(np.arctan2(z, np.hypot(x, y)))
            fronts.append(d)
            n_pers.append(pers.sum())
            n_fly.append(fly.sum())
            R.append(np.linalg.norm(P, axis=2))
            # central view: use this frame's angles where valid; invalid pixels have no angle, so take the
            # pixel grid's own geometry from the median angles (filled below)
            valid.append((~np.isnan(x), az, el))
    # a config switch inside the window changes the image size: keep the frames of the most common size
    shp = [x.shape for x in R]
    keep = [i for i, q in enumerate(shp) if q == max(set(shp), key=shp.count)]
    R, valid = [R[i] for i in keep], [valid[i] for i in keep]
    fronts, n_pers, n_fly = [fronts[i] for i in keep], [n_pers[i] for i in keep], [n_fly[i] for i in keep]
    if len(R) < 5:
        return None
    R = np.array(R)
    AZ = np.nanmedian(np.array([v[1] for v in valid]), 0)
    EL = np.nanmedian(np.array([v[2] for v in valid]), 0)
    centre = (np.abs(AZ) < 20) & (EL > -5) & (EL < 25)
    vf = np.mean([v[0][centre].mean() for v in valid]) * 100
    with np.errstate(invalid="ignore"):
        med = np.nanmedian(R, 0)
        d = np.median(fronts)
        # pixels on the person in >= 80 % of frames
        Pm = med  # range per pixel
        on_p = (np.mean(np.abs(R - d) < 0.5, 0) >= 0.8) & (EL > -20)
        sd = np.nanstd(R, 0)
        Y = med * np.sin(np.radians(AZ))
        on_w = (np.abs(Y) > 0.6) & (np.abs(Y) < 1.5) & (np.mean(np.isfinite(R), 0) >= 0.8) & (med > 4.0)
    return dict(frames=len(R), hz=(len(R) - 1) / (t1 - t0), person_m=d,
                pix_sd_mm=np.nanmedian(sd[on_p]) * 1e3 if on_p.any() else np.nan,
                fly_pct=100 * np.sum(n_fly) / max(np.sum(n_pers), 1), valid_pct=vf,
                wall_sd_mm=np.nanmedian(sd[on_w]) * 1e3 if on_w.any() else np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    a = ap.parse_args()
    rows = []
    print(f"{'run':15s} {'stand':5s} {'config':10s} {'fr':>4s} {'Hz':>5s} {'person_m':>8s} {'pix_sd':>6s} "
          f"{'fly%':>5s} {'valid%':>6s} {'wall_sd':>7s}", flush=True)
    for run in a.runs:
        for name, t0, t1 in stands(run):
            cfg = cfg_at(run, (t0 + t1) / 2)
            m = measure(run, t0, t1)
            if m is None:
                continue
            rows.append(dict(run=run, stand=name, config=cfg, **m))
            print(f"{run:15s} {name:5s} {cfg:10s} {m['frames']:4d} {m['hz']:5.1f} {m['person_m']:8.3f} "
                  f"{m['pix_sd_mm']:6.1f} {m['fly_pct']:5.1f} {m['valid_pct']:6.1f} {m['wall_sd_mm']:7.1f}", flush=True)
    if a.csv:
        import csv
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
