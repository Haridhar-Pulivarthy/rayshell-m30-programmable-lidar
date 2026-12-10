#!/usr/bin/env python3
"""Metric 2.2 for the M30: parked facing a flat wall, how far it thinks the wall is vs. the tape, and how fuzzy the wall is.

    python m30_wall.py <run>:<tape cm> [<run>:<tape cm> ...] [--roi-deg 10] [--out wall.json]

<run> = a drive_m30.sh run dir (uses its pi_bag/) or a bag dir. <tape cm> = tape from the M30's FRONT FACE to the wall,
square to the wall, at the sensor's height. The robot must not move during the recording (odom path is checked).

Per run, from the pixels within --roi-deg of straight ahead (elevation -2 deg to +roi) that land on the wall plane:
  wall dist   perpendicular sensor-origin -> fitted wall plane (temporal mean cloud), and dist - tape
  incidence   angle between the sensor's x axis and the wall normal (robot not square to the wall if > ~2 deg)
  centre      3x3 pixels nearest the wall normal, mean range and 1-sigma over frames
  precision   per-pixel range std over frames (mean, median and p90)
  thickness   wall fuzziness: RMS of one frame's wall points about the plane (median over frames)
  flatness    the time-averaged wall about the plane: RMS, peak-to-peak (flatness against the plane)
  valid       fraction of ROI pixel-frames with a return
With >= 2 runs: least squares measured = a * tape + b. a - 1 = scale error; b = offset of the range origin behind the
front face plus any constant bias (inseparable without the origin's position); residuals = what a constant can't explain.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

CLOUD = "/m30/points_0"
ODOM = "/odom"
TRIM_S = 3.0        # drop the first/last seconds (driver start, someone stepping away)
PLANE_TOL = 0.05    # m: wall inlier band for the plane fit (well above the M30's few-cm noise at <= 10 m)
EL_MIN = -2.0       # deg: ROI bottom edge (top edge = +roi_deg)


def bag_of(p):
    p = Path(p).expanduser()
    return p / "pi_bag" if (p / "pi_bag").is_dir() else p


def xyz(m):
    off = {f.name: f.offset for f in m.fields}
    raw = np.asarray(m.data, dtype=np.uint8).reshape(m.height * m.width, m.point_step)
    return np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1)


def plane_fit(P):
    """Iterative least-squares plane n.p = d (|n| = 1, d > 0) keeping points within PLANE_TOL; returns n, d, inlier mask."""
    keep = np.ones(len(P), bool)
    for _ in range(6):
        c = P[keep].mean(0)
        n = np.linalg.svd(P[keep] - c)[2][-1]
        d = float(n @ c)
        if d < 0:
            n, d = -n, -d
        new = np.abs(P @ n - d) < PLANE_TOL
        if (new == keep).all():
            break
        keep = new
    return n, d, keep


def load(bag, roi_deg):
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        od = [c for c in r.connections if c.topic == ODOM]
        xy = np.array([(m.pose.pose.position.x, m.pose.pose.position.y)
                       for m in (r.deserialize(raw, c.msgtype) for c, _, raw in r.messages(connections=od))])
        conns = [c for c in r.connections if c.topic == CLOUD]
        if not conns:
            sys.exit(f"{bag}: no {CLOUD}")
        t_all = [t for _, t, _ in r.messages(connections=conns)]
        t0, t1 = t_all[0] + TRIM_S * 1e9, t_all[-1] - TRIM_S * 1e9
        idx, frames = None, []
        for c, t, raw in r.messages(connections=conns):
            if not t0 <= t <= t1:
                continue
            p = xyz(r.deserialize(raw, c.msgtype))
            if idx is None:   # ROI = organized pixels whose ray is within roi_deg of +x, from the first frame's rays
                ok = np.isfinite(p).all(1)
                az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
                el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
                # floor: at 0.35 m up, a ray at -10 deg lands on it 2 m out; from -2 deg up the wall wins out to ~10 m
                idx = np.flatnonzero(ok & (np.abs(az) < roi_deg) & (el > EL_MIN) & (el < roi_deg))
                if len(idx) < 50:
                    sys.exit(f"{bag}: only {len(idx)} returns within {roi_deg} deg of straight ahead in the first frame")
            frames.append(p[idx])
    path = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()) if len(xy) > 1 else float("nan")
    return np.stack(frames), path


def one(bag, tape_m, roi_deg):
    F, path = load(bag, roi_deg)                       # (frames, pixels, 3), NaN = no return
    valid = np.isfinite(F).all(2)
    mean = np.nanmean(np.where(valid[..., None], F, np.nan), 0)
    seen = valid.mean(0) >= 0.5
    n, d, inl = plane_fit(mean[seen])
    wall = np.flatnonzero(seen)[inl]                   # ROI pixel indices on the wall
    R = np.linalg.norm(F[:, wall], axis=2)             # range per frame per wall pixel
    std = np.nanstd(R, 0)
    # centre 3x3: the 9 wall pixels whose mean ray is closest to the wall normal
    rays = mean[wall] / np.linalg.norm(mean[wall], axis=1, keepdims=True)
    c9 = np.argsort(-(rays @ n))[:9]
    Rc = np.nanmean(R[:, c9], 1)
    thick = [np.sqrt(np.mean((F[k, wall][valid[k, wall]] @ n - d) ** 2)) for k in range(len(F))]
    res = mean[wall] @ n - d
    out = dict(bag=str(bag), tape_m=tape_m, frames=len(F), odom_path_m=path, roi_pixels=int(F.shape[1]),
               wall_pixels=int(len(wall)), valid_frac=float(valid[:, wall].mean()),
               wall_dist_m=d, incidence_deg=float(np.degrees(np.arccos(abs(n[0])))),
               centre_range_m=float(np.nanmean(Rc)), centre_sigma_mm=float(np.nanstd(Rc) * 1e3),
               precision_mean_mm=float(np.nanmean(std) * 1e3), precision_median_mm=float(np.nanmedian(std) * 1e3),
               precision_p90_mm=float(np.nanpercentile(std, 90) * 1e3),
               thickness_rms_mm=float(np.nanmedian(thick) * 1e3),
               flatness_rms_mm=float(np.sqrt(np.mean(res ** 2)) * 1e3), flatness_p2p_mm=float(np.ptp(res) * 1e3))
    if tape_m is not None:
        out["dist_minus_tape_mm"] = (d - tape_m) * 1e3
        out["centre_minus_tape_mm"] = (out["centre_range_m"] - tape_m) * 1e3
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="<run dir or bag>[:<tape cm from the front face>]")
    ap.add_argument("--roi-deg", type=float, default=10.0, help="half-angle of the straight-ahead ROI (default 10)")
    ap.add_argument("--out", help="write all results as JSON here")
    a = ap.parse_args()
    rows = []
    for s in a.runs:
        run, _, cm = s.rpartition(":") if ":" in s else (s, "", "")
        r = one(bag_of(run), float(cm) / 100 if cm else None, a.roi_deg)
        rows.append(r)
        warn = "  ROBOT MOVED" if r["odom_path_m"] > 0.01 else ""
        warn += "  NOT SQUARE" if r["incidence_deg"] > 2 else ""
        print(f"{Path(run).name}: tape {cm or '?'} cm | wall {r['wall_dist_m'] * 100:.1f} cm"
              + (f" ({r['dist_minus_tape_mm']:+.0f} mm)" if cm else "")
              + f", centre 3x3 {r['centre_range_m'] * 100:.1f} cm ± {r['centre_sigma_mm']:.1f} mm"
              + f" | precision {r['precision_mean_mm']:.1f} mm mean, {r['precision_p90_mm']:.1f} p90"
              + f" | thickness {r['thickness_rms_mm']:.1f} mm, flatness {r['flatness_rms_mm']:.1f} mm rms"
              + f" / {r['flatness_p2p_mm']:.0f} p2p | valid {r['valid_frac'] * 100:.0f} %, {r['wall_pixels']} px"
              + f" | incidence {r['incidence_deg']:.1f} deg, {r['frames']} frames{warn}")
    fit = None
    pts = [(r["tape_m"], r["wall_dist_m"]) for r in rows if r["tape_m"] is not None]
    if len(pts) >= 2:
        T, M = np.array(pts).T
        A = np.stack([T, np.ones_like(T)], 1)
        (s, b), *_ = np.linalg.lstsq(A, M, rcond=None)
        resid = (M - (s * T + b)) * 1e3
        fit = dict(scale=float(s), offset_mm=float(b * 1e3), residuals_mm=resid.tolist())
        print(f"fit: measured = {s:.4f} x tape {b * 1e3:+.1f} mm  (scale error {(s - 1) * 100:+.2f} %);"
              f" residuals {', '.join(f'{x:+.0f}' for x in resid)} mm")
    if a.out:
        json.dump(dict(runs=rows, fit=fit, roi_deg=a.roi_deg), open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
