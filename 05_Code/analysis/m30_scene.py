#!/usr/bin/env python3
"""Block 3 (near/far scene) per configuration: a target ~1 m ahead and the wall behind it, judged in the same frames.

    python m30_scene.py <run> [--target-cm 100] [--wall-cm 500] [--skip 2] [--out f.json]

<run> = drive_m30.sh run dir with pi_bag/ and configs.log (m30_cfg.sh sweep), robot parked, nothing moving.
Regions are boxes in angle space (azimuth x elevation, sensor frame, +el = up), fixed for every config so resolution
changes don't move them:
  target  the near cluster's angular extent (from the first default-setting window), shrunk by --margin deg
  wall    far returns within +-30 deg az, -2..+12 deg el, outside the target box grown by 3 deg
Per window and region: valid (share of the region's pixels with a return), smear (median over frames of the RMS
about the region's plane), sigma (centre 3x3 of the region, mm), range error of that centre vs. the tape.
  flying  returns just beside the target's left/right edges that are off the target plane and >30 cm in front of
          the wall plane: depth smear at the edges, what the NN filter is meant to remove (% of valid returns there)
  err     region plane distance (perpendicular, as taped) minus the tape
Two passes over the bag: 1) per-pixel mean per window -> planes; 2) per-frame residuals and range series.
"""
import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m30_sweep import windows  # noqa: E402
from m30_wall import bag_of, plane_fit, xyz  # noqa: E402

CLOUD = "/m30/points_0"
TRIM_S = 3.0


def frames(run, W):
    """Yield (window index, t, (h, w), points (h*w, 3) with NaN = no return) for VS0 frames inside a window."""
    with AnyReader([bag_of(run)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        conns = [c for c in r.connections if c.topic == CLOUD]
        first = next(t for _, t, _ in r.messages(connections=conns))
        if W[0][0] == "start":
            W[0] = ("start", first, first + TRIM_S * 1e9, W[0][3])
        for c, t, raw in r.messages(connections=conns):
            i = next((k for k, w in enumerate(W) if w[2] <= t < w[3]), None)
            if i is None:
                continue
            m = r.deserialize(raw, c.msgtype)
            p = xyz(m)
            p[(p == 0).all(1)] = np.nan
            yield i, t, (m.height, m.width), p


def angles(mean, shape):
    """az, el (deg) per pixel of an organized cloud; pixels with no mean return get their column's az / row's el."""
    h, w = shape
    az = np.degrees(np.arctan2(mean[:, 1], mean[:, 0])).reshape(h, w)
    el = np.degrees(np.arctan2(mean[:, 2], np.hypot(mean[:, 0], mean[:, 1]))).reshape(h, w)
    col = np.nanmedian(az, 0)
    row = np.nanmedian(el, 1)
    for v, idx in ((col, np.arange(w)), (row, np.arange(h))):
        ok = np.isfinite(v)
        if ok.sum() >= 2:
            v[~ok] = np.interp(idx[~ok], idx[ok], v[ok])
    az = np.where(np.isfinite(az), az, col[None, :])
    el = np.where(np.isfinite(el), el, row[:, None])
    return az.ravel(), el.ravel()


def analyse(run, tape_t, tape_w, skip, margin):
    W = windows(run, skip)
    # pass 1: per-window per-pixel sums
    S, N, shape, nfr, stamps = {}, {}, {}, defaultdict(int), defaultdict(list)
    for i, t, sh, p in frames(run, W):
        if i not in shape:
            shape[i] = sh
            S[i] = np.zeros((sh[0] * sh[1], 3))
            N[i] = np.zeros(sh[0] * sh[1])
        if sh != shape[i]:
            continue
        ok = np.isfinite(p).all(1)
        S[i][ok] += p[ok]
        N[i][ok] += 1
        nfr[i] += 1
        stamps[i].append(t)
    mean = {i: np.where((N[i] >= 0.5 * nfr[i])[:, None], S[i] / np.maximum(N[i], 1)[:, None], np.nan) for i in S}
    ang = {i: angles(mean[i], shape[i]) for i in mean}
    # regions from the first default-setting window
    ref = next(i for i, w in enumerate(W) if w[0] in ("start", "DEFAULT") and i in mean and nfr[i] > 20)
    az, el = ang[ref]
    rng = np.linalg.norm(mean[ref], axis=1)
    near = np.isfinite(rng) & (np.abs(rng - tape_t) < 0.35) & (np.abs(az) < 45) & (el > -10)
    if near.sum() < 30:
        sys.exit(f"{run}: only {near.sum()} returns within 35 cm of the target distance {tape_t} m")
    tb = (np.percentile(az[near], 2) + margin, np.percentile(az[near], 98) - margin,
          np.percentile(el[near], 2) + margin, np.percentile(el[near], 98) - margin)
    in_box = lambda a, e, b, g=0.0: (a > b[0] - g) & (a < b[1] + g) & (e > b[2] - g) & (e < b[3] + g)
    regions = {}
    for i in mean:
        a, e = ang[i]
        r = np.linalg.norm(mean[i], axis=1)
        tgt = in_box(a, e, tb)
        wall = (np.abs(a) < 30) & (e > -2) & (e < 12) & ~in_box(a, e, tb, 3.0)
        wall &= ~(np.isfinite(r) & (r < tape_w - 0.5))                  # drop near clutter (tables) from the wall box
        side = ((a > tb[0] - 3.0) & (a < tb[0] + 1.0)) | ((a > tb[1] - 1.0) & (a < tb[1] + 3.0))
        ring = side & (e > tb[2]) & (e < tb[3])                          # beside the target's vertical edges
        regions[i] = dict(target=tgt, wall=wall, ring=ring)
    # planes per window and region from the mean cloud
    planes = {}
    for i in mean:
        planes[i] = {}
        for k in ("target", "wall"):
            sel = regions[i][k] & np.isfinite(mean[i]).all(1)
            if sel.sum() >= 20:
                n, d, inl = plane_fit(mean[i][sel])
                idx = np.flatnonzero(sel)[inl]
                rays = mean[i][idx] / np.linalg.norm(mean[i][idx], axis=1, keepdims=True)
                c9 = idx[np.argsort(-(rays @ n))[:9]] if k == "wall" else idx[np.argsort(
                    np.hypot(ang[i][0][idx] - (tb[0] + tb[1]) / 2, ang[i][1][idx] - (tb[2] + tb[3]) / 2))[:9]]
                planes[i][k] = (n, d, idx, c9)
    # pass 2: per-frame residuals, centre series, valid counts, flying pixels
    acc = defaultdict(lambda: defaultdict(list))
    for i, t, sh, p in frames(run, W):
        if sh != shape.get(i):
            continue
        ok = np.isfinite(p).all(1)
        rg = np.linalg.norm(p, axis=1)
        for k in ("target", "wall"):
            sel = regions[i][k]
            acc[i][k + "_valid"].append(ok[sel].mean() if sel.any() else np.nan)
            if k in planes[i]:
                n, d, idx, c9 = planes[i][k]
                v = idx[ok[idx]]
                if len(v):
                    acc[i][k + "_thick"].append(np.sqrt(np.mean((p[v] @ n - d) ** 2)))
                acc[i][k + "_c9"].append(np.nanmean(np.where(ok[c9], rg[c9], np.nan)))
        ring = regions[i]["ring"] & ok
        if ring.any() and "target" in planes[i] and "wall" in planes[i]:
            (nt, dt, *_), (nw, dw, *_) = planes[i]["target"], planes[i]["wall"]
            q = p[ring]
            fly = (np.abs(q @ nt - dt) > 0.10) & (q @ nw < dw - 0.30)   # off the target, clearly in front of the wall
            acc[i]["flying"].append(fly.mean())
    rows = []
    for i, (name, t_send, t0, t1) in enumerate(W):
        row = dict(window=i, config=name)
        st = np.array(stamps.get(i, []), float)
        if len(st) < 10:
            row["note"] = f"{len(st)} frames"
            rows.append(row)
            continue
        dur = (st[-1] - st[0]) / 1e9
        per = np.diff(st) / 1e9
        row.update(frames=len(st), rate_hz=(len(st) - 1) / dur, gaps=int((per > 2 * np.median(per)).sum()))
        a = acc[i]
        for k, tape in (("target", tape_t), ("wall", tape_w)):
            row[k + "_valid"] = float(np.nanmean(a[k + "_valid"])) if a[k + "_valid"] else np.nan
            if a[k + "_thick"]:
                row[k + "_smear_mm"] = float(np.nanmedian(a[k + "_thick"]) * 1e3)
            if a[k + "_c9"]:
                c = np.array(a[k + "_c9"])
                row[k + "_sigma_mm"] = float(np.nanstd(c) * 1e3)
                if k in planes[i]:
                    row[k + "_err_mm"] = float((planes[i][k][1] - tape) * 1e3)   # plane distance vs. tape
        if a["flying"]:
            row["flying_pct"] = float(np.mean(a["flying"]) * 100)
        rows.append(row)
    return rows, dict(target_box_deg=[float(x) for x in tb], ref_window=ref,
                      target_px=int(regions[ref]["target"].sum()), wall_px=int(regions[ref]["wall"].sum()))


KEYS = ["rate_hz", "gaps", "target_valid", "target_smear_mm", "target_sigma_mm", "target_err_mm",
        "wall_valid", "wall_smear_mm", "wall_sigma_mm", "wall_err_mm", "flying_pct"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--target-cm", type=float, default=100.0)
    ap.add_argument("--wall-cm", type=float, default=500.0)
    ap.add_argument("--skip", type=float, default=2.0)
    ap.add_argument("--margin", type=float, default=1.5, help="deg shaved off the target box edges (default 1.5)")
    ap.add_argument("--out")
    a = ap.parse_args()
    rows, info = analyse(a.run, a.target_cm / 100, a.wall_cm / 100, a.skip, a.margin)
    by = defaultdict(list)
    for r in rows:
        by[r["config"]].append(r)
    summ = {n: {k: float(np.nanmean([r[k] for r in rs if k in r])) for k in KEYS if any(k in r for r in rs)}
            for n, rs in by.items()}
    b = info["target_box_deg"]
    print(f"== {Path(a.run).name}: target box az {b[0]:+.0f}..{b[1]:+.0f}, el {b[2]:+.0f}..{b[3]:+.0f} deg "
          f"({info['target_px']} px), wall {info['wall_px']} px; tape target {a.target_cm} cm, wall {a.wall_cm} cm")
    print(f"{'config':10s} {'Hz':>4s} {'gaps':>4s} | {'TARGET valid':>12s} {'smear':>6s} {'σ':>5s} {'err':>7s} |"
          f" {'WALL valid':>10s} {'smear':>6s} {'σ':>5s} {'err':>7s} | {'flying %':>8s}")
    g = lambda d, k, f, s=1: (f.format(d[k] * s) if k in d and np.isfinite(d[k]) else "-")
    for n, d in summ.items():
        print(f"{n:10s} {g(d, 'rate_hz', '{:4.1f}'):>4s} {g(d, 'gaps', '{:4.0f}'):>4s} |"
              f" {g(d, 'target_valid', '{:11.1f}%', 100):>12s} {g(d, 'target_smear_mm', '{:6.1f}'):>6s}"
              f" {g(d, 'target_sigma_mm', '{:5.2f}'):>5s} {g(d, 'target_err_mm', '{:+7.1f}'):>7s} |"
              f" {g(d, 'wall_valid', '{:9.1f}%', 100):>10s} {g(d, 'wall_smear_mm', '{:6.1f}'):>6s}"
              f" {g(d, 'wall_sigma_mm', '{:5.2f}'):>5s} {g(d, 'wall_err_mm', '{:+7.1f}'):>7s} |"
              f" {g(d, 'flying_pct', '{:8.1f}'):>8s}")
    if a.out:
        json.dump(dict(info=info, windows=rows, summary=summ), open(a.out, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
