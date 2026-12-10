#!/usr/bin/env python3
"""Per-configuration wall metrics for an m30_cfg.sh sweep: one recording, many scan configurations, robot parked.

    python m30_sweep.py <run>:<tape cm> [<run>:<tape cm> ...] [--roi-deg 10] [--skip 2] [--out f.json]

<run> = a drive_m30.sh run dir with pi_bag/ and configs.log (written by m30_cfg.sh). Windows: from each config's send
returning (Pi clock, = the Pi bag's clock) + --skip s, to the next send. Per window, the m30_wall.py metrics (same ROI,
plane fit, centre 3x3, thickness = smear) on /m30/points_0, plus:
  rate / gaps   frames per second, frame gaps > 2x the median period
  img valid     fraction of the WHOLE image with a return (not just the straight-ahead ROI)
  elev          5th..95th percentile elevation (deg, +z up in the sensor frame) of returns: UPPER -> which sign is up
  vs1 rate      frames/s on /m30/points_1 (2-band configs: OVERLAP, FLOORBAND)
  switch        seconds from the send starting to the first frame that looks like the new config (image size changes,
                or the whole-image valid count crosses halfway from the old window's median to the new one's); only
                reported when the two windows differ clearly.
Then the mean per configuration over its windows (rounds).
"""
import argparse
import json
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m30_wall import EL_MIN, bag_of, plane_fit, xyz  # noqa: E402

VS = [f"/m30/points_{i}" for i in range(4)]
LAST_S = 30.0       # s: last window length (after that the robot may be stopped or moved)
TRIM_S = 3.0        # s: dropped at the start of the bag (driver start)
LINE = re.compile(r"(?:^|\s)(\d{10}\.\d+) (\d{10}\.\d+) (\S+) http=(\d+)")


def windows(run, skip):
    """[(name, t_send, t_start, t_end)] in ns from configs.log; t_end = next send (last: open-ended)."""
    sends = []
    for ln in open(Path(run) / "configs.log"):
        m = LINE.search(ln)
        if m and m.group(4) == "200":
            sends.append((m.group(3), float(m.group(1)), float(m.group(2))))
    sends.sort(key=lambda s: s[1])
    # "start" = the still period before the first send (settings as at start: m30_settings_start.txt), from 3 s after
    # the bag starts; the last window ends LAST_S after its send (the robot gets stopped/docked some time after).
    out = [("start", 0.0, -1.0, sends[0][1] * 1e9)] if sends else []
    for i, (name, t0, t1) in enumerate(sends):
        t_end = sends[i + 1][1] if i + 1 < len(sends) else t1 + LAST_S
        out.append((name, t0 * 1e9, (t1 + skip) * 1e9, t_end * 1e9))
    return out


def wall_metrics(F, tape_m):
    """m30_wall.one() on already-loaded ROI frames F (frames, pixels, 3), NaN = no return."""
    valid = np.isfinite(F).all(2)
    mean = np.nanmean(np.where(valid[..., None], F, np.nan), 0)
    seen = valid.mean(0) >= 0.5
    if seen.sum() < 20:
        return dict(note=f"only {int(seen.sum())} ROI pixels with returns")
    # start the plane fit from the dominant range (the wall), so something partly in view (d1_b2_7m: ~12 % of the ROI
    # at 3-6 m) can't pull the fit onto a wrong plane
    rng = np.linalg.norm(mean, axis=1)
    h, e = np.histogram(rng[seen], bins=np.arange(0, np.nanmax(rng[seen]) + 0.2, 0.1))
    mode = e[np.argmax(h)] + 0.05
    seen &= np.abs(rng - mode) < 0.5
    n, d, inl = plane_fit(mean[seen])
    wall = np.flatnonzero(seen)[inl]
    out_extra = dict(roi_off_wall=float(1 - seen.sum() / max(1, (valid.mean(0) >= 0.5).sum())))
    R = np.linalg.norm(F[:, wall], axis=2)
    std = np.nanstd(R, 0)
    rays = mean[wall] / np.linalg.norm(mean[wall], axis=1, keepdims=True)
    c9 = np.argsort(-(rays @ n))[:9]
    Rc = np.nanmean(R[:, c9], 1)
    thick = [np.sqrt(np.mean((F[k, wall][valid[k, wall]] @ n - d) ** 2)) for k in range(len(F)) if valid[k, wall].any()]
    out = dict(wall_px=int(len(wall)), roi_valid=float(valid[:, wall].mean()), wall_dist_m=float(d),
               incidence_deg=float(np.degrees(np.arccos(min(1.0, abs(n[0]))))),
               centre_m=float(np.nanmean(Rc)), sigma_mm=float(np.nanstd(Rc) * 1e3),
               precision_mm=float(np.nanmean(std) * 1e3), smear_mm=float(np.nanmedian(thick) * 1e3))
    out.update(out_extra)
    if tape_m is not None:
        out["centre_err_mm"] = (out["centre_m"] - tape_m) * 1e3
    return out


def analyse(run, tape_m, roi_deg, skip):
    W = windows(run, skip)
    if not W:
        sys.exit(f"{run}: no accepted sends in configs.log")
    roi = {}                                   # window -> ROI pixel index (set from its first full frame)
    frames = defaultdict(list)                 # window -> ROI points per frame
    shape = {}                                 # window -> (h, w) of its first frame
    stamps = defaultdict(list)                 # window -> receive times (ns) of VS0 frames
    vs1 = defaultdict(int)
    elev = defaultdict(list)
    timeline = []                              # (t, h*w, valid count) of every VS0 frame, for the switch latency
    win_of = lambda t: next((i for i, w in enumerate(W) if w[2] <= t < w[3]), None)
    with AnyReader([bag_of(run)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        conns = [c for c in r.connections if c.topic in VS[:2]]
        if not any(c.topic == VS[0] for c in conns):
            sys.exit(f"{run}: no {VS[0]} in the bag")
        first = next(t for c, t, _ in r.messages(connections=conns) if c.topic == VS[0])
        if W[0][0] == "start":
            W[0] = ("start", first, first + TRIM_S * 1e9, W[0][3])
        for c, t, raw in r.messages(connections=conns):
            if c.topic == VS[1]:
                i = win_of(t)
                if i is not None:
                    vs1[i] += 1
                continue
            m = r.deserialize(raw, c.msgtype)
            p = xyz(m)
            p[(p == 0).all(1)] = np.nan                         # zero = no return, if the driver writes zeros
            ok = np.isfinite(p).all(1)
            timeline.append((t, m.height * m.width, int(ok.sum())))
            i = win_of(t)
            if i is None:
                continue
            if i not in shape:
                shape[i] = (m.height, m.width)
            if (m.height, m.width) != shape[i]:
                continue                                        # straggler from the previous config
            stamps[i].append(t)
            if len(stamps[i]) % 10 == 1 and ok.any():           # elevation spread, sampled
                q = p[ok]
                elev[i].append(np.degrees(np.arctan2(q[:, 2], np.hypot(q[:, 0], q[:, 1]))))
            if i not in roi:
                az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
                el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
                roi[i] = np.flatnonzero(ok & (np.abs(az) < roi_deg) & (el > EL_MIN) & (el < roi_deg))
            frames[i].append(p[roi[i]] if len(roi[i]) else np.empty((0, 3)))
    T = np.array(timeline, dtype=float)
    rows = []
    for i, (name, t_send, t_start, t_end) in enumerate(W):
        row = dict(window=i, config=name, t_send=t_send / 1e9)
        st = np.array(stamps.get(i, []), dtype=float)
        if len(st) < 10:
            row["note"] = f"{len(st)} frames"
            rows.append(row)
            continue
        dur = (st[-1] - st[0]) / 1e9
        per = np.diff(st) / 1e9
        row.update(frames=len(st), seconds=round(dur, 1), rate_hz=(len(st) - 1) / dur,
                   gaps=int((per > 2 * np.median(per)).sum()), shape=list(shape[i]), vs1_hz=vs1.get(i, 0) / dur)
        sel = (T[:, 0] >= t_start) & (T[:, 0] < min(t_end, T[-1, 0] + 1))
        row["img_valid"] = float(np.median(T[sel, 2] / T[sel, 1])) if sel.any() else float("nan")
        if elev.get(i):
            e = np.concatenate(elev[i])
            row["elev_p5"], row["elev_p95"] = float(np.percentile(e, 5)), float(np.percentile(e, 95))
        F = np.stack(frames[i]) if len({len(f) for f in frames[i]}) == 1 else None
        if F is not None and F.shape[1] >= 50:
            row.update(wall_metrics(F, tape_m))
        else:
            row["note"] = "ROI too small or changing"
        # switch latency vs. the previous window
        if i > 0 and rows and "img_valid" in rows[-1]:
            prev = W[i - 1]
            old = (T[:, 0] >= prev[2]) & (T[:, 0] < prev[3])
            if old.any() and sel.any():
                ov, nv = np.median(T[old, 2]), np.median(T[sel, 2])
                osz, nsz = np.median(T[old, 1]), np.median(T[sel, 1])
                after = T[T[:, 0] >= t_send]
                hit = None
                if osz != nsz:
                    k = np.flatnonzero(after[:, 1] == nsz)
                    hit = after[k[0], 0] if len(k) else None
                elif abs(nv - ov) > 0.1 * max(ov, nv, 1):
                    mid = (ov + nv) / 2
                    k = np.flatnonzero((after[:, 2] - mid) * np.sign(nv - ov) > 0)
                    hit = after[k[0], 0] if len(k) else None
                if hit is not None:
                    row["switch_s"] = (hit - t_send) / 1e9
        rows.append(row)
    return rows


def summary(rows):
    keys = ["rate_hz", "gaps", "img_valid", "roi_valid", "centre_err_mm", "sigma_mm", "precision_mm", "smear_mm",
            "vs1_hz", "switch_s", "elev_p5", "elev_p95"]
    by = defaultdict(list)
    for r in rows:
        by[r["config"]].append(r)
    out = {}
    for name, rs in by.items():
        out[name] = {k: float(np.nanmean([r[k] for r in rs if k in r])) for k in keys if any(k in r for r in rs)}
        out[name]["windows"] = len(rs)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="<run dir>[:<tape cm from the front face>]")
    ap.add_argument("--roi-deg", type=float, default=10.0)
    ap.add_argument("--skip", type=float, default=2.0, help="seconds dropped after each send returns (default 2)")
    ap.add_argument("--out", help="JSON with every window and the per-config summary")
    a = ap.parse_args()
    allres = {}
    for s in a.runs:
        run, _, cm = s.rpartition(":") if re.search(r":[\d.]+$", s) else (s, "", "")
        rows = analyse(run, float(cm) / 100 if cm else None, a.roi_deg, a.skip)
        summ = summary(rows)
        allres[Path(run).name] = dict(tape_cm=float(cm) if cm else None, windows=rows, summary=summ)
        print(f"\n== {Path(run).name}  (tape {cm or '?'} cm)")
        print(f"{'config':14s} {'n':>2s} {'Hz':>5s} {'gaps':>4s} {'img%':>5s} {'roi%':>5s} {'err mm':>7s} {'σ mm':>6s}"
              f" {'prec':>6s} {'smear':>6s} {'vs1 Hz':>6s} {'switch s':>8s} {'elev 5..95':>11s}")
        f = lambda d, k, fmt: (fmt.format(d[k]) if k in d and np.isfinite(d[k]) else "-")
        for name, d in summ.items():
            print(f"{name:14s} {d['windows']:2d} {f(d, 'rate_hz', '{:5.1f}'):>5s} {f(d, 'gaps', '{:4.0f}'):>4s}"
                  f" {f({k: v * 100 for k, v in d.items() if k in ('img_valid',)}, 'img_valid', '{:5.1f}'):>5s}"
                  f" {f({k: v * 100 for k, v in d.items() if k in ('roi_valid',)}, 'roi_valid', '{:5.1f}'):>5s}"
                  f" {f(d, 'centre_err_mm', '{:+7.1f}'):>7s} {f(d, 'sigma_mm', '{:6.2f}'):>6s}"
                  f" {f(d, 'precision_mm', '{:6.2f}'):>6s} {f(d, 'smear_mm', '{:6.1f}'):>6s}"
                  f" {f(d, 'vs1_hz', '{:6.1f}'):>6s} {f(d, 'switch_s', '{:8.2f}'):>8s}"
                  f" {f(d, 'elev_p5', '{:+5.0f}'):>5s}..{f(d, 'elev_p95', '{:+.0f}'):<4s}")
        notes = [f"w{r['window']} {r['config']}: {r['note']}" for r in rows if "note" in r]
        if notes:
            print("notes: " + "; ".join(notes))
    if a.out:
        json.dump(allres, open(a.out, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
