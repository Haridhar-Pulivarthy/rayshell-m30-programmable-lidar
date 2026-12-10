#!/usr/bin/env python3
"""Side-by-side picture of what each M30 config looks like, from a parked run with a configs.log sweep.

    python m30_compare.py <run> CFG [CFG ...] [--round 1] [--frames 20] [--out compare.png]

Per config (one column), from the round-N window of that config (first 2 s after the switch skipped):
  1. range image: what the sensor "sees", coloured by distance (resolution and dropouts show here)
  2. intensity image: return strength (log scale); saturation shows as a flat bright blob
  3. top-down close-up of the near target: --frames frames overlaid; a fuzzy, thick line = smear
  4. top-down close-up of the far wall: same; a thick band = jitter
Plus the OAK-D colour frame from the first window for context.
"""
import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m30_sweep import windows  # noqa: E402
from m30_wall import bag_of  # noqa: E402

CLOUD = "/m30/points_0"
CAM = "/oakd/rgb/preview/image_raw"
SKIP_S = 2.0
BAND = (-3.0, 10.0)        # elevation band (deg) for the top-down views


def decode(m):
    off = {f.name: f.offset for f in m.fields}
    raw = np.asarray(m.data, dtype=np.uint8).reshape(m.height * m.width, m.point_step)
    p = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1)
    inten = raw[:, off["intensity"]:off["intensity"] + 2].copy().view(np.uint16)[:, 0].astype(float)
    bad = (p == 0).all(1) | ~np.isfinite(p).all(1)
    p[bad] = np.nan
    inten[bad] = np.nan
    return p.reshape(m.height, m.width, 3), inten.reshape(m.height, m.width)


def collect(run, cfgs, rnd, nfr):
    W = windows(run, 0)
    want = {}
    for c in cfgs:
        hits = [w for w in W if w[0] == c]
        if len(hits) < rnd:
            sys.exit(f"{c}: no round-{rnd} window in {run}/configs.log")
        _, _, t0, t1 = hits[rnd - 1]
        want[c] = (t0 + SKIP_S * 1e9, t1)
    got = {c: [] for c in cfgs}
    cam = None
    lo = min(v[0] for v in want.values())
    hi = max(v[1] for v in want.values())
    with AnyReader([bag_of(run)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        conns = [c for c in r.connections if c.topic in (CLOUD, CAM)]
        for con, t, raw in r.messages(connections=conns, start=int(lo), stop=int(hi)):
            if con.topic == CAM:
                if cam is None:
                    m = r.deserialize(raw, con.msgtype)
                    img = np.asarray(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
                    cam = img[..., ::-1] if m.encoding.lower().startswith("bgr") else img
                continue
            for c, (a, b) in want.items():
                if a <= t < b and len(got[c]) < nfr:
                    got[c].append(decode(r.deserialize(raw, con.msgtype)))
            if all(len(v) >= nfr for v in got.values()) and cam is not None:
                break
    return got, cam


def view_angles(P):
    """Per-row elevation and per-column azimuth (deg) of an organized cloud (h, w, 3)."""
    az = np.degrees(np.arctan2(P[..., 1], P[..., 0]))
    el = np.degrees(np.arctan2(P[..., 2], np.hypot(P[..., 0], P[..., 1])))
    with np.errstate(all="ignore"):
        return np.nanmedian(el, 1), np.nanmedian(az, 0)


def orient(img, row_el, col_az):
    """Flip so up = +elevation and left = +azimuth (robot's left), like looking out from the sensor."""
    if np.nanmean(np.diff(row_el)) > 0:
        img = img[::-1]
    if np.nanmean(np.diff(col_az)) < 0:
        img = img[:, ::-1]
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("cfgs", nargs="+")
    ap.add_argument("--round", type=int, default=1)
    ap.add_argument("--frames", type=int, default=20)
    ap.add_argument("--title", default="")
    ap.add_argument("--out", default="compare.png")
    a = ap.parse_args()
    got, cam = collect(a.run, a.cfgs, a.round, a.frames)

    # near target / wall from the first config's frames: ranges inside the elevation band
    P0 = np.concatenate([f[0].reshape(-1, 3) for f in got[a.cfgs[0]]])
    el0 = np.degrees(np.arctan2(P0[:, 2], np.hypot(P0[:, 0], P0[:, 1])))
    P0 = P0[(el0 > BAND[0]) & (el0 < BAND[1]) & np.isfinite(P0).all(1)]
    near = P0[P0[:, 0] < 2.0]
    far = P0[P0[:, 0] > 3.0]
    bx = np.median(near[:, 0])
    by = np.percentile(near[:, 1], [2, 98])
    wx = np.median(far[:, 0])

    n = len(a.cfgs)
    fig, ax = plt.subplots(4, n + 1, figsize=(3.3 * (n + 1), 12.5),
                           gridspec_kw=dict(height_ratios=[1, 1, 1.1, 1.1]))
    for k, c in enumerate(a.cfgs):
        F = got[c]
        P, I = F[len(F) // 2]
        row_el, col_az = view_angles(P)
        rng = np.linalg.norm(P, axis=2)
        h, w = rng.shape
        im = ax[0, k].imshow(orient(rng, row_el, col_az), cmap="turbo_r", vmin=0.5, vmax=6.0, aspect="auto",
                             interpolation="nearest")
        ax[0, k].set_title(f"{c}\n{w}×{h} px, {np.isfinite(rng).mean() * 100:.0f} % returns", fontsize=10)
        ax[1, k].imshow(orient(np.log10(I + 1), row_el, col_az), cmap="gray", vmin=0.5, vmax=4.0, aspect="auto",
                        interpolation="nearest")
        # top-down overlays (x forward, y left: plot -y on the horizontal axis so left is left)
        for row, (x0, ylim, span) in ((2, (bx, by, 0.10)), (3, (wx, (-1.5, 1.5), 0.10))):
            for P_, _ in F:
                Q = P_.reshape(-1, 3)
                el = np.degrees(np.arctan2(Q[:, 2], np.hypot(Q[:, 0], Q[:, 1])))
                s = (el > BAND[0]) & (el < BAND[1]) & np.isfinite(Q).all(1)
                s &= (np.abs(Q[:, 0] - x0) < span) & (Q[:, 1] > ylim[0]) & (Q[:, 1] < ylim[1])
                ax[row, k].plot(-Q[s, 1], (Q[s, 0] - x0) * 1000, ",", color="C0", alpha=0.6)
            ax[row, k].set_ylim(-60, 60)
            ax[row, k].set_xlim(-ylim[1], -ylim[0])
            ax[row, k].grid(alpha=0.3)
        for r in range(2):
            ax[r, k].set_xticks([]), ax[r, k].set_yticks([])
    ax[2, 0].set_ylabel(f"near target (~{bx:.2f} m)\ndepth about its median, mm")
    ax[3, 0].set_ylabel(f"far wall (~{wx:.2f} m)\ndepth about its median, mm")
    ax[0, 0].set_ylabel("range image")
    ax[1, 0].set_ylabel("intensity (log)")
    for r in (2, 3):
        ax[r, n // 2].set_xlabel("sideways (m), robot's left = left")
    # context column
    for r in range(4):
        ax[r, n].axis("off")
    if cam is not None:
        ax[0, n].imshow(cam)
        ax[0, n].set_title("OAK-D camera", fontsize=10)
    fig.colorbar(im, ax=ax[1, n], orientation="horizontal", fraction=0.5, label="range (m)")
    ax[2, n].text(0, 0.5, f"{a.frames} frames overlaid\nper config.\nThin line = sharp.\nThick/fuzzy = smear\n"
                  f"(near) or jitter (far).", fontsize=10, va="center")
    fig.suptitle(a.title or f"{Path(a.run).name}, round {a.round}", fontsize=13)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print("wrote", a.out)


if __name__ == "__main__":
    main()
