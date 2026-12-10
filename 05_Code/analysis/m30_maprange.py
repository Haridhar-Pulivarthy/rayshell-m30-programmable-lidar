#!/usr/bin/env python3
"""Mapping runs: how much long-range data each frame carries, per active config (added 6 Dec 2026 for the report).
    python m30_maprange.py <run>... [--csv out.csv]
Per M30 frame of the Pi bag: valid points, share of valid points beyond 3 m and beyond 6 m (range from the sensor).
For D runs the active config per frame comes from configs.log (send confirmed + 1.2 s switch latency), so the
numbers are split into D_FAR / D_NEAR time. Answers: did D's near setting cost SLAM its distant wall returns?"""
import argparse, csv, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from m30_compare import CLOUD, decode  # noqa: E402
TS = get_typestore(Stores.ROS2_JAZZY)
LAT = 1.2

def switches(run):
    f = HERE / 'runs' / run / 'configs.log'
    out = []
    if f.exists():
        for ln in open(f):
            p = ln.split()
            if ln.startswith('#') or len(p) < 3: continue
            if p[0] in ('round', 'end'): p = p[2:]
            try: out.append((float(p[1]) + LAT, p[2]))
            except ValueError: pass
    return sorted(out)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--csv'); a = ap.parse_args()
    rows = []
    for run in a.runs:
        sw = switches(run); acc = {}
        with AnyReader([HERE / 'runs' / run / 'pi_bag'], default_typestore=TS) as r:
            for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic == CLOUD]):
                ts = t * 1e-9
                cfg = 'DEFAULT (power-on)'
                for s, n in sw:
                    if s <= ts: cfg = n
                m = r.deserialize(raw, c.msgtype)
                p, _ = decode(m)
                rng = np.linalg.norm(p.reshape(-1, 3), axis=1); rng = rng[np.isfinite(rng)]
                d = acc.setdefault(cfg, dict(n=0, pts=0.0, gt3=0.0, gt6=0.0))
                d['n'] += 1; d['pts'] += len(rng); d['gt3'] += (rng > 3).sum(); d['gt6'] += (rng > 6).sum()
        tot = sum(d['n'] for d in acc.values())
        for cfg, d in sorted(acc.items()):
            row = dict(run=run, config=cfg, frames=d['n'], time_share_pct=round(100 * d['n'] / tot, 1),
                       pts_per_frame=round(d['pts'] / d['n']), pct_beyond_3m=round(100 * d['gt3'] / d['pts'], 2),
                       pct_beyond_6m=round(100 * d['gt6'] / d['pts'], 2))
            rows.append(row); print(row, flush=True)
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

if __name__ == '__main__':
    main()
