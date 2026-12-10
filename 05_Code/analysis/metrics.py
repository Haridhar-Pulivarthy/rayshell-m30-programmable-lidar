# Per-run metrics from a drive.sh run dir (numbers refer to tb4-mapping-metrics.md):
#   2.1 valid-return fraction, 3.1 effective scan rate, 3.2 data rate (from the bag)
#   1.4 wall sharpness (from map.pgm)
#   python3 ~/tb4/metrics.py ~/tb4/runs/run2 [--wall X1,Y1,X2,Y2] [--map-frame]
#
# The wall for 1.4 is given in the start-X frame (metres, x along the arrow, y to the robot's left), because each
# run's map frame starts wherever the Create 3's odometry began, not on the X. The script places it in the map with
# the robot's first SLAM pose from the bag. --map-frame takes the wall in map coordinates instead (for a run with no
# bag, e.g. example_run1).
"""Per-run metrics for a mapping run folder (November baseline): valid-return fraction, effective scan rate and
data rate from the bag, and wall sharpness from map.pgm.

    python metrics.py <run folder> [--wall X1,Y1,X2,Y2] [--map-frame]

Prints the metrics; the comment block above explains the wall frame."""
import argparse, math, sys
from pathlib import Path
import numpy as np
import rosbag2_py
from bagread import messages, Poses, yaw, compose

SCAN = '/scan'                 # the topic SLAM consumes (on the M30 robot: the pointcloud_to_laserscan output)
BASE = 'base_link'
FRONT_DEG = 58                 # half-width of the shared front sector, the M30's FOV (±58° of straight ahead)
WALL = (1.0, 0.5, 5.0, 0.5)    # 1.4: the long wall to the robot's left at the start, 1-5 m ahead (start-X frame)
SEARCH = 0.6                   # 1.4: look this far (m) either side of WALL for the wall; parking is only good to ~±4°
BAND = 0.3                     # 1.4: profile half-length (m) either side of the fitted wall line
PROFILES = 10                  # 1.4: number of perpendicular profiles along the wall


# ---------- bag ----------

def mount_yaw(bag, frame):
    """Yaw of the scan frame in base_link, chained through /tf_static."""
    parent = {}
    for _, m, _ in messages(bag, {'/tf_static'}):
        for t in m.transforms:
            parent[t.child_frame_id] = (t.header.frame_id, yaw(t.transform.rotation))
    a = 0.0
    while frame != BASE:
        if frame not in parent:
            sys.exit(f'no /tf_static chain from the scan frame to {BASE}')
        frame, y = parent[frame]
        a += y
    return a


def scan_metrics(bag):
    """2.1 and 3.1 from the scan topic."""
    stamps, full, front = [], [], []
    sector = None
    for _, m, _ in messages(bag, {SCAN}):
        stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        r = np.asarray(m.ranges, dtype=np.float64)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
        if sector is None or len(sector) != len(r):
            off = mount_yaw(bag, m.header.frame_id)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment + off      # beam angle in base_link
            sector = np.abs(np.arctan2(np.sin(a), np.cos(a))) <= math.radians(FRONT_DEG)
        full.append(ok.mean())
        front.append(ok[sector].mean())
    if len(stamps) < 2:
        sys.exit(f'fewer than 2 messages on {SCAN}')
    s = np.sort(np.array(stamps))
    gaps = np.diff(s)
    nominal = np.median(gaps)
    return dict(n=len(s), rate=(len(s) - 1) / (s[-1] - s[0]), nominal=nominal, longest=gaps.max(),
                long_gaps=int((gaps > 2 * nominal).sum()), full=np.mean(full), front=np.mean(front),
                full_min=np.min(full), front_min=np.min(front))


def data_rates(bag):
    """3.2: summed serialized bytes per topic over the bag's duration."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
    size, t0, t1 = {}, None, None
    while r.has_next():
        topic, data, t = r.read_next()
        size[topic] = size.get(topic, 0) + len(data)
        t0 = t if t0 is None else min(t0, t)
        t1 = t if t1 is None else max(t1, t)
    dur = (t1 - t0) * 1e-9
    return {k: v / dur for k, v in size.items()}, dur


def start_pose(bag):
    """The robot's first pose in the map frame (x, y, yaw)."""
    poses = Poses()
    for _, m, _ in messages(bag, {'/tf'}):
        poses.feed(m)
        if poses.map is not None:
            return poses.map
    return None


# ---------- map ----------

def load_map(run):
    meta = {}
    for line in (run / 'map.yaml').read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = (float(v) for v in meta['origin'].strip('[]').split(',')[:2])
    with open(run / meta['image'], 'rb') as f:
        if f.readline().strip() != b'P5':
            sys.exit('map image is not a binary PGM')
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()                                                   # maxval
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)
    occ = img[::-1] == 0          # row 0 = min y; trinary maps write occupied cells as 0
    return occ, res, ox, oy


def wall_sharpness(occ, res, ox, oy, p1, p2):
    """1.4: fit the wall line to the occupied cells near the given segment, then measure its thickness
    (first to last occupied cell) on PROFILES profiles perpendicular to it. Returns (median, profiles, fit) in m."""
    p1, p2 = np.array(p1), np.array(p2)
    d = (p2 - p1) / np.linalg.norm(p2 - p1)
    rows, cols = np.nonzero(occ)
    pts = np.column_stack([ox + (cols + 0.5) * res, oy + (rows + 0.5) * res])
    along = (pts - p1) @ d
    pts = pts[(along >= 0) & (along <= np.linalg.norm(p2 - p1))]
    c = p1
    for band in (SEARCH, BAND, BAND / 2):          # refit on the cells ever closer to the line: clutter drops out
        n = np.array([-d[1], d[0]])
        near = pts[np.abs((pts - c) @ n) <= band]
        if len(near) < 10:
            return None, [], None
        c = near.mean(0)                                               # fitted line through c along d
        _, _, vt = np.linalg.svd(near - c)
        d = vt[0] if vt[0] @ d > 0 else -vt[0]
    n = np.array([-d[1], d[0]])
    a0, a1 = (p1 - c) @ d, (p2 - c) @ d
    h, w = occ.shape
    widths = []
    for s in np.linspace(a0, a1, PROFILES + 2)[1:-1]:                  # skip the segment's ends (corners)
        t = np.arange(-BAND, BAND + 1e-9, res / 4)
        q = c + s * d + np.outer(t, n)
        ci = np.floor((q[:, 0] - ox) / res).astype(int)
        ri = np.floor((q[:, 1] - oy) / res).astype(int)
        inside = (ci >= 0) & (ci < w) & (ri >= 0) & (ri < h)
        hit = np.zeros(len(t), bool)
        hit[inside] = occ[ri[inside], ci[inside]]
        if hit.any():
            k = np.nonzero(hit)[0]
            widths.append(t[k[-1]] - t[k[0]] + res / 4)       # + one sample step: k cells read as k * res
    angle = math.degrees(math.atan2(d[1], d[0]))
    return (float(np.median(widths)) if widths else None), widths, (c, angle, len(near))


# ---------- main ----------

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run')
    ap.add_argument('--wall', help='X1,Y1,X2,Y2 in m: the wall for 1.4 (default: start-X frame %s)' % (WALL,))
    ap.add_argument('--map-frame', action='store_true', help='--wall is in map coordinates, not the start-X frame')
    args = ap.parse_args()
    run = Path(args.run).expanduser()
    bag = str(run / 'bag')
    wall = tuple(float(v) for v in args.wall.split(',')) if args.wall else WALL
    has_bag = (run / 'bag' / 'metadata.yaml').exists()

    print(f'run           {run.name}')
    if has_bag:
        s = scan_metrics(bag)
        print(f'2.1 valid returns   full scan {s["full"] * 100:.1f} % (worst scan {s["full_min"] * 100:.0f} %), '
              f'front ±{FRONT_DEG}° {s["front"] * 100:.1f} % (worst {s["front_min"] * 100:.0f} %)')
        print(f'3.1 scan rate       {s["rate"]:.2f} Hz over {s["n"]} scans, longest gap {s["longest"]:.3f} s, '
              f'{s["long_gaps"]} gaps > 2x the {s["nominal"]:.3f} s median period')
        rates, dur = data_rates(bag)
        print(f'3.2 data rate       over {dur:.1f} s')
        for topic, bps in sorted(rates.items(), key=lambda kv: -kv[1]):
            print(f'      {topic:42s} {bps / 1e3:8.1f} kB/s')
    else:
        print('2.1, 3.1, 3.2       no bag in this run dir')

    if not (run / 'map.yaml').exists():
        print('1.4 wall sharpness  no map in this run dir')
        return
    p1, p2 = wall[:2], wall[2:]
    if not args.map_frame:
        start = start_pose(bag) if has_bag else None
        if start is None:
            print('1.4 wall sharpness  no start pose (no bag?): give the wall in map coordinates with --map-frame')
            return
        p1, p2 = compose(start, (*p1, 0))[:2], compose(start, (*p2, 0))[:2]
    occ, res, ox, oy = load_map(run)
    med, widths, fit = wall_sharpness(occ, res, ox, oy, p1, p2)
    where = f'map ({p1[0]:.2f}, {p1[1]:.2f}) -> ({p2[0]:.2f}, {p2[1]:.2f})'
    if med is None:
        print(f'1.4 wall sharpness  no wall found within {SEARCH} m of {where}')
        return
    c, angle, npts = fit
    print(f'1.4 wall sharpness  {med * 100:.1f} cm median ({med / res:.1f} cells) over {len(widths)} profiles, '
          f'range {min(widths) * 100:.0f}-{max(widths) * 100:.0f} cm')
    print(f'      wall {where}; fitted line through ({c[0]:.2f}, {c[1]:.2f}) at {angle:.1f}°, {npts} cells')


if __name__ == '__main__':
    main()
