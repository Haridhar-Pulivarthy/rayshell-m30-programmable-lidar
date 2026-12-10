#!/usr/bin/env python3
"""Drift, jitter and 3D map from one M30 drive bag (tb8 floor run, 11-17).

Needs kiss-icp, rosbags, polyscope and matplotlib:
  python m30_drift.py ~/tb4/runs/floor_1117/floor_1117            # analyse, writes into the bag's parent dir
  python m30_drift.py ~/tb4/runs/floor_1117/floor_1117 --view     # 3D viewer of the written maps + paths

Outputs: summary.json, traj.csv, traj.png, map_kiss.ply, map_odom.ply.
The drive should start and end parked on the same spot, same heading, still for >= 10 s each.
A still end is required; without a still start, the first 0.5 s of clouds is the start pose and start jitter is skipped.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path

import numpy as np

CLOUD = "/m30/points_0"
ODOM = "/odom"
# m ahead of base_link. tb8 (11-17): 0.13, "front tip of the top plate", not measured. Bot 7 (11-23): 0, "fairly central".
SENSOR_X = float(os.environ.get("M30_X", 0.13))
STILL_V, STILL_W, STILL_MIN_S = 0.005, 0.01, 10.0  # m/s, rad/s, s
START_S = 0.5  # s of clouds used as the start pose when the drive has no still start
MAP_EVERY, MAP_VOXEL = 5, 0.05  # every 5th cloud, 5 cm voxels
RANGE_BINS = [(0, 2), (2, 5), (5, 10), (10, 26)]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def se2(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = x, y
    return T


def yaw_of_T(T):
    return math.atan2(T[1, 0], T[0, 0])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def xyz(m):
    """(H*W, 3) float32 from a PointCloud2; NaN where the pixel has no return."""
    off = {f.name: f.offset for f in m.fields}
    raw = np.asarray(m.data, dtype=np.uint8).reshape(m.height * m.width, m.point_step)
    return np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1)


def voxel(p, size):
    _, idx = np.unique(np.floor(p / size).astype(np.int64), axis=0, return_index=True)
    return p[idx]


def read_odom(reader):
    conns = [c for c in reader.connections if c.topic == ODOM]
    rows = []
    for c, _, raw in reader.messages(connections=conns):
        m = reader.deserialize(raw, c.msgtype)
        p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        rows.append((stamp(m.header), p.x, p.y, yaw_of(q),
                     math.hypot(tw.linear.x, tw.linear.y), abs(tw.angular.z)))
    return np.array(rows)


def still_windows(od):
    """Every run of odom samples below the still thresholds lasting >= STILL_MIN_S, as (t0, t1)."""
    still = (od[:, 4] < STILL_V) & (od[:, 5] < STILL_W)
    segs, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        if start is not None and (not s or i == len(still) - 1):
            end = i if s else i - 1
            if od[end, 0] - od[start, 0] >= STILL_MIN_S:
                segs.append((od[start, 0], od[end, 0]))
            start = None
    return segs


def odom_at(od, t):
    i = int(np.clip(np.searchsorted(od[:, 0], t), 1, len(od) - 1))
    a, b = od[i - 1], od[i]
    f = 0.0 if b[0] == a[0] else float(np.clip((t - a[0]) / (b[0] - a[0]), 0, 1))
    return se2(a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * wrap(b[3] - a[3]))


def floor_fit(pts):
    """Plane z = a x + b y + c through the points below the sensor; None if the floor isn't seen."""
    p = pts[np.isfinite(pts).all(1)]
    p = p[p[:, 2] < -0.15]
    if len(p) < 500:
        return None
    keep = np.ones(len(p), bool)
    for _ in range(5):
        A = np.c_[p[keep, :2], np.ones(keep.sum())]
        (a, b, c), *_ = np.linalg.lstsq(A, p[keep, 2], rcond=None)
        keep = np.abs(p[:, 2] - (a * p[:, 0] + b * p[:, 1] + c)) < 0.03
    n = np.array([-a, -b, 1.0]) / math.sqrt(a * a + b * b + 1)
    return dict(height_m=float(-c * n[2]), normal=n.tolist(), inliers=int(keep.sum()),
                slope_x_deg=float(math.degrees(math.atan(a))), slope_y_deg=float(math.degrees(math.atan(b))))


def sensor_in_base(floor):
    """base_link <- sensor: SENSOR_X ahead, floor height up, rotated so the fitted floor is level."""
    T = np.eye(4)
    T[:3, 3] = SENSOR_X, 0.0, floor["height_m"] if floor else 0.39
    if floor:
        n, z = np.array(floor["normal"]), np.array([0.0, 0.0, 1.0])
        v, c = np.cross(n, z), float(n @ z)
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        T[:3, :3] = np.eye(3) + K + K @ K / (1 + c)
    return T


def range_jitter(imgs):
    R = np.stack(imgs)
    valid = np.isfinite(R) & (R > 0)
    ok = valid.mean(0) >= 0.9
    Rm = np.where(valid, R, np.nan)[:, ok]
    std, mean = np.nanstd(Rm, 0), np.nanmean(Rm, 0)
    out = dict(frames=len(imgs), pixels=int(ok.sum()),
               median_std_mm=float(np.median(std) * 1e3), p90_std_mm=float(np.percentile(std, 90) * 1e3), by_range={})
    for a, b in RANGE_BINS:
        s = std[(mean >= a) & (mean < b)]
        if len(s):
            out["by_range"][f"{a}-{b} m"] = dict(pixels=int(len(s)), median_std_mm=float(np.median(s) * 1e3))
    return out


def pose_spread(Ts):
    xy = np.array([T[:2, 3] for T in Ts])
    yaw = np.unwrap([yaw_of_T(T) for T in Ts])
    return dict(xy_std_mm=float(np.linalg.norm(xy.std(0)) * 1e3), yaw_std_deg=float(math.degrees(np.std(yaw))))


def mean_pose(Ts):
    xy = np.mean([T[:2, 3] for T in Ts], 0)
    yaw = math.atan2(np.mean([math.sin(yaw_of_T(T)) for T in Ts]), np.mean([math.cos(yaw_of_T(T)) for T in Ts]))
    return se2(xy[0], xy[1], yaw)


def loop_error(Ts, times, w0, w1):
    a = mean_pose([T for T, t in zip(Ts, times) if w0[0] <= t <= w0[1]])
    b = mean_pose([T for T, t in zip(Ts, times) if w1[0] <= t <= w1[1]])
    d = np.linalg.inv(a) @ b
    return dict(xy_m=float(np.linalg.norm(d[:2, 3])), yaw_deg=float(math.degrees(yaw_of_T(d))))


def write_ply(path, p):
    p = np.ascontiguousarray(p, dtype=np.float32)
    with open(path, "wb") as f:
        f.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(p)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n".encode())
        f.write(p.tobytes())


def read_ply(path):
    data = Path(path).read_bytes()
    return np.frombuffer(data[data.index(b"end_header\n") + 11:], dtype=np.float32).reshape(-1, 3)


def analyse(bag, out):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    cfg = KISSConfig()
    cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = 25.2, 0.3, False  # sensor max range; no per-point times
    cfg.mapping.voxel_size = cfg.data.max_range / 100.0  # KISS-ICP's own default rule
    kiss = KissICP(cfg)

    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        od = read_odom(reader)
        wins = still_windows(od)
        if not wins:
            raise SystemExit("need a still end (parked >= 10 s), found no still window")
        # no still start (drove off at once, proper-1 11-23): the first START_S of clouds stands in, start jitter skipped
        start_still = len(wins) > 1
        w0, w1, wf = (wins[0] if start_still else None), wins[-1], wins[0]  # wf: floor fit window
        conns = [c for c in reader.connections if c.topic == CLOUD]
        n_clouds = sum(c.msgcount for c in conns)
        poses, times, chunks, still = [], [], [], ([], [])
        floor = None
        for i, (c, _, raw) in enumerate(reader.messages(connections=conns)):
            m = reader.deserialize(raw, c.msgtype)
            t, pts = stamp(m.header), xyz(m)
            if w0 is None:
                w0 = (t, t + START_S)
            for k, w in enumerate((w0, w1)):
                if w[0] <= t <= w[1]:
                    still[k].append(np.linalg.norm(pts, axis=1))
            if floor is None and wf[0] <= t <= wf[1]:
                floor = floor_fit(pts)
            v = pts[np.isfinite(pts).all(1)].astype(np.float64)
            kiss.register_frame(v, np.zeros(len(v)))
            poses.append(kiss.last_pose.copy())
            times.append(t)
            if i % MAP_EVERY == 0:
                chunks.append((i, voxel(v, MAP_VOXEL)))
            if i % 500 == 0:
                print(f"{i}/{n_clouds} clouds", flush=True)

    T_bs = sensor_in_base(floor)
    T_sb = np.linalg.inv(T_bs)
    kiss_base = [T_bs @ T @ T_sb for T in poses]  # world = base_link at the first cloud
    o0 = np.linalg.inv(odom_at(od, times[0]))
    odom_base = [o0 @ odom_at(od, t) for t in times]

    div = np.array([np.linalg.norm(a[:2, 3] - b[:2, 3]) for a, b in zip(kiss_base, odom_base)])
    path_len = float(np.sum(np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2]))))
    summary = dict(
        bag=str(bag), clouds=len(times), duration_s=float(times[-1] - times[0]), odom_path_m=path_len,
        still_start=start_still,
        still_start_s=[w0[0] - times[0], w0[1] - times[0]], still_end_s=[w1[0] - times[0], w1[1] - times[0]],
        floor_fit=floor, sensor_x_assumed_m=SENSOR_X,
        loop_error=dict(kiss=loop_error(kiss_base, times, w0, w1), odom=loop_error(odom_base, times, w0, w1)),
        kiss_vs_odom_xy_m=dict(max=float(div.max()), final=float(div[-1])),
        pose_jitter_kiss=dict(start=pose_spread([T for T, t in zip(kiss_base, times) if w0[0] <= t <= w0[1]]) if start_still else None,
                              end=pose_spread([T for T, t in zip(kiss_base, times) if w1[0] <= t <= w1[1]])),
        range_jitter=dict(start=range_jitter(still[0]) if start_still else None, end=range_jitter(still[1])),
        kiss_config=dict(max_range=cfg.data.max_range, min_range=cfg.data.min_range,
                         voxel_size=cfg.mapping.voxel_size, deskew=cfg.data.deskew),
    )
    (out / "summary.json").write_text(json.dumps(summary, indent=2))

    with open(out / "traj.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "kiss_x", "kiss_y", "kiss_yaw", "odom_x", "odom_y", "odom_yaw"])
        for t, a, b in zip(times, kiss_base, odom_base):
            w.writerow([f"{t - times[0]:.3f}", *(f"{v:.4f}" for v in (a[0, 3], a[1, 3], yaw_of_T(a), b[0, 3], b[1, 3], yaw_of_T(b)))])

    for name, Ts in (("kiss", kiss_base), ("odom", odom_base)):
        # sensor points -> base_link (T_bs) -> world at that cloud's base pose
        world = [((Ts[i] @ T_bs) @ np.c_[p, np.ones(len(p))].T).T[:, :3] for i, p in chunks]
        write_ply(out / f"map_{name}.ply", voxel(np.concatenate(world), MAP_VOXEL))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    k = np.array([T[:2, 3] for T in kiss_base])
    o = np.array([T[:2, 3] for T in odom_base])
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    ax[0].plot(k[:, 0], k[:, 1], label="KISS-ICP (M30)")
    ax[0].plot(o[:, 0], o[:, 1], label="wheel odom")
    ax[0].plot(0, 0, "k*", ms=12, label="start")
    ax[0].set_aspect("equal")
    ax[0].legend()
    ax[0].set_title("Path, top-down (m)")
    ax[1].plot(np.array(times) - times[0], div)
    ax[1].set_xlabel("s")
    ax[1].set_ylabel("m")
    ax[1].set_title("KISS-ICP vs odom, xy distance")
    fig.tight_layout()
    fig.savefig(out / "traj.png", dpi=120)
    print(json.dumps(summary, indent=2))


def view(out):
    import polyscope as ps
    ps.init()
    ps.set_up_dir("z_up")
    for name in ("kiss", "odom"):
        p = read_ply(out / f"map_{name}.ply")
        pc = ps.register_point_cloud(f"map_{name}", p, radius=0.0015, enabled=name == "kiss")
        pc.add_scalar_quantity("height", p[:, 2], enabled=True)
    rows = np.loadtxt(out / "traj.csv", delimiter=",", skiprows=1)
    for name, cols in (("path_kiss", (1, 2)), ("path_odom", (4, 5))):
        xy = rows[:, cols]
        nodes = np.c_[xy, np.zeros(len(xy))]
        ps.register_curve_network(name, nodes, "line", radius=0.002)
    ps.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--view", action="store_true")
    a = ap.parse_args()
    out = a.out or a.bag.parent
    out.mkdir(parents=True, exist_ok=True)
    view(out) if a.view else analyse(a.bag, out)


if __name__ == "__main__":
    main()
