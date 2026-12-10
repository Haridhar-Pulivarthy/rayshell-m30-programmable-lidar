#!/usr/bin/env python3
"""Where did the robot really end, relative to where it started? Independent of SLAM: ICP between the RPLiDAR
(/scan, 360 deg, not used by the M30 SLAM) at the start and at the end of a mapping run, while parked on the X.
Compares that with SLAM's own return error (map frame) and wheel odometry.
    python m30_xreturn.py <run>..."""
import math, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
TS = get_typestore(Stores.ROS2_JAZZY)


def load(run):
    S, O, TF = [], [], []
    with AnyReader([HERE / 'runs' / run / 'bag'], default_typestore=TS) as r:
        cs = [c for c in r.connections if c.topic in ('/scan', '/odom', '/tf')]
        mo = None
        for c, t, raw in r.messages(connections=cs):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/scan':
                rr = np.asarray(m.ranges, float); a = m.angle_min + m.angle_increment * np.arange(len(rr))
                ok = np.isfinite(rr) & (rr > 0.2) & (rr < 8)
                S.append((t / 1e9, np.c_[rr[ok] * np.cos(a[ok]), rr[ok] * np.sin(a[ok])]))
            elif c.topic == '/odom':
                p = m.pose.pose; q = p.orientation
                O.append((t / 1e9, p.position.x, p.position.y, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z)))
            else:
                for tr in m.transforms:
                    if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                        q = tr.transform.rotation
                        TF.append((t / 1e9, tr.transform.translation.x, tr.transform.translation.y,
                                   math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z)))
    return S, np.array(O), np.array(TF)


def still(O, which):
    """time window when the robot is parked at the start (first) or end (last): odom speed ~0"""
    v = np.hypot(np.diff(O[:, 1]), np.diff(O[:, 2])) / np.maximum(np.diff(O[:, 0]), 1e-3)
    w = np.abs(np.diff(np.unwrap(O[:, 3]))) / np.maximum(np.diff(O[:, 0]), 1e-3)
    mov = np.flatnonzero((v > 0.01) | (w > 0.02))
    return (O[0, 0], O[mov[0], 0] - 0.3) if which == 'start' else (O[mov[-1] + 1, 0] + 0.5, O[-1, 0])


class cKDTree:   # brute force nearest neighbour (scipy is not in this venv); fine for ~2k points
    def __init__(self, P):
        self.P = P
    def query(self, Q):
        D = ((Q[:, None, :] - self.P[None, :, :]) ** 2).sum(-1)
        j = D.argmin(1)
        return np.sqrt(D[np.arange(len(Q)), j]), j


def vox(P, s=0.03):
    k = np.unique(np.floor(P / s).astype(int), axis=0, return_index=True)[1]
    return P[k]


def icp(src, dst, it=60):
    src, dst = vox(src), vox(dst)
    tree = cKDTree(dst); R = np.eye(2); t = np.zeros(2)
    for k in range(it):
        p = src @ R.T + t
        d, j = tree.query(p)
        keep = d < (0.5 if k < 15 else 0.1 if k < 35 else 0.05)
        a, b = p[keep], dst[j[keep]]
        ma, mb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ma).T @ (b - mb))
        dR = (U @ Vt).T
        if np.linalg.det(dR) < 0:
            Vt[1] *= -1; dR = (U @ Vt).T
        R, t = dR @ R, dR @ t + mb - dR @ ma
    p = src @ R.T + t
    d, _ = tree.query(p)
    return R, t, np.mean(d < 0.05), np.median(d[d < 0.05])


for run in sys.argv[1:]:
    S, O, TF = load(run)
    w0, w1 = still(O, 'start'), still(O, 'end')
    A = np.vstack([s for t, s in S if w0[0] <= t <= w0[1]])
    B = np.vstack([s for t, s in S if w1[0] <= t <= w1[1]])
    R, t, fit, res = icp(B, A)       # end scan expressed in the start pose frame: t = where the robot ended
    true = np.hypot(*t) * 100
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    # SLAM's estimate of the same offset: map pose at end vs start, in the start pose frame
    def mpose(tt):
        i = np.searchsorted(O[:, 0], tt).clip(0, len(O) - 1); j = np.searchsorted(TF[:, 0], tt).clip(0, len(TF) - 1)
        mx, my, mth = TF[j, 1:]; ox, oy, oth = O[i, 1:]
        return np.array([mx + ox * math.cos(mth) - oy * math.sin(mth), my + ox * math.sin(mth) + oy * math.cos(mth)]), mth + oth
    (p0, h0), (p1, h1) = mpose(w0[1]), mpose(w1[0])
    d = p1 - p0; c, s = math.cos(-h0), math.sin(-h0)
    slam = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
    print(f'{run:26s} parked start {w0[1]-w0[0]:4.1f}s end {w1[1]-w1[0]:4.1f}s | REAL end offset {true:5.1f} cm '
          f'({t[0]*100:+5.1f}, {t[1]*100:+5.1f}) yaw {yaw:+5.1f} deg  [ICP fit {fit*100:.0f}%, resid {res*1000:.0f} mm] | '
          f'SLAM says ({slam[0]*100:+5.1f}, {slam[1]*100:+5.1f}) -> SLAM error {np.hypot(*(slam - t))*100:5.1f} cm')
