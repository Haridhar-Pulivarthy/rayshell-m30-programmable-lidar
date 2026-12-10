#!/usr/bin/env python3
"""Where did the robot really end, relative to where it started? Independent of SLAM: ICP between the RPLiDAR
(/scan, 360 deg, not used by the M30 SLAM) at the start and at the end of a mapping run, while parked on the X.
Compares that with SLAM's own return error (map frame) and wheel odometry.
    python m30_xreturn_1209.py <run>..."""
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
    """time window when the robot is parked at the start (first) or end (last). Motion = more than 2 cm or 1 deg within
    1 s: per-sample rates are jitter-prone (two odom messages ~1 ms apart in the bag turned 0.1 deg of gyro creep into
    'turning', so d4_map_A1b had no start window at all, 12-09)"""
    t, yaw = O[:, 0], np.unwrap(O[:, 3])
    s = np.r_[0, np.cumsum(np.hypot(np.diff(O[:, 1]), np.diff(O[:, 2])))]
    j = np.searchsorted(t, t + 1.0).clip(0, len(t) - 1)
    mov = ((s[j] - s > 0.02) | (np.abs(yaw[j] - yaw) > math.radians(1))).astype(int)
    # the route = first to last moving stretch with >= 1 m of wheel path (pauses mid-route stay inside it, d4_map_F3a);
    # start/end = the still stretches right before/after it. Same as first/last motion for a normal run; skips a carry
    # from the dock to the X (no wheel path, only a turn) at the start (d4_map_D1, 12-09)
    e = np.flatnonzero(np.diff(np.r_[0, mov, 0]))
    segs = list(zip(e[::2], e[1::2] - 1))
    big = [k for k, g in enumerate(segs) if s[min(g[1] + 1, len(s) - 1)] - s[g[0]] >= 1.0]
    # still stretches: still[k] is right before segs[k], still[k + 1] right after it. Take the longest one before /
    # after the route: small nudges onto the X after the end hold (d4_map_F3a) don't steal the window
    still = ([(t[0], t[segs[0][0]] - 0.3)] + [(t[p[1]] + 1.5, t[q[0]] - 0.3) for p, q in zip(segs[:-1], segs[1:])]
             + [(t[segs[-1][1]] + 1.5, t[-1])])
    cand = still[:big[0] + 1] if which == 'start' else still[big[-1] + 1:]
    return max(cand, key=lambda w: w[1] - w[0])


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
