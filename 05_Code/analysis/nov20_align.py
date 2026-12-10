#!/usr/bin/env python3
"""20 Nov mapping session: put each 3D map (PLY, own odom frame) into the frame of d2_map_A1c so that
m30_room3d_fit.py can measure the room on it. 2D alignment on the wall slice 1.6-2.4 m: yaw search, then ICP.
    python nov20_align.py   (maps from tb4-runs/nov20_m30_mapping/m30_3D_maps.zip, unzipped to nov20/maps3d)
    then: python m30_room3d_fit.py nov20_1456 nov20_1551 nov20_1601"""
import sys, numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
HERE = Path(__file__).resolve().parent; WS = HERE

def ply(p):
    b = open(p, 'rb').read(); i = b.index(b'end_header\n') + 11
    props = [l.split() for l in b[:i].decode().split('\n') if l.startswith('property')]
    n = int([l for l in b[:i].decode().split('\n') if l.startswith('element vertex')][0].split()[2])
    T = dict(float='<f4', uchar='u1', uint='<u4', int='<i4', double='<f8', ushort='<u2')
    a = np.frombuffer(b, np.dtype([(q[2], T[q[1]]) for q in props]), n, i)
    return np.c_[a['x'], a['y'], a['z']].astype(np.float64)

def rot(t): return np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])

ref = np.load(WS / 'derived' / 'd2_map_A1c_walls3d.npy'); ref = ref[(ref[:, 2] > 1.6) & (ref[:, 2] < 2.4), :2]
ref = np.unique(np.round(ref / 0.1), axis=0) * 0.1; tree = cKDTree(ref)
for run in ('1456', '1547', '1551', '1555', '1601'):
    X = ply(HERE / 'nov20' / 'maps3d' / 'maps_m30_3d' / f'm30_3d_20261120_{run}_denoised.ply')
    S = X[(X[:, 2] > 1.6) & (X[:, 2] < 2.4), :2]; S = np.unique(np.round(S / 0.1), axis=0) * 0.1
    best = None
    for t0 in np.radians(np.arange(0, 360, 5)):
        R = rot(t0); P = S @ R.T; t = ref.mean(0) - P.mean(0)
        for it in range(40):
            d, j = tree.query(P @ np.eye(2) + t)
            k = d < np.percentile(d, 70)
            a, b = P[k] + t, ref[j[k]]
            ca, cb = a.mean(0), b.mean(0); H = (a - ca).T @ (b - cb); U, _, Vt = np.linalg.svd(H)
            dR = Vt.T @ U.T
            if np.linalg.det(dR) < 0: Vt[1] *= -1; dR = Vt.T @ U.T
            P = (P + t) @ dR.T; t = cb - dR @ ca; R = dR @ R
            P = P - 0; P, t = P + t, np.zeros(2)
        d, _ = tree.query(P); score = np.mean(d < 0.15)
        if best is None or score > best[0]:
            # recover full transform by solving from S -> P
            A = np.c_[S, np.ones(len(S))]; M, *_ = np.linalg.lstsq(A, P, rcond=None)
            best = (score, M)
    score, M = best
    Y = np.c_[np.c_[X[:, :2], np.ones(len(X))] @ M, X[:, 2]]
    np.save(WS / 'derived' / f'nov20_{run}_walls3d.npy', Y.astype(np.float32))
    print(run, 'share of wall cells within 15 cm of the reference: %.2f' % score, flush=True)
