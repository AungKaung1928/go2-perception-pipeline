#!/usr/bin/env python3
"""scan_motion.py [data_dir]: how far the sensor moved between the 6 KITTI scans (point-to-point ICP).
Uses points above z = -1.2 m, so the flat road does not hide the motion. Needs numpy and scipy."""
import sys

import numpy as np
from scipy.spatial import cKDTree

data = sys.argv[1] if len(sys.argv) > 1 else 'bench/data'


def load(i):
    c = np.fromfile(f'{data}/00000{i}.bin', np.float32).reshape(-1, 4)[:, :3].astype(float)
    r = np.linalg.norm(c[:, :2], axis=1)
    return c[(c[:, 2] > -1.2) & (r > 4) & (r < 50)][::6]


def icp(a, b):
    tree, best = cKDTree(a), (0, None)
    for x0 in (0., 1., 2., 4.):  # several starts; keep the one that matches most points
        t, R = np.array([x0, 0, 0]), np.eye(3)
        for k in range(40):
            p = b @ R.T + t
            d, i = tree.query(p)
            m = d < max(.3, 2 * .9 ** k)
            q, p = a[i[m]], p[m]
            u, _, v = np.linalg.svd((p - p.mean(0)).T @ (q - q.mean(0)))
            r = v.T @ np.diag([1, 1, np.sign(np.linalg.det(v.T @ u.T))]) @ u.T
            t = r @ t + q.mean(0) - r @ p.mean(0)
            R = r @ R
        share = (tree.query(b @ R.T + t)[0] < .3).mean()
        best = max(best, (share, np.linalg.norm(t)))
    return best


scans = [load(i) for i in range(6)]
for i in range(5):
    share, dist = icp(scans[i], scans[i + 1])
    print(f'{i} -> {i + 1}: moved {dist:.2f} m, {share:.2f} of the points match within 0.3 m')
