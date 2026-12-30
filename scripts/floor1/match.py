"""Robust planar lidar registration. All moving inputs use measurement timestamps."""

import math

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def compose(a, b):
    return np.r_[a[:2] + rot(a[2]) @ b[:2], wrap(a[2] + b[2])]


def inverse(a):
    return np.r_[-rot(-a[2]) @ a[:2], -a[2]]


def frame(r, times, angles, rel):
    # Input azimuth is in base axes. Laser position is from the URDF.
    x = 0.207 + r * np.cos(angles)
    y = r * np.sin(angles)
    c = np.cos(times * rel[2])
    s = np.sin(times * rel[2])
    return np.c_[c * x - s * y + times * rel[0], s * x + c * y + times * rel[1]]


def solve(xy, p, correspond, steps=5, initial=0.22, stop=0.05):
    pose = p.copy()
    status = (0, 0, 1.0)
    for j in range(steps):
        tolerance = max(stop, initial * (0.62**j))
        d = xy @ rot(pose[2]).T
        x = d + pose[:2]
        axis, e = correspond(x, tolerance)
        k = np.where(np.abs(e) < tolerance)[0]
        if len(k) < 55:
            break
        a = axis[k].astype(int)
        h = np.column_stack((1 - a, a, np.where(a == 0, -d[k, 1], d[k, 0])))
        n = np.bincount(a, minlength=2)
        w = 1 / (1 + (e[k] / (0.55 * tolerance)) ** 2)
        lhs = (h.T * w) @ h
        rhs = -(h.T * w) @ e[k]
        lhs += np.diag([1.0, 1.0, 10.0])
        v = np.linalg.solve(lhs, rhs)
        if n[0] < 6:
            v[0] = 0
        if n[1] < 6:
            v[1] = 0
        pose += v
        status = (len(k), int(n.min()), round(float(np.median(abs(e[k]))), 5))
        if tolerance <= stop and np.linalg.norm(v) < 0.00015:
            break
    pose[2] = wrap(pose[2])
    return pose, status


class CloudLines:
    """Nearest measured surface per normal axis. No world-model access."""

    def __init__(self, path="maps/f1nav_2d/lines.npz"):
        from scipy.spatial import cKDTree

        cloud = np.load(path)
        self.ref = [cloud["axis0"], cloud["axis1"]]
        self.trees = [cKDTree(p) for p in self.ref]

    def __call__(self, x, tol):
        info = []
        for a, tr in enumerate(self.trees):
            dist, idx = tr.query(x)
            e = x[:, a] - self.ref[a][idx, a]
            info.append((dist, e))
        axis = info[0][0] > info[1][0]
        err = np.where(axis, info[1][1], info[0][1])
        err[np.minimum(info[0][0], info[1][0]) > tol] = 100.0
        return axis, err
