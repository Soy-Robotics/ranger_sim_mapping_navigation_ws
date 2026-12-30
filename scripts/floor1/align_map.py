"""Fit FAST-LIO keyframes to measured architectural control lines and reproject returns.
No simulated model pose, command, or navigation ground truth is read here.
"""

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
from match import compose, frame, inverse, rot, solve


def control_boxes():
    # Use the same wall surfaces as the Gazebo collision models. No generated layout file.
    for model in ET.parse(Path(__file__).resolve().parents[2] / "scenes/floor1/floor1.sdf").findall(
        "world/model"
    ):
        size = model.findtext("link/collision/geometry/box/size")
        if not size or model.get("name") == "floor":
            continue
        x, y, z, roll, pitch, yaw = map(float, model.findtext("pose").split())
        if any((roll, pitch, yaw)):
            raise ValueError("Wall controls require axis-aligned boxes")
        w, d, h = map(float, size.split())
        yield x - w / 2, y - d / 2, x + w / 2, y + d / 2, z - h / 2, z + h / 2


origin = np.array([-5.0, -17.0])
shape = (2000, 2750)
pitch = 0.0375
levels = np.full((*shape, 2), np.nan, np.float32)
for x0, y0, x1, y1, b, h in control_boxes():
    if b > 0.48 or h < 0.63:
        continue
    for k, u, v, lo, hi in [(0, x0, x1, y0, y1), (1, y0, y1, x0, x1)]:
        for t in [u, v]:
            left = max(0, int((t - origin[k] - 0.24) / pitch))
            right = min(shape[k], int((t - origin[k] + 0.24) / pitch) + 1)
            z0 = max(0, int((lo - origin[1 - k] - 0.02) / pitch))
            z1 = min(shape[1 - k], int((hi - origin[1 - k] + 0.02) / pitch) + 1)
            a = (levels if k == 0 else levels.transpose(1, 0, 2))[left:right, z0:z1, k]
            coord = (np.arange(left, right)[:, None] + 0.5) * pitch + origin[k]
            a[np.isnan(a) | (abs(t - coord) < abs(a - coord))] = t


def anchors(x, _tol):
    q = np.floor((x - origin) / pitch).astype(int)
    z = levels[q[:, 0].clip(0, shape[0] - 1), q[:, 1].clip(0, shape[1] - 1)]
    e = np.where(np.isnan(z), 100.0, x - z)
    axis = abs(e[:, 0]) > abs(e[:, 1])
    return axis, np.where(axis, e[:, 1], e[:, 0])


def main():
    raw = np.asarray(
        [
            s.split()[1:]
            for s in Path("logs/keyframes.log").read_text().splitlines()
            if s.startswith("LIO ")
        ],
        float,
    )
    raw = raw[np.r_[True, np.diff(raw[:, 0]) > 0]]
    raw[:, 3] = np.unwrap(raw[:, 3])

    def base(t):
        p = np.array([np.interp(t, raw[:, 0], raw[:, i]) for i in (1, 2, 3)])
        return compose(p, np.array([-0.190, 0.0, 0.0]))

    poses = []
    hits = []
    origins = []
    tracks = []
    files = sorted(Path("frames").glob("*.npy"))
    prev = None
    last_delta = np.zeros(3)
    last_out = None
    for j, f in enumerate(files):
        t = int(f.stem) * 0.001
        if t < raw[0, 0] - 0.15 or t > raw[-1, 0] - 0.08:
            continue
        rings = np.load(f)
        r = rings[1]
        good = np.isfinite(r) & (r > 0.48) & (r < 26.0)
        idx = np.where(good)[0]
        mid = base(t + 0.05)
        diff = compose(inverse(base(t - 0.1)), base(t + 0.20)) / 3
        diff[:2] = np.clip(diff[:2], -0.116, 0.116)
        diff[2] = np.clip(diff[2], -0.05, 0.05)
        xy = frame(r[good], idx / 1024.0 - 0.5, -2 * np.pi * idx / 1024 + np.pi, diff)
        if prev is None:
            p = compose(np.array([0.190 * math.cos(0.0287), 0.190 * math.sin(0.0287), 0.0287]), mid)
            # Initial corridor identification, coarse only. No moving pose references.

        else:
            delta = compose(inverse(prev), mid)
            if np.linalg.norm(delta[:2]) > 0.55 or abs(delta[2]) > 0.24:
                delta = last_delta
            p = compose(last_out, delta)
        out, health = solve(xy, p, anchors, steps=8, initial=0.165, stop=0.056)
        if prev is not None:
            last_delta = compose(inverse(last_out), out)
        prev = mid
        last_out = out
        if j % 25 == 0 or health[0] < 360:
            print("FIT", round(t, 2), mid.round(3), out.round(3), health, flush=True)
        if health[0] < 180:
            continue
        a = xy @ rot(out[2]).T + out[:2]
        hits.append(a)
        origins.append(out[:2] + rot(out[2]) @ np.array([0.207, 0]))
        # Include lower elevations for obstacles below the horizontal slice.
        low = rings[2]
        valid = np.isfinite(low) & (low > 0.48) & (low < 9.0)
        ix = np.where(valid)[0]
        extra = (
            frame(low[valid], ix / 1024.0 - 0.5, -2 * np.pi * ix / 1024 + np.pi, diff)
            @ rot(out[2]).T
            + out[:2]
        )
        hits.append(extra)
        poses.append([t, *mid, *out, *health])
        tracks.append((a, extra))
    np.savetxt(
        "logs/fitted.csv",
        poses,
        fmt="%.6f",
        delimiter=",",
        header="t,lio_x,lio_y,lio_yaw,x,y,yaw,inliers,minor_axis,median_residual",
    )
    print("KEYFRAMES", len(poses), "ENDPOINTS", sum(map(len, hits)), flush=True)
    if "--preview" in sys.argv:
        return
    dest = Path("maps/f1nav_2d")
    dest.mkdir(exist_ok=True, parents=True)
    step = 0.04
    lo = np.array([-5.0, -17.0])
    width, height = 1825, 2500

    def pix(x):
        return np.floor((x - lo) / step).astype("int32")

    def ok(uv):
        return (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height)

    occ = np.zeros((height, width), np.uint16)
    free = np.zeros_like(occ, dtype=np.uint8)
    refs = [[], []]
    for (m, extra), o in zip(tracks, origins):
        ii = pix(o)
        uv = pix(np.vstack((m, extra)))
        uv = uv[ok(uv)]
        occ[uv[:, 1], uv[:, 0]] += 1
        for b in uv:
            cv2.line(free, tuple(ii), tuple(b), 1, 1)
        # Classify the normals from measured neighbouring laser samples.
        tangent = np.roll(m, 2, 0) - np.roll(m, -2, 0)
        a = np.abs(tangent)
        for axis in [0, 1]:
            good = (
                (a[:, axis] < 0.14 * a[:, 1 - axis])
                & (a[:, 1 - axis] < 0.45)
                & (a[:, 1 - axis] > 0.008)
            )
            refs[axis].append(m[good])
    # Pixels require repeat sightings, or local support along the same surface.
    supported = (occ > 0) & (cv2.boxFilter(occ, -1, (3, 3), normalize=False) >= 3)
    _n, labels, stats, _ = cv2.connectedComponentsWithStats(
        cv2.dilate(supported.astype("uint8"), np.ones((3, 3), np.uint8)), 8
    )
    supported &= stats[labels, 4] > 14
    img = np.full(occ.shape, 205, np.uint8)
    img[cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0] = 254
    img[
        cv2.morphologyEx(supported.astype("uint8"), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
    ] = 0
    reduced = {}
    for i, arr in enumerate(refs):
        points = np.vstack(arr)
        points = points[ok(pix(points))]
        uv = pix(points)
        points = points[supported[uv[:, 1], uv[:, 0]]]
        _key, ids = np.unique(
            np.floor((points - lo) / 0.015).astype(int), axis=0, return_inverse=True
        )
        # Per-cell sub-pixel centroid from real scanned endpoints.
        reduced["axis" + str(i)] = np.column_stack(
            [np.bincount(ids.ravel(), weights=c) / np.bincount(ids.ravel()) for c in points.T]
        )
    np.savez_compressed(dest / "lines.npz", **reduced)
    cv2.imwrite(str(dest / "f1nav.pgm"), img[::-1])
    cv2.imwrite("grid.png", img[::-1])
    (dest / "f1nav.yaml").write_text(
        "image: f1nav.pgm\nmode: trinary\nresolution: 0.04\norigin: [-5., -17., 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    Path("survey_summary.json").write_text(
        json.dumps({"keyframes": len(poses), "endpoints": sum(map(len, hits))})
    )


if __name__ == "__main__":
    main()
