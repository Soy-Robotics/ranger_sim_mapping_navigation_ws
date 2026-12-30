"""Extract an axis-aligned indoor model from a level, static LiDAR cloud.

The XY axes must follow the main building axes. All coordinates are metres.
We only infer the scanned storey. Non-Manhattan objects are conservative
axis-aligned envelopes. The recorded path is protected from moving clutter.
"""

import math

import cv2 as cv
import numpy as np


def _kernel(n):
    return np.ones((n, n), np.uint8)


def _segments(line, gap):
    indices = np.flatnonzero(line)
    if len(indices):
        for run in np.split(indices, np.flatnonzero(np.diff(indices) > gap + 1) + 1):
            yield run[0], run[-1] + 1, len(run)


class _Survey:
    def __init__(self, xyz, track, radius):
        points = np.asarray(xyz)
        path = np.asarray(track, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3:
            raise ValueError("expected a non-empty N x 3 XYZ cloud")
        if path.ndim != 2 or path.shape[1] < 2 or not len(path) or not np.isfinite(path).all():
            raise ValueError("expected a finite trajectory")
        if not np.isfinite(radius) or radius < 0:
            raise ValueError("radius must be finite and non-negative")
        self.radius = radius
        self.track = path[:, :2]
        sample = points[:: max(1, len(points) // 100000)]
        sample = sample[np.isfinite(sample).all(axis=1)]
        if not len(sample):
            raise ValueError("no finite points")
        lo, hi = np.percentile(sample[:, :2], [0.05, 99.95], axis=0)
        a, b = self.track.min(axis=0), self.track.max(axis=0)
        self.lo = np.minimum(np.maximum(lo, a - 25), a) - 1.0
        upper = np.maximum(np.minimum(hi, b + 25), b) + 1.0
        self.step = 0.06
        size = np.ceil((upper - self.lo) / self.step)
        if not np.isfinite(size).all() or np.prod(size) > 12000000:
            raise ValueError("footprint too large for one indoor scene; split the recording")
        self.width, self.height = map(int, size)
        self.shape = (self.height, self.width)
        self.uv = np.floor((self.track - self.lo) / self.step).astype(np.int32)
        corridor = np.zeros(self.shape, np.uint8)
        # Cover the path between LiDAR samples. Allow for quantization and
        # the thickness added later to vertical surfaces.
        pad = math.ceil(radius / self.step) + 2
        cv.polylines(corridor, [self.uv], False, 1, 2 * pad)
        cv.circle(corridor, tuple(self.uv[0]), pad, 1, -1)
        self.protected = corridor.astype(bool)
        self.boxes = []
        self.columns = []
        self._project(points)

    def _project(self, points):
        # A hit in each of several height bins is more convincing than many
        # returns from a single horizontal shelf or moving obstacle.
        size = int(np.prod(self.shape))
        floor = np.zeros(size, np.uint8)
        levels = np.zeros(size, np.uint16)
        hits = np.zeros(size, np.float32)
        self.sx = np.zeros(size, np.float32)
        self.sy = np.zeros(size, np.float32)
        overhead = []
        for start in range(0, len(points), 500000):
            p = points[start : start + 500000]
            p = p[np.isfinite(p).all(axis=1) & (p[:, 2] > -0.1) & (p[:, 2] < 12)]
            uv = np.floor((p[:, :2] - self.lo) / self.step).astype(np.int32)
            valid = (
                (uv[:, 0] >= 0)
                & (uv[:, 0] < self.width)
                & (uv[:, 1] >= 0)
                & (uv[:, 1] < self.height)
            )
            p, uv = p[valid], uv[valid]
            z = p[:, 2]
            ix = uv[:, 1] * self.width + uv[:, 0]
            floor[ix[z < 0.1]] = 1
            m = (z > 0.14) & (z < 2.8)
            layer = ((z[m] - 0.14) / 0.18).astype(np.uint16)
            np.bitwise_or.at(levels, ix[m], np.left_shift(np.uint16(1), layer))
            np.add.at(hits, ix[m], 1)
            np.add.at(self.sx, ix[m], p[m, 0])
            np.add.at(self.sy, ix[m], p[m, 1])
            overhead.append(p[z > 2.15][::2])
        self.sx = (self.sx / np.maximum(hits, 1)).reshape(self.shape)
        self.sy = (self.sy / np.maximum(hits, 1)).reshape(self.shape)
        self.hits = hits.reshape(self.shape)
        levels = levels.reshape(self.shape)
        self.zmax = np.log2(np.maximum(levels, 1)).astype(np.uint8) * 0.18 + 0.23
        occupied = np.zeros(self.shape, np.uint8)
        for i in range(15):
            occupied += cv.dilate(((levels >> i) & 1).astype(np.uint8), _kernel(3))
        floor = floor.reshape(self.shape)
        ground_hits = cv.boxFilter(floor, cv.CV_16U, (9, 9), normalize=False)
        floor = (ground_hits > 4).astype(np.uint8)
        floor = cv.morphologyEx(floor, cv.MORPH_CLOSE, _kernel(11))
        floor = cv.morphologyEx(floor, cv.MORPH_OPEN, _kernel(9))
        floor[self.protected] = 1
        rough = ((occupied >= 10) & (hits.reshape(self.shape) >= 3)).astype(np.uint8)
        blocked = cv.morphologyEx(rough, cv.MORPH_CLOSE, np.ones((1, 19), np.uint8))
        blocked |= cv.morphologyEx(rough, cv.MORPH_CLOSE, np.ones((19, 1), np.uint8))
        floor[cv.dilate(blocked, _kernel(5)) > 0] = 0
        floor = cv.morphologyEx(floor, cv.MORPH_OPEN, _kernel(11))
        floor[self.protected] = 1
        _, labels = cv.connectedComponents(floor)
        self.ground = (labels == labels[tuple(self.uv[0, ::-1])]).astype(np.uint8)
        near = cv.dilate(self.ground, _kernel(37))
        totals = cv.boxFilter(hits.reshape(self.shape), -1, (3, 3), normalize=False)
        self.evidence = (
            (self.hits >= 3) & (occupied >= 4) & (near > 0) & (totals > 12) & ~self.protected
        )
        high = (occupied >= 9) & (self.zmax > 1.93) & (totals > 24)
        # A closed door seen earlier can still span the entire trajectory.
        # Detect crossings before clipping to the swept footprint, otherwise
        # two false stubs are left protruding into the corridor.
        crossed = high & self.protected & (self.hits >= 3)
        for k in ((3, 31), (31, 3)):
            gate = cv.morphologyEx(
                crossed.astype(np.uint8), cv.MORPH_CLOSE, np.ones((3, 3), np.uint8)
            )
            gate = cv.morphologyEx(
                gate, cv.MORPH_OPEN, np.ones((k[0] // 2 + 1, k[1] // 2 + 1), np.uint8)
            )
            self.evidence[cv.dilate(gate, np.ones(k, np.uint8)) > 0] = False
        self.tall = self.evidence & high
        self._roof(np.concatenate(overhead))

    def _roof(self, cloud):
        # Horizontal return peaks above head height define possible ceilings.
        self.top = 3.0
        self.peaks = []
        if len(cloud) < 100:
            return
        h = np.rint(cloud[:, 2] / 0.05).astype(int)
        hist = np.convolve(np.bincount(h, minlength=242), [1, 2, 1], mode="same")
        for k in np.argsort(-hist):
            if hist[k] < max(100, hist.max() * 0.03):
                break
            if k < 46 or hist[k] < 1.75 * np.median(hist[k - 6 : k + 7]):
                continue
            if all(abs(k * 0.05 - prev) > 0.15 for prev in self.peaks):
                self.peaks.append(float(np.median(cloud[np.abs(h - k) <= 1, 2])))
            if len(self.peaks) == 6:
                break
        if self.peaks:
            self.top = self.peaks[0]
        self.ceiling = []
        for z in self.peaks:
            # Half-metre tiles with repeated near-horizontal returns.
            xy = cloud[np.abs(cloud[:, 2] - z) < 0.055, :2]
            uv = np.floor((xy - self.lo) / 0.5).astype(int)
            w, h = np.ceil(np.array([self.width, self.height]) * self.step / 0.5).astype(int)
            count = np.bincount(uv[:, 1] * w + uv[:, 0], minlength=w * h).reshape(h, w)
            self.ceiling.append(count)
        if len(self.peaks) > 1:
            self.free = cv.resize(self.ground, (w, h), interpolation=cv.INTER_AREA)
            uv = np.floor((cloud[:, :2] - self.lo) / 0.5).astype(int)
            self.upper = np.zeros((h, w), dtype=np.float32)
            np.maximum.at(self.upper, (uv[:, 1], uv[:, 0]), cloud[:, 2])

    def _roof_panels(self, floor):
        if len(self.peaks) < 2:
            self._box(*floor, self.top + 0.12, "roof", self.top)
            return
        scores = np.stack(self.ceiling)
        tile = np.where(scores.max(axis=0) >= 6, scores.argmax(axis=0) + 1, 0).astype(np.uint8)
        near = cv.dilate(self.free, _kernel(5))
        tile[near == 0] = 0
        # In a high atrium the scanner often observes the upper walls and
        # columns but misses the roof itself. Extend a measured higher plane
        # only where we see both the floor and unobstructed high returns.
        for i, z in enumerate(self.peaks):
            if z > self.top + 1:
                upper = (self.upper > self.top + 0.9).astype(np.uint8)
                tall = cv.boxFilter(upper, cv.CV_16U, (13, 13), normalize=False) > 6
                tile[(tile == 0) & (near > 0) & tall] = i + 1
        tile = cv.medianBlur(tile, 3)
        # Segment at persistent changes of ceiling height. A shallow decision
        # tree gives a compact set of non-overlapping rectangular slabs even
        # when the roof returns themselves are sparse.
        panels = []

        def partition(x0, y0, x1, y1, depth=0):
            values = tile[y0:y1, x0:x1]
            masks = values[:, :, None] == np.arange(1, len(self.peaks) + 1)
            total = masks.sum(axis=(0, 1))
            best = None
            if depth < 7 and total.sum() - total.max() > 32:
                for axis in [0, 1]:
                    head = masks.sum(axis=axis).cumsum(axis=0)[:-1]
                    if len(head) < 7:
                        continue
                    tail = total - head
                    both = np.minimum(head.sum(axis=1), tail.sum(axis=1))
                    gain = (
                        sum(
                            (v * v).sum(axis=1) / np.maximum(1, v.sum(axis=1)) for v in (head, tail)
                        )
                        - (total * total).sum() / total.sum()
                    )
                    gain[both < 16] = 0
                    gain[:3] = gain[-3:] = 0
                    i = int(np.argmax(gain))
                    if gain[i] > 23 and (best is None or gain[i] > best[0]):
                        best = (gain[i], axis, i + 1)
            if best is None:
                low = np.maximum(floor[:2], self.lo + np.array([x0, y0]) * 0.5)
                high = np.minimum(floor[2:], self.lo + np.array([x1, y1]) * 0.5)
                if np.all(high > low):
                    panels.append((*low, *high, self.peaks[total.argmax()]))
                return
            _, axis, offset = best
            if axis == 0:
                partition(x0, y0, x0 + offset, y1, depth + 1)
                partition(x0 + offset, y0, x1, y1, depth + 1)
            else:
                partition(x0, y0, x1, y0 + offset, depth + 1)
                partition(x0, y0 + offset, x1, y1, depth + 1)

        partition(0, 0, tile.shape[1], tile.shape[0])
        for a, b, c, d, h in panels:
            self._box(a, b, c, d, h + 0.12, "roof", h)
        for column in self.columns:
            _, x, y, r, _ = column
            column[4] = max(
                (h for a, b, c, d, h in panels if a - r <= x <= c + r and b - r <= y <= d + r),
                default=self.top,
            )
        for box in self.boxes:
            if box[-1] != "wall":
                continue
            _, x, y, u, v, *_ = box
            box[6] = max(
                (h for a, b, c, d, h in panels if u >= a and x <= c and v >= b and y <= d),
                default=self.top,
            )
        # At a change in level add the exposed soffit between adjacent panels.
        for i, (a, b, c, d, h) in enumerate(panels):
            for x, y, u, v, z in panels[i + 1 :]:
                if h == z:
                    continue
                low, high = sorted((h, z))
                if abs(c - x) < 0.001 or abs(u - a) < 0.001:
                    k = max(a, x)
                    self._box(k - 0.04, max(b, y), k + 0.04, min(d, v), high, "loft", low)
                if abs(d - y) < 0.001 or abs(v - b) < 0.001:
                    k = max(b, y)
                    self._box(max(a, x), k - 0.04, min(c, u), k + 0.04, high, "loft", low)

    def _circle(self, x, y, prior=None):
        """Refit a putative arc, allowing an incompletely observed column."""
        if prior is None:
            q = np.array([x, y]).T
            mid = q.mean(axis=0)
            p = q - mid
            a, b, r2 = np.linalg.lstsq(
                np.c_[2 * p, np.ones(len(p))], (p * p).sum(axis=1), rcond=None
            )[0]
            radius = math.sqrt(max(0.0, r2 + a * a + b * b))
            c = mid + [a, b]
        else:
            radius, c = prior, np.array([x, y])
        if not (0.16 < radius < 1.25):
            return
        i, j = np.floor((c - self.lo) / self.step).astype(int)
        w = math.ceil((radius + 0.25) / self.step)
        patch = np.s_[max(0, j - w) : j + w + 1, max(0, i - w) : i + w + 1]
        good = self.tall[patch]
        cloud = np.column_stack((self.sx[patch][good], self.sy[patch][good])).astype(float)
        for tol in (0.11, 0.07, 0.045):
            v = cloud - c
            dist = np.linalg.norm(v, axis=1)
            use = abs(dist - radius) < tol
            if use.sum() < 12:
                return
            v, dist = v[use], dist[use]
            design = v / dist[:, None]
            if prior is None:
                design = np.c_[design, np.ones(len(v))]
            correction = np.linalg.lstsq(design, dist - radius, rcond=None)[0]
            if prior is None:
                radius += correction[2]
            c += correction[:2]
            if not (0.16 < radius < 1.25):
                return
        v = cloud - c
        error = abs(np.linalg.norm(v, axis=1) - radius)
        if (np.linalg.norm(v, axis=1) < 0.77 * radius).sum() > 0.15 * len(v):
            return
        angles = np.arctan2(v[:, 1], v[:, 0])
        bins = int(max(16, round(2 * math.pi * radius / 0.095)))
        support = np.histogram(
            angles[error < min(0.028, 0.057 * radius)], bins, (-math.pi, math.pi)
        )[0]
        fraction = max((n for _, _, n in _segments(np.tile(support, 2), 1)), default=0) / bins
        if prior is not None:
            if fraction > 0.355 and np.count_nonzero(support) >= bins * 0.36:
                return c[0], c[1], radius
            return
        if fraction < 0.43 or np.count_nonzero(support) < bins * 0.46:
            return
        if np.quantile(error, 0.67) > 0.035 and fraction < 0.77:
            return
        if np.median(error) > 0.024 and fraction < 0.78:
            return
        return c[0], c[1], radius

    def _add_column(self, result):
        if result is None:
            return False
        cx, cy, r = map(float, result)
        if any(math.hypot(cx - u, cy - v) < r + s for _, u, v, s, _ in self.columns):
            return False
        if self._path_distance(cx, cy, cx, cy) < r + self.radius + self.step:
            return False
        self.columns.append([f"column_{len(self.columns)}", cx, cy, r, self.top])
        u, v = np.floor((np.array([cx, cy]) - self.lo) / self.step).astype(int)
        for mask in (self.tall, self.evidence):
            cv.circle(mask.view(np.uint8), (u, v), math.ceil((r + 0.1) / self.step), 0, -1)
        return True

    def _pillars(self):
        contours, _ = cv.findContours(
            cv.morphologyEx(self.tall.astype(np.uint8), cv.MORPH_CLOSE, _kernel(3)),
            cv.RETR_LIST,
            cv.CHAIN_APPROX_NONE,
        )
        for contour in sorted(contours, key=len, reverse=True):
            v = contour[:, 0, :]
            q = v[self.tall[v[:, 1], v[:, 0]]]
            if len(q) < 12:
                continue
            for n in (min(len(q), 60), 26, 16):
                for k in range(0, len(q) - n + 1, max(n // 3, 5)):
                    p = q[k : k + n]
                    if np.min(np.ptp(p, axis=0)) < 4:
                        continue
                    x, y = p.T
                    result = self._circle(self.sx[y, x], self.sy[y, x])
                    if self._add_column(result):
                        break
        # Frequent sizes serve as priors for partial arcs at walls. Candidates
        # still need observed curvature over a contiguous third of a circle.
        radii = np.asarray([r for _, _, _, r, _ in self.columns])
        if len(radii) < 3:
            return
        r = np.median(radii)
        if np.count_nonzero(abs(radii - r) < 0.04) < 3:
            return
        centers = np.array([[x, y] for _, x, y, s, _ in self.columns if abs(s - r) < 0.04])
        n = math.ceil(r / self.step) + 2
        y, x = np.ogrid[-n : n + 1, -n : n + 1]
        ring = (abs(np.hypot(x, y) * self.step - r) < 0.06).astype(np.float32)
        score = cv.filter2D(self.tall.astype(np.float32), -1, ring, borderType=cv.BORDER_CONSTANT)
        rows, cols = np.nonzero(
            (score >= cv.dilate(score, _kernel(5))) & (score > max(12, ring.sum() * 0.12))
        )
        for _, u, v in sorted(zip(score[rows, cols], cols, rows), reverse=True):
            x, y = self.lo + (np.array([u, v]) + 0.5) * self.step
            if np.max(np.sum(abs(centers - [x, y]) < 0.16, axis=0)) < 3:
                continue
            fit = self._circle(x, y, r)
            if fit is not None and np.max(np.sum(abs(centers - fit[:2]) < 0.09, axis=0)) >= 3:
                self._add_column(fit)

    def _path_distance(self, x, y, u, v):
        delta = np.maximum(np.maximum([x, y] - self.track, self.track - [u, v]), 0.0)
        return math.sqrt(np.min(np.einsum("ij,ij->i", delta, delta)))

    def _box(self, a, b, c, d, height, style, z=0.0):
        if c <= a or d <= b:
            return
        if z < 1.5 and self._path_distance(a, b, c, d) < self.radius + self.step:
            return
        self.boxes.append(
            [f"{style}_{len(self.boxes)}", *map(float, (a, b, c, d, z, height)), style]
        )

    def _walls(self):
        # Generate axis-aligned segments from cells with support across height.
        # Select strongest first, then explain shorter fragments by residuals.
        proposals = []
        for axis, m in enumerate((self.tall, self.tall.T)):
            wide = cv.dilate(m.astype(np.uint8), np.ones((3, 1), np.uint8))
            for j in np.flatnonzero(np.count_nonzero(wide, axis=1) >= 12):
                for i, end, count in _segments(wide[j], 9):
                    if count >= 11 and count >= (end - i) * 0.64:
                        weight = self.hits if axis == 0 else self.hits.T
                        score = count + np.minimum(25, weight[j, i:end]).sum() * 0.02
                        proposals.append((score, axis, j, i, end))
        for _, axis, j, i, end in sorted(proposals, reverse=True):
            view = self.tall.T if axis else self.tall
            sl = np.s_[max(0, j - 1) : j + 2, i:end]
            live = view[sl].any(axis=0)
            if live.sum() < 9:
                continue
            for u, v, count in _segments(live, 9):
                if count < 10 or count < (v - u) * 0.58:
                    continue
                l, h = i + u, i + v
                window = np.s_[max(0, j - 1) : j + 2, l:h]
                pts = self.sx.T if axis else self.sy
                center = float(np.median(pts[window][view[window]]))
                free = self.ground.T if axis else self.ground
                plus = free[j + 2 : j + 9, l:h].sum()
                minus = free[max(0, j - 8) : j - 1, l:h].sum()
                # Keep the surveyed face on the side of free space.
                left = center - (
                    0.115 if plus > 1.6 * minus else 0.005 if minus > 1.6 * plus else 0.06
                )
                a = self.lo[axis] + l * self.step - 0.115
                b = self.lo[axis] + h * self.step + 0.115
                if axis:
                    self._box(left, a, left + 0.12, b, self.top, "wall")
                else:
                    self._box(a, left, b, left + 0.12, self.top, "wall")
                for mask in (self.tall, self.evidence):
                    dest = mask.T if axis else mask
                    dest[max(0, j - 3) : j + 4, max(0, l - 2) : h + 2] = False

    def _panels(self, x, y, good):
        # Preserve the contour of sizeable low barriers, without filling
        # their entire bounding rectangle across an entrance.
        rows, cols = np.nonzero(good)
        if len(rows) < 14:
            return
        u, v = cols.min(), rows.min()
        x, y = x + u, y + v
        good = good[v : rows.max() + 1, u : cols.max() + 1]
        h, w = good.shape
        if max(w, h) > 18 and good.mean() < 0.48:
            if w > h:
                self._panels(x, y, good[:, : w // 2])
                self._panels(x + w // 2, y, good[:, w // 2 :])
            else:
                self._panels(x, y, good[: h // 2])
                self._panels(x, y + h // 2, good[h // 2 :])
            return
        high = float(np.percentile(self.zmax[y : y + h, x : x + w][good], 92))
        a, b = self.lo + np.array([x, y]) * self.step
        self._box(a, b, a + w * self.step, b + h * self.step, high, "panel")

    def _objects(self):
        # Remaining compact evidence describes desks, barriers, and posts.
        rest = cv.morphologyEx(self.evidence.astype(np.uint8), cv.MORPH_CLOSE, _kernel(3))
        _, lab, stats, _ = cv.connectedComponentsWithStats(rest)
        for i, (x, y, w, h, area) in enumerate(stats[1:], 1):
            if area < 9 or max(w, h) < 6 or max(w, h) * self.step > 6:
                continue
            sl = np.s_[y : y + h, x : x + w]
            good = (lab[sl] == i) & self.evidence[sl]
            if (
                area > 150
                and min(w, h) > 10
                and w * h > area * 3
                and self.ground[sl].mean() < 0.7
                and self.hits[sl][good].mean() > 16
            ):
                self._panels(x, y, good)
                continue
            if good.sum() < 10 or (w * h > area * 5 and min(w, h) > 8):
                continue
            if self.hits[sl][good].sum() < 120:
                continue
            if self.ground[sl].mean() > 0.75 and (
                min(w, h) > 5 or good.sum() < 0.85 * max(w, h) or self.hits[sl][good].mean() < 7
            ):
                continue
            high = float(np.percentile(self.zmax[sl][good], 92))
            if high < 0.52:
                continue
            a, b = self.lo + np.array([x, y]) * self.step
            self._box(
                a,
                b,
                a + w * self.step,
                b + h * self.step,
                self.top if high > 2.4 else high,
                "panel",
            )

    def result(self):
        self._pillars()
        self._walls()
        self._objects()
        lo = [list(self.track.min(0) - 1.0)]
        hi = [list(self.track.max(0) + 1.0)]
        for _, a, b, c, d, *_ in self.boxes:
            lo.append((a, b))
            hi.append((c, d))
        for _, x, y, r, _ in self.columns:
            lo.append((x - r, y - r))
            hi.append((x + r, y + r))
        floor = [*map(float, np.min(lo, axis=0) - 0.35), *map(float, np.max(hi, axis=0) + 0.35)]
        self._roof_panels(floor)
        return {"boxes": self.boxes, "columns": self.columns, "floor": floor}


def extract(xyz, track, radius=0.48):
    """Return boxes, fitted upright columns and floor bounds in world metres."""
    return _Survey(xyz, track, radius).result()
