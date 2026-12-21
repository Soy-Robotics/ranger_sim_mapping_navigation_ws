"""Scan-to-map diagnostics and bounded, per-goal low-match filtering."""
import numpy as np


def sector_pattern(bins, hits):
    """Use 12 equal angle sectors, counting all returns including out-of-map misses."""
    counts = np.bincount(bins, minlength=12)
    misses = np.bincount(bins[~hits], minlength=12)
    valid = counts >= 8
    rates = 1. - misses / np.maximum(1, counts)
    rates[~valid] = np.nan
    if not misses.sum() or hits.mean() >= 0.95:
        return 'consistent', rates
    # Do not discard the weakest sectors from the actual match score.
    outside = valid.copy()
    outside[np.argsort(misses)[-4:]] = False
    if (outside.sum() >= 6 and misses[outside].sum() <= 0.25 * misses.sum()
            and misses[outside].sum() <= 0.15 * counts[outside].sum()
            and np.count_nonzero(rates < 0.70) <= 4):
        return 'localized_change', rates
    return 'distributed_mismatch', rates


def occupied(near, x, y):
    i, j = np.floor(x).astype(int), np.floor(y).astype(int)
    valid = (i >= 0) & (i < near.shape[1]) & (j >= 0) & (j < near.shape[0])
    hits = np.zeros(i.shape, dtype=bool)
    hits[valid] = near[j[valid], i[valid]]
    return hits


def coherent_shift(near, x, y, dx, dy, resolution, bins, hits):
    """Probe rigid shifts of the scan in grid coordinates for diagnosis only.

    A better fit in just one direction does not establish a pose error.
    Neither the actual pose nor the acceptance score is adjusted here.
    """
    step = max(1, (len(hits) + 255) // 256)
    dx, dy, bins, hits = (v[::step] for v in (dx, dy, bins, hits))
    sx, sy, yaw = np.meshgrid([-.4, -.2, 0., .2, .4], [-.4, -.2, 0., .2, .4],
                              np.deg2rad([-10., -5., 0., 5., 10.]))
    sx, sy, yaw = (v.reshape(-1, 1) for v in (sx, sy, yaw))
    c, s = np.cos(yaw), np.sin(yaw)
    fit = occupied(near, x + sx/resolution + c*dx - s*dy,
                   y + sy/resolution + s*dx + c*dy)
    best = fit[np.argmax(fit.sum(axis=1))]
    gain = best.astype(float) - hits
    count = np.bincount(bins, minlength=12)
    delta = np.bincount(bins, weights=gain, minlength=12)
    return gain.mean() >= .10 and np.count_nonzero((count >= 4) & (delta >= .15*count)) >= 3


class MatchGate:
    def __init__(self, startup, running, frames, local_frames):
        if not (0 < running <= startup <= 1 and 2 <= frames <= local_frames <= 10):
            raise ValueError('Invalid match thresholds or frame counts')
        self.startup, self.running = startup, running
        self.frames, self.local_frames = frames, local_frames
        self.reset()

    def reset(self):
        self.last = 0
        self.low = 0
        self.local_only = True
        self.limit = self.frames

    def problem(self, continuing, stamp, scores, pattern):
        if not continuing:
            self.reset()
            if np.median(scores) < self.startup or scores[-1] < self.startup:
                return 'map match below threshold (startup)'
            return None
        if stamp > self.last:
            self.last = stamp
            if scores[-1] < self.running:
                self.low += 1
                self.local_only &= pattern == 'localized_change'
            else:
                self.low = 0
                self.local_only = True
            self.limit = self.local_frames if self.low and self.local_only else self.frames
        if self.low >= self.limit:
            return 'map match below threshold (running: ' + pattern + ')'
        return None
