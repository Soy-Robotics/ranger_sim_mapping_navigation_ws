"""Recheck each nominal goal directly from the action client log and the independent Gazebo audit.
No interpolation across missing intervals. No post-hoc coordinate or time fitting.
"""

import json
import math
import sys
from pathlib import Path

import numpy as np


def report(partial=False):
    goals = json.loads(Path("goals.json").read_text())
    a = np.genfromtxt("live/audit.csv", delimiter=",", names=True, invalid_raise=False)
    t = a["t"]
    assert np.isfinite(t).all() and np.all(np.diff(t) > 0)

    def truth(s):
        k = np.searchsorted(t, s)
        assert 0 < k < len(t) and t[k] - t[k - 1] < 0.16, (s, t[max(0, k - 1) : k + 1])
        return np.array([np.interp(s, t, a[key]) for key in ["wx", "wy"]])

    lines = [r.split() for r in Path("live/tour.log").read_text().splitlines()]

    def find(word):
        return [r for r in lines if r and r[0] == word]

    res = []
    for n, (g, start, action, stop) in enumerate(
        zip(goals, find("START"), find("ACTION"), find("STOP")), 1
    ):
        assert (
            int(start[1]) == int(action[1]) == int(stop[1]) == n
            and list(map(float, start[2:5])) == g
        )
        assert int(action[2]) == 4
        ta, ts = float(action[3]), float(stop[2])
        tf0, tf1 = float(action[6]), float(stop[5])
        assert 1.23 <= ts - ta < 1.55 and -0.02 <= ta - tf0 < 0.32 and -0.02 <= ts - tf1 < 0.32

        def dist(p, target=g):
            return float(np.linalg.norm(np.array(p) - target[:2]) * 100.0)

        stop_xy = truth(ts)
        settled = (t >= ts - 0.5) & (t <= ts)
        v = np.hypot(a["wvx"][settled], a["wvy"][settled])
        w = np.abs(a["wwz"][settled])
        stable = bool(len(v) >= 6 and v.max() < 0.01 and w.max() < 0.02)
        err = {
            "map_action": dist(list(map(float, action[4:6]))),
            "truth_action": dist(truth(ta)),
            "map_stop": dist(list(map(float, stop[3:5]))),
            "truth_stop_tf": dist(truth(tf1)),
            "truth_stop": dist(stop_xy),
            "truth_stop_window_max": float(
                100 * np.max(np.hypot(a["wx"][settled] - g[0], a["wy"][settled] - g[1]))
            ),
        }
        ok = stable and max(err.values()) <= 5.0
        res.append({"id": n, "errors_cm": err, "pass_all": ok})
        print(n, "ok" if ok else "FAIL", " ".join(f"{val:.3f}" for val in err.values()))
    if partial:
        return
    assert (
        len(res) == len(goals) == len(find("START")) == len(find("STOP")) == len(find("ACTION"))
        and len(find("TOUR_COMPLETE")) == 1
    )
    start = float(find("START")[0][5])
    journey = (t >= start) & (t <= ts)

    def compare(stamp, xx, yy, angle=0.0):
        h, ids = np.unique(a[stamp], return_index=True)
        use = np.isfinite(h) & (h >= start) & (h <= ts)
        u = h[use]
        q = np.stack([a[xx][ids[use]], a[yy][ids[use]]])
        c, s = math.cos(angle), math.sin(angle)
        z = np.array([[c, -s], [s, c]]) @ q
        delta = z - np.stack([np.interp(u, t, a[k]) for k in ("wx", "wy")])
        e = np.linalg.norm(delta, axis=0) * 100
        return {
            "samples": len(u),
            "median_cm": float(np.median(e)),
            "p95_cm": float(np.quantile(e, 0.95)),
            "max_cm": float(e.max()),
            "end_cm": float(e[-1]),
        }

    ans = {
        "targets": res,
        "max_cm": {key: max(r["errors_cm"][key] for r in res) for key in err},
        "passed": all(r["pass_all"] for r in res),
        "longest_audit_gap_s": float(np.diff(t[journey]).max()),
        "lio": compare("odom_t", "ox", "oy", 0.0287),
        "localized": compare("tf_t", "mx", "my"),
    }
    Path("crosscheck.json").write_text(json.dumps(ans, indent=2, allow_nan=False))
    print({k: v for k, v in ans.items() if k != "targets"})
    if not ans["passed"]:
        raise SystemExit("Stationarity or 5 cm check failed")


if __name__ == "__main__":
    report("--partial" in sys.argv)
