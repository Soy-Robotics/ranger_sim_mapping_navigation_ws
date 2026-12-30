"""Pure Numpy/OpenCV tests, no ROS graph or prerecorded files required."""

import json

import numpy as np
import pytest
from bag_to_gazebo.geometry import extract


def _surface(x, y, z):
    return np.stack(np.meshgrid(x, y, z), axis=-1).reshape(-1, 3)


def _room(offset=(0.0, 0.0)):
    x = np.arange(-4, 4.01, 0.04)
    y = np.arange(-3, 3.01, 0.04)
    z = np.arange(0.05, 3.18, 0.04)
    a, b = np.meshgrid(np.arange(0.0, 2 * np.pi, 0.052), z)
    cylinder = np.column_stack(
        (1.6 + 0.42 * np.cos(a.ravel()), 1.45 + 0.42 * np.sin(a.ravel()), b.ravel())
    )
    all_xyz = np.vstack(
        [
            _surface(x, y, [0, 3.17]),
            _surface([-4, 4], y, z),
            _surface(x, [-3, 3], z),
            _surface(np.arange(-2.0, -0.8, 0.04), [1.75], z[z < 0.92]),
            # A door seen closed in some scans and crossed later. Neither
            # half of the panel should remain as a false obstacle.
            _surface([-0.03, 0.03], np.arange(-1.32, 1.33, 0.04), z),
            cylinder,
            [np.nan, 0.0, 1.0],
        ]
    )
    t = np.column_stack((np.linspace(-2.0, 2.0, 33), np.zeros(33), np.full(33, 0.63)))
    for a in (all_xyz, t):
        a[:, :2] += offset
    return all_xyz.astype(np.float32), t


def test_room():
    for dx, dy in ((0.0, 0.0), (49.2, -208.137)):
        m = extract(*_room((dx, dy)))
        json.dumps(m, allow_nan=False)
        assert len(m["columns"]) == 1
        _, x, y, r, h = m["columns"][0]
        assert np.allclose([x - dx, y - dy, r, h], [1.6, 1.45, 0.42, 3.17], atol=0.06)
        assert any(b[-1] == "roof" and abs(b[5] - 3.17) < 0.06 for b in m["boxes"])
        assert any(b[-1] == "panel" and 0.7 < b[6] < 1.2 for b in m["boxes"])
        assert sum(b[-1] == "wall" for b in m["boxes"]) == 4
        assert all(abs(b[1] - dx) > 0.5 or b[5] > 2 for b in m["boxes"])
        assert all(
            (
                b[4] < dy - 0.48
                or b[2] > dy + 0.48
                or b[3] < dx - 2.48
                or b[1] > dx + 2.48
                or b[5] > 2
            )
            for b in m["boxes"]
        )


def test_scene_bounds_and_input_validation():
    xyz, t = _room()
    with pytest.raises(ValueError):
        extract(xyz, np.empty((0, 3)))
    with pytest.raises(ValueError):
        extract(xyz, t, -1.0)
    with pytest.raises(ValueError):
        extract(np.full((10, 3), np.nan), t)
    with pytest.raises(ValueError):
        extract(xyz, np.array([[0.0, 0.0], [1e5, 1e5]]))
    m = extract(xyz[xyz[:, 2] < 2.0], t)
    assert all(x < xx and y < yy and z < zz for _, x, y, xx, yy, z, zz, _ in m["boxes"])
    assert m["floor"][0] < -3 and m["floor"][2] > 3
