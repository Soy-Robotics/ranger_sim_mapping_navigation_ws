"""Measure output noise at rest before allowing navigation."""

import json
import time
from pathlib import Path

import numpy as np
import rclpy
from ranger_gazebo.maps import require_sim
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Imu, PointCloud2

require_sim()
rclpy.init()
n = rclpy.create_node("floor1_noise_readback")
v = []
c = []
times = []


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def xyz(a):
    return [a.x, a.y, a.z]


def imu(m):
    v.append([stamp(m), *xyz(m.linear_acceleration), *xyz(m.angular_velocity)])


def cloud(m):
    assert m.width == 1024 and m.height == 128 and m.point_step == 48
    c.append(
        np.ndarray(
            (128, 1024), dtype="<u4", buffer=m.data, offset=32, strides=(m.row_step, m.point_step)
        ).copy()
    )
    times.append(stamp(m))


n.create_subscription(Imu, "/ouster/imu", imu, qos)
n.create_subscription(PointCloud2, "/ouster/points", cloud, qos)
deadline = time.monotonic() + 65
while time.monotonic() < deadline and (len(c) < 20 or len(v) < 1280):
    rclpy.spin_once(n, timeout_sec=0.08)
n.destroy_node()
rclpy.shutdown()
assert len(c) > 10 and len(v) > 850
v = np.array(v)
r = np.array(c) * 0.001
valid = (r.min(0) > 0.8) & (r.max(0) < 12) & (np.ptp(r, axis=0) < 0.25)
s = r[:, valid].std(0)
result = {
    "imu_samples": len(v),
    "imu_hz": 1 / np.median(np.diff(v[:, 0])),
    "imu_mean": v[:, 1:].mean(0).tolist(),
    "imu_std": v[:, 1:].std(0).tolist(),
    "scans": len(c),
    "scan_hz": 1 / np.median(np.diff(times)),
    "range_cells": len(s),
    "range_std_quartile_m": np.quantile(s, [0.25, 0.50, 0.75]).tolist(),
}
print(json.dumps(result, indent=2))
assert (
    np.all(v[:, 1:].std(0) > [0.004, 0.004, 0.004, 0.00018, 0.00018, 0.00018])
    and 0.0006 < np.median(s) < 0.02
)
Path("live/noise.json").write_text(json.dumps(result, indent=2))
print("PASS SENSOR VARIANCE")
