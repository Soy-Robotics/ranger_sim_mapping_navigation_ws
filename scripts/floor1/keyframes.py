"""Retain measured mid-height ranges, including the rolling scan timestamps."""

import math
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

require_sim()
rclpy.init()
node = rclpy.create_node("ranger_floor1_keyframes")
frames = Path("frames")
frames.mkdir(exist_ok=True)
prev = -1


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def scan(m):
    global prev
    t = stamp(m)
    if t - prev < 0.299:
        return
    prev = t
    a = np.ndarray(
        (128, 1024, 3), dtype="<f4", buffer=m.data, strides=(m.row_step, m.point_step, 4)
    )
    # middle, lower and upper elevation strips. Z filtered to exclude the floor and ceiling.
    keep = np.isfinite(a[:, :, 0]) & (a[:, :, 2] > -0.42) & (a[:, :, 2] < 1.0)
    for ii in (0, 1, 2):
        i0, i1 = [(0, 56), (56, 72), (72, 128)][ii]
        r = np.hypot(a[i0:i1, :, 0], a[i0:i1, :, 1])
        r[~keep[i0:i1]] = np.nan
        v = np.nanmedian(r, axis=0)
        if ii == 0:
            rng = [v]
        else:
            rng.append(v)
    np.save(frames / f"{round(t * 1000):010d}.npy", np.asarray(rng, dtype=np.float32))
    if round(t * 10) % 30 == 1:
        print("FRAME", t, np.isfinite(rng[1]).sum(), flush=True)


def odom(m):
    p = m.pose.pose
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    print("LIO", stamp(m), p.position.x, p.position.y, yaw, flush=True)


node.create_subscription(Odometry, "/Odometry", odom, qos_profile_sensor_data)
node.create_subscription(PointCloud2, "/ouster/points_filtered", scan, qos_profile_sensor_data)
while rclpy.ok() and not Path("logs/save.log").exists():
    rclpy.spin_once(node, timeout_sec=0.3)
node.destroy_node()
rclpy.shutdown()
