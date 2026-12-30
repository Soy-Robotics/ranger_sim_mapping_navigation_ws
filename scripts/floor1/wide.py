"""Show the full current FAST-LIO output in RViz. Filtering is for display only."""

import time
from pathlib import Path

import numpy as np
import rclpy
from ranger_gazebo.maps import require_sim
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

require_sim()
rclpy.init()
n = rclpy.create_node("floor1_map_view")
pub = n.create_publisher(PointCloud2, "/sim/floor1_preview", 1)


def show(m):
    global last
    if time.monotonic() - last < 4:
        return
    last = time.monotonic()
    assert [f.offset for f in m.fields if f.name in ("x", "y", "z")] == [0, 4, 8]
    a = np.ndarray((m.width * m.height, 3), dtype="<f4", buffer=m.data, strides=(m.point_step, 4))
    z = a[:, 2]
    xy = a[(z > -0.50) & (z < 3.4)]
    key = (np.floor(xy / 0.14).astype(np.int32) + 1000) @ np.array([2048 * 64, 64, 1], np.int32)
    ids = np.unique(key, return_index=True)[1]
    points = np.ascontiguousarray(xy[ids])
    cloud = PointCloud2(
        header=m.header,
        height=1,
        width=len(points),
        point_step=12,
        row_step=12 * len(points),
        is_dense=True,
    )
    cloud.fields = [
        PointField(name=k, offset=j * 4, datatype=PointField.FLOAT32, count=1)
        for j, k in enumerate("xyz")
    ]
    cloud.data.frombytes(points.tobytes())
    pub.publish(cloud)
    print("PREVIEW", m.header.stamp.sec, m.width, len(points), flush=True)


last = time.monotonic() - 4
n.create_subscription(PointCloud2, "/Laser_map", show, qos_profile_sensor_data)
while rclpy.ok() and not Path("logs/save.log").exists() and time.monotonic() - last < 60:
    rclpy.spin_once(n, timeout_sec=1)
n.destroy_node()
rclpy.try_shutdown()
