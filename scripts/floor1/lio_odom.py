#!/usr/bin/env python3
"""Humble simulation adapter: FAST-LIO IMU pose -> planar base odometry.

The only motion estimate is /Odometry. Only static TF is accepted for
extrinsics. Laser scan matching owns map -> odom. The source TF camera_init -> body stays
separate from the navigation tree.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from ranger_gazebo.node_lifetime import init_sim_node
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformException


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(q, v):
    """Rotate a vector by a nonzero xyzw quaternion."""
    a, b, c, w = q.x, q.y, q.z, q.w
    norm2 = a * a + b * b + c * c + w * w
    if not math.isfinite(norm2) or norm2 < 1e-12:
        raise ValueError("Invalid quaternion")
    x, y, z = v
    u, v, t = b * z - c * y, c * x - a * z, a * y - b * x
    k = 2.0 / norm2
    return (
        x + k * (w * u + b * t - c * v),
        y + k * (w * v + c * u - a * t),
        z + k * (w * t + a * v - b * u),
    )


def base_pose(pose, extrinsic):
    # Compose in 3D before discarding height, roll and pitch. The IMU is
    # offset both vertically and horizontally from the base footprint.
    q = pose.orientation
    p = extrinsic.translation
    dx, dy, _ = rotate(q, (p.x, p.y, p.z))
    fx, fy, _ = rotate(q, rotate(extrinsic.rotation, (1.0, 0.0, 0.0)))
    xyh = pose.position.x + dx, pose.position.y + dy, math.atan2(fy, fx)
    if not all(map(math.isfinite, xyh)) or math.hypot(fx, fy) < 1e-6:
        raise ValueError("Invalid base pose")
    return xyh


def relative(origin, current):
    x, y, heading = origin
    dx, dy = current[0] - x, current[1] - y
    c, s = math.cos(heading), math.sin(heading)
    return c * dx + s * dy, -s * dx + c * dy, wrap(current[2] - heading)


def velocity(previous, current, dt, last):
    """Body-frame finite differences with a short first-order low-pass."""
    if not 0.001 < dt < 0.5:
        return 0.0, 0.0, 0.0
    dx, dy = current[0] - previous[0], current[1] - previous[1]
    dh = wrap(current[2] - previous[2])
    midpoint = previous[2] + dh / 2
    c, s = math.cos(midpoint), math.sin(midpoint)
    raw = ((c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, dh / dt)
    alpha = 1.0 - math.exp(-dt / 0.10)
    return tuple(a + alpha * (b - a) for a, b in zip(last, raw))


class LioOdom(Node):
    def __init__(self):
        super().__init__("lio_odom", parameter_overrides=[Parameter("use_sim_time", value=True)])
        if not self.get_parameter("use_sim_time").value:
            raise RuntimeError("FAST-LIO simulation requires use_sim_time")
        self.static = Buffer()
        self.extrinsic = self.origin = self.last = self.joint_ns = None
        self.twist = (0.0, 0.0, 0.0)
        self.next_refresh = self.budget = self.samples = 0
        self.tf = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, "/odom", 20)
        self.status = self.create_publisher(String, "/sim/chassis_status", 1)
        self.create_subscription(
            TFMessage,
            "/tf_static",
            self.on_static,
            QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            JointState, "/joint_states", self.on_joints, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/Odometry", self.on_lio, qos_profile_sensor_data)
        self.get_logger().info("Waiting for FAST-LIO /Odometry and static os_imu <- base_footprint")

    def on_static(self, msg):
        if self.extrinsic is not None:
            return
        for tf in msg.transforms:
            self.static.set_transform_static(tf, "tf_static")
        try:
            transform = self.static.lookup_transform("os_imu", "base_footprint", rclpy.time.Time())
        except TransformException:
            return
        self.extrinsic = transform.transform
        p, q = self.extrinsic.translation, self.extrinsic.rotation
        self.get_logger().info(
            f"EXTRINSIC os_imu <- base_footprint xyz_m=({p.x:.7f},{p.y:.7f},{p.z:.7f}) "
            f"xyzw=({q.x:.7f},{q.y:.7f},{q.z:.7f},{q.w:.7f})"
        )

    def on_joints(self, msg):
        # Joint presence gates the simulator-ready flag only.
        if len(msg.name) >= 8:
            self.joint_ns = self.get_clock().now().nanoseconds

    def on_lio(self, msg):
        if self.extrinsic is None:
            return
        if (msg.header.frame_id, msg.child_frame_id) != ("camera_init", "body"):
            raise RuntimeError(
                f"Unexpected FAST-LIO frames: {msg.header.frame_id}, {msg.child_frame_id}"
            )
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns <= 0 or (self.last is not None and ns <= self.last[0]):
            return
        now = self.get_clock().now().nanoseconds
        if not now:
            return
        if self.count_publishers("/odom") > 1 or self.count_publishers("/Odometry") > 1:
            raise RuntimeError("Duplicate odometry publisher, check simulation launch")
        pose = base_pose(msg.pose.pose, self.extrinsic)
        if self.origin is None:
            self.origin = pose
            self.get_logger().info(f"ORIGIN source=fastlio t_ns={ns} base_xy_yaw={pose}")
        current = relative(self.origin, pose)
        if self.last is not None:
            self.twist = velocity(self.last[1], current, (ns - self.last[0]) * 1e-9, self.twist)
        self.last = ns, current
        x, y, yaw = current
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        p = odom.pose.pose
        p.position.x, p.position.y = x, y
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        twist = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.angular.z = self.twist
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = p.orientation
        self.tf.sendTransform(tf)
        self.odom.publish(odom)
        ready = (
            self.joint_ns is not None
            and 0 <= now - self.joint_ns < 500_000_000
            and -150_000_000 <= now - ns < 700_000_000
        )
        self.status.publish(
            String(data="source=fastlio control_mode=1 motion_ready=" + str(ready).lower())
        )
        self.samples += 1
        if self.samples == 1 or self.samples % 100 == 0:
            self.get_logger().info(
                f"ODOM source=fastlio samples={self.samples} stamp_ns={ns} "
                f"lag_ms={(now - ns) / 1e6:.1f} base_xy_yaw={current} ready={ready}"
            )


if __name__ == "__main__":
    require_sim()
    spin = init_sim_node()
    spin(LioOdom())
