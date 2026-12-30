"""Passive ROS 2 Humble simulation recorder. Run with python3 audit.py.

Time is in simulated seconds. Position, yaw and rates use m, rad, m/s, rad/s.
t is the sampled Gazebo pose stamp. tf_t, odom_t and lio_t are the latest
available source stamps, not interpolated to t. cmd_t is the receipt time
of the unstamped Twist, recv_t the receipt time of the Gazebo pose. For
offline comparison use the source times, not the row number. Missing = nan.
World rates are backward differences in world axes. Odometry twists are the
original reported values, which some LIO implementations leave at zero.
"""

import csv
import fcntl
import math
import os
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

HEADER = [
    "t",
    "wx",
    "wy",
    "wyaw",
    "tf_t",
    "mx",
    "my",
    "myaw",
    "odom_t",
    "ox",
    "oy",
    "oyaw",
    "ovx",
    "ovy",
    "owz",
    "lio_t",
    "lx",
    "ly",
    "lyaw",
    "lvx",
    "lvy",
    "lwz",
    "cmd_t",
    "cvx",
    "cvy",
    "cwz",
    "recv_t",
    "wvx",
    "wvy",
    "wwz",
]
PERIOD_NS = 50_000_000


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def xy_yaw(p):
    return p.position.x, p.position.y, yaw(p.orientation)


def rates(twist):
    return twist.linear.x, twist.linear.y, twist.angular.z


class Recorder:
    def __init__(self, node, stream):
        self.node = node
        self.csv = csv.writer(stream)
        self.csv.writerow(HEADER)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.odom = self.lio = (math.nan,) * 7
        self.cmd = (math.nan,) * 4
        self.last = self.next_ns = None
        self.rows = 0
        qos = qos_profile_sensor_data
        node.create_subscription(Odometry, "/odom", lambda m: self.motion("odom", m), qos)
        node.create_subscription(Odometry, "/Odometry", lambda m: self.motion("lio", m), qos)
        node.create_subscription(Twist, "/sim/precision_cmd", self.command, qos)
        node.create_subscription(PoseStamped, "/model/ranger_mini_v3_upper/pose", self.truth, qos)

    def now(self):
        ns = self.node.get_clock().now().nanoseconds
        return ns / 1e9 if ns else math.nan

    def motion(self, key, msg):
        t = stamp_ns(msg) / 1e9
        if t > 0 and not t < getattr(self, key)[0]:
            setattr(self, key, (t, *xy_yaw(msg.pose.pose), *rates(msg.twist.twist)))

    def command(self, msg):
        self.cmd = (self.now(), *rates(msg))

    def latest_tf(self):
        try:
            msg = self.buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return (math.nan,) * 4
        p = msg.transform.translation
        return stamp_ns(msg) / 1e9, p.x, p.y, yaw(msg.transform.rotation)

    def truth(self, msg):
        ns = stamp_ns(msg)
        if ns <= 0 or (self.next_ns is not None and ns < self.next_ns):
            return
        received = self.now()
        if self.next_ns is None:
            self.next_ns = ns
        self.next_ns += ((ns - self.next_ns) // PERIOD_NS + 1) * PERIOD_NS
        x, y, a = xy_yaw(msg.pose)
        velocity = (math.nan,) * 3
        if self.last is not None:
            t0, x0, y0, a0 = self.last
            dt = (ns - t0) / 1e9
            if dt <= 0.25:
                da = math.atan2(math.sin(a - a0), math.cos(a - a0))
                velocity = (x - x0) / dt, (y - y0) / dt, da / dt
        self.last = (ns, x, y, a)
        self.csv.writerow(
            (
                ns / 1e9,
                x,
                y,
                a,
                *self.latest_tf(),
                *self.odom,
                *self.lio,
                *self.cmd,
                received,
                *velocity,
            )
        )
        self.rows += 1


def main():
    if (
        os.environ.setdefault("ROS_DOMAIN_ID", "100") != "100"
        or os.environ.setdefault("ROS_LOCALHOST_ONLY", "1") != "1"
    ):
        raise SystemExit("Only local ROS simulation domain 100 is allowed")
    path = Path.cwd() / "live" / "audit.csv"
    path.parent.mkdir(exist_ok=True)
    # Refuse a concurrent writer, and preserve any completed earlier trial.
    lock = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = rclpy.create_node(
            "floor1_passive_audit", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        try:
            if not node.get_parameter("use_sim_time").value:
                raise SystemExit("Simulation time must be enabled")
            if path.exists():
                path.rename(path.with_name(datetime.now().strftime("audit_%Y%m%d_%H%M%S_%f.csv")))
            with path.open("x", encoding="utf-8", newline="", buffering=1) as stream:
                recorder = Recorder(node, stream)
                print(f"AUDIT_READY {path}", flush=True)
                try:
                    rclpy.spin(node)
                except (KeyboardInterrupt, ExternalShutdownException):
                    pass
                finally:
                    print(f"AUDIT_ROWS {recorder.rows}", flush=True)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        os.close(lock)


if __name__ == "__main__":
    main()
