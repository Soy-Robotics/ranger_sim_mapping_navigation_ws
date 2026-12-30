"""Velocity arbiter. Nav2 plans and approaches, then a slow local holonomic servo
uses only the latest laser localization. Missing or stale input always brakes."""

import math

import numpy as np
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from locate import pose, stamp
from match import rot, wrap
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from ranger_gazebo.node_lifetime import init_sim_node
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import LaserScan


class Approach(Node):
    def __init__(self):
        super().__init__(
            "floor1_approach", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.out = self.create_publisher(Twist, "/sim/precision_cmd", 1)
        self.target = None
        self.cmd = Twist()
        self.tc = self.ts = self.to = self.tp = self.tg = -100.0
        self.mode = "WAIT"
        self.close = False
        self.clear = False
        self.create_subscription(Twist, "/cmd_vel", self.nav, 1)
        self.create_subscription(PoseStamped, "/sim/active_target", self.goal, 3)
        self.create_subscription(PoseWithCovarianceStamped, "/matched_pose", self.set_pose, qos)
        self.create_subscription(Odometry, "/odom", self.set_odom, qos)
        self.create_subscription(LaserScan, "/scan", self.set_scan, qos)
        self.create_timer(0.04, self.send)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def goal(self, m):
        if m.header.frame_id != "map":
            self.target = None
            self.close = False
            self.out.publish(Twist())
            return
        a = pose(m.pose)
        if self.target is None or np.linalg.norm(self.target - a) > 0.001:
            self.close = False
            self.orient = False
        self.target = a
        self.tg = stamp(m)

    def nav(self, m):
        self.cmd = m
        self.tc = self.now()

    def set_odom(self, m):
        self.to = stamp(m)

    def set_pose(self, m):
        self.tp = stamp(m)
        self.point = pose(m.pose.pose)

    def set_scan(self, m):
        self.ts = stamp(m)
        r = np.array(m.ranges)
        valid = (r > 0.4) & np.isfinite(r)
        a = m.angle_min + m.angle_increment * np.where(valid)[0] + math.pi
        rr = r[valid]
        self.clear = (
            len(rr) > 250
            and np.count_nonzero(np.hypot(0.207 + rr * np.cos(a), rr * np.sin(a)) < 0.55) < 3
        )

    def compute(self):
        t = self.now()
        stop = Twist()
        if self.target is None or t - self.tg > 0.55:
            return "WAIT", stop
        if max(t - self.ts, t - self.tp, t - self.to) > 0.39:
            return "HOLD_DATA", stop
        delta = self.target[:2] - self.point[:2]
        d = np.linalg.norm(delta)
        if not self.close and d > 0.50:
            if t - self.tc > 0.31:
                return "HOLD_NAV", stop
            return "NAV2", self.cmd
        if not self.clear or d > 0.60:
            return "HOLD_CLEARANCE", stop
        self.close = True
        err = wrap(self.target[2] - self.point[2])
        if d > 0.023:
            self.orient = False
        elif d < 0.012:
            self.orient = True
        m = Twist()
        if not self.orient:
            xy = rot(-self.point[2]) @ delta
            speed = max(0.020, min(0.23, 1.14 * d))
            m.linear.x = float(xy[0] * speed / d)
            m.linear.y = float(xy[1] * speed / d)
            return "FINE_XY", m
        if abs(err) > 0.014:
            m.angular.z = float(np.clip(1.3 * err, -0.52, 0.52))
            return "FINE_YAW", m
        return "SETTLED", stop

    def send(self):
        mode, m = self.compute()
        if mode != self.mode:
            print("CONTROL", round(self.now(), 3), mode, flush=True)
            self.mode = mode
        self.out.publish(m)


if __name__ == "__main__":
    require_sim()
    spin = init_sim_node()
    spin(Approach())
