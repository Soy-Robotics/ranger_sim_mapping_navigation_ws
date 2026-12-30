"""Planar localization against this run's measured scan map. FAST-LIO supplies all odometry."""

import collections
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from match import CloudLines, compose, frame, inverse, np, solve, wrap
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from ranger_gazebo.node_lifetime import init_sim_node
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def pose(p):
    q = p.orientation
    return np.array(
        [
            p.position.x,
            p.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        ]
    )


class Locate(Node):
    def __init__(self):
        super().__init__(
            "floor1_scan_localization", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.lines = CloudLines()
        self.tf = TransformBroadcaster(self)
        self.out = self.create_publisher(PoseWithCovarianceStamped, "/matched_pose", 5)
        self.trajectory = collections.deque(maxlen=32)
        self.scans = collections.deque(maxlen=10)
        self.corr = np.array([0.0, 0.0, 0.0287])
        self.count = 0
        self.last_good = -1
        self.create_subscription(Odometry, "/odom", self.odom, qos)
        self.create_subscription(LaserScan, "/scan_localization", self.scan, qos)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.reset, 5)

    def reset(self, m):
        if self.trajectory:
            self.corr = compose(pose(m.pose.pose), inverse(self.trajectory[-1][1]))

    def scan(self, m):
        assert m.header.frame_id == "os_lidar" and len(m.ranges) == 1024
        self.scans.append(m)
        self.process()

    def odom(self, m):
        self.trajectory.append((stamp(m), pose(m.pose.pose)))
        self.process()

    def interpolate(self, t):
        a = np.array([p for _, p in self.trajectory])
        s = np.array([k for k, _ in self.trajectory])
        a[:, 2] = np.unwrap(a[:, 2])
        return np.array([np.interp(t, s, b) for b in a.T])

    def process(self):
        if len(self.trajectory) < 3:
            return
        last, current = self.trajectory[-1]
        while self.scans and stamp(self.scans[0]) + 0.08 <= last:
            scan = self.scans.popleft()
            t = stamp(scan)
            if t < self.trajectory[0][0] or last - t > 0.45:
                continue
            # Rev8 rays are 2 pi/1024 apart. The ROS floor-bin converter starts
            # at -3.14159 and uses 0.006136 rad. Restore true ray centre angles.
            r = np.asarray(scan.ranges, float)
            idx = np.where(np.isfinite(r) & (r > 0.48) & (r < 25))[0]
            if len(idx) < 120:
                continue
            angle = (idx + 1) * (2 * np.pi / 1024)
            fraction = ((512 - idx - 1) % 1024) / 1024.0
            mid = self.interpolate(t + 0.05)
            rel = compose(inverse(self.interpolate(t)), self.interpolate(t + 0.1))
            xy = frame(r[idx], fraction - 0.5, angle, rel)
            prediction = compose(self.corr, mid)
            estimated, (n, minor, residual) = solve(
                xy, prediction, self.lines, steps=5, initial=0.165, stop=0.042
            )
            delta = estimated - prediction
            delta[2] = wrap(delta[2])
            if n < 230 or np.linalg.norm(delta[:2]) > 0.16 or abs(delta[2]) > 0.09:
                print("REJECT", round(t, 3), n, minor, residual, delta, flush=True)
                continue
            # Smooth small corrections without suppressing observable odometry drift.
            self.corr = compose(prediction + 0.68 * delta, inverse(mid))
            self.last_good = t
            tf = TransformStamped()
            tf.header.stamp = rclpy.time.Time(nanoseconds=round((last + 0.18) * 1e9)).to_msg()
            tf.header.frame_id = "map"
            tf.child_frame_id = "odom"
            tf.transform.translation.x = float(self.corr[0])
            tf.transform.translation.y = float(self.corr[1])
            tf.transform.rotation.z = math.sin(self.corr[2] / 2)
            tf.transform.rotation.w = math.cos(self.corr[2] / 2)
            self.tf.sendTransform(tf)
            estimate = compose(self.corr, current)
            p = PoseWithCovarianceStamped()
            p.header.frame_id = "map"
            p.header.stamp = rclpy.time.Time(nanoseconds=round(last * 1e9)).to_msg()
            p.pose.pose.position.x = float(estimate[0])
            p.pose.pose.position.y = float(estimate[1])
            p.pose.pose.orientation.z = math.sin(estimate[2] / 2)
            p.pose.pose.orientation.w = math.cos(estimate[2] / 2)
            p.pose.covariance[0] = p.pose.covariance[7] = max(0.01, residual) ** 2
            p.pose.covariance[35] = 0.0001
            self.out.publish(p)
            if self.count % 8 == 0:
                print("MATCH", round(last, 3), *estimate.round(5), n, minor, residual, flush=True)
            self.count += 1


if __name__ == "__main__":
    require_sim()
    spin = init_sim_node()
    spin(Locate())
