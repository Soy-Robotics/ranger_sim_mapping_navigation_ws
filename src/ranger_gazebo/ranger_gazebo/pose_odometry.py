import math
import os
from std_msgs.msg import String
from sensor_msgs.msg import JointState
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseWithCovarianceStamped
from std_srvs.srv import Empty
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class PoseOdometry(Node):
    def __init__(self):
        super().__init__('sim_pose_odometry')
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(PoseStamped, '/model/ranger_mini_v3_upper/pose', self.on_pose, 20)
        self.last = None
        self.joint_time = None
        self.refresh = self.create_client(Empty, '/request_nomotion_update')
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.initialized, qos_profile_sensor_data)
        self.after = None
        self.budget = 0
        self.status = self.create_publisher(String, '/sim/chassis_status', 1)
        self.create_subscription(JointState, '/joint_states', self.joints, 1)

    def initialized(self, msg):
        # AMCL may first process a queued scan older than the RViz estimate.
        if msg.header.frame_id == 'map':
            self.after = self.get_clock().now().nanoseconds + 400000000
            self.budget = 3

    def joints(self, msg):
        if len(msg.name) >= 8:
            self.joint_time = self.get_clock().now()

    def on_pose(self, sample):
        # Use Gazebo sample time, never the delayed DDS arrival time.
        pose = sample.pose
        stamp = rclpy.time.Time.from_msg(sample.header.stamp)
        if not stamp.nanoseconds or (self.last and stamp <= self.last[0]):
            return
        ready = (self.joint_time is not None and
                 -50000000 <= (stamp - self.joint_time).nanoseconds < 500000000)
        self.status.publish(String(data='source=gazebo control_mode=1 motion_ready='
                                   + str(ready).lower()))
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = pose.position.x, pose.position.y
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        if self.last is not None:
            t0, x0, y0, yaw0 = self.last
            dt = (stamp - t0).nanoseconds * 1e-9
            if 0.001 < dt < 1.0:
                dx, dy = x - x0, y - y0
                odom.twist.twist.linear.x = (math.cos(yaw) * dx + math.sin(yaw) * dy) / dt
                odom.twist.twist.linear.y = (-math.sin(yaw) * dx + math.cos(yaw) * dy) / dt
                odom.twist.twist.angular.z = math.atan2(math.sin(yaw-yaw0), math.cos(yaw-yaw0)) / dt
        self.last = (stamp, x, y, yaw)
        if self.budget and stamp.nanoseconds >= self.after:
            v = odom.twist.twist
            if math.hypot(v.linear.x, v.linear.y) > 0.015 or abs(v.angular.z) > 0.02:
                self.budget = 0
            elif self.refresh.service_is_ready():
                self.refresh.call_async(Empty.Request())
                self.budget -= 1
                self.after = stamp.nanoseconds + 550000000
        self.pub.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    if os.getenv('ROS_DOMAIN_ID') != '100' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Sim odometry requires local domain 100')
    rclpy.init()
    node = PoseOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
