import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class PoseOdometry(Node):
    def __init__(self):
        super().__init__('sim_pose_odometry')
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Pose, '/model/ranger_mini_v3_upper/pose', self.on_pose, 20)
        self.last = None

    def on_pose(self, pose):
        stamp = self.get_clock().now()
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
        self.pub.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = PoseOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
