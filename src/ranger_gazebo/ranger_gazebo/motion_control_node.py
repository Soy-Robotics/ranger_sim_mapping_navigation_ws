#!/usr/bin/env python3
"""
Ranger Mini V3 四轮四转向仿真运动控制节点。

订阅 /cmd_vel（Twist），用四轮独立转向(Swerve)逆运动学把底盘速度
(vx, vy, wz) 分解成 4 个转向角 + 4 个驱动轮速，发布到 8 个关节命令话题。
这些话题由 ros_gz_bridge 桥接到 Gazebo 的关节控制器。

底盘几何（与 URDF 一致，单位 m）:
  轴距 L = 0.494 (前轮 x=+0.247, 后轮 x=-0.247)
  轮距 W = 0.386 (左轮 y=+0.193, 右轮 y=-0.193)
  轮半径 r = 0.1
轮序: fl(左前) fr(右前) rl(左后) rr(右后)
  机体系: x 前正, y 左正, 绕 z 逆时针为正
"""

import math
import fcntl
import os
import tempfile

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class MotionControlNode(Node):
    # 底盘几何参数（与 URDF/xacro 一致）
    WHEELBASE = 0.494          # 轴距 L (m)
    TRACK = 0.386              # 轮距 W (m)
    WHEEL_RADIUS = 0.1         # 轮半径 r (m)
    HALF_L = WHEELBASE / 2.0   # 0.247
    HALF_W = TRACK / 2.0       # 0.193

    # 速度/转向限幅（与实车 ranger_node.cpp 一致）
    MAX_LINEAR = 2.0           # 最大线速度 m/s
    MAX_ANGULAR = 1.0          # 最大角速度 rad/s
    MAX_STEERING = math.radians(90)  # 转向角机械限位 ±90°

    # 指令超时（秒），收不到新指令即停车
    CMD_TIMEOUT = 0.35
    LINEAR_ACCEL = 0.35
    ANGULAR_ACCEL = 0.8
    STEERING_RATE = 1.2
    WHEEL_ACCEL = 4.0
    BRAKE_ACCEL = 2.5  # longitudinal deceleration in nav2_real.yaml
    STEERING_TOLERANCE = 0.04

    def __init__(self):
        super().__init__('ranger_motion_control')
        lock_dir = os.environ.get('XDG_RUNTIME_DIR', tempfile.gettempdir())
        lock_path = os.path.join(lock_dir, f'ranger_motion_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock')
        self._instance_lock = open(lock_path, 'a+')
        try:
            fcntl.flock(self._instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Ranger motion controller already running in this ROS domain') from exc

        # 轮心位置（机体系，相对底盘几何中心）
        # 位置符号: x 前正后负, y 左正右负
        self.wheel_pos = {
            'fl': ( self.HALF_L,  self.HALF_W),  # 左前
            'fr': ( self.HALF_L, -self.HALF_W),  # 右前
            'rl': (-self.HALF_L,  self.HALF_W),  # 左后
            'rr': (-self.HALF_L, -self.HALF_W),  # 右后
        }

        # 关节名 -> 轮子名映射（与 URDF 关节名一致）
        self.steering_joints = {
            'fl': 'fl_steering_joint',
            'fr': 'fr_steering_joint',
            'rl': 'rl_steering_joint',
            'rr': 'rr_steering_joint',
        }
        self.wheel_joints = {
            'fl': 'fl_wheel',
            'fr': 'fr_wheel',
            'rl': 'rl_wheel',
            'rr': 'rr_wheel',
        }

        # 发布 8 个关节命令话题（由 ros_gz_bridge 桥接到 Gazebo）
        # 转向关节 -> 角度命令 (rad)
        self.steer_pubs = {}
        for name, joint in self.steering_joints.items():
            self.steer_pubs[name] = self.create_publisher(
                Float64, f'/model/ranger_mini_v3_upper/joint/{joint}/cmd_pos', 10)

        # 驱动关节 -> 角速度命令 (rad/s)
        self.wheel_pubs = {}
        for name, joint in self.wheel_joints.items():
            self.wheel_pubs[name] = self.create_publisher(
                Float64, f'/model/ranger_mini_v3_upper/joint/{joint}/cmd_vel', 10)

        # 订阅 /cmd_vel
        self.sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.joint_positions = {}
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.on_joint_states, 10)

        self.manual = self.create_subscription(
            Twist, '/sim/teleop_cmd_vel', self.on_manual, 1)
        self.last_cmd_time = self.get_clock().now()
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0
        self.output_vx = 0.0
        self.output_vy = 0.0
        self.output_wz = 0.0
        self.last_update = self.get_clock().now()
        self.steering_target = {name: 0.0 for name in self.steering_joints}
        self.wheel_target = {name: 0.0 for name in self.wheel_joints}
        self.last_direction = self.steering_target.copy()
        self.drive_aligned = {name: False for name in self.wheel_joints}
        self.aligned_angle = {name: 0.0 for name in self.wheel_joints}

        # 定时器：周期发布 + 超时停车
        self.timer = self.create_timer(0.02, self.update)  # 50 Hz

        self.get_logger().info('Ranger 四轮四转向仿真控制节点已启动')
        self.get_logger().info(
            f'轴距={self.WHEELBASE}m 轮距={self.TRACK}m 轮半径={self.WHEEL_RADIUS}m')

    def on_joint_states(self, msg):
        for joint, position in zip(msg.name, msg.position):
            self.joint_positions[joint] = position

    def on_manual(self, msg):
        # Never mix keyboard commands with Nav2, even before a goal is sent.
        if self.count_publishers('/sim/chassis_status') == 0:
            self.on_cmd_vel(msg)

    def on_cmd_vel(self, msg):
        self.current_vx = msg.linear.x
        self.current_vy = msg.linear.y
        self.current_wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = max(0.0, min(0.1, (now - self.last_update).nanoseconds * 1e-9))
        self.last_update = now
        command_age = (now - self.last_cmd_time).nanoseconds * 1e-9
        if command_age > self.CMD_TIMEOUT:
            self.current_vx = self.current_vy = self.current_wz = 0.0
        braking = abs(self.current_vx) < abs(self.output_vx)
        accel = self.BRAKE_ACCEL if braking else self.LINEAR_ACCEL
        self.output_vx = self._approach(self.output_vx, self.current_vx, accel * dt)
        self.output_vy = self._approach(self.output_vy, self.current_vy, self.LINEAR_ACCEL * dt)
        self.output_wz = self._approach(self.output_wz, self.current_wz, self.ANGULAR_ACCEL * dt)
        vx, vy, wz = self.output_vx, self.output_vy, self.output_wz

        # 限幅
        linear_speed = math.hypot(vx, vy)
        if linear_speed > self.MAX_LINEAR:
            vx *= self.MAX_LINEAR / linear_speed
            vy *= self.MAX_LINEAR / linear_speed
        wz = max(-self.MAX_ANGULAR, min(self.MAX_ANGULAR, wz))

        for name, (xi, yi) in self.wheel_pos.items():
            # 四轮独立转向逆运动学:
            #   轮心速度 = 中心平移速度 + 旋转切向速度
            #   vxi = vx - wz*yi
            #   vyi = vy + wz*xi
            vxi = vx - wz * yi
            vyi = vy + wz * xi

            # 转向角 = atan2(vyi, vxi)，就近转向处理
            # At 0.03 rad/s the wheel travels only 9.4 mm/s. Preserve the
            # final yaw correction while still handling exact stops.
            if math.hypot(vxi, vyi) < 0.001:
                # Stop traction immediately, but hold steering through the
                # zero-speed samples between DWB translation and spin.
                steer = self.last_direction[name]
                wheel_vel = 0.0
            else:
                steer = math.atan2(vyi, vxi)
                wheel_vel = math.hypot(vxi, vyi) / self.WHEEL_RADIUS

            # 就近转向：若转向角与当前朝向差 > 90°，翻转并反向轮速
            # （简化处理：不维护状态，直接按结果发布；真车需要状态跟踪）

            # 用反向车轮旋转表示超过 90 度的转向请求。
            if steer > self.MAX_STEERING:
                steer -= math.pi
                wheel_vel = -wheel_vel
            elif steer < -self.MAX_STEERING:
                steer += math.pi
                wheel_vel = -wheel_vel

            # Keep steering targets continuous and limit their slew rate.
            previous = self.steering_target[name]
            steer += 2.0 * math.pi * round((previous - steer) / (2.0 * math.pi))
            steer = max(-self.MAX_STEERING, min(self.MAX_STEERING, steer))
            self.last_direction[name] = steer
            self.steering_target[name] = self._approach(
                previous, steer, self.STEERING_RATE * dt)
            feedback = self.joint_positions.get(self.steering_joints[name])
            # Gate drive only while changing the requested travel direction.
            # Once aligned, contact-force deflections must not repeatedly cut
            # wheel torque while the robot is already moving.
            if abs(steer - self.aligned_angle[name]) > 0.15:
                self.drive_aligned[name] = False
            if (not self.drive_aligned[name] and feedback is not None and
                    abs(feedback - steer) <= self.STEERING_TOLERANCE):
                self.drive_aligned[name] = True
                self.aligned_angle[name] = steer
            drive_target = wheel_vel if self.drive_aligned[name] else 0.0
            slowing = abs(drive_target) < abs(self.wheel_target[name])
            rate = self.BRAKE_ACCEL / self.WHEEL_RADIUS if slowing else self.WHEEL_ACCEL
            self.wheel_target[name] = self._approach(
                self.wheel_target[name], drive_target, rate * dt)

            # 发布转向角与轮速
            steer_msg = Float64()
            steer_msg.data = self.steering_target[name]
            self.steer_pubs[name].publish(steer_msg)

            wheel_msg = Float64()
            wheel_msg.data = self.wheel_target[name]
            self.wheel_pubs[name].publish(wheel_msg)

    @staticmethod
    def _approach(value, target, max_delta):
        return value + max(-max_delta, min(max_delta, target - value))


def main(args=None):
    rclpy.init(args=args)
    node = MotionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
