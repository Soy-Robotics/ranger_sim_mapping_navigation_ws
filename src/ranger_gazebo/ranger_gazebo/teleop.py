#!/usr/bin/env python3
"""Ranger simulation keyboard: publish at 20 Hz and stop after key release."""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from teleop_twist_keyboard import moveBindings, speedBindings, msg, vels

DOMAIN = os.environ.get('RANGER_SIM_ROS_DOMAIN_ID', '100')
PERIOD = 0.05
KEY_TIMEOUT = 0.8


def main():
    if DOMAIN != '100':
        raise RuntimeError('Keyboard requires simulation domain 100')
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    old = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = Node('teleop_twist_keyboard')
    pub = node.create_publisher(Twist, '/sim/teleop_cmd_vel', 10)
    speed, turn = float(os.environ.get('RANGER_SIM_SPEED', '0.15')), 0.3
    axes = (0.0, 0.0, 0.0, 0.0)
    last_key = 0.0
    print(msg)
    print(vels(speed, turn))
    print('Ranger sim domain %s; hold a movement key, release to stop.' % DOMAIN)
    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            readable, _, _ = select.select([sys.stdin], [], [], PERIOD)
            now = time.monotonic()
            if readable:
                key = sys.stdin.read(1)
                if key == '\x03':
                    break
                if key in moveBindings:
                    axes = moveBindings[key]
                    last_key = now
                elif key in speedBindings:
                    speed *= speedBindings[key][0]
                    turn *= speedBindings[key][1]
                    print(vels(speed, turn))
                else:
                    axes = (0.0, 0.0, 0.0, 0.0)
                    last_key = 0.0
            if now - last_key > KEY_TIMEOUT:
                axes = (0.0, 0.0, 0.0, 0.0)
            command = Twist()
            command.linear.x = axes[0] * speed
            command.linear.y = axes[1] * speed
            command.linear.z = axes[2] * speed
            command.angular.z = axes[3] * turn
            pub.publish(command)
    finally:
        pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
