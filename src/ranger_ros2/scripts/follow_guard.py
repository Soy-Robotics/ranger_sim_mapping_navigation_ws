#!/usr/bin/env python3
"""Fail closed on orphaned Ranger FollowPath requests, even if BT exits."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from std_msgs.msg import Header, String

# Only RangerFollowPath assigns this namespace. Never cancel an unrelated UUID.
PREFIX = '5247465001a5'
LEASE = 0.60

class Guard(Node):
    def __init__(self):
        super().__init__('ranger_follow_guard')
        self.last = {}
        self.active = {}
        self.retired = {}
        self.retries = {}
        self.client = self.create_client(CancelGoal, '/follow_path/_action/cancel_goal')
        self.health = self.create_publisher(Header, '/ranger/follow_guard', 1)
        self.create_subscription(String, '/ranger/follow_lease', self.lease, 20)
        self.create_subscription(GoalStatusArray, '/follow_path/_action/status', self.status,
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.check)

    def lease(self, message):
        op, k = message.data[:1], message.data[1:]
        if not k.startswith(PREFIX) or len(k) != 32:
            return
        if op == '-':
            self.retired[k] = time.monotonic()
            self.last.pop(k, None)
        elif op == '+' and k not in self.retired:
            self.last[k] = time.monotonic()

    def status(self, message):
        now = time.monotonic()
        for s in message.status_list:
            k = bytes(s.goal_info.goal_id.uuid).hex()
            if not k.startswith(PREFIX):
                continue
            if s.status in (1, 2, 3):
                self.active.setdefault(k, now)
            elif s.status >= 4:
                if k in self.retries:
                    self.get_logger().info('FollowPath terminal %s status=%d' % (k, s.status))
                self.active.pop(k, None)
                self.retries.pop(k, None)
                self.last.pop(k, None)
                self.retired.pop(k, None)

    def check(self):
        now = time.monotonic()
        if not self.client.service_is_ready():
            return
        self.health.publish(Header(stamp=self.get_clock().now().to_msg()))
        for k, first in list(self.active.items()):
            if k not in self.retired and now - self.last.get(k, first) < LEASE:
                continue
            self.retired.setdefault(k, now)
            previous = self.retries.get(k)
            if previous:
                t, future = previous
                if now - t < 0.20:
                    continue
                if not future.done():
                    self.client.remove_pending_request(future)
            if not previous or now - self.retired[k] > 1.0:
                self.get_logger().warn('Canceling stale FollowPath %s' % k, throttle_duration_sec=1.0)
            request = CancelGoal.Request()
            request.goal_info.goal_id.uuid = list(bytes.fromhex(k))
            self.retries[k] = (now, self.client.call_async(request))
        for table in (self.last, self.retired):
            for key, t in list(table.items()):
                if now - t > 30.0 and key not in self.active:
                    del table[key]

def main():
    rclpy.init()
    n = Guard()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
