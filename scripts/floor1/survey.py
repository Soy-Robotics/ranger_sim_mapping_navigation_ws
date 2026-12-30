"""Drive only the isolated Gazebo mapping demo. Never send a chassis command."""

import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from rclpy.parameter import Parameter

ROUTE = json.loads(Path("survey.json").read_text())


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def pose(m):
    q = m.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return m.position.x, m.position.y, yaw


def main():
    require_sim()
    rclpy.init()
    n = rclpy.create_node(
        "floor1_survey", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    values = {}

    def update(key, msg):
        values[key] = time.monotonic(), pose(msg)

    n.create_subscription(
        PoseStamped, "/model/ranger_mini_v3_upper/pose", lambda m: update("model", m.pose), 1
    )
    n.create_subscription(Odometry, "/Odometry", lambda m: update("lio", m.pose.pose), 1)
    pub = n.create_publisher(Twist, "/sim/teleop_cmd_vel", 1)
    start = time.monotonic()
    idx, last, logged, stable = 0, -1.0, -1.0, None
    stale_since = None
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.08)
            wall = time.monotonic()
            t = n.get_clock().now().nanoseconds * 1e-9
            if wall - start > 7200 or (wall - start > 100 and len(values) != 2):
                raise RuntimeError("Missing simulator or mapping timeout")
            if t < 6.0 or len(values) != 2:
                continue
            if wall - values["model"][0] > 1.2 or wall - values["lio"][0] > 3:
                pub.publish(Twist())
                if stale_since is None:
                    stale_since = wall
                    print("HOLD stale stream", idx, flush=True)
                if wall - stale_since > 60:
                    raise RuntimeError("Stale Gazebo or FAST-LIO stream")
                continue
            if stale_since is not None:
                print("RESUME streams fresh", idx, flush=True)
                stale_since = None
            if (
                n.count_publishers("/sim/chassis_status")
                or n.count_publishers("/sim/teleop_cmd_vel") != 1
            ):
                raise RuntimeError("Stop navigation / keyboard first")
            if t - last < 0.035:
                continue
            x, y, yaw = values["model"][1]
            if n.count_subscribers("/sim/teleop_cmd_vel") != 1:
                raise RuntimeError("Expected exactly one Gazebo controller")
            if last < 0 and math.hypot(x, y) > 0.4:
                raise RuntimeError("Expected floor1 start")
            last = t
            goal = ROUTE[idx]
            dx, dy = goal[0] - x, goal[1] - y
            dist = math.hypot(dx, dy)
            m = Twist()
            final = idx == len(ROUTE) - 1
            if not final and dist < 0.72:
                idx += 1
                continue
            turning = final and dist < 0.095
            err = wrap(0.0287 - yaw if turning else math.atan2(dy, dx) - yaw)
            if not turning:
                m.linear.x = (
                    min(1.02 if abs(err) < 0.12 else 0.71, dist * 0.9)
                    * max(0.0, math.cos(err)) ** 2
                )
            m.angular.z = max(-0.45, min(0.45, 1.3 * err))
            if stable is not None or (turning and abs(err) < 0.045):
                m = Twist()
                stable = stable or t
            else:
                stable = None
            pub.publish(m)
            if t - logged > 0.25:
                print(
                    "sample",
                    idx,
                    *(round(v, 4) for v in (t, x, y, yaw, *values["lio"][1])),
                    flush=True,
                )
                logged = t
            if stable and t - stable > 2:
                print("SURVEY_COMPLETE", values, flush=True)
                return
    finally:
        if rclpy.ok():
            pub.publish(Twist())
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
