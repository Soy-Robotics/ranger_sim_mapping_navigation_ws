"""Ask Nav2 for a global path for each leg, without moving the robot."""

import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from ranger_gazebo.maps import require_sim
from rclpy.action import ActionClient
from rclpy.parameter import Parameter

require_sim()
rclpy.init()
node = rclpy.create_node(
    "floor1_plan_check", parameter_overrides=[Parameter("use_sim_time", value=True)]
)
client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
assert client.wait_for_server(timeout_sec=45)


def pose(x, y, deg):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(math.radians(deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(deg) / 2)
    return p


def wait(f):
    rclpy.spin_until_future_complete(node, f, timeout_sec=35)
    if not f.done():
        raise RuntimeError("planning timeout")
    return f.result()


start = pose(0, 0, math.degrees(0.0287))
plans = []
for n, target in enumerate(json.loads(Path("goals.json").read_text()), 1):
    q = ComputePathToPose.Goal()
    q.start = start
    q.goal = pose(*target)
    q.use_start = True
    q.planner_id = "GridBased"
    t = time.monotonic()
    handle = wait(client.send_goal_async(q))
    assert handle.accepted
    result = wait(handle.get_result_async())
    path = np.array([[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses])
    print(
        n,
        "status",
        result.status,
        "poses",
        len(path),
        "wall time",
        round(time.monotonic() - t, 3),
        flush=True,
    )
    assert result.status == 4 and len(path) > 2
    assert np.linalg.norm(path[-1] - target[:2]) < 0.05
    plans.append(path)
    start = q.goal
np.savez_compressed("logs/nav_plans.npz", *plans)
print(
    "PASS PLANNING",
    len(plans),
    sum(np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in plans),
)
node.destroy_node()
rclpy.shutdown()
