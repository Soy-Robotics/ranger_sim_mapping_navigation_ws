"""Audit the live graph and controller settings before sending a Nav2 action."""

import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

require_sim()
rclpy.init()
node = rclpy.create_node(
    "floor1_readiness", parameter_overrides=[Parameter("use_sim_time", value=True)]
)
received = {}
tf = {}


def save(k, m):
    received[k] = m


def transforms(m):
    for t in m.transforms:
        tf[t.child_frame_id] = t.header.frame_id


node.create_subscription(TFMessage, "/tf", transforms, qos)
for topic, kind in [
    ("/odom", Odometry),
    ("/Odometry", Odometry),
    ("/matched_pose", PoseWithCovarianceStamped),
    ("/scan", LaserScan),
]:
    node.create_subscription(kind, topic, lambda m, k=topic: save(k, m), qos)
start = time.monotonic()


def wait(f, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if f():
            return True
    return False


assert wait(
    lambda: (
        len(received) == 4
        and tf.get("odom") == "map"
        and tf.get("base_footprint") == "odom"
        and node.get_clock().now().nanoseconds > 7500000000
    ),
    140,
), (list(received), tf)


def pub(name):
    return sorted(ep.node_name for ep in node.get_publishers_info_by_topic(name))


def sub(name):
    return sorted(ep.node_name for ep in node.get_subscriptions_info_by_topic(name))


topics = [
    "/odom",
    "/Odometry",
    "/matched_pose",
    "/sim/precision_cmd",
    "/model/ranger_mini_v3_upper/pose",
    "/ouster/imu",
    "/sim/ouster/fastlio",
    "/scan_localization",
    "/scan",
    "/cmd_vel",
]


def report():
    return {s: {"publishers": pub(s), "subscribers": sub(s)} for s in topics}


graph = report()
print("GRAPH", json.dumps(graph), flush=True)
assert pub("/odom") == ["lio_odom"] and pub("/Odometry") == ["laser_mapping"]
assert pub("/sim/precision_cmd") == ["floor1_approach"]
assert sub("/model/ranger_mini_v3_upper/pose") == ["floor1_passive_audit"]
assert "laser_mapping" in sub("/ouster/imu") and "laser_mapping" in sub("/sim/ouster/fastlio")
assert "sim_pose_odometry" not in node.get_node_names()
assert tf.get("body") == "camera_init"
params = {}
for name, keys in [
    (
        "controller_server",
        [
            "general_goal_checker.xy_goal_tolerance",
            "general_goal_checker.yaw_goal_tolerance",
            "general_goal_checker.stateful",
            "FollowPath.xy_goal_tolerance",
            "FollowPath.max_vel_x",
        ],
    ),
    ("map_server", ["yaml_filename"]),
    ("global_costmap/global_costmap", ["robot_radius", "resolution"]),
    ("local_costmap/local_costmap", ["robot_radius"]),
    ("planner_server", ["GridBased.tolerance"]),
    (
        "laser_mapping",
        [
            "common.imu_sensor_qos_depth",
            "preprocess.scan_line",
            "mapping.extrinsic_est_en",
            "pcd_save.pcd_save_en",
        ],
    ),
]:
    c = node.create_client(GetParameters, "/" + name + "/get_parameters")
    assert c.wait_for_service(timeout_sec=12.0), name
    f = c.call_async(GetParameters.Request(names=keys))
    assert wait(f.done, 10)
    vals = [
        Parameter.from_parameter_msg(
            __import__("rcl_interfaces.msg", fromlist=["Parameter"]).Parameter(name=k, value=v)
        ).value
        for k, v in zip(keys, f.result().values)
    ]
    params[name] = dict(zip(keys, vals))
    print("PARAM", name, params[name], flush=True)
assert params["controller_server"]["general_goal_checker.xy_goal_tolerance"] <= 0.025
assert params["map_server"]["yaml_filename"] == str(Path("maps/f1nav_2d/f1nav.yaml").resolve())
assert params["laser_mapping"]["common.imu_sensor_qos_depth"] == 1024
assert not params["laser_mapping"]["pcd_save.pcd_save_en"]
assert min(params[s + "/" + s]["robot_radius"] for s in ("global_costmap", "local_costmap")) >= 0.48
p = received["/matched_pose"].pose.pose.position
assert math.hypot(p.x, p.y) < 0.06, (p.x, p.y)
print("INITIAL_XY", p.x, p.y)
Path("live/graph.json").write_text(
    json.dumps(
        {"nodes": sorted(node.get_node_names()), "topics": graph, "params": params, "frames": tf},
        indent=2,
    )
)
print("PASS NAV GRAPH")
node.destroy_node()
rclpy.shutdown()
