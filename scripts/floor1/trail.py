"""RViz display of live scan-matched samples and predeclared goal positions."""

import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import Path as PlannedPath
from ranger_gazebo.maps import require_sim
from ranger_gazebo.node_lifetime import init_sim_node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

require_sim()
spin = init_sim_node()
node = rclpy.create_node("floor1_display_trace")
pub = node.create_publisher(MarkerArray, "/sim/tour_markers", 2)
targets = json.loads(Path("goals.json").read_text())
history = []
current = []


def track(msg):
    p = msg.pose.pose.position
    if msg.header.frame_id == "map" and (
        not history or math.hypot(p.x - history[-1].x, p.y - history[-1].y) > 0.085
    ):
        history.append(Point(x=p.x, y=p.y, z=0.08))


def goal(msg):
    current[:] = [msg.poses[-1].pose.position] if msg.header.frame_id == "map" and msg.poses else []


def draw():
    a = MarkerArray()

    def make(i, kind, color):
        m = Marker(id=i, ns="floor1", type=kind)
        m.header.frame_id = "map"
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = color
        a.markers.append(m)
        return m

    line = make(1, Marker.LINE_STRIP, (0.00, 0.46, 0.42, 1.0))
    line.scale.x = 0.35
    if len(history) > 1:
        line.points = history
    else:
        line.action = Marker.DELETE
    for k, (x, y, deg) in enumerate(targets, 1):
        active = current and math.hypot(x - current[0].x, y - current[0].y) < 0.10
        col = (0.99, 0.34, 0.02, 1.0) if active else (0.03, 0.22, 0.38, 1.0)
        ring = make(2 * k, Marker.LINE_STRIP, col)
        ring.scale.x = 0.25
        ring.points = [
            Point(
                x=x + 0.71 * math.cos(i * math.pi / 20),
                y=y + 0.71 * math.sin(i * math.pi / 20),
                z=0.13,
            )
            for i in range(41)
        ]
        lab = make(2 * k + 1, Marker.TEXT_VIEW_FACING, col)
        lab.text = str(k)
        lab.pose.position = Point(x=x + 1.6, y=y + 1.3, z=0.17)
        lab.scale.z = 1.95
    pub.publish(a)


node.create_subscription(PoseWithCovarianceStamped, "/matched_pose", track, qos_profile_sensor_data)
node.create_subscription(PlannedPath, "/plan", goal, qos_profile_sensor_data)
node.create_timer(0.4, draw)
spin(node)
