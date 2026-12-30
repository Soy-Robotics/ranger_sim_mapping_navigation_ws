"""Nav2 multi-stop run. The independent truth logger has no role in this node."""

import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from ranger_gazebo.maps import require_sim
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def main():
    require_sim()
    goals = json.loads(Path("goals.json").read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = rclpy.create_node(
        "floor1_test_loop", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    tf = Buffer()
    _listener = TransformListener(tf, n)  # Keep subscriptions alive throughout the tour.
    nav = ActionClient(n, NavigateToPose, "/navigate_to_pose")
    active = None
    target = n.create_publisher(PoseStamped, "/sim/active_target", 2)
    state = {}

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    def msg(k, m):
        state[k] = (now(), m)

    for topic, kind in [
        ("/odom", Odometry),
        ("/Odometry", Odometry),
        ("/sim/chassis_status", String),
        ("/matched_pose", PoseWithCovarianceStamped),
        ("/scan", LaserScan),
    ]:
        n.create_subscription(kind, topic, lambda m, k=topic: msg(k, m), qos)

    def live():
        t = now()
        return (
            t > 4
            and len(state) == 5
            and all(t - v[0] < 0.46 for v in state.values())
            and "source=fastlio" in state["/sim/chassis_status"][1].data
            and "motion_ready=true" in state["/sim/chassis_status"][1].data
            and tf.can_transform("map", "base_footprint", rclpy.time.Time())
            and n.count_publishers("/odom")
            == n.count_publishers("/Odometry")
            == n.count_publishers("/sim/precision_cmd")
            == 1
            and target.get_subscription_count() == 1
        )

    def pose():
        p = tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        a = p.transform.translation
        q = p.transform.rotation
        return (
            a.x,
            a.y,
            2 * math.atan2(q.z, q.w),
            p.header.stamp.sec + p.header.stamp.nanosec * 1e-9,
        )

    def wait(fn, limit):
        start = time.monotonic()
        while time.monotonic() - start < limit:
            rclpy.spin_once(n, timeout_sec=0.12)
            if fn():
                return True
        return False

    def clear():
        target.publish(PoseStamped())

    try:
        check = n.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        if not wait(lambda: live() and nav.server_is_ready() and check.service_is_ready(), 130):
            raise RuntimeError("Sensors, TF, FAST-LIO or Nav2 not ready")
        status = check.call_async(Trigger.Request())
        if not wait(status.done, 10) or not status.result().success:
            raise RuntimeError("Inactive Nav2")
        print("INITIAL", now(), pose(), flush=True)
        assert math.hypot(*pose()[:2]) < 0.09
        for idx, (x, y, deg) in enumerate(goals, 1):
            if not wait(live, 20):
                raise RuntimeError("Missing laser localization")
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = "map"
            p = g.pose.pose
            p.position.x = float(x)
            p.position.y = float(y)
            p.orientation.z = math.sin(math.radians(deg) / 2)
            p.orientation.w = math.cos(math.radians(deg) / 2)
            start = now()
            print("START", idx, x, y, deg, start, flush=True)
            sent = nav.send_goal_async(g)
            if not wait(sent.done, 15) or not sent.result().accepted:
                raise RuntimeError("Rejected")
            active = sent.result()
            result = active.get_result_async()
            deadline = time.monotonic() + 1400
            sample = 0
            last_ok = start
            while not result.done():
                rclpy.spin_once(n, timeout_sec=0.08)
                t = now()
                if t >= sample:
                    if live():
                        px, py, heading, ts = pose()
                        if -0.06 < t - ts < 0.38:
                            last_ok = t
                            g.pose.header.stamp = n.get_clock().now().to_msg()
                            target.publish(g.pose)
                            print(
                                "TRACK",
                                idx,
                                *(round(v, 6) for v in (t, px, py, heading, ts)),
                                flush=True,
                            )
                    sample = t + 0.10
                if t - last_ok > 2.0 or t - start > 200 or time.monotonic() > deadline:
                    raise RuntimeError("Lost sensor stream or goal timed out")
            clear()
            code = result.result().status
            active = None
            end = now()
            x1, y1, theta, ts = pose()
            print("ACTION", idx, code, end, x1, y1, ts, math.hypot(x1 - x, y1 - y), flush=True)
            if code != 4:
                raise RuntimeError("Nav2 action failed")
            if not wait(lambda ended=end: now() - ended >= 1.25 and live(), 40):
                raise RuntimeError("Post-stop check timed out")
            x2, y2, theta, ts = pose()
            d = math.hypot(x2 - x, y2 - y)
            print("STOP", idx, now(), x2, y2, ts, d, theta, flush=True)
            if d > 0.05:
                print("OUT_OF_TOLERANCE", idx, d, flush=True)
        print("TOUR_COMPLETE 1", len(goals), flush=True)
    finally:
        clear()
        if active is not None:
            cancel = active.cancel_goal_async()
            wait(cancel.done, 4)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
