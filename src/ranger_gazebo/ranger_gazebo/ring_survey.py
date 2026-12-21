"""Drive only the isolated Gazebo mapping demo. Never send a chassis command."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from ranger_gazebo.maps import require_sim

ROUTE = [(-6,-9.3),(7,-9.3),(11,-9.5),(12.1,-8.6),(12.1,7.9),
         (11.5,9.1),(10.2,9.3),(-10.5,9.3),(-11.8,8.9),(-12.1,7.6),
         (-12.1,-5.2),(-13.5,-10.5)]


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def pose(m):
    q = m.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return m.position.x, m.position.y, yaw


def main():
    require_sim()
    rclpy.init()
    n = rclpy.create_node('ring_survey', parameter_overrides=[
        Parameter('use_sim_time',value=True)])
    values = {}
    def update(key, msg):
        values[key] = time.monotonic(), pose(msg)
    n.create_subscription(PoseStamped, '/model/ranger_mini_v3_upper/pose',
                          lambda m: update('model',m.pose), 1)
    n.create_subscription(Odometry, '/Odometry', lambda m: update('lio',m.pose.pose), 1)
    pub = n.create_publisher(Twist,'/sim/teleop_cmd_vel',1)
    start = time.monotonic()
    idx, last, logged, stable = 0, -1., -1., None
    try:
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.08)
            wall = time.monotonic()
            t = n.get_clock().now().nanoseconds * 1e-9
            if wall-start > 900 or (wall-start > 35 and len(values)!=2):
                raise RuntimeError('Missing simulator or mapping timeout')
            if not t or len(values)!=2:
                continue
            if wall-values['model'][0] > 1.2 or wall-values['lio'][0] > 3:
                raise RuntimeError('Stale Gazebo or FAST-LIO stream')
            if n.count_publishers('/sim/chassis_status') or n.count_publishers('/sim/teleop_cmd_vel')!=1:
                raise RuntimeError('Stop navigation / keyboard first')
            if t-last < .035:
                continue
            x,y,yaw = values['model'][1]
            if last<0 and math.hypot(x+13.5,y+10.5)>.4:
                raise RuntimeError('Expected loop_corridor start')
            last = t
            goal = ROUTE[idx]
            dx,dy = goal[0]-x,goal[1]-y
            dist = math.hypot(dx,dy)
            m = Twist()
            final = idx==len(ROUTE)-1
            if not final and dist < 1.05:
                idx += 1
                continue
            turning = final and dist < .095
            err = wrap(-yaw if turning else math.atan2(dy,dx)-yaw)
            if not turning:
                m.linear.x = min(.88,dist*.85)*max(0.,math.cos(err))**2
            m.angular.z = max(-.49,min(.49,1.3*err))
            if stable is not None or (turning and abs(err)<.045):
                m = Twist()
                stable = stable or t
            else:
                stable = None
            pub.publish(m)
            if t-logged>.5:
                print('sample',idx,*(round(v,4) for v in (t,x,y,yaw,*values['lio'][1])),flush=True)
                logged=t
            if stable and t-stable>2:
                print('SURVEY_COMPLETE', values,flush=True)
                return
    finally:
        if rclpy.ok():
            pub.publish(Twist())
        n.destroy_node()
        rclpy.try_shutdown()
