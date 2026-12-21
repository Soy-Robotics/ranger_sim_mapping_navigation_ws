"""RViz overlay for the simulation. Only actual observations are drawn."""
import math
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Point
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray
from ranger_gazebo.maps import require_sim


def main():
    require_sim()
    rclpy.init()
    node = rclpy.create_node('ranger_sim_trace')
    pub = node.create_publisher(MarkerArray, '/sim/tour_markers', 2)
    trail = []
    goal = []

    def reset(_):
        trail.clear()
        goal.clear()

    def track(msg):
        p = msg.pose.pose.position
        if msg.header.frame_id != 'map':
            return
        if not trail or math.hypot(p.x-trail[-1].x,p.y-trail[-1].y) >= .08:
            trail.append(Point(x=p.x,y=p.y,z=.06))
            del trail[:-2400]

    def plan(msg):
        if msg.header.frame_id=='map' and msg.poses:
            p=msg.poses[-1].pose.position
            goal[:] = [Point(x=p.x,y=p.y,z=.10)]

    def paint():
        def marker(idx,kind,color):
            m=Marker(id=idx,ns='tour',type=kind)
            m.header.frame_id='map'
            m.color.r,m.color.g,m.color.b,m.color.a=color
            return m
        line=marker(1,Marker.LINE_STRIP,(.02,.50,.47,.93))
        line.scale.x=.105
        if len(trail)>=2:
            line.points=trail
        else:
            line.action=Marker.DELETE
        ring=marker(2,Marker.LINE_STRIP,(1.,.35,.07,1.))
        ring.scale.x=.09
        if goal:
            p=goal[0]
            ring.points=[Point(x=p.x+.43*math.cos(i*math.pi/24),
                               y=p.y+.43*math.sin(i*math.pi/24),z=.1)
                         for i in range(49)]
        else:
            ring.action=Marker.DELETE
        pub.publish(MarkerArray(markers=[line,ring]))

    node.create_subscription(PoseWithCovarianceStamped,'/initialpose',reset,qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',track,qos_profile_sensor_data)
    node.create_subscription(Path,'/plan',plan,qos_profile_sensor_data)
    node.create_timer(.3,paint)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
