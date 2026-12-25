"""Sequential NavigateToPose runner for a new loop_corridor map only."""
import argparse
import math
import time
import rclpy
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ranger_gazebo.maps import require_sim

# New maps start at the selected IMU with yaw near zero.
STOPS = [(2.,.12,0.), (6.,.64,0.), (10.,1.2,0.), (17.8,1.2,0.),
         (25.1,1.2,90.), (25.1,19.6,180.), (1.1,19.6,-90.), (1.1,.25,0.)]


def main():
    require_sim()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start',type=int,default=1)
    parser.add_argument('--end',type=int,default=4)
    parser.add_argument('--map-lidar',choices=['ouster','ouster_rev8','mid360','fairy'],default='ouster',
                        help='Sensor used to build the map (origin is the initial IMU)')
    parser.add_argument('--initialize',action='store_true')
    args=parser.parse_args()
    if not 1<=args.start<=args.end<=len(STOPS):
        parser.error('Expected ordered goal indices 1..8')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n=rclpy.create_node('ranger_ring_tour',parameter_overrides=[Parameter('use_sim_time',value=True)])
    client=ActionClient(n,NavigateToPose,'/navigate_to_pose')
    initial=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',1)
    lifecycle=n.create_client(Trigger,'/lifecycle_manager_navigation/is_active')
    state={}
    buffer=Buffer()
    listener=TransformListener(buffer,n)
    n.create_subscription(Odometry,'/odom',lambda m:save('odom',m),qos_profile_sensor_data)
    def save(k,v):
        state[k]=(time.monotonic(),v)
    def fresh(k,limit=1.):
        return k in state and time.monotonic()-state[k][0]<limit
    n.create_subscription(PoseStamped,'/model/ranger_mini_v3_upper/pose',
                          lambda m:save('robot',m.pose),qos_profile_sensor_data)
    n.create_subscription(String,'/sim/chassis_status',lambda m:save('sim',m.data),1)
    n.create_subscription(LaserScan,'/scan',lambda m:save('scan',m.header.stamp),
                          qos_profile_sensor_data)
    n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',
                          lambda m:save('pose',m.pose.pose),qos_profile_sensor_data)
    def wait(test,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.1)
            if test():return True
        return False
    def sim():
        return fresh('robot') and fresh('sim') and 'source=gazebo' in state['sim'][1]
    def ready():
        return (sim() and fresh('scan') and fresh('odom') and
                buffer.can_transform('map', 'base_footprint', rclpy.time.Time()))
    active=None
    try:
        if not wait(lambda:sim() and initial.get_subscription_count()>=2,45):
            raise RuntimeError('Expected Gazebo / Nav2 on localhost domain 100')
        if args.initialize:
            p=state['robot'][1]
            if math.hypot(p.position.x+13.5,p.position.y+10.5)>.12 or abs(p.orientation.z)>.04:
                raise RuntimeError('Not at the ring spawn; initialize manually')
            m=PoseWithCovarianceStamped()
            m.header.frame_id='map'
            m.header.stamp=n.get_clock().now().to_msg()
            x0,y0,yaw0 = {'mid360': (-.21788,-.02329,0.), 'ouster': (-.209953,.011775,0.),
                          'ouster_rev8': (-.18988,0.,0.),
                          'fairy': (-.22043,-.01022,.010897)}[args.map_lidar]
            m.pose.pose.position.x=x0
            m.pose.pose.position.y=y0
            m.pose.pose.orientation.w=math.cos(yaw0/2)
            m.pose.pose.orientation.z=math.sin(yaw0/2)
            m.pose.covariance[0]=m.pose.covariance[7]=.0025
            m.pose.covariance[35]=.0009
            # RViz and the trace can match before AMCL. Check discovery
            # of the actual AMCL endpoint, then wait for its pose sample.
            def amcl_connected():
                return any(ep.node_name=='amcl' for ep in
                           n.get_subscriptions_info_by_topic('/initialpose'))
            if not wait(amcl_connected,30):
                raise RuntimeError('AMCL subscriber unavailable')
            wait(lambda:False,1.)
            for attempt in range(3):
                if not sim():
                    raise RuntimeError('Lost Gazebo while initializing')
                m.header.stamp=n.get_clock().now().to_msg()
                state.pop('pose',None)
                initial.publish(m)
                if wait(lambda: 'pose' in state,6.):
                    break
            else:
                raise RuntimeError('AMCL did not confirm the initial pose')
            wait(lambda:False,2.)
        # Action servers are discoverable before the lifecycle manager has
        # activated the controller, navigator and velocity smoother.
        deadline=time.monotonic()+75
        while time.monotonic()<deadline:
            if lifecycle.service_is_ready() and ready():
                probe=lifecycle.call_async(Trigger.Request())
                if wait(probe.done,3.) and probe.result().success:
                    break
            wait(lambda: False,.5)
        else:
            raise RuntimeError('Navigation not active. Check /scan, /odom and the initial pose.')
        wait(lambda: False,2.)
        for idx in range(args.start-1,args.end):
            if not wait(lambda:ready() and client.server_is_ready(),45):
                raise RuntimeError('Check Nav2 action server, laser scan and localization.')
            x,y,deg=STOPS[idx]
            goal=NavigateToPose.Goal()
            goal.pose.header.frame_id='map'
            pose=goal.pose.pose
            pose.position.x=x
            pose.position.y=y
            pose.orientation.z=math.sin(math.radians(deg)/2)
            pose.orientation.w=math.cos(math.radians(deg)/2)
            print('START',idx+1,x,y,deg,flush=True)
            f=client.send_goal_async(goal)
            if not wait(f.done,10) or not f.result().accepted:
                raise RuntimeError('Goal not acknowledged; check Nav2 status')
            active=f.result()
            result=active.get_result_async()
            # Slow headless hosts can take >300 wall seconds on the 24 m leg.
            # Keep the motion budget in simulation time and bound stalled clocks.
            deadline=n.get_clock().now().nanoseconds + 300_000_000_000
            wall_limit=time.monotonic()+900.
            while not result.done():
                rclpy.spin_once(n,timeout_sec=.1)
                if (n.get_clock().now().nanoseconds>deadline or
                        time.monotonic()>wall_limit or not sim()):
                    raise RuntimeError('Timed out or lost simulator')
            active=None
            status=result.result().status
            p=state['robot'][1]
            print('RESULT',idx+1,status,'world',round(p.position.x,3),round(p.position.y,3),flush=True)
            if status!=4:
                raise RuntimeError('Stop on failed goal')
        print('TOUR_COMPLETE',args.start,args.end,flush=True)
    except KeyboardInterrupt:
        print('Stopping tour',flush=True)
    finally:
        if active and rclpy.ok():
            cancel=active.cancel_goal_async()
            wait(cancel.done,4.)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
