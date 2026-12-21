"""Sequential NavigateToPose runner for a new loop_corridor map only."""
import argparse
import math
import time
import rclpy
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ranger_gazebo.maps import require_sim

# New maps start at the OS1 IMU with yaw near zero.
STOPS = [(2.,.12,0.), (6.,.64,0.), (10.,1.2,0.), (17.8,1.2,0.),
         (25.1,1.2,90.), (25.1,19.6,180.), (1.1,19.6,-90.), (1.1,.25,0.)]


def errors(tf, x, y, deg):
    p, q = tf.translation, tf.rotation
    if not all(math.isfinite(z) for z in (p.x, p.y, q.x, q.y, q.z, q.w)):
        raise ValueError('Invalid TF value')
    if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > .01:
        raise ValueError('Invalid TF orientation')
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return math.hypot(x-p.x,y-p.y), abs((math.degrees(yaw)-deg+180)%360-180)


def within_limits(xy, angle):
    return 0 <= xy < .05 and 0 <= angle < 1.


def main():
    require_sim()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start',type=int,default=1)
    parser.add_argument('--end',type=int,default=4)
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
    n.create_subscription(DiagnosticArray,'/ranger/navigation_check',
                          lambda m:save('check',m.status[0].message),1)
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
        return sim() and fresh('check') and state['check'][1]=='READY'
    def verify(number, x, y, deg):
        # Evaluate a full stationary interval, not a best sample or a
        # fixed wall-time delay. Require new simulated odometry and TF.
        start=n.get_clock().now().nanoseconds
        until=time.monotonic()+8.
        samples=[]
        while time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.05)
            if not sim() or not fresh('odom'):
                raise RuntimeError('Simulator or odometry missing at stop')
            msg=state['odom'][1]
            v=msg.twist.twist
            if not all(math.isfinite(z) for z in (v.linear.x,v.linear.y,v.angular.z)):
                raise RuntimeError('Invalid velocity while verifying stop')
            if math.hypot(v.linear.x,v.linear.y)>.005 or abs(v.angular.z)>.005:
                samples.clear()
                continue
            try:
                tf=buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
            except TransformException:
                samples.clear()
                continue
            stamp=rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds
            now=n.get_clock().now().nanoseconds
            ot=rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
            if stamp < start+300000000 or abs(now-stamp)>100000000 or abs(ot-stamp)>100000000:
                continue
            if samples and stamp<=samples[-1][0]:
                continue
            if samples and stamp-samples[-1][0]>100000000:
                samples.clear()
            samples.append((stamp,*errors(tf.transform,x,y,deg)))
            if stamp-samples[0][0]>=500000000:
                xy=max(row[1] for row in samples)
                angle=max(row[2] for row in samples)
                print('ACCURACY',number,'max_cm',round(xy*100,4),'max_deg',round(angle,4),
                      'samples',len(samples),'sim_s',round(stamp/1e9,3),flush=True)
                if not within_limits(xy, angle):
                    raise RuntimeError('Outside 5 cm / 1 degree at rest')
                return
        raise RuntimeError('No fresh, stationary TF interval at goal')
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
            m.pose.pose.position.x=-.209953
            m.pose.pose.position.y=.011775
            m.pose.pose.orientation.w=1.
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
            raise RuntimeError('Navigation not active: '+str(state.get('check')))
        wait(lambda: False,2.)
        for idx in range(args.start-1,args.end):
            if not wait(lambda:ready() and client.server_is_ready(),45):
                raise RuntimeError('Not ready: '+str(state.get('check')))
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
            deadline=time.monotonic()+300.
            while not result.done():
                rclpy.spin_once(n,timeout_sec=.1)
                if time.monotonic()>deadline or not sim():
                    raise RuntimeError('Timed out or lost simulator')
            active=None
            status=result.result().status
            if status==4:
                verify(idx+1,x,y,deg)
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
