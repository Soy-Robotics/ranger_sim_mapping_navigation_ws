"""Check IMU rotation and FAST-LIO yaw against Gazebo during a loop turn."""
import math
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

def stamp(m):
    return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def main():
    rclpy.init()
    n=rclpy.create_node('fairy_turn_check')
    truth=[]; gyro=[]; lio=[]
    n.create_subscription(PoseStamped,'/model/ranger_mini_v3_upper/pose',
        lambda m:truth.append((stamp(m),yaw(m.pose.orientation))),qos_profile_sensor_data)
    n.create_subscription(Imu,'/fairy96/imu',lambda m:gyro.append((stamp(m),m.angular_velocity.z)),100)
    n.create_subscription(Odometry,'/Odometry',
        lambda m:lio.append((stamp(m),yaw(m.pose.pose.orientation))),qos_profile_sensor_data)
    deadline=time.monotonic()+210
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.2)
            if len(truth)>100 and len(gyro)>200 and len(lio)>20 and abs(math.remainder(truth[-1][1]-truth[0][1],2*math.pi))>1.12:
                break
        gt,imu,est=[np.array(v) for v in [truth,gyro,lio]]
        a=max(v[0,0] for v in (gt,imu,est))+.05
        b=min(v[-1,0] for v in (gt,imu,est))-.05
        def change(v):
            x=np.interp([a,b],v[:,0],np.unwrap(v[:,1]))
            return x[1]-x[0]
        integral=np.cumsum(np.diff(imu[:,0])*(imu[1:,1]+imu[:-1,1])*.5)
        delta=np.diff(np.interp([a,b],imu[1:,0],integral))[0]
        print("Interval",a,b,"yaw change (rad) Gazebo, gyro, FAST-LIO:",change(gt),delta,change(est))
        assert abs(change(gt))>.75 and abs(change(gt)-delta)<.03 and abs(change(gt)-change(est))<.06
        print("PASS Fairy96 dynamic yaw")
    finally:
        n.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
