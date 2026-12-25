"""Validate live MID-360 simulation output against the original Livox directions."""
import math
import time
from pathlib import Path
import rclpy
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu
from ament_index_python.packages import get_package_share_directory

def stamp(m):
    return m.header.stamp.sec*1000000000 + m.header.stamp.nanosec

def main():
    csv = Path(get_package_share_directory("livox_mid360_sim")) / "scan_mode/mid360.csv"
    az, ze = np.deg2rad(np.loadtxt(csv, delimiter=",", skiprows=1, usecols=(1,2))).T
    ref = np.column_stack((np.sin(ze)*np.cos(az), np.sin(ze)*np.sin(az), np.cos(ze)))
    assert len(ref)==800000
    rclpy.init()
    node=rclpy.create_node("check_sim_livox")
    frames, imu = [], []
    def on_packet(m):
        assert m.header.frame_id=="mid360_lidar"
        assert m.timebase == stamp(m)
        assert 0 < m.point_num == len(m.points) <= 20000
        off=np.fromiter((p.offset_time for p in m.points),dtype=np.int64)
        assert off[-1] < 100000000 and np.all(np.diff(off)>0) and np.all(off%5000==0)
        lines=np.fromiter((p.line for p in m.points),dtype=np.uint8)
        assert set(lines)=={0,1,2,3} and np.all(lines==off//5000%4)
        assert all(p.tag==16 for p in m.points)
        xyz=np.array([(p.x,p.y,p.z) for p in m.points[::83]])
        xyz/=np.linalg.norm(xyz,axis=1)[:,None]
        idx=off[::83]//5000
        matches=[k for k in range(40) if np.max(np.abs(ref[20000*k+idx]-xyz)) < 2e-6]
        assert len(matches)==1,matches
        frames.append((m.timebase,m.point_num,matches[0]))
    node.create_subscription(CustomMsg,"/livox/lidar",on_packet,5)
    node.create_subscription(Imu,"/livox/imu",lambda m:imu.append(stamp(m)),100)
    end=time.monotonic()+20
    try:
        while time.monotonic()<end and (len(frames)<10 or len(imu)<50):
            rclpy.spin_once(node,timeout_sec=.3)
        assert len(frames)>=10 and len(imu)>=50,(len(frames),len(imu))
        t,n,seq=np.array(frames).T
        assert np.all(np.diff(t)>0) and np.all(np.diff(t)%100000000==0)
        assert np.all((np.diff(seq)-np.diff(t)//100000000)%40==0)
        assert np.median(np.diff(imu))==5000000
        print("CustomMsg frames:",len(t),"valid returns:",n.min(),n.max(),"CSV slices:",seq)
        print("Scan period ns:",np.median(np.diff(t)),"IMU period ns:",np.median(np.diff(imu)))
        print("PASS: trajectory, line, tag, frame, point_num, offsets and timebase")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":
    main()
