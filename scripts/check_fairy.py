"""Estimate Fairy96 mounting pose on the stationary SoyAI rig in loop_corridor."""
import argparse
import math
import time
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from geometry_msgs.msg import PoseStamped

def stamp(m):
    return m.header.stamp.sec*10**9 + m.header.stamp.nanosec

def vec(v):
    return np.array([v.x,v.y,v.z])

def rotation(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def fit(xyz, pose, grav):
    # Fit three mutually perpendicular planes from the Gazebo loop at spawn.
    # The initial guess uses only the rough rig position, not the URDF extrinsics.
    base=vec(pose.position)
    rb=rotation(pose.orientation)
    assert np.linalg.norm(base[:2]-[-13.5,-10.5])<.08, "Start at the loop spawn"
    r=rb.copy()
    t=base+rb@np.array([.18,.04,.69])
    planes=np.array([-16.9,-13.9,0.])
    xyz=xyz[np.linalg.norm(xyz,axis=1)<8]
    for it in range(6):
        p=xyz@r.T
        d=p+t-planes
        blocks=[]
        for k,n in enumerate(np.eye(3)):
            mask=np.abs(d[:,k])<(.11 if it==0 else .025)
            mask &= np.min(np.delete(d,k,axis=1),axis=1)>.12
            assert mask.sum()>1000
            blocks.append(np.column_stack((np.tile(n,(mask.sum(),1)),np.cross(p[mask],n),-d[mask,k])))
        a=np.vstack(blocks)
        step,_,rank,_=np.linalg.lstsq(a[:,:6],a[:,6],rcond=None)
        assert rank==6
        t+=step[:3]
        x,y,z=step[3:]
        skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        u,_,vt=np.linalg.svd((np.eye(3)+skew)@r)
        r=u@vt
    mount=rb.T@(t-base)-[0,0,.345]
    m=rb.T@r
    rpy=np.array([math.atan2(m[2,1],m[2,2]),-math.asin(m[2,0]),math.atan2(m[1,0],m[0,0])])
    rms=np.sqrt(np.mean(a[:,6]**2))
    print('Plane inliers:',len(a),'RMS m:',round(rms,6))
    print('Lidar in upper xyz m:',mount,'rpy rad:',rpy)
    cfg=Path(__file__).resolve().parents[1]/'src/ranger_upper_self_filter/config/fairy96.yaml'
    ext=yaml.safe_load(cfg.read_text())['/**']['ros__parameters']['mapping']
    ril=np.array(ext['extrinsic_R']).reshape(3,3)
    g=r@ril.T@grav
    print('IMU gravity in world:',g)
    print('IMU in upper xyz m:',mount-m@ril.T@ext['extrinsic_T'])
    assert np.linalg.norm(mount-[.20688,0,.3117079])<.005 and np.linalg.norm(rpy)<.003
    assert rms<.007 and np.linalg.norm(g-[0,0,9.81])<.08

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--calibrate',action='store_true',help='Static loop spawn only')
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('check_fairy')
    frames=[]; imu=[]; poses=[]; processed=[]
    for topic,cls,out in [('points_raw',PointCloud2,frames),('imu',Imu,imu),('points',PointCloud2,processed)]:
        node.create_subscription(cls,'/fairy96/'+topic,lambda m,l=out:l.append(m),qos_profile_sensor_data)
    if args.calibrate:
        node.create_subscription(PoseStamped,'/model/ranger_mini_v3_upper/pose',poses.append,qos_profile_sensor_data)
    end=time.monotonic()+24
    try:
        while time.monotonic()<end and (len(frames)<8 or len(imu)<120 or not processed or (args.calibrate and not poses)):
            rclpy.spin_once(node,timeout_sec=.2)
        print('Samples: raw, processed, IMU, pose',len(frames),len(processed),len(imu),len(poses))
        assert len(frames)>=8 and len(imu)>=100 and processed
        assert np.median(np.diff(list(map(stamp,frames))))==100000000
        assert np.median(np.diff(list(map(stamp,imu))))==5000000
        assert imu[0].header.frame_id=='fairy96_imu_link'
        cloud=frames[-1]
        assert cloud.header.frame_id=='fairy96_link'
        assert (cloud.width,cloud.height,cloud.point_step)==(96,1440,26)
        assert [(f.name,f.offset,f.datatype) for f in cloud.fields]==[
            ('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('ring',16,4),('timestamp',18,8)]
        p=np.frombuffer(cloud.data,dtype=[('xyz','<f4',3),('intensity','<f4'),('ring','<u2'),('t','<f8')])
        assert np.all(p['ring'].reshape(-1,96)==np.arange(96))
        offset=(np.arange(1440)[:,None]*100000000//1440+np.repeat([0,8160,31008,53856],[32,16,16,32])).ravel()
        assert np.max(np.abs(p['t']-(stamp(cloud)+offset)*1e-9))<1e-8
        az=-2*np.pi*offset/1e8
        origins=np.column_stack((np.cos(az),np.sin(az),np.zeros_like(az)))*math.hypot(.01952,.0095)
        origins[:,2]=.045
        valid=np.isfinite(p['xyz']).all(axis=1)
        assert valid.sum()>20000
        delta=(p['xyz']-origins)[valid]
        elev=np.rad2deg(np.arctan2(delta[:,2],np.hypot(delta[:,0],delta[:,1])))
        assert np.max(np.abs(elev-np.linspace(-16,16,96)[p['ring'][valid]]))<.001
        assert processed[-1].point_step==24 and processed[-1].fields[-1].name=='time'
        print('96 x 1440, 10 Hz, IMU 200 Hz, valid returns:',valid.sum())
        if args.calibrate:
            assert poses
            fit(p['xyz'][valid].astype(float),poses[-1].pose,np.mean([vec(m.linear_acceleration) for m in imu],axis=0))
        print('PASS Fairy96')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
