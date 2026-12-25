"""Live verification for SoyAI OS1-128. Optional comparison against a read-only real rosbag2 file."""
import argparse
from pathlib import Path
import sqlite3
import time
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu

FIELDS = [('x',0,7),('y',4,7),('z',8,7),('intensity',16,7),('t',20,6),
          ('reflectivity',24,4),('ring',26,4),('ambient',28,4),('range',32,6)]

def stamp(m):
    return m.header.stamp.sec*10**9 + m.header.stamp.nanosec

def layout(m):
    return (m.header.frame_id,m.width,m.height,m.point_step,m.row_step,m.is_dense,m.is_bigendian,
            [(f.name,f.offset,f.datatype,f.count) for f in m.fields])

def imu_info(m):
    return (m.header.frame_id,list(m.orientation_covariance),
            list(m.angular_velocity_covariance),list(m.linear_acceleration_covariance))

def field(m,name):
    f=next(i for i in m.fields if i.name==name)
    return np.ndarray((m.height,m.width),dtype={7:'<f4',6:'<u4',4:'<u2',2:'u1'}[f.datatype],
                      buffer=m.data,offset=f.offset,strides=(m.row_step,m.point_step))

def reference(db):
    with sqlite3.connect(Path(db).resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        def first(topic,typ):
            row=con.execute('SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) LIMIT 1',(topic,)).fetchone()
            if row is None:
                raise ValueError('Topic missing: '+topic)
            return deserialize_message(row[0],typ)
        return first('/ouster/points',PointCloud2),first('/ouster/imu',Imu)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--reference-bag',type=Path)
    parser.add_argument('--rev8', action='store_true', help='Check OS1-128 Rev8 instead of Rev6')
    parser.add_argument('--mapping',action='store_true')
    parser.add_argument('--stand',action='store_true',help='Bare sensor, no vehicle or self filter')
    parser.add_argument('--frames',type=int,default=10,help='Minimum number of consecutive scans')
    args=parser.parse_args()
    if args.frames<2:
        parser.error('At least two frames are required')
    if args.stand and args.mapping:
        parser.error('Select only one mode')
    config=Path(get_package_share_directory('ouster_os1_sim'))/'config'
    cal=np.loadtxt(config/('rev8_128.csv' if args.rev8 else 'os1_128.csv'),delimiter=',',skiprows=1)
    body=np.loadtxt(config/('rev8_body.csv' if args.rev8 else 'soy_body.csv'),delimiter=',',skiprows=1)
    rows,cols=body[:,:2].astype(int).T
    shift=cal[:,3].astype(int)
    cols=(cols+shift[rows])%1024
    assert cal.shape==(128,6) and len(body)==(7003 if args.rev8 else 6875)
    if args.rev8:
        assert np.allclose(cal[:,1], np.linspace(22,-22,128)) and np.all(cal[:,2:]==0)
    rclpy.init()
    node=rclpy.create_node('verify_os1')
    frames,imu,samples=[],[],{}
    def record(topic,m):
        samples[topic]=m
        if topic=='points':
            frames.append(stamp(m))
        if topic=='imu':
            imu.append(stamp(m))
    topics={'points':'/ouster/points','imu':'/ouster/imu','filtered':'/ouster/points_filtered'}
    if args.stand:
        topics.pop('filtered')
    if args.mapping:
        topics['fastlio']='/sim/ouster/fastlio'
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    reliability = ReliabilityPolicy.RELIABLE if args.rev8 else ReliabilityPolicy.BEST_EFFORT
    imu_qos = QoSProfile(depth=1024, reliability=reliability)
    cloud_qos = QoSProfile(depth=8, reliability=reliability) if args.rev8 else qos_profile_sensor_data
    for key,topic in topics.items():
        node.create_subscription(Imu if key=='imu' else PointCloud2,topic,
                                 lambda m,k=key:record(k,m),imu_qos if key=='imu' else cloud_qos)
    end=time.monotonic()+35+args.frames
    try:
        while time.monotonic()<end and (len(frames)<args.frames or len(imu)<60 or len(samples)<len(topics)):
            rclpy.spin_once(node,timeout_sec=0.25)
        print('Frames:',len(frames),'IMU:',len(imu),'topics:',list(samples))
        assert len(frames)>=args.frames and len(imu)>=60
        raw=samples['points']
        expected=('os_lidar',1024,128,48,49152,False,False,[(*i,1) for i in FIELDS])
        assert layout(raw)==expected and len(raw.data)==6291456,layout(raw)
        if not args.stand:
            assert layout(samples['filtered'])==expected
        assert samples['imu'].header.frame_id=='os_imu'
        print('PointCloud2',layout(raw))
        if args.reference_bag:
            ref,real_imu=reference(args.reference_bag)
            assert layout(raw)==layout(ref)
            assert np.array_equal(np.argmin(field(ref,'t'),axis=1),shift%1024)
            assert np.all(np.isnan(field(ref,'x')[field(ref,'range')==0]))
            assert imu_info(samples['imu'])==imu_info(real_imu),(imu_info(samples['imu']),imu_info(real_imu))
            print('PASS real bag: frame IDs, fields/types/count/offset, dimensions, strides, endian, density, row shifts, missing returns and IMU covariances')
        for stamps,inc in [(frames,100000000),(imu,1562500 if args.rev8 else 10000000)]:
            dt=np.diff(stamps)
            print('Period ns median/min/max:',np.median(dt),dt.min(),dt.max())
            assert np.all(dt>0) and np.median(dt)==inc and np.all(dt%inc==0)
            if args.rev8 and np.any(dt!=inc):
                raise RuntimeError(f'Rev8 timestamp discontinuity: expected {inc} ns, gaps {int(np.sum(dt//inc-1))}')
            if np.any(dt>inc):
                print("WARNING: skipped intervals observed with best-effort QoS:", int(np.sum(dt//inc-1)))
        ring=field(raw,'ring')
        assert np.all(ring==np.arange(128)[:,None])
        j=(np.arange(1024)[None,:]-shift[:,None])%1024
        assert np.array_equal(field(raw,'t'),j*100000000//1024)
        distance=field(raw,'range').astype(float)*0.001
        valid=distance!=0
        encoder=-2*np.pi*j/1024
        az=encoder-np.deg2rad(cal[:,2,None])
        alt=np.deg2rad(cal[:,1,None])
        bx,bz=cal[:,4,None]/1000,cal[:,5,None]/1000
        radius=distance-np.hypot(bx,bz)
        predicted=[radius*np.cos(az)*np.cos(alt)+bx*np.cos(encoder),
                   radius*np.sin(az)*np.cos(alt)+bx*np.sin(encoder),
                   radius*np.sin(alt)+bz]
        errors=[]
        for key,xyz in zip('xyz',predicted):
            values=field(raw,key)
            assert np.array_equal(np.isfinite(values),valid)
            errors.append(np.max(np.abs(values[valid]-xyz[valid])))
        assert max(errors)<1.e-5 and np.count_nonzero(valid)>20000
        print('Valid returns:',int(valid.sum()),'Max XYZ residual (m):',max(errors))
        if not args.stand:
            own=distance[rows,cols]
            removed=np.count_nonzero(~np.isfinite(field(samples['filtered'],'x')[rows,cols]))
            print('CAD mask candidates:',len(rows),'close hits:',np.count_nonzero((own>.2)&(own<.65)),'filtered:',removed)
            assert np.count_nonzero((own>.2)&(own<.65))>len(body)*.98 and removed>len(body)*.98
        if args.mapping:
            private=samples['fastlio']
            assert field(private,'ring').dtype==np.uint8
            assert np.all(field(private,'t')==np.arange(1024)[None,:]*100000000//1024)
        print('PASS OS1-128', 'Rev8 nominal' if args.rev8 else 'Rev6 calibrated', 'geometry, nanosecond timestamps, masks and topic formats')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
