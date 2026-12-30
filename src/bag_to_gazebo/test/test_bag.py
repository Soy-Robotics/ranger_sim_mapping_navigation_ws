"""Offline end-to-end regression with a synthetic ROS 2 bag, no external dataset."""
import json

import numpy as np
from rclpy.serialization import serialize_message
import rosbag2_py as bags
from sensor_msgs.msg import Imu, PointCloud2, PointField

from bag_to_gazebo.cli import convert, options


def write_room(directory):
    writer = bags.SequentialWriter()
    writer.open(bags.StorageOptions(uri=str(directory), storage_id='sqlite3'),
                bags.ConverterOptions('', ''))
    for name, kind in [('/lidar', 'PointCloud2'), ('/gyro', 'Imu')]:
        writer.create_topic(bags.TopicMetadata(name=name, type='sensor_msgs/msg/'+kind,
                                               serialization_format='cdr'))
    # A stationary scanner in a closed 8 x 6 x 3 m room. Generate rays against
    # all six faces, so the map and colour genuinely have to come from the bag.
    h, w = 64, 720
    a = np.arange(w) * (2*np.pi/w) - np.pi
    slope = np.linspace(-.67, .95, h)[:, None]
    distance = np.minimum(4/np.maximum(np.abs(np.cos(a)), 1.e-6),
                          3/np.maximum(np.abs(np.sin(a)), 1.e-6))
    distance = np.minimum(distance, np.where(slope < 0, -.7, 2.3)/slope)
    rows = np.empty((h,w), dtype=[('x','<f4'), ('y','<f4'), ('z','<f4'),
                                   ('t','<u4'), ('rgb','<u4')])
    rows['x'], rows['y'] = distance*np.cos(a), distance*np.sin(a)
    rows['z'] = distance*slope
    rows['t'] = np.arange(w)*(1.e8/w)
    rows['rgb'] = np.where(rows['z'] > .8, 0x38CABE, 0xBE5332)
    cloud = PointCloud2(width=w, height=h, point_step=20, row_step=20*w)
    cloud.header.frame_id = 'forward'
    cloud.fields = [PointField(name=n, offset=i*4, datatype=(7 if i < 3 else 6), count=1)
                    for i,n in enumerate(rows.dtype.names)]
    cloud.data = rows.tobytes()
    imu = Imu()
    for i in range(80):
        stamp = 10**9 + i*10**7
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(stamp, 10**9)
        writer.write('/gyro', serialize_message(imu), stamp)
        if i % 10 == 0:
            cloud.header.stamp = imu.header.stamp
            writer.write('/lidar', serialize_message(cloud), stamp)
    del writer


def test_full_bag_to_scene(tmp_path):
    source = tmp_path/'room'
    write_room(source)
    args = options().parse_args([str(source/'metadata.yaml'), '--output',str(tmp_path/'output'),
                                 '--points','/lidar','--imu','/gyro','--frame','forward',
                                 '--stride','1','--atlas-size','1024'])
    dest = convert(args)
    report = json.loads((dest/'report.json').read_text())
    assert report['input']['accepted'] == 8
    assert report['world']['collision_count'] >= 5
    assert report['texture']['measured_texels'] > 100
    assert (dest/'room.sdf').is_file()
    assert not any(p.name.startswith('.') for p in dest.parent.iterdir())
