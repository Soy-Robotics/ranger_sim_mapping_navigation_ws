"""Bounded-memory rosbag2 import. Never play the bag on a live ROS graph."""
import json
from pathlib import Path

import numpy as np
import yaml

# Internal point records use a per-return offset (seconds) and packed 0xAARRGGBB.
RAW = np.dtype([('xyz', '<f4', 3), ('dt', '<f4'), ('rgb', '<u4')])
SAMPLE = np.dtype([('xyz', '<f4', 3), ('rgb', 'u1', 3), ('pad', 'u1')])
_FIELD = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_view(msg):
    """Map PointCloud2 rows including padding. RGB in float32 is bit-packed."""
    fields = {f.name: f for f in msg.fields}
    color = 'rgb' if 'rgb' in fields else 'rgba'
    names = ['x', 'y', 'z', 't', color]
    if not all(k in fields and fields[k].count == 1 for k in names):
        raise ValueError('Expected organized Ouster PointCloud2 with x y z t(ns) and rgb/rgba')
    if (any(fields[k].datatype != 7 for k in names[:3]) or
            fields['t'].datatype != 6 or fields[color].datatype not in (6, 7)):
        raise ValueError('Need float32 XYZ, uint32 t, packed uint32/float32 RGB')
    if (msg.height < 8 or msg.width < 128 or msg.point_step < 20 or
            msg.row_step < msg.width * msg.point_step or
            len(msg.data) < msg.height * msg.row_step):
        raise ValueError('Invalid size or unorganized cloud. Use the original organized RGB data.')
    endian = '>' if msg.is_bigendian else '<'
    formats = [endian + _FIELD[fields[k].datatype] for k in names[:-1]] + [endian + 'u4']
    dtype = np.dtype(dict(names=['x', 'y', 'z', 't', 'rgb'], formats=formats,
                          offsets=[fields[k].offset for k in names], itemsize=msg.point_step))
    return np.ndarray((msg.height, msg.width), buffer=msg.data, dtype=dtype,
                      strides=(msg.row_step, msg.point_step))


def records(a, sign, near, far):
    x, y, z = a['x'], a['y'], a['z']
    dist = x*x + y*y + z*z
    ok = np.isfinite(dist) & (dist > near**2) & (dist < far**2)
    out = np.empty(np.count_nonzero(ok), RAW)
    out['xyz'][:, 0] = sign*x[ok]
    out['xyz'][:, 1] = sign*y[ok]
    out['xyz'][:, 2] = z[ok]
    out['dt'] = a['t'][ok] * 1.e-9
    out['rgb'] = a['rgb'][ok]
    return out


def import_bag(bag, work, **opt):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2, Imu
    bag = Path(bag)
    if bag.name == 'metadata.yaml':
        bag = bag.parent
    if bag.is_dir():
        meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
        storage = meta['storage_identifier']
        if str(meta.get('compression_mode') or '').lower() not in ('', 'none'):
            raise ValueError('Use an uncompressed ROS 2 bag (ros2 bag convert).')
    elif bag.is_file() and bag.suffix in ('.db3', '.mcap'):
        storage = {'.db3': 'sqlite3', '.mcap': 'mcap'}[bag.suffix]
    else:
        raise ValueError('Supply the bag directory containing metadata.yaml, or a .db3/.mcap file')
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id=storage), rb.ConverterOptions('', ''))
    topics = {k.name: k.type for k in reader.get_all_topics_and_types()}
    cloud, imu = opt['points'], opt['imu']
    if topics.get(cloud) != 'sensor_msgs/msg/PointCloud2' or topics.get(imu) != 'sensor_msgs/msg/Imu':
        raise ValueError(f'Expected PointCloud2 on {cloud} and Imu on {imu}. Available: {topics}')
    reader.set_filter(rb.StorageFilter(topics=[cloud, imu]))
    scans, rejected, gyro = [], [], []
    period = 1. / opt['hz']
    count = offset = colored = 0
    shape = None
    with (work/'raw.bin').open('wb') as raw:
        while reader.has_next():
            topic, data, _ = reader.read_next()
            msg = deserialize_message(data, Imu if topic == imu else PointCloud2)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            if topic == imu:
                gyro.append((stamp, msg.angular_velocity.z))
                continue
            count += 1
            a = cloud_view(msg)
            if shape is None:
                shape = a.shape
                print('Organized scan', shape, 'frame', msg.header.frame_id, flush=True)
            if shape != a.shape:
                raise ValueError('Scan dimensions changed during recording')
            # Check the entire time field, not just the retained samples.
            dt = a['t']
            span = float(dt.max()) * 1.e-9
            if not (.88*period < span < 1.08*period) or dt.min()*1.e-9 > .1*period:
                rejected.append([count, 'scan_span'])
                continue
            if scans and stamp-scans[-1][1] < .5*period:
                rejected.append([count, 'stamp'])
                continue
            # In destaggered Ouster data each ring can wrap once per revolution.
            times = dt[::max(1, shape[0]//8)].astype(np.int64)
            jumps = np.diff(times, axis=1)*1.e-9
            if np.any(np.abs((jumps+.5*period) % period-.5*period) > .05*period):
                rejected.append([count, 'column_clock'])
                continue
            stride = opt['stride']
            sub = a.reshape(-1)[count % stride::stride]
            rows = records(sub, -1 if opt['frame'] == 'os_lidar' else 1,
                           opt['near'], opt['far'])
            if len(rows) < 300:
                rejected.append([count, 'sparse'])
                continue
            scans.append((count, stamp, offset, len(rows)))
            rows.tofile(raw)
            colored += int(np.count_nonzero(rows['rgb'] & 0xffffff))
            offset += len(rows)
            if len(scans) % 200 == 0:
                print(f'import: {count} scans / {offset:,} returns', flush=True)
    if len(scans) < 4 or len(gyro) < 4 or not colored:
        raise ValueError('Too few usable RGB scans/IMU samples. Check topics, scan rate and fields.')
    gyro = np.asarray(gyro)
    np.save(work/'scans.npy', np.asarray(scans))
    np.save(work/'gyro.npy', gyro)
    info = dict(storage=storage, shape=shape, scans=count, accepted=len(scans), rejected=rejected,
                points=offset, colored=colored, imu=len(gyro), duration_s=scans[-1][1]-scans[0][1])
    (work/'import.json').write_text(json.dumps(info, indent=2))
    return info
