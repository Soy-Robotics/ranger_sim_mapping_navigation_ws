"""Check every Rev8 header on the local simulation domain until SIGINT or SIGTERM."""
import signal
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Imu, PointCloud2
from ranger_gazebo.maps import require_sim


class Stream:
    def __init__(self, name, period):
        self.name, self.period = name, period
        self.first = self.last = None
        self.count = self.missing = self.irregular = 0

    def record(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.last is None:
            self.first = stamp
        else:
            dt = stamp - self.last
            if dt != self.period:
                if self.irregular < 5:
                    print('GAP', self.name, self.last, stamp, dt, flush=True)
                self.irregular += 1
                self.missing += max(0, dt // self.period - 1)
        self.last = stamp
        self.count += 1

    def report(self):
        print('STREAM', self.name, self.count, self.first, self.last,
              'missing', self.missing, 'irregular', self.irregular, flush=True)


def main():
    require_sim()
    stop = False

    def finish(sig, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('rev8_continuity')
    streams = [Stream('points', 100000000), Stream('points_filtered', 100000000),
               Stream('imu', 1562500)]
    for stream in streams:
        imu = stream.name == 'imu'
        qos = QoSProfile(depth=1024 if imu else 8, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Imu if imu else PointCloud2, '/ouster/' + stream.name,
                                 stream.record, qos)
    poses = {}

    def pose(key, msg):
        p = msg.pose if key == 'world' else msg.pose.pose
        poses[key] = (p.position.x, p.position.y)

    node.create_subscription(PoseStamped, '/model/ranger_mini_v3_upper/pose',
                             lambda msg: pose('world', msg), qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                             lambda msg: pose('map', msg), qos_profile_sensor_data)
    start = time.monotonic()
    last_sample = None
    active = False
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not active:
                if all(s.count >= 3 for s in streams):
                    print('MONITOR_READY', flush=True)
                    active = True
                elif time.monotonic() - start > 60:
                    raise RuntimeError('Rev8 streams unavailable')
            now = streams[0].last
            if now is not None and (last_sample is None or now - last_sample >= 500000000):
                last_sample = now
                print('POSE', now, *('%.4f' % v for k in ('world', 'map')
                      for v in poses.get(k, (float('nan'),)*2)),
                      *(s.count for s in streams), flush=True)
    finally:
        for stream in streams:
            stream.report()
        node.destroy_node()
        rclpy.try_shutdown()
    if not active or any(s.irregular or s.count < 10 for s in streams):
        raise RuntimeError('Rev8 data missing or discontinuous')
    if max(s.last for s in streams) - min(s.last for s in streams) > 350000000:
        raise RuntimeError('Rev8 stream stopped prematurely')
    print('CONTINUITY_OK')


if __name__ == '__main__':
    main()
