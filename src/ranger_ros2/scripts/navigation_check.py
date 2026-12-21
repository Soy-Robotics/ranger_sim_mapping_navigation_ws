#!/usr/bin/env python3
from collections import deque
from ranger_match import MatchGate, occupied, sector_pattern, coherent_shift
import math
import numpy as np
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from std_msgs.msg import String
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry, OccupancyGrid
from action_msgs.msg import GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped as Pose


class Check(Node):
    def __init__(self):
        super().__init__('ranger_navigation_check')
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.output = self.create_publisher(DiagnosticArray, '/ranger/navigation_check', 1)
        self.inputs = {}
        self.previous = None
        self.good_since = None
        self.reset_stamp = 0
        self.max_xy = self.declare_parameter('max_sigma_xy', 0.10).value
        self.max_yaw = math.radians(self.declare_parameter('max_sigma_yaw_deg', 5.0).value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, typ, qos in [('/scan', LaserScan, qos_profile_sensor_data),
                                ('/scan_obstacles', LaserScan, qos_profile_sensor_data),
                                ('/scan_localization', LaserScan, qos_profile_sensor_data),
                                ('/ranger/status', String, 1), ('/amcl_pose', Pose, latched)]:
            self.create_subscription(typ, topic, lambda m, k=topic: self.receive(k, m), qos)
        self.create_subscription(Pose, '/initialpose', self.reset, qos_profile_sensor_data)
        self.update_client = self.create_client(Empty, '/request_nomotion_update')
        self.budget = self.declare_parameter('initial_update_limit', 4).value
        self.remaining = 0
        self.last_odom = self.still_since = 0.
        self.active = set()
        self.nav_ids = {}
        self.validated_ids = frozenset()
        self.grid = None
        self.match_min = self.declare_parameter('min_map_match', 0.80).value
        self.gate = MatchGate(
            self.match_min, self.declare_parameter('running_min_map_match', 0.70).value,
            self.declare_parameter('low_match_frames', 3).value,
            self.declare_parameter('local_low_match_frames', 5).value)
        self.radius = self.declare_parameter('match_distance', 0.15).value
        self.max_range = self.declare_parameter('match_range', 6.0).value
        self.min_returns = self.declare_parameter('match_min_returns', 100).value
        if not (0 < self.match_min <= 1 and 0 < self.radius <= 1
                and self.max_range > 0 and self.min_returns > 0):
            raise ValueError('Invalid scan matching parameters')
        self.recent = deque(maxlen=9)
        self.samples = deque(maxlen=5)
        self.clear_match()
        self.last_pose_used = 0
        self.pending = None
        self.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_received, latched)
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
                       'follow_path', 'spin', 'backup', 'drive_on_heading', 'assisted_teleop'):
            self.create_subscription(GoalStatusArray, '/' + action + '/_action/status',
                                     lambda msg, k=action: self.action_status(k, msg), latched)
        self.create_timer(0.1, self.report)

    def receive(self, key, msg):
        self.inputs[key] = (time.monotonic(), msg)
        if key == '/scan_localization':
            self.recent.append(msg)

    def clear_match(self):
        self.samples.clear()
        self.gate.reset()
        self.pattern = 'unavailable'
        self.sectors = ''
        self.validated_ids = frozenset()
        self.hold_start = None
        self.holding = False
        self.recent.clear()
        self.sample_stamp = 0
        self.score = None
        self.returns = 0
        self.good_since = None

    def map_received(self, msg):
        self.grid = None
        self.clear_match()
        g = msg.info
        if (msg.header.frame_id != 'map' or not math.isfinite(g.resolution)
                or g.resolution <= 0 or min(g.width, g.height) == 0
                or len(msg.data) != g.width * g.height):
            return
        # Dilate occupied cells once per map. Unknown cells cannot provide hits.
        occ = np.asarray(msg.data, dtype=np.int8).reshape(g.height, g.width) >= 65
        margin = self.radius / g.resolution
        n = int(margin + 1e-6)
        if n > 64 or not occ.any():
            self.get_logger().error('Invalid map or unsupported match radius')
            return
        near = np.zeros_like(occ)
        pad = np.pad(occ, n)
        for j in range(-n, n+1):
            for i in range(-n, n+1):
                if i*i + j*j <= margin*margin + 1e-5:
                    near |= pad[n+j:n+j+g.height, n+i:n+i+g.width]
        self.near = near
        self.grid = g

    def action_status(self, name, msg):
        if name in ('navigate_to_pose', 'navigate_through_poses'):
            self.nav_ids[name] = {bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                                  if s.status == 2}
            # A new or preempting goal must pass the startup test again.
            if self.validated_ids != frozenset().union(*self.nav_ids.values()):
                self.validated_ids = frozenset()
                self.gate.reset()
        if any(s.status in (1, 2, 3) for s in msg.status_list):
            self.active.add(name)
            self.remaining = 0
        else:
            self.active.discard(name)

    def odometry(self, msg):
        t = time.monotonic()
        v = msg.twist.twist
        if t - self.last_odom > 0.25:
            self.still_since = t
        self.last_odom = t
        if not (math.hypot(v.linear.x, v.linear.y) < 0.005 and abs(v.angular.z) < 0.01):
            self.still_since = t
            self.remaining = 0

    def reset(self, msg):
        if msg.header.frame_id != 'map':
            return
        self.clear_match()
        self.last_pose_used = 0
        self.reset_stamp = self.get_clock().now().nanoseconds
        self.good_since = None
        self.remaining = 0 if self.active else self.budget
        self.start = time.monotonic()
        self.next_update = self.start + 0.6
        self.last_scan = 0

    @staticmethod
    def yaw(q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.z*q.z+q.y*q.y))

    def match_problem(self, now, steady, continuing):
        # A single DDS ordering miss must not throw away a validated window.
        # Never extrapolate odom, count a repeated scan or extend grace on retry.
        self.holding = False
        age = (now.nanoseconds - self.sample_stamp) * 1e-9
        can_hold = (continuing and 0 <= age <= 0.75
                    and (self.hold_start is None or steady - self.hold_start <= 0.20)
                    and self.score is not None and self.score >= self.gate.running
                    and len(self.samples) == self.samples.maxlen
                    and np.median(self.samples) >= self.gate.running)
        if self.grid is None or '/scan_localization' not in self.inputs:
            self.clear_match()
            return 'map match missing input'
        # DDS can deliver a scan ahead of odometry. Select the newest
        # time-aligned frame, without ever using latest odom for an old scan.
        for scan in reversed(self.recent):
            stamp = Time.from_msg(scan.header.stamp)
            ns = stamp.nanoseconds
            if (scan.header.frame_id != 'os_lidar' or ns <= self.reset_stamp
                    or not -0.1 <= (now-stamp).nanoseconds*1e-9 <= 0.55):
                continue
            if ns < self.sample_stamp:
                continue
            try:
                mo = self.buf.lookup_transform('map', 'odom', Time()).transform
                ol = self.buf.lookup_transform('odom', 'os_lidar', stamp).transform
                break
            except TransformException:
                continue
        else:
            if can_hold:
                if self.hold_start is None:
                    self.hold_start = steady
                    self.get_logger().warn('Waiting briefly for timestamp-aligned localization scan')
                self.holding = True
                return None
            self.clear_match()
            return 'map match missing fresh scan with TF'
        self.hold_start = None
        if ns > self.sample_stamp:
            r = np.asarray(scan.ranges)
            sel = np.flatnonzero(np.isfinite(r) & (r >= scan.range_min)
                                 & (r <= min(scan.range_max, self.max_range)))
            if len(sel) < self.min_returns or len(np.unique(8*sel//len(r))) < 4:
                self.clear_match()
                self.returns = len(sel)
                return 'map match insufficient angular coverage or returns'
            max_gap = 750000000 if continuing else 550000000
            if self.sample_stamp and ns-self.sample_stamp > max_gap:
                self.samples.clear()
                self.gate.reset()
                self.good_since = None
            g = self.grid
            a = self.yaw(mo.rotation)
            b = self.yaw(g.origin.orientation)
            x = (mo.translation.x + math.cos(a)*ol.translation.x
                 - math.sin(a)*ol.translation.y - g.origin.position.x)
            y = (mo.translation.y + math.sin(a)*ol.translation.x
                 + math.cos(a)*ol.translation.y - g.origin.position.y)
            angle = a + self.yaw(ol.rotation) - b + scan.angle_min + sel*scan.angle_increment
            gx = (math.cos(b)*x + math.sin(b)*y) / g.resolution
            gy = (-math.sin(b)*x + math.cos(b)*y) / g.resolution
            dx = r[sel]*np.cos(angle) / g.resolution
            dy = r[sel]*np.sin(angle) / g.resolution
            hits = occupied(self.near, gx+dx, gy+dy)
            self.returns = len(sel)
            self.score = float(hits.mean())
            bins = np.floor(np.mod(scan.angle_min + sel*scan.angle_increment,
                                   2*math.pi) * (6/math.pi)).astype(int) % 12
            self.pattern, rates = sector_pattern(bins, hits)
            if (self.score < self.match_min and self.pattern == 'distributed_mismatch'
                    and coherent_shift(self.near, gx, gy, dx, dy, g.resolution, bins, hits)):
                self.pattern = 'possible_pose_shift'
                self.get_logger().warn(
                    f'Possible pose shift across several scan sectors, match={self.score:.1%}. '
                    'Check map alignment. Pose and match score left unchanged.',
                    throttle_duration_sec=3.0)
            self.sectors = ','.join(f'{v:.2f}' if np.isfinite(v) else '-' for v in rates)
            self.samples.append(self.score)
            self.sample_stamp = ns
        if len(self.samples) < self.samples.maxlen:
            return 'map match collecting distinct scans'
        return self.gate.problem(continuing, self.sample_stamp, self.samples, self.pattern)

    def refine(self, steady, issues):
        if self.remaining <= 0:
            return
        if self.active or steady - self.start > 6.0:
            self.remaining = 0
            return
        # A timer tick can precede the first AMCL response. Do not consume
        # the update budget until there is a pose from this initialization.
        if '/amcl_pose' not in self.inputs or self.inputs['/amcl_pose'][0] <= self.start:
            return
        if not any(x.startswith(('AMCL sigma', 'waiting for AMCL')) for x in issues):
            self.remaining = 0
            return
        if (steady < self.next_update or steady - self.last_odom > 0.25
                or steady - self.still_since < 0.6 or not self.update_client.service_is_ready()
                or (self.pending is not None and not self.pending.done())):
            return
        if any(not x.startswith(('AMCL sigma', 'waiting for AMCL')) for x in issues):
            return
        receipt, scan = self.inputs['/scan_localization']
        stamp = Time.from_msg(scan.header.stamp).nanoseconds
        pose_time, pose = self.inputs['/amcl_pose']
        pose_stamp = Time.from_msg(pose.header.stamp).nanoseconds
        if (pose_stamp <= self.last_pose_used or pose_time <= self.start or pose.header.frame_id != 'map'
                or stamp != self.sample_stamp or stamp <= max(self.reset_stamp, self.last_scan)
                or steady - receipt > 0.3 or self.score is None
                or self.score < self.match_min):
            return
        self.last_pose_used = pose_stamp
        self.pending = self.update_client.call_async(Empty.Request())
        self.remaining -= 1
        self.last_scan = stamp
        self.next_update = steady + 0.7

    def problems(self, now, steady):
        for name in ('/scan', '/scan_obstacles', '/scan_localization', '/ranger/status', '/amcl_pose'):
            if name not in self.inputs:
                yield name + ' missing'
                continue
            receipt, msg = self.inputs[name]
            if name == '/ranger/status':
                fields = dict(item.split('=', 1) for item in msg.data.split() if '=' in item)
                if steady - receipt > 0.5:
                    yield 'stale chassis status'
                if fields.get('control_mode') != '1' or fields.get('motion_ready') != 'true':
                    yield 'CAN or motion_ready unavailable'
            elif name == '/amcl_pose':
                # AMCL need not republish when stationary. Check the live TF separately.
                stamp = Time.from_msg(msg.header.stamp).nanoseconds
                if stamp <= self.reset_stamp or msg.header.frame_id != 'map':
                    yield 'waiting for AMCL after initial pose'
                c = msg.pose.covariance
                for i, limit, key in [(0,self.max_xy,'x'),(7,self.max_xy,'y'),(35,self.max_yaw,'yaw')]:
                    if not 0 <= c[i] <= limit**2:
                        yield 'AMCL sigma ' + key + ' exceeds limit or invalid'
            else:
                age = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
                if steady-receipt > 0.8 or not -0.1 <= age <= 1.0 or msg.header.frame_id != 'os_lidar':
                    yield name + ' stale or wrong frame'
                elif not any(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges):
                    yield name + ' no usable returns'
        for parent, child, future in [('map','odom',1.7),('odom','base_footprint',0.1),
                                      ('base_footprint','os_lidar',None)]:
            try:
                tf = self.buf.lookup_transform(parent, child, Time())
                age = (now - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
                if future is not None and not -future <= age <= 0.6:
                    yield parent + ' to ' + child + ' stale'
            except TransformException:
                yield parent + ' to ' + child + ' missing'

    def report(self):
        now, steady = self.get_clock().now(), time.monotonic()
        issues = list(self.problems(now, steady))
        ids = frozenset().union(*self.nav_ids.values())
        continuing = bool(len(ids) == 1 and ids == self.validated_ids and not issues)
        problem = self.match_problem(now, steady, continuing)
        if problem:
            issues.append(problem)
        self.refine(steady, issues)
        if issues:
            self.good_since = None
        elif self.good_since is None:
            self.good_since = steady
        if not issues and steady - self.good_since < 1.0:
            issues.append('waiting for stable inputs')
        self.validated_ids = ids if not issues else frozenset()
        reason = ', '.join(issues) or 'READY'
        status = DiagnosticStatus(name='ranger/preflight', level=b'\x02' if issues else b'\x00',
                                  message=reason, hardware_id='ranger')
        values = dict(match_hold=str(self.holding).lower(),
                      map_match_median=f'{np.median(self.samples):.4f}' if self.samples else 'n/a',
                      map_match_latest=f'{self.score:.4f}' if self.score is not None else 'n/a',
                      map_match_threshold=str(self.gate.running if continuing else self.match_min),
                      match_phase='running' if continuing else 'startup',
                      match_pattern=self.pattern, low_match_frames=str(self.gate.low),
                      low_match_limit=str(self.gate.limit),
                      sector_match_lidar_30deg=self.sectors, valid_returns=str(self.returns),
                      distinct_scans=str(len(self.samples)),
                      matched_scan_age_s=(f'{(now.nanoseconds-self.sample_stamp)*1e-9:.3f}'
                                          if self.sample_stamp else 'n/a'))
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        report = DiagnosticArray(status=[status])
        report.header.stamp = now.to_msg()
        self.output.publish(report)
        if reason != self.previous:
            self.get_logger().info(reason)
            self.previous = reason


if __name__ == '__main__':
    rclpy.init()
    node = Check()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
