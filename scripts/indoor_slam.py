#!/usr/bin/env python3
"""ROS 2 backend. Consumes registered clouds, never commands the robot."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import json
import signal
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseWithCovarianceStamped
from std_msgs.msg import Int32, String, Header
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from indoor_graph import Rotation
from map_session import Session


def matrix(pose):
    q = pose.orientation
    p = pose.position
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def fill(T, p, q):
    p.x, p.y, p.z = map(float, T[:3, 3])
    q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(T[:3, :3]).as_quat())


def xyz(m):
    fields = {f.name: (f.offset, f.datatype) for f in m.fields}
    if (m.is_bigendian or m.point_step < 12 or
            any(fields.get(k) != (i * 4, PointField.FLOAT32) for i, k in enumerate('xyz'))):
        raise ValueError('Expected little endian FLOAT32 XYZ at offsets 0/4/8')
    return np.ndarray((m.height, m.width, 3), '<f4', buffer=m.data,
                      strides=(m.row_step, m.point_step, 4)).reshape(-1, 3)


class IndoorSlam(Node):
    def __init__(self):
        super().__init__('indoor_slam')
        self.frame = self.declare_parameter('global_frame', 'slam_map').value
        self.session = Session(
            self.declare_parameter('mode', 'slam').value,
            self.declare_parameter('map_dir', '').value,
            self.declare_parameter('output_dir', 'slam_result').value,
            self.frame, self.declare_parameter('anchor_sigma', 0.).value,
            self.declare_parameter('tracking_period', .45).value,
            self.declare_parameter('submap_window', 14).value,
            self.declare_parameter('coast_max_s', 20.).value,
            self.declare_parameter('coast_max_m', 7.).value)
        self.graph = self.session.graph
        radius = self.declare_parameter('keyframe_radius', 5.15).value
        if not 5.15 <= radius <= 50.:
            raise ValueError('keyframe_radius must be in [5.15, 50] m')
        if self.graph and not self.graph.poses:
            self.graph.map_radius = radius
        self.auto_save = self.declare_parameter('save_on_loop', True).value
        self.status = self.create_publisher(String, 'slam/status', 10)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.initial, 1)
        self.create_service(Trigger, 'slam/relocalize', self.relocalize)
        self.last_state = None
        self.map_subs = self.path_subs = 0
        self.wall_scan = None
        self.create_timer(.8, self.monitor)
        self.parent = None
        self.pending = {}
        self.last_stamp = -1
        self.preview = ThreadPoolExecutor(max_workers=1, thread_name_prefix='map-preview')
        self.preview_job = self.preview_version = self.preview_points = None
        self.preview_count = 0
        self.create_timer(.25, self.update_preview)
        self.next_preview = 0.
        self.tf = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, 'slam/odometry', 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(PointCloud2, 'slam/map', retained)
        self.path = self.create_publisher(PathMsg, 'slam/path', retained)
        self.count = self.create_publisher(Int32, 'slam/loops', 1)
        self.create_subscription(Odometry, 'planar/odometry', self.receive, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'planar/cloud', self.receive, qos_profile_sensor_data)
        self.create_service(Trigger, 'slam/save', self.save_service)

    def initial(self, msg):
        if msg.header.frame_id != self.frame:
            self.get_logger().warn('initialpose must be in global_frame')
            return
        try:
            pose = matrix(msg.pose.pose)
            if not np.isfinite(pose).all() or not self.session.initialize(pose):
                self.get_logger().warn('Initial pose ignored in current mode')
            else:
                self.pending.clear()
                self.report()
        except ValueError as exc:
            self.get_logger().warn(str(exc))

    def relocalize(self, req, res):
        res.success = self.session.initialize(None)
        if res.success:
            self.pending.clear()
            self.report()
        res.message = 'Searching' if res.success else 'Restart the mapping session to change its origin'
        return res

    def report(self):
        loc = self.session.localizer
        state = self.session.status
        if self.wall_scan is not None and time.monotonic()-self.wall_scan > 1.:
            state = 'STALE'
        msg = dict(mode=self.session.mode, state=state,
                   score=round(loc.score, 4) if loc else None,
                   margin=round(loc.margin, 4) if loc else None,
                   searches=loc.searches if loc else 0,
                   keyframes=len(self.graph.poses) if self.graph else 0,
                   loops=len(self.graph.loops) if self.graph else 0)
        bridge = self.session.bridge
        if bridge:
            msg.update(stamp_ns=self.last_stamp, map_state=bridge.map_state,
                       source={'TRACKING': 'MAP_LIO', 'COASTING': 'LIO'}.get(state, 'NONE'),
                       map_age_s=None if bridge.age is None else round(bridge.age, 3),
                       lio_distance_m=round(bridge.distance, 3), stop_reason=bridge.reason)
        self.status.publish(String(data=json.dumps(msg)))
        self.last_state = state

    def monitor(self):
        self.check_save()
        self.report()
        count = self.map.get_subscription_count()
        if count > self.map_subs and self.session.localizer and self.session.base is None:
            header = Header(frame_id=self.frame)
            self.publish_map(header)
        self.map_subs = count
        paths = self.path.get_subscription_count()
        if (paths > self.path_subs and self.graph and self.graph.poses and
                (self.session.localizer is None or self.session.base is not None)):
            self.publish_path(Header(frame_id=self.frame))
        self.path_subs = paths

    @staticmethod
    def render(view, count, prefix):
        try:
            return view.map_points(start=count, prefix=prefix)
        finally:
            view.frames.file.close()

    def update_preview(self):
        # Corrections are append-only until refresh() replaces the entire list.
        # Never show a stale partial update after a graph optimization.
        g = self.graph
        if not g or not g.poses or (self.session.localizer and self.session.base is None):
            return
        if self.preview_job is not None:
            if not self.preview_job.done():
                return
            job, self.preview_job = self.preview_job, None
            version, n, stamp = self.rendering
            try:
                points = job.result()
            except (OSError, ValueError) as exc:
                self.get_logger().error(f'Map preview failed: {exc}')
                return
            if version is g.corrections:
                self.preview_version, self.preview_count, self.preview_points = version, n, points
                header = Header(frame_id=self.frame, stamp=rclpy.time.Time(nanoseconds=stamp).to_msg())
                self.publish_map(header, points)
        if not self.map.get_subscription_count():
            return
        same = self.preview_version is g.corrections
        if same and (len(g.poses) == self.preview_count or time.monotonic() < self.next_preview):
            return
        self.rendering = g.corrections, len(g.poses), self.last_stamp
        self.preview_job = self.preview.submit(
            self.render, g.snapshot_view(durable=False),
            self.preview_count if same else 0, self.preview_points if same else None)
        self.next_preview = time.monotonic() + 1.5

    def publish_map(self, header, pts=None):
        if pts is None:
            pts = self.session.points()
        cloud = PointCloud2(header=header, height=1, width=len(pts), is_dense=True,
                            point_step=12, row_step=len(pts)*12)
        cloud.fields = [PointField(name=k, offset=i*4, datatype=7, count=1)
                        for i, k in enumerate('xyz')]
        cloud.data = array('B',pts.astype('<f4', copy=False).tobytes())
        self.map.publish(cloud)

    def receive(self, msg):
        stamp = msg.header.stamp
        key = stamp.sec * 1000000000 + stamp.nanosec
        if key <= self.last_stamp:
            return
        if self.session.bridge and isinstance(msg, Odometry):
            # If a cloud did not arrive by the next odometry sample, process
            # that pose once, without reusing an old scan or waiting indefinitely.
            for older in sorted(k for k in self.pending if k < key):
                previous = self.pending.pop(older).get(Odometry)
                if previous is not None:
                    self.process(older, previous, None)
        slot = self.pending.setdefault(key, {})
        slot[type(msg)] = msg
        while len(self.pending) > 32:
            self.pending.pop(next(iter(self.pending)))
        if len(slot) < 2:
            return
        del self.pending[key]
        self.process(key, slot[Odometry], slot[PointCloud2])

    def process(self, key, od, scan):
        if self.parent is None:
            self.parent = od.header.frame_id
        if (not self.parent or self.parent == self.frame or
                od.header.frame_id != self.parent or
                (scan is not None and scan.header.frame_id != self.parent)):
            raise ValueError('Registered scan and odometry need a common continuous frame distinct from global_frame')
        self.last_stamp = key
        self.wall_scan = time.monotonic()
        t = key * 1e-9
        try:
            T = matrix(od.pose.pose)
        except ValueError:
            if not self.session.bridge:
                raise
            # Invalid quaternion. Drop the trusted transform before the next scan.
            T = np.full((4, 4), np.nan)
        graph = self.graph
        old = len(graph.loops) if graph else 0
        C, added = self.session.process(t, T, None if scan is None else xyz(scan))
        if self.session.status != self.last_state:
            self.report()
        if C is None:
            return
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = od.header.stamp, self.frame, self.parent
        fill(C, tf.transform.translation, tf.transform.rotation)
        self.tf.sendTransform(tf)
        out = Odometry()
        out.header, out.child_frame_id = tf.header, od.child_frame_id
        out.twist = od.twist
        fill(C @ T, out.pose.pose.position, out.pose.pose.orientation)
        self.odom.publish(out)
        if added:
            self.count.publish(Int32(data=len(graph.loops)))
            if self.path.get_subscription_count():
                self.publish_path(tf.header)
            if len(graph.loops) > old:
                self.get_logger().info('LOOP ' + json.dumps(graph.loops[-1]))
                if self.auto_save:
                    self.check_save(start=True)

    def publish_path(self, header):
        graph = self.graph
        path = PathMsg(header=header)
        for s, corr, pose in zip(graph.stamps, graph.corrections, graph.poses):
            p = PoseStamped()
            p.header.frame_id = self.frame
            p.header.stamp = rclpy.time.Time(nanoseconds=int(round(s * 1e9))).to_msg()
            fill(corr @ pose, p.pose.position, p.pose.orientation)
            path.poses.append(p)
        self.path.publish(path)

    def check_save(self, start=False, wait=False):
        try:
            self.session.finish_save(wait=wait or start)
            if start:
                self.session.save_loop()
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'Loop snapshot failed: {exc}')

    def safe_save(self):
        self.check_save(wait=True)
        try:
            return self.session.save()
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'Map save failed: {exc}')
            return False

    def save_service(self, req, res):
        res.success = self.safe_save()
        res.message = (str(self.session.directory) if res.success else
                       'Read-only mode, no verified keyframes or write failure. Check slam/status and logs.')
        return res


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IndoorSlam()
    stopping = False
    def stop(*_):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.preview.shutdown()
        node.safe_save()
        node.session.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
