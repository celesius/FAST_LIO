#!/usr/bin/env python3
"""ROS 2 backend. Consumes registered clouds, never commands the robot."""
from pathlib import Path
import json
import os
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from indoor_graph import Backend, Rotation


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
        self.graph = Backend(self.declare_parameter("anchor_sigma", 0.).value)
        self.frame = self.declare_parameter('global_frame', 'slam_map').value
        self.directory = Path(self.declare_parameter('output_dir', 'slam_result').value)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.parent = None
        self.pending = {}
        self.last_stamp = -1
        self.last_map = -1e15
        self.tf = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, 'slam/odometry', 10)
        self.map = self.create_publisher(PointCloud2, 'slam/map', 1)
        self.path = self.create_publisher(PathMsg, 'slam/path', 1)
        self.count = self.create_publisher(Int32, 'slam/loops', 1)
        self.create_subscription(Odometry, 'planar/odometry', self.receive, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'planar/cloud', self.receive, qos_profile_sensor_data)
        self.create_service(Trigger, 'slam/save', self.save_service)

    def receive(self, msg):
        stamp = msg.header.stamp
        key = stamp.sec * 1000000000 + stamp.nanosec
        if key <= self.last_stamp:
            return
        slot = self.pending.setdefault(key, {})
        slot[type(msg)] = msg
        while len(self.pending) > 32:
            self.pending.pop(next(iter(self.pending)))
        if len(slot) < 2:
            return
        del self.pending[key]
        od, scan = slot[Odometry], slot[PointCloud2]
        if self.parent is None:
            self.parent = od.header.frame_id
        if (not self.parent or self.parent == self.frame or
                od.header.frame_id != self.parent or scan.header.frame_id != self.parent):
            raise ValueError('Registered scan and odometry need a common continuous frame distinct from global_frame')
        self.last_stamp = key
        t = key * 1e-9
        T = matrix(od.pose.pose)
        graph = self.graph
        old = len(graph.loops)
        added = graph.add(t, T, xyz(scan))
        if not graph.poses:
            return
        C = graph.corrections[-1]
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, self.frame, self.parent
        fill(C, tf.transform.translation, tf.transform.rotation)
        self.tf.sendTransform(tf)
        out = Odometry()
        out.header, out.child_frame_id = tf.header, od.child_frame_id
        out.twist = od.twist
        fill(C @ T, out.pose.pose.position, out.pose.pose.orientation)
        self.odom.publish(out)
        if added:
            self.count.publish(Int32(data=len(graph.loops)))
            path = PathMsg(header=tf.header)
            for s, corr, pose in zip(graph.stamps, graph.corrections, graph.poses):
                p = PoseStamped()
                p.header.frame_id = self.frame
                p.header.stamp = rclpy.time.Time(nanoseconds=int(round(s * 1e9))).to_msg()
                fill(corr @ pose, p.pose.position, p.pose.orientation)
                path.poses.append(p)
            self.path.publish(path)
            if len(graph.loops) > old:
                self.get_logger().info('LOOP ' + json.dumps(graph.loops[-1]))
            if len(graph.poses) % 25 == 0 or len(graph.loops) > old:
                self.save(False)
        if self.map.get_subscription_count() and (t-self.last_map >= 6. or len(graph.loops) > old):
            pts = graph.map_points()
            cloud = PointCloud2(header=tf.header, height=1, width=len(pts), is_dense=True,
                                point_step=12, row_step=len(pts)*12)
            cloud.fields = [PointField(name=k, offset=i*4, datatype=7, count=1)
                            for i, k in enumerate('xyz')]
            cloud.data = pts.astype('<f4', copy=False).tobytes()
            self.map.publish(cloud)
            self.last_map = t

    def save(self, full=True):
        graph = self.graph
        if not graph.frames:
            return False
        def put(name, data):
            path = self.directory / name
            tmp = path.with_suffix('.tmp')
            tmp.write_bytes(data)
            os.replace(tmp, path)
        graph.refresh()
        result = dict(frame=self.frame, anchor_sigma=graph.anchor_sigma, keyframes=len(graph.frames), trials=graph.trials,
                      stamps=graph.stamps, loops=graph.loops,
                      local=[p.tolist() for p in graph.poses],
                      optimized=[(c @ p).tolist() for c,p in zip(graph.corrections, graph.poses)])
        put('graph.json', json.dumps(result).encode())
        if full:
            pts = graph.map_points()
            header = ('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                      f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                      f'POINTS {len(pts)}\nDATA binary\n')
            put('optimized.pcd', header.encode('ascii') + pts.astype('<f4', copy=False).tobytes())
        return True

    def save_service(self, req, res):
        res.success = self.save()
        res.message = str(self.directory.resolve()) if res.success else 'No keyframes yet'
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
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
