"""Publish a completed map and its optimized path in RViz without a running estimator."""
from array import array
import json
from pathlib import Path
import argparse

import rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Trajectory
from sensor_msgs.msg import PointCloud2, PointField
from scipy.spatial.transform import Rotation
import numpy as np


def main(folder, once):
    rclpy.init()
    node = rclpy.create_node('saved_real_map')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(PointCloud2, '/slam/map', qos)
    trajectory = node.create_publisher(Trajectory, '/slam/path', qos)
    graph = json.loads((folder/'graph.json').read_text())
    with (folder/'optimized.pcd').open('rb') as f:
        header = {}
        for _ in range(20):
            line = f.readline(1024).split()
            if line:
                header[line[0]] = line[1:]
                if line[0] == b'DATA':
                    break
        if (header.get(b'DATA') != [b'binary'] or header.get(b'FIELDS') != [b'x', b'y', b'z']
                or header.get(b'TYPE') != [b'F'] * 3 or header.get(b'SIZE') != [b'4'] * 3):
            raise ValueError('Expected binary XYZ float32 PCD')
        data = f.read()
        if not data or len(data) != int(header[b'POINTS'][0]) * 12:
            raise ValueError('Missing or incomplete saved map')
    msg = PointCloud2()
    msg.header.frame_id = graph['frame']
    msg.fields = [PointField(name=n, offset=i*4, datatype=7, count=1)
                  for i,n in enumerate('xyz')]
    msg.width, msg.height = len(data)//12, 1
    msg.point_step, msg.row_step, msg.is_dense = 12, len(data), True
    msg.data = array('B', data)
    path = Trajectory()
    path.header.frame_id = graph['frame']
    for T in np.array(graph['optimized']):
        pose = PoseStamped()
        pose.header.frame_id = graph['frame']
        p, q = pose.pose.position, pose.pose.orientation
        p.x,p.y,p.z = T[:3,3]
        q.x,q.y,q.z,q.w = Rotation.from_matrix(T[:3,:3]).as_quat()
        path.poses.append(pose)
    def send():
        msg.header.stamp = path.header.stamp = node.get_clock().now().to_msg()
        trajectory.publish(path)
        pub.publish(msg)
    try:
        send()
        if once:
            for _ in range(15):
                rclpy.spin_once(node, timeout_sec=.2)
            send()
            pub.wait_for_all_acked(Duration(seconds=2))
        else:
            print(f'Keeping {msg.width} points and {len(path.poses)} poses on /slam/map and /slam/path', flush=True)
            while rclpy.ok() and node.count_publishers('/slam/map') < 2:
                rclpy.spin_once(node, timeout_sec=.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('folder', type=Path)
    p.add_argument('--once', action='store_true')
    args = p.parse_args()
    main(args.folder, args.once)
