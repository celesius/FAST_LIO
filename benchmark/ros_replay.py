"""Paced playback of Xiaoban sensor.bin. Run from the simulation workspace."""
import argparse
from array import array
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
from threading import Thread
from time import monotonic as now, sleep

import numpy as np
import psutil
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger


def stamp(k):
    return Time(sec=10 + k // 200, nanosec=k % 200 * 5000000)


def stats(values):
    return dict(
        zip(
            ('p50', 'p95', 'p99', 'max'),
            np.round(np.percentile(values, [50, 95, 99, 100]), 4).tolist(),
        )
    )


def replay(node, args, root, output):
    imu = node.create_publisher(Imu, '/imu/data', 100)
    lidar = node.create_publisher(PointCloud2, '/odin/points_lio', 10)
    save = node.create_client(Trigger, '/slam/save')
    sends, poses, status = {}, {}, []
    topics = dict(raw='/Odometry', fast='/lio/odometry_200hz')
    if args.mode != 'lio':
        topics.update(planar='/planar/odometry', slam='/slam/odometry')
    for key, topic in topics.items():
        poses[key] = []

        def receive(m, name=key):
            arrival = now()
            t = m.header.stamp
            secs = t.sec - 10 + t.nanosec * 1.0e-9
            k = round(secs * 200) if name == 'fast' else int(secs * 10)
            sent = sends.get(('imu' if name == 'fast' else 'scan', k))
            if sent is None:
                return
            p, q = m.pose.pose.position, m.pose.pose.orientation
            poses[name].append(
                (secs, arrival, (arrival - sent) * 1000, p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            )

        node.create_subscription(Odometry, topic, receive, 256)
    node.create_subscription(
        String, '/slam/status', lambda m: status.append((now(), json.loads(m.data))), 20
    )
    rays = np.load('sim/rays.npz')
    dirs, valid = rays['dirs'], rays['valid']
    pc = np.zeros(
        len(dirs),
        dtype=[
            ('xyz', '<f4', 3),
            ('intensity', '<f4'),
            ('time', '<f4'),
            ('ring', '<u2'),
            ('pad', '<u2'),
        ],
    )
    pc['ring'] = np.arange(len(pc)) // 1536
    pc['time'], pc['intensity'] = rays['t'], 60.0
    fields = [
        PointField(name=n, offset=i * 4, datatype=4 if i == 5 else 7, count=1)
        for i, n in enumerate(['x', 'y', 'z', 'intensity', 'time', 'ring'])
    ]
    deadline = now() + 15.0
    while (
        imu.get_subscription_count() < 2
        or not lidar.get_subscription_count()
        or any(node.count_publishers(topic) != 1 for topic in topics.values())
        or (args.mode != 'lio' and not save.service_is_ready())
    ):
        if now() > deadline or root.poll() is not None:
            raise RuntimeError('Launch failed or missing topics. Check launch.log')
        sleep(0.1)
    sleep(0.5)
    proc = {}
    for child in psutil.Process(root.pid).children(recursive=True):
        if any('fastlio_mapping' in x for x in child.cmdline()):
            proc['frontend'] = child
        elif any('indoor_slam' in x for x in child.cmdline()):
            proc['backend'] = child
    assert len(proc) == (1 if args.mode == 'lio' else 2)
    cpu = {k: [] for k in proc}
    start = now()
    with (args.log / 'sensor.bin').open('rb') as data:
        for i in range(round(args.seconds * 10)):
            inertial, raw = data.read(560), data.read(len(pc) * 4)
            if len(raw) != 4 * len(pc):
                break
            rr = np.frombuffer(raw, '<f4')
            ok = valid & (rr > 0.16) & (rr <= 10.0)
            pc['xyz'] = dirs * rr[:, None]
            b = pc[ok].tobytes()
            m = PointCloud2()
            m.header.stamp = stamp(i * 20)
            m.header.frame_id = 'lidar'
            m.point_step, m.fields, m.height = 24, fields, 1
            m.width, m.row_step, m.data, m.is_dense = len(b) // 24, len(b), array('B', b), True
            for j in range(20):
                k, *v = struct.unpack_from('<I6f', inertial, 28 * j)
                assert k == i * 20 + j
                u = Imu()
                u.header.stamp = stamp(k)
                u.header.frame_id = 'body'
                u.linear_acceleration.x, u.linear_acceleration.y, u.linear_acceleration.z = v[:3]
                u.angular_velocity.x, u.angular_velocity.y, u.angular_velocity.z = v[3:]
                wait = start + 0.005 * k / args.speed - now()
                if wait > 0:
                    sleep(wait)
                sends['imu', k] = now()
                imu.publish(u)
            sends['scan', i] = now()
            lidar.publish(m)
            if i % 5 == 0:
                for name, child in proc.items():
                    c = child.cpu_times()
                    cpu[name].append(
                        (now() - start, c.user + c.system, child.memory_info().rss / 2**20)
                    )
    sleep(0.6)
    result = {
        'imu_send_ms': stats(np.diff([v for (k, i), v in sends.items() if k == 'imu']) * 1000)
    }
    for name, values in poses.items():
        if not values:
            result[name] = dict(n=0)
            continue
        a = np.asarray(values)
        np.savetxt(
            output / (name + '.csv'),
            a,
            delimiter=',',
            header='sensor,wall,latency_ms,x,y,z,qx,qy,qz,qw',
            comments='',
        )
        dt = np.diff(a[:, 0])
        result[name] = dict(
            n=len(a),
            start=a[0, 0],
            last=a[-1, 0],
            sensor_hz=1.0 / dt.mean(),
            wall_hz=1.0 / np.diff(a[:, 1]).mean(),
            latency_ms=stats(a[:, 2]),
            delivery_interval_ms=stats(np.diff(a[:, 1]) * 1000),
            gaps=int((dt > (0.0075 if name == 'fast' else 0.15)).sum()),
        )
    for name, values in cpu.items():
        a = np.asarray(values)
        np.savetxt(
            output / (name + '_cpu.csv'),
            a,
            delimiter=',',
            header='wall,cpu_sec,rss_mib',
            comments='',
        )
        rate = np.diff(a[:, 1]) / np.diff(a[:, 0])
        result[name] = dict(mean_cores=float(rate.mean()), peak_mib=max(a[:, 2]), cores=stats(rate))
    if args.mode != 'lio':
        tic = now()
        f = save.call_async(Trigger.Request())
        while not f.done() and now() - tic < 60.0:
            sleep(0.002)
        result['save_ms'] = (now() - tic) * 1e3
        result['saved'] = bool(f.done() and f.result().success)
        result['states'] = list(dict.fromkeys(m['state'] for _, m in status))
        (output / 'status.json').write_text(json.dumps([(t - start, m) for t, m in status]))
    (output / 'metrics.json').write_text(json.dumps(result, indent=2))
    print(
        args.mode,
        {k: v.get('n') for k, v in result.items() if k in topics},
        result.get('states'),
        result.get('saved'),
        flush=True,
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument('log', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('mode', choices=['lio', 'slam', 'localization', 'incremental'])
    p.add_argument('--map', type=Path)
    p.add_argument('--seconds', type=float, default=65.0)
    p.add_argument('--speed', type=float, default=1.0)
    args = p.parse_args()
    if args.speed <= 0:
        raise ValueError('Playback speed must be positive')
    if (
        os.environ.get('ROS_DOMAIN_ID') in ('0', '189', None)
        or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
    ):
        raise ValueError('Use a dedicated local ROS domain')
    args.output.mkdir(parents=True, exist_ok=False)
    cmd = [
        'ros2',
        'launch',
        'fast_lio',
        'xiaoban_slam.launch.py',
        'mode:=' + args.mode,
        'output_dir:=' + str(args.output.resolve() / 'map'),
    ]
    if args.map:
        cmd.append('map_dir:=' + str(args.map.resolve()))
    rclpy.init()
    node = rclpy.create_node('paced_replay')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    thread = Thread(target=executor.spin)
    thread.start()
    with (args.output / 'launch.log').open('w') as f:
        root = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            replay(node, args, root, args.output)
        finally:
            if root.poll() is None:
                root.send_signal(signal.SIGINT)
                root.wait(timeout=45)
            executor.shutdown()
            thread.join()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
