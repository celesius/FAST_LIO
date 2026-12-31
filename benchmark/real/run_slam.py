"""Paced, sensor-only ROS 2 slam playback. No reference or navigation data read here."""
import argparse
from array import array
import json
import os
from pathlib import Path
import signal
import subprocess
from threading import Thread
from time import monotonic, sleep

import numpy as np
import yaml
import rclpy
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField, Imu
from std_srvs.srv import Trigger


def config(data, outdoor, stride=None, concurrent_imu=True):
    m = dict(concurrent_imu=concurrent_imu, imu_gap_warning_s=.025, interval_imu=False, stationary_window=0., moving_start='velocity' in data,
             initial_velocity=data.get('velocity', np.zeros(3)).tolist(),
             acc_cov=.1, gyr_cov=.01, b_acc_cov=.0001, b_gyr_cov=.00001,
             det_range=85. if outdoor else 50., fov_degree=360., extrinsic_est_en=False,
             extrinsic_R=data['R'].astype(float).ravel().tolist(),
             extrinsic_T=data['T'].astype(float).ravel().tolist())
    cfg = dict(common=dict(imu_topic='/real/imu', lid_topic='/real/points',
                           time_offset_lidar_to_imu=0., time_sync_en=False),
               mapping=m, feature_extract_enable=False, output_frame='map',
               preserve_raw_xy_yaw=True, use_ground=False, level_from_lidar=False,
               use_imu_prior=False, point_filter_num=stride or (3 if outdoor else 1), max_iteration=4,
               cube_side_length=600., filter_size_map=.4 if outdoor else .25,
               filter_size_surf=.42 if outdoor else .22,
               preprocess=dict(lidar_type=2, scan_line=64, scan_rate=10,
                               blind=2. if outdoor else .55, timestamp_unit=0),
               publish=dict(path_en=False, dense_publish_en=False, scan_publish_en=True,
                            scan_bodyframe_pub_en=False, high_rate_en=False),
               pcd_save=dict(pcd_save_en=False, interval=-1))
    return {'/**': {'ros__parameters': cfg}}


def stamp(t):
    return Time(nanoseconds=round(t * 1.e9)).to_msg()


def scan_msg(file, start):
    p = np.fromfile(file, '<f4').reshape(-1, 5)
    if not len(p) or not np.isfinite(p).all() or p[-1, 4] <= 0 or np.any(np.diff(p[:, 4]) < 0):
        raise ValueError(f'Invalid input or nonmonotone point time in {file}')
    fields = ['x', 'y', 'z', 'intensity', 'time', 'ring']
    # With explicit point offsets and feature extraction off, ring is unused.
    buf = np.zeros((len(p), 6), '<f4')
    buf[:, :5] = p
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = 'lidar', stamp(start)
    msg.height, msg.width = 1, len(p)
    msg.fields = [PointField(name=f, offset=i*4, datatype=4 if i == 5 else 7, count=1)
                  for i, f in enumerate(fields)]
    msg.point_step, msg.row_step = 24, len(p)*24
    msg.data, msg.is_dense = array('B', buf.tobytes()), True
    return msg, start + float(p[-1, 4])


def run(node, args, inputs, proc):
    imu = node.create_publisher(Imu, '/real/imu', 512)
    lid = node.create_publisher(PointCloud2, '/real/points', 10)
    save = node.create_client(Trigger, '/slam/save')
    poses = {'slam': [], 'lio': []}
    for key, topic in [('lio','/Odometry'), ('slam','/slam/odometry')]:
        def callback(msg, name=key):
            p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
            poses[name].append([t.sec + t.nanosec * 1.e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        node.create_subscription(Odometry, topic, callback, 512)
    end = monotonic() + 25
    while not (imu.get_subscription_count() and lid.get_subscription_count() and save.service_is_ready()
               and node.count_subscribers('/planar/cloud') and node.count_publishers('/slam/odometry')):
        if monotonic() > end or proc.poll() is not None:
            raise RuntimeError('SLAM not ready. Check launch.log')
        sleep(.1)
    sleep(.7)
    u, times = inputs['imu'], inputs['times']
    if np.any(np.diff(u[:, 0]) <= 0) or np.any(np.diff(times) <= 0):
        raise ValueError('Nonmonotone sensor inputs')
    i, start = 0, monotonic()
    began = start
    stop = None
    sent = 0
    for j, t in enumerate(times):
        if t > u[-1, 0]:
            break
        # Bound outstanding work without changing a single sensor timestamp.
        # The next IMU sample can arrive with the next scan, so allow two in flight.
        wait = monotonic()
        while (not args.fixed_rate and j > 5 and
               (not poses['slam'] or poses['slam'][-1][0] < times[j-3] + .02)):
            if proc.poll() is not None or monotonic() - wait > 12.:
                raise RuntimeError(f'Estimator stalled before scan {j}. Check launch.log')
            sleep(.005)
        start += monotonic() - wait
        msg, scan_end = scan_msg(args.data / f'{j:06}.bin', t)
        if scan_end > u[-1, 0]:
            if not j:
                raise ValueError('No IMU coverage')
            break
        stop = scan_end
        while i < len(u) and u[i, 0] <= stop + .001:
            tt, ax, ay, az, gx, gy, gz = u[i]
            m = Imu()
            m.header.frame_id, m.header.stamp = 'body', stamp(tt)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax, ay, az
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx, gy, gz
            delay = start + (tt - u[0, 0])/args.speed - monotonic()
            if delay > 0:
                sleep(delay)
            imu.publish(m)
            i += 1
        lid.publish(msg)
        sent += 1
        if j % 100 == 0:
            print(j, len(times), 'frames, estimates', len(poses['slam']), flush=True)
    if sent < 4:
        raise ValueError('Insufficient IMU coverage')
    for tt, ax, ay, az, gx, gy, gz in u[i:i+5]:
        m = Imu()
        m.header.frame_id, m.header.stamp = 'body', stamp(tt)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax, ay, az
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx, gy, gz
        imu.publish(m)
    end = monotonic() + 45
    while monotonic() < end:
        if poses['slam'] and poses['slam'][-1][0] > stop - .02:
            break
        sleep(.1)
    if not poses['slam'] or poses['slam'][-1][0] < stop - .02:
        raise RuntimeError('Last scan not processed')
    print('replay wall seconds', round(monotonic()-began, 3),
          'wait seconds', round(start-began, 3), flush=True)
    job = save.call_async(Trigger.Request())
    end = monotonic() + 150
    while not job.done() and monotonic() < end:
        sleep(.05)
    for k, data in poses.items():
        np.savetxt(args.output / (k + '.csv'), data, delimiter=',',
                   header='t,x,y,z,qx,qy,qz,qw', comments='')
    if not job.done() or not job.result().success:
        raise RuntimeError('Missing map')
    graph = json.loads((args.output/'map/graph.json').read_text())
    print('scans', len(times), 'sent', sent, 'poses', {k:len(v) for k,v in poses.items()},
          'keyframes', graph['keyframes'], 'loop edges', len(graph['loops']), flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('data', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--speed', type=float, default=1.)
    p.add_argument('--stride', type=int, choices=range(1, 9))
    p.add_argument('--outdoor', action='store_true')
    p.add_argument('--serial-imu', action='store_true', help='Baseline with IMU in the LiDAR callback group')
    p.add_argument('--fixed-rate', action='store_true', help='Stress test without estimator pacing')
    p.add_argument('--hold-map', action='store_true', help='Keep the optimized map available until Ctrl+C')
    args = p.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0 or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get(
            'ROS_DOMAIN_ID') in ('0', '189', None):
        raise ValueError('Set a dedicated local ROS domain and positive replay speed')
    args.output.mkdir(parents=True, exist_ok=False)
    data = np.load(args.data/'sensors.npz')
    cfg = args.output.resolve()/'input.yaml'
    cfg.write_text(yaml.safe_dump(config(data, args.outdoor, args.stride, not args.serial_imu)))
    cmd = ['ros2', 'launch', 'fast_lio', 'xiaoban_slam.launch.py', 'mode:=slam',
           'config:='+str(cfg), 'output_dir:='+str(cfg.parent/'map'), 'high_rate:=false',
           'anchor_sigma:=0.0', 'keyframe_radius:=' + ('22.0' if args.outdoor else '8.0')]
    rclpy.init()
    node = rclpy.create_node('real_sensor_replay')
    if node.count_publishers('/Odometry') or node.count_publishers('/real/points'):
        raise RuntimeError('Domain already in use')
    thread = Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    with (args.output/'launch.log').open('w') as f:
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            run(node, args, data, proc)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=90)
            rclpy.shutdown()
            thread.join()
            node.destroy_node()
    if args.hold_map:
        from show_map import main as display
        display(args.output/'map', once=False)


if __name__ == '__main__':
    main()
