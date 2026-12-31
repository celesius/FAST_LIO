"""Convert ROS1 bags to the same sensor-only replay format. Calibrations are sequence specific."""
import argparse
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import get_typestore, Stores
from scipy.spatial.transform import Rotation


TOPICS = {
    'carto': ('imu', 'horizontal_laser_3d', 'vertical_laser_3d'),
    'hilti': ('/alphasense/imu', '/hesai/pandar'),
    'ntu': ('/imu/imu', '/os1_cloud_node1/points', '/leica/pose/relative'),
}


def convert(bag, out, mode):
    out.mkdir(parents=True, exist_ok=False)
    store = get_typestore(Stores.ROS1_NOETIC)
    topics = TOPICS[mode]
    # The body origin stays at the IMU. Express upside-down IMUs in upright axes.
    U = np.diag([1., -1., -1.])
    R, T = np.eye(3), np.zeros(3)
    if mode == 'ntu':
        R = U
        T = U @ [-.050, 0., .055]
    elif mode == 'hilti':
        U = Rotation.from_quat([.7071068, -.7071068, 0., 0.]).as_matrix().T
        T = U @ [-.001, -.00855, .055]
    mounts = {
        'horizontal_laser_3d': (Rotation.from_euler('xyz', [0., -.1745, 3.1416]).as_matrix(), [.01, 0., .19]),
        'vertical_laser_3d': (Rotation.from_euler('xyz', [0., 1.3963, 0.]).as_matrix(), [.19, 0., .04]),
    }
    imu, times, refs, packets = [], [], [], []
    def save(start, cloud):
        valid = np.isfinite(cloud).all(1) & (np.sum(cloud[:, :3]**2, axis=1) > .25)
        cloud = cloud[valid]
        if len(cloud) < 300 or (times and start <= times[-1]):
            return
        cloud = cloud[np.argsort(cloud[:, 4], kind='stable')]
        if not 0 < cloud[-1, 4] < .25:
            raise ValueError('Bad point timestamps')
        cloud.astype('<f4').tofile(out / f'{len(times):06}.bin')
        times.append(start)
    with Reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic in topics]
        if len(conns) != len(topics):
            raise ValueError('Unexpected bag topics')
        origin = None
        for c, _, raw in reader.messages(connections=conns):
            m = store.deserialize_ros1(raw, c.msgtype)
            stamp = m.header.stamp
            absolute = stamp.sec + stamp.nanosec * 1.e-9
            if origin is None:
                origin = absolute - 10.
            t = absolute - origin
            if c.topic == topics[0]:
                a, g = m.linear_acceleration, m.angular_velocity
                imu.append((t, a.x,a.y,a.z,g.x,g.y,g.z))
            elif c.topic == '/leica/pose/relative':
                p = m.pose.position
                refs.append((t, p.x, p.y, p.z))
            elif mode == 'carto':
                # Each VLP-16 packet is a small cloud. Group approximately 100 ms.
                if packets and t - packets[0][0] >= .1:
                    t0 = packets[0][0]
                    a = np.vstack([v for _,v in packets])
                    a[:,4] -= t0
                    save(t0, a)
                    packets.clear()
                P = np.frombuffer(m.data, '<f4').reshape(-1, 4)[:, :3]
                A, b = mounts[c.topic]
                packet = np.zeros((len(P),5))
                packet[:, :3] = P @ A.T + b
                packet[:, 4] = t
                packets.append((t, packet))
            else:
                offsets = {field.name:field.offset for field in m.fields}
                def field(name, dtype='<f4'):
                    return np.ndarray((m.width*m.height,), dtype, buffer=m.data,
                                      offset=offsets[name], strides=[m.point_step])
                dt = (field('timestamp','<f8') - absolute if mode == 'hilti'
                      else field('t','<u4') * 1.e-9)
                save(t + dt.min(),np.column_stack([field(k) for k in ('x','y','z','intensity')] + [dt - dt.min()]))
    u = np.asarray(imu)
    u = u[np.unique(u[:,0],return_index=True)[1]]
    u[:,1:4] = u[:,1:4] @ U.T
    u[:,4:] = u[:,4:] @ U.T
    np.savez(out/'sensors.npz', imu=u, times=times, R=R, T=T, origin=origin)
    if refs:
        np.save(out/'prism.npy', np.array(refs))
        np.save(out/'lever.npy', U @ [-.293656,-.012288,-.273095])
    print('scans',len(times),'seconds',times[-1]-times[0],'IMU',len(u),
          'first acceleration',u[:50,1:4].mean(0),'IMU gaps',np.diff(u[:,0]).max(),
          'cloud gap',np.diff(times).max(),'refs',len(refs))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=TOPICS)
    p.add_argument('bag',type=Path)
    p.add_argument('output',type=Path)
    a = p.parse_args()
    convert(a.bag, a.output, a.mode)
