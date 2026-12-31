# Indoor SLAM for ROS 2

> This document covers the original within-session backend. For current multi-session storage, initialization, and modes, see the [fast-lio2-slam guide](../README.md#localization).

The experimental `indoor_slam` process adds pose graph optimization to the continuous local odometry from the integrated `fastlio_mapping` frontend or the standalone `indoor_lio` adapter. See the [Chinese README](../README.md) for the combined launch file. Use a new process and output directory for each independent mapping session.

## Installation

Build the ROS package with colcon. For the Python interpreter used by ROS 2, install SciPy, NumPy 1.x and the GTSAM 4.2 Python bindings. The backend has been exercised with ROS 2 Humble, Python 3.10 and the PyPI `gtsam==4.2` wheel. Isolate dependencies from the system Python installation. A local target directory works with the system ROS 2 interpreter.

```bash
python3 -m pip install --target "$HOME/.local/share/indoor_slam" --no-deps gtsam==4.2
export PYTHONPATH="$HOME/.local/share/indoor_slam:$PYTHONPATH"
python3 -c 'import gtsam, numpy, scipy, rclpy'
ros2 run fast_lio indoor_slam --ros-args -p output_dir:="$HOME/slam_map_01"
```

If using the standalone adapter, start the FAST-LIO mapping and indoor correction nodes as documented in [indoor-lio.md](indoor-lio.md). Set `preserve_raw_xy_yaw:=true` on the indoor node to retain EKF horizontal motion while applying ground leveling. It defaults to false. The diagnostic `lio/conditioning` reports the eigenvalue ratio of the horizontal scan-matching information block with the numerical prior removed. A ratio near zero indicates weak geometry along at least one axis. A value of -1 indicates insufficient usable matches. This scalar is an asynchronous diagnostic.

## Frames and outputs

The backend requires `planar/odometry` and `planar/cloud` with equal scan-end timestamps and the same continuous local frame. The input XYZ points must already be registered in that frame. The TF transform from `slam_map` to the local frame contains the latest global correction. Keep local control on continuous odometry. Use a distinct fixed frame for the global map. The local frame must have no competing TF parent.

* `slam/odometry` gives the global pose for the latest paired scan.
* `slam/path` contains all reoptimized keyframe poses.
* `slam/loops` counts inserted factors.
* `slam/map` rebuilds the point cloud from corrected keyframes on demand, at most every six sensor seconds during normal mapping and immediately following loop closure.
* `ros2 service call /slam/save std_srvs/srv/Trigger '{}'` commits graph.json, optimized.pcd and the compressed keyframe prefix. Orderly shutdown saves the same files. Each save replaces the previous snapshot in the configured directory.

## Validation boundary

The detector uses a Scan Context style maximum-height descriptor on five-keyframe local submaps, a spatial prior, trimmed robust ICP, normal diversity checks, independent newest-scan alignment and two consistent observations. Measurements enter a robust SE(3) GTSAM iSAM2 graph. All keyframe clouds are transformed again when exporting the map. Candidate gating assumes gravity alignment, nearby revisits (1.6 m) and small heading drift. This is local loop closure. The independent map localizer handles initialization in a prior map. Stored keyframes and graph size grow with path length.

Run `python3 test/test_indoor_graph.py -v` in the backend environment. The synthetic tests check featureless scans, no motion, transform direction, newest-scan rejection, history correction and continuity of the input. Validate real sensor timing, IMU noise, calibration, repeated structures, and loop-edge errors independently before deployment. The low-noise simulation parameters are intentionally kept outside the robot configuration.

Related implementations and methods include [Scan Context](https://github.com/gisbi-kim/scancontext_tro), [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) and [GTSAM](https://github.com/borglab/gtsam).

## Optional map regularization

The `anchor_sigma` parameter is disabled at zero. A positive value adds a soft prior every fifth keyframe at its local scan-to-map pose. It limits the effect of infrequent loops on previously observed segments. This prior is a regularizer correlated with the odometry factors. It can suppress valid large corrections. Assess it separately on representative routes. Start with it disabled on new sensors.

This implementation targets short-range revisits. The input scan-end poses are continuous, but the optimized pose and map can jump. Compare relative loop transforms with independent reference data, check geometry in repeated rooms and evaluate the trajectory both before and after optimization. Counting accepted constraints alone does not measure correctness.

## Short-range inertial propagation experiments

These FAST-LIO front-end options are independent of the ROS graph node. The original instantaneous IMU model remains the default.

* `mapping.interval_imu` is for sensors reporting an angular increment divided by the sample interval and an interval-average specific force expressed in the **end** body frame, in rad/s and m/s². This is the convention used by the Isaac test driver. Verify a device's sampling convention before enabling it. The scan borrows the IMU sample spanning its end, integrates only the overlapping interval, rotates specific force to the prediction frame, and applies the half-step velocity correction to the position mean. The EKF retains its first-order covariance propagation.
* `mapping.stationary_window` in seconds enables a continuous quiet window after `mapping.settle_time`. Both default to zero. During initialization the measured angular speed must stay under 0.03 rad/s, specific-force magnitude within 0.35 m/s² of gravity and deviation from the running vector mean below 0.30 m/s². A break resets the window. The robot must actually be stationary. Uniform translation cannot be detected this way. Odometry output waits for initialization.
* For a stationary start, the initial standard deviations for velocity, rotation, gravity tilt, gyro bias and accelerometer bias are set with `mapping.initial_velocity_std` (m/s), `mapping.initial_rotation_std` (rad), `mapping.initial_gravity_tilt_std` (rad), `mapping.initial_gyro_bias_std` (rad/s) and `mapping.initial_acc_bias_std` (m/s²). The default values recover the original covariance diagonal. Small simulation priors require independent calibration before hardware use.
* IMU receive history covers 256 messages. A positive `mapping.imu_gap_warning_s` prints timestamp gaps exceeding the given seconds. Treat gaps as possible invalid data. This diagnostic does not reconstruct missing measurements.

Evaluate on the intersection of scan timestamps, aligning initial XY and heading once per estimator. Retain raw, optimized and reference tracks separately. Record peak, tail and final errors as well as RMSE. Check both sides of each accepted loop against independent poses. Repeat with a held-out trajectory before changing deployment defaults.

## Delayed correction in the simulator

`scripts/indoor_recovery.py` contains a separate experimental horizontal smoother. Feed `RecoveryMonitor.sample` with 200 Hz interval IMU data, `observation` with the geometric ratio and `pose` with 10 Hz local poses, all in seconds on one clock. After a weak segment it fits displacement using the surrounding three seconds on each side, checks a second fit on shorter windows, and emits historical offsets and a cumulative offset for subsequent poses. No correction is available during the weak interval. Store original keyframes for reprojection. Never feed the jump into local velocity control.

This is specific to the simulated low-bias sensor and roughly level indoor motion. Constant acceleration error can be estimated from boundary velocities. Large gyro bias, motion-dependent errors, a missing recovery window or incorrect boundary velocities can invalidate the result. The 0.5 m threshold targets large accumulated shifts. The diagnostic is separate from iSAM2 and the FAST-LIO state. Run `python3 test/test_indoor_recovery.py -v` to exercise the fit and guards.

## Xiaoban flat residential simulation

[The Isaac Sim profile](../config/xiaoban_isaac.yaml) records the exact mapping settings used for the 10 m tests. The driver emits interval IMU at 200 Hz and 10 Hz scans with per-point times in seconds. The simulator sets the physical range and field of view. The mapping field of view controls map selection. Use this profile only with matching simulator extrinsics and noise. The ROS 2 nodes run with the following overrides in separate shells after sourcing the workspace.

```bash
params="$(ros2 pkg prefix fast_lio)/share/fast_lio/config/xiaoban_isaac.yaml"
ros2 run fast_lio fastlio_mapping --ros-args --params-file "$params"
ros2 run fast_lio indoor_lio --ros-args --params-file "$params" -p preserve_raw_xy_yaw:=true -p use_imu_prior:=true -p use_ground:=true -p level_from_lidar:=true -p output_frame:=map
ros2 run fast_lio indoor_slam --ros-args -p output_dir:="$HOME/slam_xiaoban_01" -p anchor_sigma:=0.35
```

Report horizontal errors for raw odometry and optimized keyframes separately. Align only at startup. Audit every inserted loop against the relative simulation pose at both keyframe times. Neither wheel odometry nor simulator poses are required by the estimator.

## Stationary initialization and robust point-to-plane updates

The simulator starts at rest and defines the local origin at initialization. The optional `mapping.initial_position_std` sets the initial position standard deviation in meters only when `stationary_window` is enabled. The default 1 m retains the original covariance. In the Xiaoban simulation the local position, rotation and velocity standard deviations are 0.002 m, 0.003 rad and 0.005 m/s. The uncertainty is relative to the initial local frame. It does not describe the robot's global location. The smaller process noise values apply to the interval-average, low-bias simulation IMU. Measure noise and biases before using hardware.

The following correspondence settings control the iterated point-to-plane update.

| Parameter | Default | Xiaoban Isaac | Effect |
| --- | ---: | ---: | --- |
| `mapping.neighbor_radius_m` | √5 | 0.55 | Limit the distance to the farthest support point |
| `mapping.plane_tolerance_m` | 0.10 | 0.045 | Maximum support distance allowed in the existing plane fit |
| `mapping.huber_delta_m` | 0 | 0.025 | Downweight large residuals by applying the square root of the Huber weight to both the Jacobian and innovation. Zero disables this weighting |

For a new sensor, check the usable match count and conditioning in open spaces, along walls and through turns. A short neighborhood can discard useful distant returns in sparse scans. Test the same packets with only the settings of interest changed.

### Offline regression on the 10 m simulation profile

Three recorded IMU and range streams were processed on separate ROS 2 domains, preserving the original times. Horizontal errors use a single initial position and heading alignment. Ground truth was used only for scoring. The test compares the combined profile against its predecessor. Individual settings may interact.

| Recording | Output scans | Previous RMSE / peak (m) | New RMSE / peak (m) |
| --- | ---: | --- | --- |
| 062 | 13 | 0.61244 / 0.80132 | 0.00286 / 0.00397 |
| 063 | 3463 | 0.18401 / 0.50621 | 0.02887 / 0.09960 |
| 067 | 4153 | 0.19911 / 0.26912 | 0.03294 / 0.08287 |

Recording 062 ends at 3.9 seconds after the startup watchdog trips. These comparisons do not establish mission completion or hardware performance. The original trials retain their failure labels.
