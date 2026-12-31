# fast-lio2-slam · 小伴室内建图与定位

适用分支为 `feat/ros2-indoor-lio`，基于上游 ROS 2 版本 `cc3c9e8`，开发和回放环境为 Ubuntu 22.04、ROS 2 Humble、Isaac Sim。只使用激光雷达和 IMU 做估计。仿真真值只用于离线评测，没有轮速、控制指令或户型真值输入。

项目统一称为 **fast-lio2-slam**。为兼容原 ROS 2 工程，包名仍为 `fast_lio`。从[四种运行模式](#localization)选择纯里程计、一次建图、历史地图定位或增量建图。

验证结果见[100 户初始化对比](docs/localization-100.md)和[定位性能与资源开销](docs/performance.md)。另有 [KITTI、NTU、Hilti 和 Cartographer 实测回放与漂移复盘](docs/real-slam.md)。测试在 27 上完成，RK3588 真机数据待测。

| 需求 | 使用接口 | 说明 |
| --- | --- | --- |
| 看 FAST-LIO2 本身的精度 | `/Odometry`、`/cloud_registered` | 前端滤波结果和配准到局部坐标系的单帧点云 |
| 让 TARE 持续规划、回到起点 | `/planar/odometry`、`/planar/cloud` | 同一时刻、同一局部坐标系，保留三维姿态和高度。探索与返航由 TARE 负责 |
| 高频运动控制输入 | `/lio/odometry_200hz` | 两次激光校正之间按 IMU 速率外推，连续局部坐标系 |
| 历史地图定位 | `/slam/odometry`、`/slam/status` | 跟踪或限时 LIO 推算的全局位姿，超限后停发 |
| 看回环与全局地图 | `/slam/loops`、`/slam/path`、`/slam/map` | 回环计数、优化后的关键帧轨迹和三维点云 |
| 导出一次建图 | `/slam/save` | 保存位姿图、关键帧点云和全局 PCD，可在下一次启动时加载 |

## 1. 数据怎样流动

```text
/imu/data (200 Hz)  +  /odin/points_lio (10 Hz)
                     │
         fastlio_mapping 进程
         ├─ /lio/odometry_200hz                            camera_init
         ├─ IMU 传播、点云去畸变、迭代 EKF、ikd-Tree
         │   └─ /Odometry + /cloud_registered                camera_init
         └─ 同帧处理、初始坐标旋转、地面高度校正、质量诊断
             ├─ /lio/imu_prediction、/lio/matches、/lio/conditioning
             └─ /planar/odometry + /planar/cloud            map
                    ├─ TARE / 局部控制
                    └─ indoor_slam 进程
                        建图 / 历史地图配准 / 定位后增量建图
                        /slam/odometry、/slam/path、/slam/map  slam_map
```

小伴配置默认启动两个进程。前端直接处理同一帧的位姿和点云，复用已经完成时间偏移校正的 IMU，省掉独立校正节点的再次订阅、传输和配对。后端通过 TF 发布 `slam_map → map`。回环可以移动历史轨迹和当前全局位姿，前端的滤波状态、在线 ikd-Tree 和局部控制坐标系继续独立工作。

| 改动位置 | 具体修改 | 是否改变前端滤波状态 |
| --- | --- | --- |
| [IMU_Processing.hpp](src/IMU_Processing.hpp)、[laserMapping.cpp](src/laserMapping.cpp) | 覆盖扫描结束时刻的 IMU 采样、静止初始化、初始协方差、间断提示 | 是，作用于初始化和传播 |
| [scan_weight.hpp](src/indoor/scan_weight.hpp)、[horizontal_guard.hpp](src/indoor/horizontal_guard.hpp) | 筛选平面邻域、对大残差降权、拒绝与短时 IMU 预测矛盾的水平突跳 | 是，作用于激光更新和入图 |
| [pose_covariance.hpp](src/indoor/pose_covariance.hpp) | 用当前帧协方差填好消息后发布，按位置、姿态排序，将右乘姿态误差和交叉项变换到父坐标系 | 否，只修正 `/Odometry` 元数据 |
| [outputs.cpp](src/indoor/outputs.cpp)、[refiner.hpp](src/indoor/refiner.hpp)、[elevation.hpp](src/indoor/elevation.hpp) | 在前端进程内生成校正位姿、同步点云和诊断，保留[独立节点](src/indoor/node.cpp)供旧系统使用 | 否，作用于输出 |
| [motion.hpp](src/indoor/motion.hpp)、[matcher.hpp](src/indoor/matcher.hpp) | 高频预测、可选水平先验与局部墙面匹配 | 否，水平修正默认在小伴配置中关闭 |
| [indoor_graph.py](scripts/indoor_graph.py)、[indoor_slam.py](scripts/indoor_slam.py) | 查找并验证回环、优化六自由度关键帧、重建地图、发布 TF 和存盘 | 否，只影响全局结果 |

## 2. 启动和保存

### 2.1 在 27 上使用现有环境

以下命令在 27 本机的 Bash 终端执行。**如果整套 Isaac Sim 和 TARE 已经启动，直接做第 2.3 节的检查。** 同一 ROS 域只运行一套前端和一套后端。

每个新终端先加载环境。最后加载小伴的编译版本，避免选中仿真工作区里旧的同名包。

```bash
cd /home/luvbot/workspace/l0_rooms
source ./env.sh
source /home/luvbot/workspace/luvbot_lio_ws/clean-install/setup.bash
export PYTHONPATH="$PWD/slam_deps:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
echo "$ROS_DOMAIN_ID $ROS_LOCALHOST_ONLY"
ros2 pkg prefix fast_lio
ros2 pkg executables fast_lio
```

27 的仿真环境预期为 `189 1`，ROS 2 仅在本机发现节点。包前缀应为 `/home/luvbot/workspace/luvbot_lio_ws/clean-install/fast_lio`。换了域且仍看不到话题时，在观测终端执行 `ros2 daemon stop` 后重新执行 `ros2 topic list`。

### 2.2 启动一次新会话

仅启动 SLAM 时使用[小伴启动文件](launch/xiaoban_slam.launch.py)。另一个终端提供传感器流，启动时让机器人静止至少 3 秒，等 `/Odometry` 正常更新再移动。启动文件不包含传感器驱动、仿真器和 TARE。

```bash
OUT="$HOME/slam_result/$(date +%Y%m%d-%H%M%S)"
echo "$OUT"
ros2 launch fast_lio xiaoban_slam.launch.py output_dir:="$OUT" anchor_sigma:=0.35
```

只调前端时改用 `ros2 launch fast_lio xiaoban_slam.launch.py mode:=lio`。要换外参或噪声参数，复制[小伴配置](config/xiaoban_isaac.yaml)，再用 `config:=/绝对路径/自己的配置.yaml` 传入。直接编辑源码目录的 YAML 后需重新构建安装，或通过 `config` 指向该文件。

已有兼容的 `/planar/*` 输入时，可以单独启动后端。新传感器先用 `anchor_sigma:=0.0` 评估。

```bash
ros2 run fast_lio indoor_slam --ros-args \
  -p output_dir:="$HOME/slam_result/$(date +%Y%m%d-%H%M%S)" \
  -p global_frame:=slam_map -p anchor_sigma:=0.0
```

旧的 [indoor.launch.py](launch/indoor.launch.py) 用于分进程对照，显式关闭内置输出，再运行 `indoor_lio`，不启动后端。通用配置默认 `indoor.enabled=false`。已使用内置输出时，额外启动 `indoor_lio` 会重复发布。检查 `/planar/odometry` 的发布者数量应为 1。

### 2.3 运行中检查

```bash
ros2 node list
ros2 topic info /planar/odometry -v
ros2 topic echo /slam/loops --once
ros2 run tf2_ros tf2_echo slam_map map
```

`tf2_echo` 和 `ros2 topic hz` 都会持续运行，用 Ctrl+C 退出当前观测命令。分别观察 `ros2 topic hz /imu/data`、`ros2 topic hz /Odometry`、`ros2 topic hz /lio/odometry_200hz`。仿真加速或离线回放时，命令给出墙钟接收速率，算法步长要看相邻消息的 `header.stamp`。

在 RViz2 中把 Fixed Frame 设为 `slam_map`，添加 PointCloud2 的 `/slam/map`、Path 的 `/slam/path` 和 Odometry 的 `/slam/odometry`。观察局部轨迹时改用 `map` 和 `/planar/*`。原始 `camera_init → body` 为单独的 TF 链。`planar_body` 是里程计消息的子坐标系名，这里没有额外广播 `map → planar_body`。

### 2.4 保存地图和查看回环

运行中另开终端，加载 2.1 的环境，执行以下命令。

```bash
ros2 service call /slam/save std_srvs/srv/Trigger '{}'
```

响应中的 `success=True` 和绝对目录表示本次保存成功。只读模式、未确认起点、没有关键帧或写盘失败时返回失败。在启动时打印的目录检查文件，将下方路径换成实际保存目录。

```bash
OUT="$HOME/slam_result/本次运行目录"
ls -lhL "$OUT/graph.json" "$OUT/optimized.pcd" "$OUT/keyframes.bin"
python3 - "$OUT/graph.json" <<'PY'
import json, sys
with open(sys.argv[1]) as f:
    g = json.load(f)
print("坐标系", g["frame"], "关键帧", g["keyframes"],
      "候选配准次数", g["trials"], "已接受回环", len(g["loops"]))
for e in g["loops"]:
    print(e["j"], "→", e["i"], "重叠率", round(e["overlap"], 3),
          "配准 RMSE/m", round(e["rmse"], 4), "配准位移/m", round(e["change"], 4))
PY
```

- `optimized.pcd` 为全局坐标系下的二进制 XYZ 点云。可在 CloudCompare 或 PCL 中查看。它不包含占据、可通行性或语义标签。
- `graph.json` 含时间戳、局部与优化后的 4×4 位姿、回环边、`anchor_sigma` 和配准统计。`change` 是配准变换在当前中心造成的位移，优化实际修正量要比较同一帧的 `local` 与 `optimized`。
- 接受回环后默认立即提交后台保存任务，冻结这一帧的位姿和关键帧索引。单个工作线程从独立的文件游标读取历史点，重建地图并切换快照。手动保存和正常退出会等待后台任务完成。`save_on_loop:=false` 可关闭自动保存。调用服务或正常处理 SIGINT / SIGTERM 退出时保存有变化的会话。每次建图都用独立目录，进程被强制终止可能丢失尚未提交的帧。
- 前端 `/map_save` 是上游局部点云保存接口，受 `pcd_save.pcd_save_en` 控制，小伴配置默认关闭。`map_file_path` 是前端写出路径，不能用它加载历史地图。

## 3. FAST-LIO2 前端改了什么

### 3.1 输入与时间

[小伴仿真配置](config/xiaoban_isaac.yaml) 中的 `common`、`preprocess` 和 `mapping` 决定输入约定。[通用仿真配置](config/indoor_sim.yaml) 假定传感器共址，不能替代小伴外参。

| 输入 | 数据约定 |
| --- | --- |
| `/odin/points_lio` | 10 Hz，`sensor_msgs/msg/PointCloud2`。XYZ、intensity、time 为 FLOAT32，ring 为 UINT16。time 是相对帧头的秒数，ring 为 0 至 31 的曝光组编号 |
| `/imu/data` | 200 Hz，`sensor_msgs/msg/Imu`，角速度 rad/s，比力 m/s²，和点云同一时间轴。前端的 IMU 订阅使用可靠传输，需与驱动的 QoS 匹配 |
| 外参 | `p_imu = extrinsic_R × p_lidar + extrinsic_T`，旋转按行存放，平移单位为米。小伴关闭在线外参估计 |
| 量程 | 002 回放雷达上限为 10 m。前端 `mapping.det_range=25` 和 `fov_degree=360` 参与局部地图管理，传感器的实际量程和视场由数据源决定。后端另有近距离截取 |

**区间 IMU 模型。** `mapping.interval_imu=true` 适用于这套仿真驱动。角速度来自区间转角除以采样间隔，比力为在区间末机体系表达的区间均值。扫描末时刻通常落在两个 IMU 采样之间，前端借用跨过末时刻的样本并留给下一帧，按实际重叠时长积分，旋转比力到预测所需的起始坐标系，用半步速度变化量修正位置均值。协方差仍采用一阶传播。

IMU 接收队列从 10 增至 256。`mapping.imu_gap_warning_s=0.00751` 用于报告超出正常 5 ms 周期的间隔，不会重建丢失的数据。实机先确认时间偏移、逐点时间、采样语义和外参。常规瞬时采样从 `interval_imu=false`、`horizontal_speed_limit_mps=0.0` 开始。

### 3.2 静止初始化与点面匹配

- 先等待 `mapping.settle_time=1.65` 秒，再要求 `stationary_window=0.65` 秒连续静止。角速度模长不超过 0.03 rad/s，比力模长与重力之差不超过 0.35 m/s²，比力向量与运行均值之差不超过 0.30 m/s²。运动、时间回退或超过 50 ms 的间隔会打断静止窗口。IMU 无法识别匀速平移，启动时仍需实际站稳。
- 静止初始化下，`initial_position_std`、`initial_rotation_std`、`initial_velocity_std`、`initial_gravity_tilt_std` 分别为 0.002 m、0.003 rad、0.005 m/s、0.001 rad。加计与陀螺零偏初始标准差分别为 0.001 m/s²、0.0001 rad/s。这些数值对应低噪声仿真，实机需要重新标定。
- 保留 FAST-LIO2 的 IMU 状态传播、点云去畸变、迭代误差状态滤波和 ikd-Tree 增量建图。小伴以 0.14 m 体素降采样，最多迭代 3 次。最近邻支撑点中最远距离由 `mapping.neighbor_radius_m=0.55` 限制，局部拟合平面容差 `plane_tolerance_m=0.045`。当残差绝对值超过 `huber_delta_m=0.025` m，雅可比和残差同时乘 Huber 权重的平方根，降低离群对应的影响。

### 3.3 水平 IMU 先验和前端跳变保护有什么区别

**前端已有 IMU 预测。** 每个激光帧更新前，FAST-LIO2 已用估计的偏置、重力、速度和姿态积分 IMU。把同一段 IMU 再当成一条独立测量会重复利用信息。小伴默认使用这次预测来判断是否应拒绝明显不合理的激光更新。

设距上次接受的扫描相隔 `dt`，沿重力方向的分量去掉后，`u` 是 IMU 预测位移，`v` 是本次激光更新后相对同一位置的位移，`L = horizontal_speed_limit_mps × dt`。小伴采用 1.5 m/s，10 Hz 下约为每帧 15 cm。仅在以下条件全部成立时拒绝更新。

1. 已有上次接受的扫描，`0 < dt ≤ 0.25 s`，区间 IMU 覆盖当前帧末，采样间隔不超过 25 ms。
2. `‖u‖ < L`、`‖v‖ > L` 并且 `‖v − u‖ > L`。这也允许合理的小修正跨过速度边界。
3. 拒绝后恢复激光更新前的**整份状态和协方差**，本帧不发布扫描里程计和点云，不写入 ikd-Tree。日志出现 `Rejected horizontal scan jump`。下一帧继续从预测状态处理。

`mapping.horizontal_speed_limit_mps=0.0` 关闭这项保护，正值要求 `mapping.interval_imu=true`。它适用于小伴的低速运动上限，无法处理慢漂、纯航向错误或长期失配。缺少连续 IMU 或超过预测期限时，该保护不参与判定，按原滤波流程处理。

**实验性的水平先验。** [Refiner](src/indoor/refiner.hpp) 还保留了一套可选的帧间推算，作用于 `/planar/*`。从上次校正的位置、姿态和速度出发，积分角速度，旋转比力并扣除重力，积分速度和位置。得到预测水平位移及航向后，用作墙面点到线匹配的初始值和正则项。该路径没有读取主滤波器的在线零偏估计，倾角偏差、初速度偏差和长时间重复积分都可能导致漂移。

| `preserve_raw_xy_yaw` | `use_imu_prior` | 输出水平运动 |
| --- | --- | --- |
| true | 任意 | 保留前端水平位置和航向。仍计算匹配质量供诊断。小伴默认用 true / false |
| false | false | 前端相对运动加局部墙面匹配 |
| false | true | IMU 有效且通过一致性检查时，以惯性预测辅助墙面匹配。否则退回前端相对运动作为初值 |

- 实验先验要求预测水平位移小于 `1.5 × dt` m，且它与前端位移差小于 `0.12 × dt` m，或前端位移本身超过 `1.5 × dt` m。以米为单位，设位移差为 `e = Δp_lio − Δp_imu`，水平初值为 `Δp_imu + 0.18 e / (1 + (‖e‖ / 0.006)²)`。航向来自惯性预测，高度另算。
- 对墙面约束不足 35 个且前端运动合理的帧，放弃实验先验，保持已有修正并跟随前端增量。匹配修正超过 0.10 m 或 0.035 rad 时回退到初值。门限匹配的是当前步行速度和帧率。
- `/lio/imu_prediction` 独立于这个开关。每次激光校正后，从缓存中重放较新的 IMU，在样本有效时可接近 200 Hz。IMU 间隔超过 25 ms 或距锚点超过 250 ms 时停止外推，等下一次有效校正。约 10 Hz 的激光更新依旧是精度基准。

### 3.4 高度、姿态与可观测性

`level_from_lidar=true` 假设启动时雷达水平，先用雷达到 IMU 旋转的逆变换统一初始坐标。`use_ground=true` 配合 `imu_height=0.41` m，从近场点拟合局部地面并匹配历史高度。近似水平、支撑充分的地面才能用于倾角估计，坡道不强行调平。高度采用历史相邻地面单元的中值，匹配不足时使用限幅的前端高度增量。

`level_ground_tilt=false` 让地面拟合只服务于高度估计。输出时对姿态和点云同步撤销额外的地面倾角修正，保留前端横滚、俯仰。打开它可以对照原先的姿态调平路径。墙面和地面辅助网格覆盖局部原点附近约 ±40 m，超出范围时不能依赖历史网格约束。

`/lio/matches` 是水平墙面模型匹配数，`/lio/conditioning` 是移除数值先验后水平信息矩阵的最小与最大特征值之比。接近 0 表示至少一个方向缺少约束，−1 表示有效匹配不足。走廊里即使匹配数很多，也可能沿走廊方向退化。这两个量只反映辅助匹配器。校正和预测的里程计消息未提供校准后的协方差，不要把全零理解为无误差。

[延迟轨迹修复实验](scripts/indoor_recovery.py) 由外部仿真桥选择性调用，用于离线分析弱约束片段。它没有向前端或 iSAM2 写入修正，也不提供历史地图定位。

## 4. 回环检测、图优化与地图生成

### 4.1 从单帧到回环边

后端要求里程计和点云的扫描结束时间精确到同一纳秒，`frame_id` 相同、稳定且区别于 `global_frame`。最多缓存 32 个待配对时间戳，忽略重复或倒退数据。点云需为已配准的小端 FLOAT32 XYZ，偏移为 0、4、8 字节。

以下阈值来自 [Backend.add、find_loop、register 和 verify_current](scripts/indoor_graph.py)，目前大多是代码常量。改变传感器量程时应单独检查它们。

| 阶段 | 当前判据 |
| --- | --- |
| 选关键帧 | 第一帧后，相对上一个关键帧平移 ≥0.48 m、三维旋转 ≥0.48 rad 或经过 ≥5 s，满足任一项。距传感器 5.15 m 内至少 80 个有限点。关键帧按 7.5 cm 体素采样 |
| 建子图 | 合并最近至多 5 个关键帧，以 13.5 cm 体素采样并保留中心 5 m 内点。按 15 个距离环、48 个扇区记录最高点，构成 Scan Context 风格描述子 |
| 找历史候选 | 从索引 12 开始。与上次接受的回环相隔超过 9 s 且多走了 3 m 以上。候选至少相隔 11 个关键帧索引、30 s 和 10 m 累计路程，估计位置相距 ≤1.6 m |
| 比较描述子 | 在共同朝向参考下尝试 0、±1、±2 个扇区的偏移，至少共享 10 个扇区，相似度 >0.30。按相似度减去 0.14 倍距离排序，仅配准前两个 |
| 三维配准 | 鲁棒 ICP 逐步收紧对应距离。检查去地面后的双向重叠率 ≥52%、配准 RMSE ≤7.1 cm 和法向分布。中心改变量 ≤0.65 m，垂直改变量 ≤0.22 m，旋转向量水平分量模长 ≤0.07 rad，垂直分量绝对值 ≤0.18 rad |
| 最新帧复核 | 单独取最新扫描做点面验证，至少 60 个且占比 ≥28% 的有效约束。中心再调整 ≤9 cm，至少 65% 残差绝对值 <4.5 cm，中位数 ≤3.2 cm |
| 两次一致 | 两个通过复核的当前关键帧在 5 s 内行进 ≥0.32 m，各自历史候选相距 ≤2.5 m。两次修正对当前中心的影响相差 ≤8.5 cm，旋转相差 ≤0.028 rad 才添加回环边 |

原地转一圈可能产生多个关键帧，但没有足够平移时无法单靠旋转完成两次确认。相似房间和长直墙可能产生错误候选，大漂移使真实位置超出 1.6 m 搜索半径时也可能漏检。看到重影先检查局部里程计、时间同步和几何约束，再看回环是否满足条件。

### 4.2 优化和发布

使用 GTSAM iSAM2 做六自由度 Pose3 增量优化。第一帧用强先验固定参考系，相邻帧加入前端相对运动。验证通过的历史帧与当前帧之间加入带 Huber 核的相对位姿因子，然后额外执行 4 次更新。小伴启动文件设 `anchor_sigma=0.35`，每 5 帧加入一个以局部位姿为中心的软约束，平移标准差 0.35 m、旋转标准差 0.03 rad。这与里程计信息相关，可能压制真实的大幅修正。后端单独启动时默认为 0，关闭软约束。

对第 i 帧，令 `Lᵢ` 表示机体到局部坐标系的变换，`Xᵢ` 表示优化后的机体到全局坐标系的变换。则

```text
局部到全局修正      Cᵢ = Xᵢ · inverse(Lᵢ)
当前全局位姿        X(t) = C最新 · L(t)
关键帧中每个地图点  p_global = Cᵢ · p_local
```

`/planar/cloud` 已经在局部世界坐标系。每次重建按各关键帧自己的修正矩阵重新投影，合并后按 8 cm 体素采样。再乘一次机体位姿会造成重复变换。小伴默认保留 5.15 m 内的点。新建图可传 `keyframe_radius:=10.0`，范围 5.15 至 50 m。超出 5.15 m 的点按 30 cm 体素保留，扩大半径后整张导出地图采用 20 cm 体素。增量续建恢复原图的半径。回环匹配仍用近距离子图。

| 输出 | 更新时机 | 如何理解 |
| --- | --- | --- |
| `/slam/odometry`、TF | 首个关键帧后，每个有效配对帧 | 当前会话的全局位姿，接受回环后可能跳变 |
| `/slam/path` | 每个新关键帧 | 所有关键帧经优化后的轨迹 |
| `/slam/loops` | 每个新关键帧 | 累计加入图的回环因子数，类型 Int32。配准尝试次数见 JSON 的 `trials` |
| `/slam/map` | 有订阅者和新增关键帧时，后台约每 1.5 秒更新一次。图优化后丢弃旧预览并重算 | **首次回环前也能看到**。有回环后使用修正过的历史位姿重建 |

RViz 的固定坐标系选 `slam_map`。对 `/slam/map` 和 `/slam/path` 设 `Reliable`、`Transient Local`、深度 1，地图的 `Decay Time` 设 0。回放结束使用 `--hold-map` 保留发布器，重开 RViz 也可直接订阅。只读定位的 `/slam/map` 在检测到新订阅时发布先验地图。建图时可从 `/slam/status` 读取实时状态和帧数，磁盘上的 `graph.json` 只反映已提交的快照。

回环计数增加只能说明约束已加入。验证时要检查两帧在独立参考轨迹上是否确实相邻，比较相对位姿误差、优化前后同一批时间戳的轨迹误差，以及墙面是否变窄。后端压缩存储逐帧点云，按需重算历史子图，长时间运行时仍需关注图和地图索引的内存增长。仅在需要地图时订阅 `/slam/map` 可减少重建开销。

<a id="localization"></a>
## 5. 有图定位、持续建图和高速里程计

### 5.1 四种模式

同一个 [launch](launch/xiaoban_slam.launch.py) 接受以下四种互斥模式。切换模式时先结束上一进程。示例中的目录是用户自定义路径，换成已保存的实际目录。没有地图时先执行一次建图，保存后退出，再单独执行定位或增量模式。

| mode | 读图 | 写图 | 输出与约束 |
| --- | --- | --- | --- |
| `lio` | 否 | 否 | 仅 FAST-LIO2，前端仍维护内部匹配用的局部地图。无 `/planar/*`、无全局后端 |
| `slam` | 否 | 是 | 默认模式，从空图开始。启动时传入 `map_dir` 会报错，防止误用历史地图 |
| `localization` | 必须 | 否 | 只读先验地图，定位成功后发布 `/slam/odometry` 和 TF。保存服务返回失败 |
| `incremental` | 有图时必须先定位 | 是 | 先恢复旧图，确认位姿后开始新会话。图目录必须与输入分开。省略 `map_dir` 表示尚无地图，首轮从空图建起 |

```bash
ros2 launch fast_lio xiaoban_slam.launch.py mode:=lio
```

```bash
ros2 launch fast_lio xiaoban_slam.launch.py mode:=slam output_dir:="$HOME/maps/home-v1"
```

```bash
ros2 launch fast_lio xiaoban_slam.launch.py mode:=localization map_dir:="$HOME/maps/home-v1"
```

```bash
ros2 launch fast_lio xiaoban_slam.launch.py mode:=incremental \
  map_dir:="$HOME/maps/home-v1" output_dir:="$HOME/maps/home-v2"
```

也可使用 `incremental:=true` 开启增量建图。显式提供的 `map_dir` 缺失 PCD 时启动失败，防止把路径错误当成首次建图。下一次使用 `home-v2` 作为输入即可继续。实际驱动和 TARE 由外部工程提供。

### 5.2 冷启动与跟踪

[定位器](scripts/map_localizer.py) 只接收当前 LIO 的局部点云和连续位姿，未知起点搜索不需要指定房间、起点位置或航向。适用条件是重力已对齐、传感器高度接近建图时的高度且地图覆盖起点。输出保留前端六自由度运动，地图匹配优化 XYZ 和偏航。它不做任意翻转姿态下的六维全局搜索。

1. **局部子图**。默认按传感器时间每 0.45 秒尝试一次地图匹配，最多缓存 14 个关键视角。移动至少 0.15 m、转过 0.10 rad 或相隔 1.5 秒时更新视角。用连续 LIO 位姿累积 5.4 m 水平半径内的回波，剔除地面，14 cm 体素采样，最多保留 3,600 点。匹配间隔内用最近可信修正乘当前前端位姿。可通过 `tracking_period` 和 `submap_window` 调整。
2. **全图检索**。按历史传感器高度分层，用 16 cm 栅格和距离场对每 6° 的航向做平移相关搜索，取至多 13 个分离候选。视角过窄且水平分布退化时等待更多观测。雷达水平视场约 135°，在有足够净空的房内缓慢转向可补足视野。定位节点本身不发布运动指令。
3. **三维核验**。鲁棒最近邻配准约束 XYZ 与航向。比较非地面结构、几何分布、候选分差和射线遮挡。低分但领先明显的候选还要在不同视角重复全局检索并得到一致位姿。下一次输入继续用当前扫描单独核验。分数是工程评分，不能当作正确概率。
4. **跟踪和失锁**。地图匹配器首个不可靠结果进入 `DEGRADED`，连续三次失败进入 `LOST`。只读定位的输出策略见下表。恢复时优先使用上次可信变换和连续 LIO，拒绝超过 0.45 m 或 0.14 rad 的远端全局候选。机器人被抱到另一房间时应显式重置。

| /slam/status 的 state | source | /slam/odometry 和 TF |
| --- | --- | --- |
| TRACKING | MAP_LIO | 最近一次校验成功，两次地图匹配之间跟随 LIO |
| COASTING | LIO | 地图观测不足，用最后可信的地图变换乘当前局部位姿。保留同一输出频率，不能视为新的地图观测 |
| SEARCHING、VERIFYING、LOST、STALE | NONE | 未初始化、推算失效或数据过期。不要复用旧位姿 |

`map_state` 单独报告匹配器状态，缺配对点云时为 `NO_CLOUD`。`map_age_s` 和 `lio_distance_m` 分别记录距最后一次地图确认的时长及累计三维行程。`stamp_ns` 可与输出时间对照，`stop_reason` 记录停发原因。状态在切换时及定时发布。推算阶段应按任务风险决定能否继续导航。

`coast_max_s:=20.0`、`coast_max_m:=7.0` 为小伴默认值，任意一个设为 0 即禁用。超过其中一项停止推算。LIO 时间不递增、间隔超过 0.25 秒、非有限位姿或单帧跳变会清除旧定位参考。两帧间隔为 dt 秒时，允许平移不超过 0.03 + 1.5 × dt 米，旋转不超过 0.05 + 3.5 × dt 弧度。这些是小伴的运动上限，不适用于高速汽车。只有里程计而无配对点云时，等待下一次里程计后处理上一帧。缺少里程计时不继续外推。手工重定位会立即清空推算参考。增量建图仍走独立的地图验证流程。参见 [002 接续测试](docs/performance.md#coast)。

在 RViz2 将 Fixed Frame 设成 `slam_map`，可通过 **2D Pose Estimate** 在 `/initialpose` 提供已知初值。消息类型为 `geometry_msgs/msg/PoseWithCovarianceStamped`，要求父坐标系为 `slam_map`。初值仍需通过局部几何检查。自动全图重搜使用以下命令。

```bash
ros2 service call /slam/relocalize std_srvs/srv/Trigger '{}'
ros2 topic echo /slam/status
```

状态为 JSON 字符串，包含 `mode`、`state`、`score`、`margin`、`searches`、`keyframes` 和 `loops`。`SEARCHING` 表示搜索，`VERIFYING` 等待复核，`TRACKING` 为纯定位有效。无新扫描超过 1 秒墙钟时间显示 `STALE`。下游还需检查消息时间戳，不能将旧 TF 视为当前有效位姿。

### 5.3 增量建图与地图格式

[会话管理](scripts/map_session.py) 在有图时先完成定位。确认前不添加新关键帧、不更新历史位姿、不发布有效全局位姿。第一帧建立固定的新会话到地图的对齐变换，用它统一转换本次前端数据。跨启动边界不构造虚假的相邻里程计边。新会话用已验证的地图匹配作为鲁棒位姿先验，满足原有几何验证的跨次重访可以增加回环边。

`MAPPING` 表示建图。离开已知区域后 `EXTENDING` 表示靠连续 LIO 和已锚定的位姿图向新区域扩展，此时没有持续的先验地图观测。新的地图匹配与已有图相差超过 0.45 m 或 0.14 rad 时进入 `CONFLICT`，暂停写入直至重新一致。开始增量写入后禁止人工改变本次会话原点。如需换位置重启，请保存后另开增量会话。

[存储实现](scripts/map_store.py) 的快照格式标为 `fast-lio2-slam/1`。**迁移地图必须复制整个目录并保留符号链接**，可在进程退出后使用 `cp -a`。仅拿本项目格式的 PCD 可以定位，此时默认按地图坐标系传感器高度 0 m 检索，无法重建历史关键帧图。

| 文件 | 内容与成本 |
| --- | --- |
| `optimized.pcd` | 默认 8 cm 体素合并的二进制 XYZ，全局地图可直接浏览。定位以只读内存映射打开，另建最近邻索引及高度检索栅格 |
| `graph.json` | 每帧局部位姿、优化位姿、时间戳、回环测量、分段起点、先验约束和关键帧块长度。按会话区分重复的传感器时间 |
| `keyframes.bin` | 以传感器为中心，2 mm 量化到三轴 int16，按帧 zlib 快速压缩并追加。在线读取与后台导出分别最多缓存 8 个解压帧，历史子图按需构造。JSON 只引用上一次成功保存的文件前缀 |
| `current`、`snapshot-*` | PCD 和图文件写完后切换当前快照链接，正常情况下只保留一个已提交版本。需要预留新旧两份快照共存时的空间 |
| `frozen.pcd`、`frozen.json` | 旧版地图没有逐帧点云时，作为冻结底图保留。可在其上新增关键帧和约束，但旧版点云内部不能重新变形 |

读取时通过原始测量与会话边界重建 iSAM2，重新计算描述子。增量输出会复制并重编码原历史帧以形成可独立迁移的目录，加载耗时随帧数增长。内存中仍有地图索引、描述子和位姿图，内存没有固定上界。断电场景下文件系统持久性、跨版本噪声模型兼容性尚需实测。

### 5.4 200 Hz 高速里程计

四种模式默认启用 `high_rate:=true`，对应参数 `publish.high_rate_en`。[独立 IMU 回调](src/indoor/high_rate.hpp) 在独立回调组中运行，和主滤波更新使用两个执行线程。每次扫描从 EKF 获取位姿、速度、重力和两类零偏作为时间锚点，重放延迟期间的 IMU，再按每个新样本传播。发布 `nav_msgs/msg/Odometry` 到 `/lio/odometry_200hz`，父坐标系为 `camera_init`，子坐标系为 `body`，速度为机体系速度。没有额外发布 TF 或估计预测协方差。

```bash
ros2 topic hz /lio/odometry_200hz
ros2 topic echo /lio/odometry_200hz --once
```

输入为 200 Hz 时每个有效样本产生一次输出。乱序和重复样本丢弃，采样间隔超过 25 ms 或激光锚点超过 250 ms 时停止外推，等待有效校正。使用已标定的固定时间偏移，要求 `common.time_sync_en=false`。墙钟接收间隔受调度影响，控制器要检查时戳。该接口与 `/Odometry` 共用估计信息，不能作为第二个独立观测融合。原 `/lio/imu_prediction` 保留用于旧仿真桥，坐标系和锚点与高速接口不同。

## 6. 从源码构建与回归

新工作区需要 ROS 2 Humble、colcon、PCL、Eigen、OpenMP 和 `livox_ros_driver2` 的 ROS 2 消息定义。即使用普通 PointCloud2，构建时也依赖这些消息。先把该包放在工作区 `src` 下，或加载已安装该包的工作区。27 现成工作区中已经有消息包。ikd-Tree 通过 Git 子模块获取。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/luvbot_lio_ws/src
cd ~/luvbot_lio_ws
git clone --branch feat/ros2-indoor-lio --recurse-submodules \
  https://github.com/celesius/FAST_LIO.git src/fast_lio
rosdep install --from-paths src --ignore-src -y
/usr/bin/python3 -m pip install --target "$PWD/slam_deps" \
  -r src/fast_lio/scripts/requirements-slam.txt
```

后端依赖系统 python3-opencv、GTSAM 4.2、NumPy 1.x 和 SciPy，详见[版本约束](scripts/requirements-slam.txt)。使用与 ROS 2 一致的系统 Python。27 更新现有代码时从 `/home/luvbot/workspace/luvbot_lio_ws` 开始执行下面的构建步骤，使用已有的 `../l0_rooms/slam_deps`。

```bash
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
colcon --log-base clean-log build --build-base clean-build \
  --install-base clean-install --executor sequential --packages-up-to fast_lio \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source clean-install/setup.bash
DEPS="$PWD/slam_deps"
if [ -d "$PWD/../l0_rooms/slam_deps" ]; then DEPS="$PWD/../l0_rooms/slam_deps"; fi
export PYTHONPATH="$DEPS:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1
./clean-build/fast_lio/indoor_test
python3 src/fast_lio/test/test_indoor_graph.py -v
python3 src/fast_lio/test/test_indoor_recovery.py -v
python3 src/fast_lio/test/test_map_session.py -v
ros2 launch fast_lio xiaoban_slam.launch.py --show-args
```

[前端用例](test/indoor_test.cpp) 覆盖 IMU 插值与过期、突跳、地面坡度、姿态保留、几何退化、协方差和鲁棒权重。[后端用例](test/test_indoor_graph.py) 覆盖单墙、静止不误触发、变换方向、独立新扫描否决和历史轨迹修正。[延迟修复用例](test/test_indoor_recovery.py) 独立运行。

## 7. 历史前端对照实验（002 号家庭）

代码版本为 `e0d2512`，记录为 27 上的 `002-20261230-201917`，Isaac Sim 双足小伴，10 m 雷达，时长约 804.9 秒，行走约 255.8 m。回放原始量程和 IMU，仿真位姿只在回放后评测。各组使用共同的 8,023 个扫描时间戳，按首帧水平位置和航向对齐，Z 比较相对首帧的高度变化。倾角误差为横滚与俯仰误差的二范数。表内每项均为均方根误差。

| 路径 | 水平位置 cm | 航向 ° | 高度 cm | 倾角 ° |
| --- | ---: | ---: | ---: | ---: |
| 同一份前端输出，未做地面校正 | 5.23 | 0.169 | 1.32 | 0.103 |
| A 保留前端水平位置和航向，地面修正高度及倾角 | 5.23 | 0.169 | 0.17 | 0.121 |
| B 在 A 的地面处理上启用墙面匹配 | 9.23 | 1.802 | 0.17 | 0.121 |
| C 在 B 的基础上加入额外水平 IMU 先验 | 14.17 | 0.313 | 0.17 | 0.121 |
| **集成版，仅将地面修正用于高度** | **5.23** | **0.170** | **0.17** | **0.103** |

前三个校正组共用同一个旧版前端的发布结果，集成版用相同传感器记录重新执行。启用额外先验后，C 的航向优于 B，但水平位置更差。集成版将地面拟合用于估高并保留前端姿态，水平误差 P95 为 8.68 cm，峰值 10.62 cm。正常回放没有触发水平突跳拒绝，不能将这条轨迹的精度归因于跳变保护。

另用一个临时测试构建，在约第 5.09 秒给激光更新结果注入 1.7 m 水平位移、错误速度和协方差。前端拒绝该帧并从下一帧恢复，在 10 秒测试中其余配对帧相对正常运行的最大水平差约 0.14 mm。正式代码没有注入逻辑。此测试验证单次突跳的处理，无法证明长期抗漂移。

**回环单独评估。** 集成版生成 651 个关键帧，尝试配准 290 次，接受 25 条回环，导出 167,145 个 XYZ 点。仅在这些关键帧的共同时间戳上，水平 RMSE 从 5.19 cm 变为 5.24 cm，P95 从 8.62 cm 降到 8.41 cm，峰值从 10.57 cm 增到 11.29 cm。用真值相对变换复核回环边，平移误差中位数约 0.42 cm，最大约 9.36 cm。此次优化未降低整体 RMSE，仍需跨户型和实机验证。不要将关键帧统计与全帧统计直接相减。

27 上的本次评测归档保存在 `/home/luvbot/workspace/l0_rooms/records/lio-e0d2512-002`，包含轨迹、位姿图、PCD 和指标脚本。可以直接重算统计，无需重启仿真。

```bash
cd /home/luvbot/workspace/l0_rooms/records/lio-e0d2512-002
python3 score.py abc
python3 score.py final
python3 graph_score.py final
```

### 如何复测

回放用的输入包只录制传感器数据。回放时关闭同域的真实驱动和仿真发布器，每轮从头启动估计器，保持相同传感器数据、外参和初始静止段。下面展示 ROS 2 bag 的通用复测方法，002 的原始仿真记录使用项目内部二进制格式，数据未包含在仓库中。

```bash
ros2 bag record -o xiaoban_inputs /imu/data /odin/points_lio
```

结束录制后，在已加载 ROS 环境的新终端里启动待测前端。以下是复测 C 组的开关示例。A 组改为 `true / false`，B 组改为 `false / false`，顺序为 `preserve_raw_xy_yaw / use_imu_prior`。三组均启用 `level_ground_tilt`。集成版基线直接采用小伴配置即可。

```bash
params="$(ros2 pkg prefix fast_lio)/share/fast_lio/config/xiaoban_isaac.yaml"
ros2 run fast_lio fastlio_mapping --ros-args --params-file "$params" \
  -p preserve_raw_xy_yaw:=false -p use_imu_prior:=true -p level_ground_tilt:=true
```

另开终端执行 `ros2 bag play xiaoban_inputs --rate 1.0`。每次同时保存原始和校正位姿，在共同时刻比较 RMSE、P95、峰值、急转弯、弱约束和回到起点的误差。评估回环还需要独立参考轨迹。只凭机器人回到了起点，无法判断中途是否漂移。

## 8. 27 上的联合仿真与排查

在 27 本机已有场景和仿真工程时，可以用下面的外部脚本启动完整可视化流程。它会同时启动传感器、前端、后端和 TARE，勿再单独执行第 2.2 节。

```bash
cd /home/luvbot/workspace/l0_rooms
CASE_ID=099 GUI=1 ./start10.sh 900
```

`start10.sh` 默认 `LIO_INTEGRATED=1`，从小伴工作区的安装目录读取 `xiaoban_isaac.yaml`，复制到本次 `logs/<运行目录>/fast.yaml`。后端结果在同一运行目录的 `slam/` 下。若要对照原分进程路径，启动时传入 `LIO_INTEGRATED=0`，使用仿真工程的 `fast.yaml`。这些集成脚本属于 27 上的仿真工作区，独立克隆本仓库可使用第 2 节的 ROS 启动方式。

| 现象 | 优先检查 |
| --- | --- |
| 有 IMU 和雷达，但没有里程计 | 静止窗口、IMU QoS 与间断、逐点时间单位、两路时钟、外参方向 |
| 有 `/Odometry`，没有 `/planar/cloud` | 检查 `publish.scan_publish_en`、内置开关、独立节点是否重复运行，查看突跳拒绝日志 |
| 有局部里程计，没有后端地图 | 确认里程计和点云同帧同坐标系，检查 5.15 m 内有效点数，保持订阅并等待新输入 |
| 看见地图但回环为 0 | 首次建图即可显示地图，核对两次重访的时间、路程、位置、重叠和运动条件 |
| 转弯后墙面重影 | 先对比原始与局部点云，再检查高频预测是否过期、量测时间和墙面约束，最后看全局轨迹和回环边 |
| 回环计数上升但墙面仍偏 | 复核 `graph.json` 中的历史帧和当前帧、配准变换、软约束及优化前后误差，确认 RViz 显示的是 `/slam/map` |

更多资料见[分进程校正说明](docs/indoor-lio.md)、[后端设计与实验记录](docs/indoor-slam.md)及[上游英文说明与论文引用](README.upstream.md)。
