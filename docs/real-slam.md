# 真实传感器回放与双雷达漂移复盘

在 27 的 ROS 2 Humble 上运行 `mode:=slam`，结果包括 FAST-LIO2 前端、关键帧、回环验证、iSAM2 优化和磁盘快照。传给估计器的传感器只有 LiDAR 和 IMU。参考轨迹只由独立评测脚本事后读取。本次没有控制实体机器人，也没有测 RK3588 上的算力和延迟。

## 1. 双雷达背包发生了什么

[Cartographer 三维背包](https://google-cartographer-ros.readthedocs.io/en/latest/data.html) 的 `b3-2016-01-19-13-50-11.bag` 包含两个 VLP-16 和一个 IMU。按[原始安装外参](https://github.com/cartographer-project/cartographer_ros/blob/master/cartographer_ros/urdf/backpack_3d.urdf)把两路雷达转到同一坐标系，以包的时间戳每约 100 ms 合并一帧。原始 IMU 约 250 Hz，共 79,696 条，最长相邻间隔 21.696 ms。

第一轮在约 50 秒后开始倾斜。3,180 帧中只有 2,871 个位姿，首末 LIO 位置相距 27.09 m。为区分雷达缺帧和 IMU 缺样，用第一轮输出的扫描结束时间精确选出对应点云，保留三帧启动输入和全部 IMU 重放。相同的 292 个超过 150 ms 的位姿间隔仍在，姿态异常却消失了。这排除了单凭这些雷达缺帧就能解释首轮漂移的推断。

随后固定 1.25 倍速发包，关闭等待估计器的功能。原调度下，雷达预处理、点云匹配和 IMU 接收共用互斥回调组。高负载时，即使 IMU 订阅使用可靠传输和 256 深度的队列，进入积分缓存的相邻样本时间戳仍出现最长 240 ms 的缺口。原始数据没有这样的空档。积分方向出错会影响点云去畸变、配准和后续地图。这个实验支持接收与处理争用是主要诱因，无法从日志确定每条消息具体在哪一级队列丢失。

[前端改动](../src/laserMapping.cpp) 增加 `mapping.concurrent_imu`。开启后 IMU 接收有独立互斥回调组和额外执行线程，积分仍按传感器时间顺序进行。缓存配对和共享的室内修正器分别加锁。真实数据回放默认启用，原小伴配置默认关闭，原有 200 Hz 预测订阅与这次变更相互独立。默认回放还会限制积压。使用 `--fixed-rate` 可关闭等待机制，验证不能主动减速的场景。

| 回放目录 | 输入条件 | LIO 输出 | >150 ms 间隔 | IMU >25 ms | 最大夹角 | 首末位置间距 | 回环 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| carto1 | 初次运行，全密度 | 2,871 | 292 | 未记录 | 24.10° | 27.09 m | 0 |
| carto3 | 全密度，限制积压 | 3,177 | 0 | 未记录 | 2.22° | 0.42 m | 8 |
| carto5 | 按首轮缺帧，限制积压 | 2,871 | 292 | 未记录 | 2.23° | 0.42 m | 8 |
| carto6 | 原调度，全密度，固定速率 | 2,883 | 281 | 678 | 23.53° | 12.77 m | 4 |
| carto7 | 独立接收，全密度，固定速率 | 3,043 | 109 | 0 | 2.19° | 0.42 m | 8 |
| carto8 | 独立接收，每 5 个点取 1 个，固定速率 | 3,177 | 0 | 0 | 2.20° | 0.42 m | 8 |

![Cartographer 固定速率全密度回放的轨迹和姿态对照](benchmarks/carto-imu.png)

最大夹角取每 10 秒内由原始 LIO 姿态旋至地图坐标系的平均比力与正 Z 轴夹角的最大值，含最后约 8.7 秒。运动加速度也影响此量。首末位置可能本来就不同。两者只用于同序列诊断，没有连续外部真值，不能由此计算绝对轨迹精度。carto6 与 carto7 的日志告警门限分别为 7 和 25 ms，统一统计超过 25 ms 的记录。两次墙钟发包时长均约 255 秒，机器负载和 RViz 订阅并未严格隔离。

全密度并发接收仍少 134 帧，最长位姿间隔 401 ms。双雷达回放选 `--stride 5` 后，初始化后最长间隔 106 ms。carto8 的 90 次几何尝试接受 8 条回环，局部几何配准 RMSE 约 6.7 至 7.1 cm。真实回环精确率尚不能从这些数值推出。该抽样率只针对这里的双 VLP-16，未用于小伴。没有增加轮速观测、平地约束或通过强制闭环修饰轨迹。

## 2. 真实数据结果

| 数据与序列 | 位姿跨度 | LIO 路程 | 输出 / 输入 | 关键帧 | 接受回环 | 对齐后位置 RMSE | 位置误差峰值 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [KITTI Raw](https://www.cvlibs.net/datasets/kitti/raw_data.php) 2011_09_26_drive_0005 | 15.90 s | 72.46 m | 155 / 158 | 107 | 0 | 0.969 m | 1.646 m |
| KITTI Raw 2011_09_30_drive_0020 | 113.15 s | 1,217.09 m | 1,090 / 1,093 | 1,069 | 0 | 0.960 m | 1.943 m |
| [Hilti 2022](https://hilti-challenge.com/dataset-2022.html) exp14_basement_2 | 73.59 s | 38.11 m | 737 / 740 | 78 | 0 | 0.065 m | 0.158 m |
| [NTU VIRAL](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET) eee_03 | 180.90 s | 141.22 m | 1,810 / 1,814 | 120 | 0 | 0.141 m | 0.581 m |
| Cartographer 三维背包 carto8 | 318.29 s | 370.07 m | 3,177 / 3,180 | 683 | 8 | 无连续参考 | 无连续参考 |

[逐项指标](benchmarks/real-slam.json) 来自 [score.py](../benchmark/real/score.py)。表中取在线位姿，按传感器时间插值参考轨迹，不跨 0.2 s 以上的参考缺口。对重叠时段做一次无尺度三维刚体对齐，统计位置欧氏距离。无回环的四次运行中，全局和原始轨迹重合。关键帧的优化指标另存，不用稀疏采样后的误差替代全轨迹结果。前三帧用于启动和建初始局部地图。NTU 最后一帧结束时已经没有 IMU 覆盖，未向前端发送。

- KITTI 采用各自日期的标定和未同步的 `extract` 数据。只取 OXTS 的加速度和角速度，按扫描始末时间与方位角估计点时间。车辆起步即在运动，前四帧结合陀螺转角做点到面配准估计初速度，在 `mapping.moving_start` 下使用 `mapping.initial_velocity`，陀螺零偏初值置零。该模式需要起始扫描有重叠且不能同时启用静止窗口。OXTS 导航轨迹用于离线比较，与输入 IMU 同源。0005 本身有 129.8 ms 和 40.0 ms 的 IMU 间隔，短程误差仍偏大。0020 原始 1,109 帧中有 1,093 帧落入 IMU 覆盖范围。221 次几何尝试没有接受回环，现有近场回环策略还需单独做室外验证。
- Hilti 使用 Hesai XT32 和 Alphasense IMU，参考为[公开的 IMU 轨迹](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/tree/main/ground_truth)。676 个有效配对。此处的 RMSE 与竞赛控制点计分规则不同。
- NTU 使用水平 OS1 和外部 IMU，离线按标定杆臂将 IMU 轨迹转到 Leica 棱镜处。参考覆盖区间有 1,507 个有效配对。姿态、局部地图与回环误匹配仍需独立检查。
- 真实数据回放关闭 200 Hz 外推、地面高度修正、水平 IMU 先验和图中弱位置正则。保留前端三维位姿，`/planar/odometry` 的速度字段仍沿用小伴限幅，评测使用位姿。地图关键帧保留半径为室外 22 m、其余 8 m，近场回环候选仍使用 5 m 子图。

## 3. 在 27 复现及查看地图

在每个终端先执行以下环境设置。使用独立的本机 ROS 域，避免向小伴的 189 域发送回放消息。新的测试使用空闲域，例如 187。

```bash
cd /home/luvbot/workspace/l0_rooms
source ./env.sh
source /home/luvbot/workspace/luvbot_lio_ws/clean-install/setup.bash
export A=/home/luvbot/workspace/real_lidar
export B=/home/luvbot/workspace/luvbot_lio_ws/src/fast_lio/benchmark/real
export PYTHONPATH="$A/deps:$PWD/slam_deps:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187
cd "$A"
```

已有 `data/` 输入可直接运行。新一轮回放前重开 RViz 以清空上一轮的 TF 时间缓存。终端一启动可用鼠标调整视角的窗口，终端二运行回放。要查看已保留的地图，终端一把域换成对应值即可。

```bash
rviz2 -d "$B/real.rviz"
```

```bash
out="runs/carto-$(date +%Y%m%d-%H%M%S)"
python3 "$B/run_slam.py" data/carto "$out" --speed 1.25 --fixed-rate --stride 5 --hold-map
```

回放完成后，`--hold-map` 让保存地图的发布器继续运行，按 Ctrl+C 退出。后续也能独立读盘显示。

```bash
python3 "$B/score.py" data/carto "$out"
python3 "$B/show_map.py" "$out/map"
```

固定坐标系用 `slam_map`。橙色是最近 0.4 秒的 `/planar/cloud`，按高度着色的是 `/slam/map`。后者设置 `Decay Time=0`，每次用新快照替换整图。地图和 `/slam/path` 使用可靠传输及 `Transient Local`，深度 1，发布器存活时晚加入的订阅者也会收到最后一份。后台仅在有订阅时更新，通常每 1.5 秒增量合并新关键帧，图优化后丢弃过期预览并按修正位姿重建。磁盘保存仍使用完整一致的图快照。若使用旧版发布器，需同步更新节点和 RViz 配置。

| 输入目录 | 回放选项 | 结果目录 |
| --- | --- | --- |
| `data/carto` | `--speed 1.25 --fixed-rate --stride 1 --serial-imu` 复现原调度，去掉 `--serial-imu` 使用新调度 | `runs/carto6`、`runs/carto7` |
| `data/carto` | `--speed 1.25 --fixed-rate --stride 5` | `runs/carto8` |
| `data/kitti05` | `--outdoor --speed 2` | `runs/kitti05_final` |
| `data/kitti20` | `--outdoor --speed 1.25` | `runs/kitti20_final` |
| `data/ntu` | `--speed 2` | `runs/ntu_final` |
| `data/hilti` | `--stride 2 --speed 2` | `runs/hilti_final` |

每次必须使用新的输出目录。配置写入 `input.yaml`，过程记录在 `launch.log`、`lio.csv`、`slam.csv`。结果在 `map/optimized.pcd`、`map/graph.json`、`map/keyframes.bin`。续建时需要复制整个 `map` 目录并保留符号链接。除 `--fixed-rate` 外，`--speed` 是目标速度上限。回放等待估计器时不改传感器时间戳。

## 4. 重新准备输入

27 已有转换结果。需要重新转换时使用新目录。依赖为 ROS 2 Humble、NumPy、SciPy、PyYAML 和 `rosbags==0.10.9`。原始包和点云不提交到仓库。标定只适用于表中平台和序列，换传感器前需重新核对。KITTI 使用原始解包文本和对应日期的标定 ZIP，镜像中只保留雷达和 OXTS 相关记录。

```bash
python3 "$B/prepare_kitti.py" data/kitti05.zip data/calib5.zip data/fresh05
python3 "$B/prepare_kitti.py" data/kitti20.zip data/calib.zip data/fresh20
python3 "$B/prepare_bag.py" carto sources/carto.bag data/fresh_carto
python3 "$B/prepare_bag.py" ntu sources/ntu.bag data/fresh_ntu
python3 "$B/prepare_bag.py" hilti sources/hilti.bag data/fresh_hilti
python3 "$B/score.py" data/hilti runs/hilti_final --hilti-ref sources/exp14_basement_2_imu.txt
```

## 5. 百户建图后的真实数据复核

五条序列使用相同的雷达、IMU、标定和回放参数。Hilti 使用每 2 个点取 1 个，NTU 用全部点，两条 KITTI 使用室外配置，Cartographer 固定 1.25 倍速、每 5 个点取 1 个。保留首次回放结果后，再分别检查相邻扫描位移和地图重载。仅检查输出条数会漏掉下面两个问题。

### 整帧没有 IMU 时的前端处理

KITTI Raw 0005 的两条实测 IMU 样本相隔 129.814 ms，覆盖了一整帧激光的结束区间。原来去畸变函数遇到空 IMU 队列直接返回，调用方仍持有上一帧去畸变点云。两个相邻时刻的位移分别为 0.0027 和 0.9803 m，位置数仍为 155。

现在每次处理前先清空输出。只在初始化完成、使用瞬时 IMU、仅单帧缺样、实际观测在扫描末端两侧且观测时间跨度不超过 150 ms 时，内部积分临时插值到当前扫描末端。右侧样本留在队列，时间戳不变。高频预测和原始缺样告警仍使用实测 IMU。该上限只限制缺样补算，不能作为传感器可容忍的丢帧指标。间隔平均 IMU、连续缺样和更长间隔不启用此补算。无法处理的空帧跳过，不发布旧点云。

标准输入独立重放两次，修复后两个位移为 0.4754 和 0.4884 m。两次前端轨迹逐帧一致。另将相同输入的一处 IMU 间隔人为扩大至 239.802 ms，两个空窗均被跳过，输出 153 个位姿。该故障注入只验证跳帧处理。原始 KITTI 0005 的整段 RMSE 从 0.96872 降至 0.96848 m，仍有明显误差。插值不能恢复缺失期间的真实高频运动。

### 增量建图读取含回环的图

用原图的测量重新构建 iSAM2 时，在线算法在回环、地图先验或既有正则更新后会刷新当前位姿。原重载逻辑只在全部读完后刷新，后续节点的初始值可能与在线版本不同。现在重放先取当前节点的优化位姿作为后续初值，全部读完再统一更新历史位姿。无需更改地图文件格式。

离线读取两份双雷达存档，修复前重建关键帧与已保存结果最大相差 5.71 和 7.26 mm。修复后对 100 份仿真存档、百户后五份真实回放存档和前一份双雷达存档逐一加载，重新生成的 XYZ 数组全部与保存点云逐点一致。这个检查只衡量重建一致性，不能用于判断场景绝对精度或回环误检率。

可在已编译、加载 ROS 2 环境并配置 GTSAM 的工作区执行以下回归。测试只读取归档或在临时目录生成数据。

```bash
ctest --test-dir clean-build/fast_lio --output-on-failure
python3 -m unittest discover -s src/fast_lio/test
```

### 修复后完整回放

使用 `f3ee23d` 重新执行全部五条数据，输入配置与原基线相同。四条有参考数据的在线 SLAM 对齐位置 RMSE 依次为 Hilti 0.0649 m、NTU 0.1423 m、KITTI 0005 0.9685 m 和 KITTI 0020 0.9604 m。三次对照的位姿时间戳配对完整。另一次按 1.25 倍固定速率重放 Cartographer 双雷达，输出 3,177 个位姿、683 个关键帧，90 次匹配尝试中接受 8 条回环，未出现额外 IMU 缺样告警。该数据没有连续独立参考轨迹，不能据此证明回环精确率。
