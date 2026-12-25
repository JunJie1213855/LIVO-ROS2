# livo_ws — LiDAR-Inertial-Visual Odometry (LIVO) 算法对比工作区

ROS 2 Humble / Ubuntu 22.04 colcon 工作区，集成并适配了多个 LIVO 算法，统一在
R3Live 与 M3DGR 数据集上运行对比。

## 包含的算法包

| 包名 | 源码位置 | 说明 |
| --- | --- | --- |
| `fast_livo` | `src/FAST-LIVO2-ROS2/FAST-LIVO2` | FAST-LIVO2 官方 ROS 2 移植 |
| `point_livo` | `src/POINT-LIVO` | Point-LIO 主干 + FAST-LIVO2 直接法视觉 |
| `instant_livo` | `src/Instant-LIVO/Instant-LIVO` | Instant-LIVO（OctVox + 单参考帧视觉地图）；**本仓库完成 ROS 1 → ROS 2 移植** |
| `urbannav_livo` | `src/urbannav_livo` | UrbanNav 数据集运行入口（多算法共用） |
| `vikit_common` / `vikit_ros` | `src/FAST-LIVO2-ROS2/vikit` | rpg_vikit 的 ROS 2 移植（FAST-LIVO2 / Instant-LIVO 共用） |

其他依赖：`livox_ros_driver2`（CustomMsg 消息）、PCL、Eigen、OpenCV、Sophus
（工作区根目录 `Sophus-legacy/`，POINT-LIVO 等引用）。

## 目录结构

```
livo_ws/
├── src/                  # 各算法包（见上表）
├── Sophus-legacy/        # Sophus 旧版副本（构建依赖）
├── build/ install/ log/  # colcon 产物（git 忽略）
└── output/               # 算法运行输出（git 忽略）
```

数据集不在仓库内，位于 `/home/ros/dataset/`：

- `R3Live/hku_campus_seq_00`、`R3Live/hku_park_01`（Livox Avia + 手持相机）
- `M3DGR/Varying-illu01`（Livox Avia + Realsense D435i）
- 两个数据集 bag 的 `metadata.yaml` 中 livox 话题类型已修正为
  `livox_ros_driver2/msg/CustomMsg`（CDR 兼容，仅改类型行）。

## 构建

```bash
cd /home/ros/ros_ws/livo_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --continue-on-error --paths \
  src/FAST-LIVO2-ROS2/FAST-LIVO2 \
  src/FAST-LIVO2-ROS2/vikit/vikit_common \
  src/FAST-LIVO2-ROS2/vikit/vikit_ros \
  src/POINT-LIVO \
  src/Instant-LIVO/Instant-LIVO
source install/setup.bash
```

建议按 `--paths` 指定包构建：工作区内存在历史遗留的同名/无关包，整仓构建容易互相干扰。
`--symlink-install` 下修改 config / launch / rviz 无需重新编译。

## 运行

统一模式：终端 1 起算法，终端 2 放包；每个终端先
`source /home/ros/ros_ws/livo_ws/install/setup.bash`。
三个算法的彩色图在 bag 中均为 compressed，各 wrapper launch 已内置
`image_transport republish compressed raw`，无需额外节点。

### R3Live（hku_campus_seq_00 / hku_park_01）

```bash
ros2 launch fast_livo    mapping_avia_r3live.launch.py use_rviz:=True   # FAST-LIVO2
ros2 launch point_livo   mapping_avia_r3live.launch.py                  # POINT-LIVO
ros2 launch instant_livo mapping_avia_r3live.launch.py                  # Instant-LIVO
# 终端 2
ros2 bag play /home/ros/dataset/R3Live/hku_campus_seq_00
```

### M3DGR（Varying-illu01）

```bash
ros2 launch fast_livo    mapping_avia_m3dgr.launch.py use_rviz:=True
ros2 launch point_livo   mapping_avia_m3dgr.launch.py
ros2 launch instant_livo mapping_avia_m3dgr.launch.py
# 终端 2
ros2 bag play /home/ros/dataset/M3DGR/Varying-illu01
```

### Instant-LIVO 直读 bag 模式（可选）

```bash
ros2 launch instant_livo mapping.launch.py \
  config:=R3LIVE.yaml camera_config:=camera_R3LIVE.yaml \
  bag_enable:=true bag_path:=/home/ros/dataset/R3Live/hku_campus_seq_00 \
  --ros-args -p use_sim_time:=true
```

仅适用于图像为 raw 的 bag；R3Live / M3DGR 图像为 compressed，请用在线模式。

## 话题与可视化

| 算法 | 彩色点云 | 轨迹 | rviz 配置 |
| --- | --- | --- | --- |
| FAST-LIVO2 / POINT-LIVO / Instant-LIVO | `/cloud_registered` | `/path` | 各包 `rviz_cfg/`（M300.rviz / point_livo.rviz / instant_livo.rviz） |

- Instant-LIVO 的 rviz 配置已全部转换为 rviz2 格式（ROS 1 类名 →
  `rviz_common/*`、`rviz_default_plugins/*`，Topic 字符串 → rviz2 Topic 结构体）。
- `/cloud_registered` 在 FAST-LIVO2 / Instant-LIVO 中对外参敏感：外参错误时
  所有点被帧内测试剔除，点云为空（rviz 空白的首要排查点）。

## 适配约定与已知坑

- **外参方向**：FAST-LIVO2 / POINT-LIVO / Instant-LIVO 的 `Rcl/Pcl` 均为
  **lidar → camera**。R3LIVE 官方 `camera_ext_R` 是 camera → lidar，需取转置、
  `Pcl = -R^T * t`；M3DGR 直接取 calibration.md 的 avia → camera。
- **POINT-LIVO 基础 launch 的 republish 只 remap `in`**，对 image_transport 实际
  订阅的 `in/compressed` 不生效；数据集 wrapper launch 均自带正确 remap 的
  republish 节点并传 `republish_compressed:=false`。
- **Instant-LIVO 移植要点**：`ros::` → `rclcpp`；livox 消息换
  `livox_ros_driver2::msg::CustomMsg`；ROS 1 rosbag 直读改为 `rosbag2_cpp` +
  `rclcpp::Serialization`（bag 模式自发布 `/clock`）；ROS 1 版 `rpg_vikit` 已加
  `COLCON_IGNORE`，复用 ROS 2 移植版 vikit。
- **QoS**：部分算法点云以 BEST_EFFORT 发布（如 Super-LIO 系），rviz 显示需把
  Reliability 改为 Best Effort，否则完全收不到消息。
- 同一时间只跑一个算法实例；换数据集前关闭上一轮进程，否则时间戳回跳触发
  loop back / 同步告警。
- `scripts/vikit-compat.patch`（Instant-LIVO 自带）未应用：它修改 vikit 鱼眼相机
  模型，仅影响 HILTI 等鱼眼配置，针孔数据集无需。

## 输出与评估

- POINT-LIVO 输出目录：`~/.ros/point_livo`。
- 各算法配置中 `pcd_save` / `image_save` / `evo.pose_output` 开关控制点云、图像、
  轨迹文件输出；跑 `hku_park_01` 时注意同步修改配置中的 `seq_name`。

## 性能基准对比

测试环境：Intel Core i7-10750H（6 核 12 线程，2.60 GHz）、15 GB RAM、
Ubuntu 22.04 / ROS 2 Humble。数据集：R3Live `hku_campus_seq_00`
（时长 202.2 s；LiDAR 2022 帧 @10 Hz、图像 3034 帧 @15 Hz、IMU @204 Hz），
`ros2 bag play` 按 1× 实时速率回放，三个算法依次单独运行（含 rviz）。

```bash
# 终端 1（三选一）
ros2 launch fast_livo    mapping_avia_r3live.launch.py use_rviz:=True
ros2 launch point_livo   mapping_avia_r3live.launch.py
ros2 launch instant_livo mapping_avia_r3live.launch.py
# 终端 2
ros2 bag play /home/ros/dataset/R3Live/hku_campus_seq_00
```

| 算法 | LIO 单帧平均耗时 | VIO 单帧平均耗时 | 端到端墙钟（实时率） | 内存峰值 RSS | 内存平均 RSS |
| --- | --- | --- | --- | --- | --- |
| FAST-LIVO2 | 25.8 ms | 12.3 ms | 232 s（1.15×） | 1.38 GB | 0.99 GB |
| POINT-LIVO | 40.8 ms | 7.3 ms | 233 s（1.15×） | 4.58 GB | 2.64 GB |
| Instant-LIVO | 21.8 ms | 10.3 ms | 233 s（1.15×） | 0.30 GB | 0.26 GB |

指标口径：

- **单帧耗时**：节点日志中 `LIO Mapping Time` / `VIO Time` 表格的
  `Average Total Time`（跑完全段数据后的累计平均值）。LIO 帧预算 100 ms
  （10 Hz）、VIO 帧预算约 66 ms（15 Hz），三者均满足实时。
- **端到端墙钟**：自 bag 开始播放至节点处理队列排空（日志计时表停止增长）；
  实时率 = 墙钟 / 202.2 s，三者均能 1× 实时跑完全段（墙钟 ≈ 回放时长 +
  约 30 s 排空/收尾，含 rviz 开销）。
- **内存**：每 2 s 采样一次算法节点进程 RSS 的峰值 / 均值。

结论：

- 单帧 LIO 耗时 Instant-LIVO（21.8 ms）< FAST-LIVO2（25.8 ms）<
  POINT-LIVO（40.8 ms）；VIO 三者同量级（7–12 ms），POINT-LIVO 略低。
- 内存差异最显著：Instant-LIVO 峰值仅约 0.3 GB（OctVox 增量体素地图 +
  单参考帧视觉地图），约为 FAST-LIVO2 的 1/5、POINT-LIVO 的 1/15；
  POINT-LIVO 峰值 4.6 GB，长序列下内存压力最大。
- 综合单帧耗时与内存，Instant-LIVO 在本机/本数据集上性价比最高；
  FAST-LIVO2 居中；POINT-LIVO 的单帧余量最小但 VIO 最轻。

运行中期 rviz 可视化截图（`docs/benchmark/`）：

FAST-LIVO2（彩色点云 + 当前帧）：

![FAST-LIVO2 rviz](docs/benchmark/rviz_fast_livo2.png)

POINT-LIVO（彩色点云 + 轨迹）：

![POINT-LIVO rviz](docs/benchmark/rviz_point_livo.png)

Instant-LIVO（彩色点云）：

![Instant-LIVO rviz](docs/benchmark/rviz_instant_livo.png)

原始数据同在 `docs/benchmark/`：`run_<算法>.log`（节点完整日志）、
`rss_<算法>.csv`（时间戳,RSS KB 采样）、`result_<算法>.txt`（墙钟）、
`bag_<算法>.log`（回放日志）；其中 `*.log` 被 `.gitignore` 忽略，
截图 / csv / result 随仓库提交。

## 安全

- `src/FAST-LIVO2-ROS2/FAST-LIVO2/maviss{,.pub}` 为 SSH 密钥，已在 `.gitignore`
  中排除，**不得提交**；建议从源码树移走。
