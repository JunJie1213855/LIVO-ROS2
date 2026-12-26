# livo_ws — LiDAR-Inertial-Visual Odometry (LIVO) 算法对比工作区

ROS 2 Humble / Ubuntu 22.04 colcon 工作区，集成并适配了多个 LIVO 算法，统一在
R3Live 与 M3DGR 数据集上运行对比。

新增 LVI-SAM、SA-LIVO、PA-LVIO 的 Humble 构建及 SE3 离线接入状态见
[移植与编译记录](docs/humble_port_status.md)。低并行构建入口为 `scripts/build_humble_sequential.sh`。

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













## 七算法统一在线 HKU 对比

仅比较用户指定的第一个序列 `hku_campus_seq_00`；第二个序列的后续测量已取消，不纳入本表。
全部采用“启动算法 launch 与 RViz → 1×回放 ROS 2 bag → 观察输出结束”的流程，逐个运行。
本轮未施加先前的 CPU 0、1 限制，运行优先级为 nice 10。数据位于 `/home/ros/dataset/R3Live/`。
RSS 只统计算法节点（LVI-SAM 合计多个节点及 Livox 转换器），不包含 RViz、bag player、图像解压和采样器；
GB 按 GiB（1024³ bytes）换算，与资源 CSV 中 MiB 对应。每秒采样；峰值为采样峰值。
墙钟自回放进程启动计时，回放后至少观察 10 秒，且连续 5 秒无位姿输出后停止，最多额外等待 65 秒。
括号实时率按“墙钟 / bag 时长”定义，越小越接近 1；这不是不限速吞吐倍数。
为保护桌面，系统可用内存低于 1 GiB 或算法采样 RSS 超过 5500 MiB 时停止，不能将部分运行列作全段排名。

LIO/VIO 采用源代码确认单位后的日志累计平均值。对于耦合更新或未单独计时的算法，以“—”表示，
并在附加信息中给出模块/联合计时，绝不把跟踪、优化子步骤冒充完整 LIO/VIO。
**SE3 下表保留的是旧 Python 在线适配器的历史测量，不能代表现有原生 C++ 节点。C++ 版本尚未重新做全段基准。**
当前 SE3 前端使用 rclcpp 接收、独立估计线程、有界缓存和相机时间戳同步；未启用全局后端。
LVI-SAM 六轴姿态适配、针孔模型及各算法外参采用前一节说明；原始 bag 不作修改。
LVI-SAM 的 LIO 数值为 cloud-info 回调平均，配置每 0.15 s 才做一次映射，统计中包含跳过优化的回调，不能当作每次实际优化耗时。
SE3 的联合计时只覆盖 register_frame 调用，在线总表现还受到 Python 消息转换、发布与 Best-Effort 接收缓存的影响；不能当作原始 C++ 前端的纯算法速度。

### hku_campus_seq_00（202.228 s）

| 算法 | LIO 单帧平均耗时 | VIO 单帧平均耗时 | 端到端墙钟（实时率） | 内存峰值 RSS | 内存平均 RSS | 状态 |
| --- | --- | --- | --- | --- | --- | --- |
| FAST-LIVO2 | 19.5 ms | 10.6 ms | 213.4 s（1.06×） | 1.39 GB | 0.95 GB | 回放结束* |
| POINT-LIVO | 32.4 ms | 6.1 ms | 212.9 s（1.05×） | 4.69 GB | 2.53 GB | 回放结束* |
| Instant-LIVO | 12.5 ms | 6.9 ms | 212.8 s（1.05×） | 0.28 GB | 0.24 GB | 回放结束* |
| LVI-SAM | 21.7 ms | — | 212.8 s（1.05×） | 0.54 GB | 0.50 GB | 回放结束* |
| SA-LIVO | — | — | 213.1 s（未完成） | 4.89 GB | 1.73 GB | 未完成：处理积压 |
| PA-LVIO | — | — | 107.7 s（异常） | 5.42 GB | 2.59 GB | 未完成/轨迹异常 |
| SE3-LIVOM | — | — | 218.1 s（异常） | 1.49 GB | 1.22 GB | 异常：疑似轨迹发散 |

*“回放结束”是观察判据，不保证中间无丢帧或全部内部队列已排空。末段覆盖、退出日志和轨迹需结合原始结果检查。

- FAST-LIVO2：观测位姿 2737 条、点云 2675 条，最大相对起点位移 47.7 m。
- POINT-LIVO：观测位姿 2845 条、点云 2754 条，最大相对起点位移 47.7 m。
- Instant-LIVO：观测位姿 2843 条、点云 5602 条，最大相对起点位移 47.6 m。
- LVI-SAM：观测位姿 1009 条、点云 1009 条，处理末段距输入结束 0.33 s，最大相对起点位移 99.8 m。
- SA-LIVO：SA 联合更新（秒），0.330。
- SA-LIVO：SIGINT 收尾时出现 ROS context 异常，保留在日志中。
- SA-LIVO：观测位姿 556 条、点云 527 条，处理末段距输入结束 60.21 s，最大相对起点位移 63.7 m。
- PA-LVIO：PA 图像跟踪（ms），45.607。
- PA-LVIO：观测位姿 148 条、点云 151 条，处理末段距输入结束 136.45 s，最大相对起点位移 33658.3 m。
- SE3-LIVOM：完整在线运行的联合调用平均 48.357 ms（来自此前已生成表格的保留值；后续接收队列复核已取消，不并入本表）。
- SE3-LIVOM：观测位姿 590 条、点云 590 条，处理末段距输入结束 0.12 s，最大相对起点位移 99070.1 m。

![hku_campus_seq_00 七算法对比表](docs/benchmark_all_hku/hku_campus_seq_00/comparison_table.png)

- [FAST-LIVO2 RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/fast/rviz.png)
- [POINT-LIVO RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/point/rviz.png)
- [Instant-LIVO RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/instant/rviz.png)
- [LVI-SAM RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/lvi/rviz.png)
- [SA-LIVO RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/sa/rviz.png)
- [SE3-LIVOM RViz 截图](docs/benchmark_all_hku/hku_campus_seq_00/se3/rviz.png)

### 当前使用方法

终端 1 启动算法，终端 2 播放数据。每次只运行一个算法：

```bash
cd /home/ros/ros_ws/livo_ws
./scripts/run_hku.sh fast       # 可选：point、instant、lvi、sa、pa
```

```bash
cd /home/ros/ros_ws/livo_ws
./scripts/play_hku.sh
```

只看将要执行的命令、不启动节点：

```bash
./scripts/run_hku.sh lvi --dry-run
```

需要自动测量时单独使用以下入口，它会自动启动算法、RViz 和 bag，不要同时手动回放：

```bash
source /opt/ros/humble/setup.bash
python3 scripts/measure_hku.py fast
python3 scripts/summarize_hku.py output/hku_measurements
```

新测量保存在 `output/hku_measurements/<时间戳>_<算法>/`，不覆盖本文历史数据。
汇总表写入 `output/hku_summary/comparison.md` 和 `comparison.csv`，不会自动改写 README。
稳定入口、参数和目录说明见 [scripts/README.md](scripts/README.md)。SE3 在线链路现已改成原生 C++，使用 `./scripts/run_hku.sh se3`；配置和实现见 `src/se3_livo_ros/README.md`。
历史七算法原始记录仍位于 `docs/benchmark_all_hku/hku_campus_seq_00/`，旧临时调度脚本已删除。

<!-- END_SEVEN_ALGORITHM_BENCHMARK -->

## 历史三算法基准（旧协议）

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

## 新增算法 HKU 实测（2026-12-26）

数据集为 R3Live `hku_campus_seq_00`：202.228 s，LiDAR 2022 帧、图像 3034 帧、
IMU 41242 条。主机 i7-10750H / 15.5 GiB RAM / ROS 2 Humble。
本节为一次顺序运行的实测，ROS 测量进程及其子进程共享逻辑 CPU 0、1，优先级 nice 10，
OpenMP / OpenBLAS 设置为 2。SE3 主线程及后创建线程绑定 0、1，但一个预创建的 BLAS 线程保留系统亲和性，故不是严格的全线程 CPU 隔离。没有启动 RViz，图像解压、数据回放及采样器开销不计入算法 RSS；
可视化由实际输出离线绘制。因此与上文“含 RViz、未限制 CPU”的旧基准不直接横比。

| 算法 | 测量模式 | 测量墙钟 / s | 算法 RSS 峰值 / 均值（MiB） | 观测位姿输出数 | 完成情况 |
| --- | --- | ---: | ---: | ---: | --- |
| LVI-SAM | ROS 2，1×回放 | 212.9 | 552 / 501 | 1010 | 全段回放结束 |
| SA-LIVO | ROS 2，1×回放 | 191.3 | 6128 / 1945 | 115 | 未完成：内存保护停止 |
| PA-LVIO（CPU） | ROS 2，1×回放 | 119.0 | 5555 / 2479 | 177 | 未完成：内存保护停止 |
| SE3-LIVOM 前端 | 离线不限速 | 866.9 | 4798 / 2500 | 3033 | 整段读取完成 |

口径与运行状态：

- ROS 模式墙钟自回放进程启动计时，包括回放后至少 10 s 观察时间；连续至少 5 s 无新位姿后停止，
  最多额外等待 65 s。这是固定 1×输入下的运行观测，不是最大离线吞吐能力测试。
  `drained` 是采样器的静默判据，并非各算法内部队列排空的证明。
- SE3 墙钟包含 SQLite/CDR 读取、数据转换、图像解码/去畸变、前端估计与采样；不限速，
  以相机时间分割 LiDAR/IMU epoch，启用视觉更新，未启用全局后端。与 ROS 回放耗时不能直接排序。
- RSS 每 1 s 采样一次，LVI-SAM 合计 8 个算法/转换进程，其他 ROS 算法为单进程；SE3 每 0.5 s
  采样独立 Python/C++ 进程。RSS 合计会重复计算共享页面，不等同于独占物理内存。
- 为保持桌面响应，整机 `MemAvailable < 1 GiB` 或算法 RSS 超过 5500 MiB 即停止。
  `memory_limit` 表示资源保护停止；其墙钟、峰值、均值只覆盖已运行部分，不代表完整序列性能。
- SA/PA 首轮测试遇到另一工作区后台编译，已保留在 `sa_background_load/`、`pa_background_load/`；
  表格采用后续顺序复测。桌面其他应用仍在运行，本结果不是隔离环境下的统计基准。

单帧日志：SA-LIVO 联合更新累计平均 1576.28 ms；LVI-SAM 映射回调累计平均 43.42 ms（累计 2000 次）；PA-LVIO 图像跟踪日志平均 93.34 ms；SE3 `register_frame` 平均 197.92 ms。这些计时覆盖的模块不同，不能视为统一口径的 LIO/VIO 排名。

SE3 离线数据时长/墙钟比为 0.233×，平均 3.50 epoch/s；这是当前两个逻辑 CPU、全分辨率图像及所存配置下的结果。

稳定性：LVI-SAM 本轮记录 5 次 VINS 重启；PA-LVIO 记录 170 次跟踪丢失；SE3 有 3030/3033 个 epoch 返回非零视觉跟踪数。位姿输出数仅是对应话题/接口的观测数，各算法发布频率不同，不等于处理帧数。逐项结果 JSON 还记录最后处理的传感器时间；末段覆盖按距数据结束 2 s 内核验，并不保证中间无丢帧。

数据适配说明：

- HKU bag 的 Livox `timebase` 是设备开机时间，`header.stamp` 是同步后的 Unix 时间。
  LVI-SAM 转换器和 SE3 新入口使用 `header.stamp + offset_time`，避免与 IMU 错开。
- LVI-SAM 的六轴 IMU 姿态由初始重力方向和后续陀螺积分生成，初始 yaw=0，无磁力计绝对航向；
  相机改为针孔模型。SA/PA/SE3 使用工作区 R3Live 标定；PA 采用 CPU 视觉路径。
- SE3 对本 bag 使用只读 SQLite 流式入口：此 bag 的 `metadata.yaml` 将 Livox 类型改成 driver2，
  SQLite `topics.type` 仍为 driver1，直接按消息 ID 读取并按兼容 CDR 布局解码，保证不漏掉雷达消息。
  原始 bag 没有被修改。该入口专用于当前 R3Live 布局，不代表 COMFORT 标定可直接通用。

性能与内存曲线（斜线柱为未完成的部分运行，不能据此认定更快）：

![新增算法性能与内存](docs/benchmark_hku/comparison.png)

实际输出的点云快照和轨迹（各自坐标系、各自比例；未做真值对齐）：

| LVI-SAM | SA-LIVO |
| --- | --- |
| ![LVI-SAM](docs/benchmark_hku/lvi/visualization.png) | ![SA-LIVO](docs/benchmark_hku/sa/visualization.png) |

| PA-LVIO（CPU） | SE3-LIVOM 前端 |
| --- | --- |
| ![PA-LVIO](docs/benchmark_hku/pa/visualization.png) | ![SE3](docs/benchmark_hku/se3/visualization.png) |

点颜色表示 z 高程。点云为每条输出抽样、最多保留最近 500 条输出的快照集合，并非全分辨率完整地图。
轨迹可视化只反映本轮估计；没有真值 ATE/RPE，不能据此得出精度优劣结论。
SA/PA 的可视化位姿发布使用节点时钟，横轴不是传感器数据覆盖率；LVI/SE3 使用传感器时间。

旧限核试验仅保留历史结果，重复的测量、绘图及 README 改写脚本已删除；新测量使用上面的统一入口。

原始结果、逐秒 RSS/CPU、轨迹 CSV、点云 NPZ、配置和环境说明均在 `docs/benchmark_hku/`。
`*.log` 由 Git 忽略，仍保留在本机各算法目录中。

## 安全

- `src/FAST-LIVO2-ROS2/FAST-LIVO2/maviss{,.pub}` 为 SSH 密钥，已在 `.gitignore`
  中排除，**不得提交**；建议从源码树移走。
