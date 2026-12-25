# UrbanNav：FAST-LIVO2 / POINT-LIVO / Super-LIVO B

这里的入口针对本机的 **UrbanNav-HK-Data20200314**：

```text
/home/ros/dataset/UrbanNav/2020-03-14-16-45-35
```

这是一个约 300.75 秒的 ROS 2 SQLite bag，包含：

| 输入 | 内容 |
| --- | --- |
| `/velodyne_points` | 32 线点云，约 10 Hz，x/y/z/intensity/ring |
| `/imu/data` | 约 200 Hz，角速度 rad/s、加速度 m/s² |
| `/camera/image_color` | 1920×1200 BGR8，约 10 Hz |

`Tokyo_Data` 下面的现有文件是 GNSS/IMU 资料，不是这三个 LIVO 算法可直接输入的相机+点云 bag。

## 已经准备的共同输入

`urbannav_adapter.py` 将原始点云发布到 `/urbannav/points`：

- 原 bag 没有逐点时间，适配器按每条 ring 的顺时针扫描角度、标称 0.1 秒扫描周期**估算**点时间，并按时间排列点。
- 保留原点数、XYZ、强度、ring 和 header，不用未声明的 padding 冒充硬件时间。
- 同时输出 `t`（uint32，微秒，FAST-LIVO2 使用）和 `time`（float32，秒，POINT-LIVO / Super-LIO 使用）。两个字段表达同一份估算值。
- 适配器把图像缩到 960×600，发布 `/urbannav/image`；三套配置均使用相应减半的内参。
- IMU 直接使用 `/imu/data`，不改量纲或时间戳。

相机内外参来自[官方该序列目录](https://github.com/IPNL-POLYU/UrbanNavDataset/tree/master/UrbanNav-HK-Data20200314)。原文件保存在 `calibration/`，坐标变换推导和来源限制见 [calibration/SOURCES.md](calibration/SOURCES.md)。官方 `body_T_LiDAR` 是单位阵，外参文件头又标记为 20190428，故这里使用的是发布方提供的名义标定，并未重新标定或验证精度。

**这些配置用于跑通和对照，不代表恢复了精确硬件点时间，也不代表已完成精度评估。**

## 最短启动方式

终端 1：

```bash
cd /home/ros/ros_ws/livo_ws
bash src/urbannav_livo/scripts/run_urbannav.sh point
# 替换 point 为 fast 或 super，分别运行 FAST-LIVO2 / Super-LIVO B。
```

终端 2：

```bash
cd /home/ros/ros_ws/livo_ws
bash src/urbannav_livo/scripts/play_urbannav.sh
```

两个脚本自动加载所需环境，默认 `ROS_DOMAIN_ID=82`，也尊重显式设置的域 ID。
换算法前先停止两个终端，再换名重跑。下面是等价的手动命令。

## 可视化

`run_urbannav.sh point`（或 `fast` / `super`）现在默认同时打开 RViz2，显示点云、轨迹、位姿箭头、TF 和相机图像。

**只打开窗口不会产生数据。必须同时运行 `play_urbannav.sh`；否则相机显示 `No Image`、地图只有网格。**

算法已经在运行时，单独打开窗口，不重启算法：

```bash
bash /home/ros/ros_ws/livo_ws/src/urbannav_livo/scripts/view_urbannav.sh point
# 同样可换成 fast / super；ROS_DOMAIN_ID 必须与算法和播放器一致。
```

| 算法 | Fixed Frame | 点云 | 轨迹 |
| --- | --- | --- | --- |
| FAST-LIVO2 / POINT-LIVO | `camera_init` | `/cloud_registered`，RGB | `/path` |
| Super-LIVO B | `world` | `/lio/cloud_world`，Intensity | `/lio/path` |

Super 的点云发布是 best-effort，可视化已配置相同 QoS；相机窗口统一订阅 `/urbannav/image`。
Super B 在线话题显示强度点云，其彩色地图由算法正常退出时写入 PCD。

窗口里的 `Local map (20 s history)` 累积最近 20 秒数据的点云，可按需调整 `Decay Time`。
鼠标左键旋转、中键平移、滚轮缩放。没有点云时先确认 bag 正在播放、固定坐标系正确；
Super 处于近静止时可能暂不发布新的 Path 点，可先看 Pose arrows。

不需要窗口时：

```bash
bash src/urbannav_livo/scripts/run_urbannav.sh point rviz:=false
```

## 手动启动：每次只运行一个算法

两个终端都先执行：

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source /home/ros/ros_ws/livo_ws/install/setup.bash
export ROS_DOMAIN_ID=82
```

终端 1，三选一：

```bash
# FAST-LIVO2
ros2 launch urbannav_livo run.launch.py algorithm:=fast

# POINT-LIVO
ros2 launch urbannav_livo run.launch.py algorithm:=point

# Super-LIVO，使用仓库内 B 方案，不是纯 Super-LIO
ros2 launch urbannav_livo run.launch.py algorithm:=super
```

终端 2，等算法启动完成后回放：

```bash
ros2 bag play /home/ros/dataset/UrbanNav/2020-03-14-16-45-35 \
  --clock 100 --rate 0.25 --read-ahead-queue-size 100 \
  --topics /velodyne_points /imu/data /camera/image_color
```

先使用 0.25 倍速；确认没有持续队列积压/掉帧，再尝试提高速度。每次换算法前，先停止 bag，再对算法终端 Ctrl-C，随后从头回放。不要把三个算法同时放到同一组话题上运行。

只回放三个必需话题，不需要安装 NovAtel 自定义消息。所有节点已启用 `use_sim_time`。不要再套用 Retail/Mid360 的 launch，否则传感器模型和标定不匹配。

查看运行输出：

```bash
# FAST / POINT
ros2 topic hz /aft_mapped_to_init
ros2 topic hz /cloud_registered

# Super-LIVO B
ros2 topic hz /lio/odom
```

POINT/Super 每次默认使用新的 `~/.ros/urbannav/<算法>_<时间>/` 输出目录，可用 `output_dir:=/绝对路径` 指定。Super B 会在正常退出时写入轨迹和地图；FAST 使用其自身源码目录下的 `Log/` 输出习惯。FAST/POINT 默认关闭 PCD 保存，避免短验证之外持续堆积大地图；可在对应 config 修改。不要用 `kill -9` 结束需要落盘的算法。

## 重新编译

本机已有 FAST-LIVO2 和迁移后的 POINT-LIVO。本轮还修正了 FAST-LIVO2 的 x86 构建选项：去掉 `-march=native`，保留 `-mtune=native`。原因是 AVX 会改变 Eigen 分配/释放 ABI，与系统二进制 PCL 不匹配，实际表现为退出时释放点云崩溃。该问题可用独立的 VoxelGrid 小程序复现；已在 FAST-LIVO2 的 mapper 测试中补充覆盖。

重新编译 FAST-LIVO2：

```bash
cd /home/ros/ros_ws/livo_ws
mkdir -p src/FAST-LIVO2-ROS2/FAST-LIVO2/Log/result
MAKEFLAGS=-j1 colcon build --base-paths src/FAST-LIVO2-ROS2/FAST-LIVO2 \
  --packages-select fast_livo --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF -DSophus_DIR="$PWD/Sophus-legacy/build"
```

只重编此入口：

```bash
cd /home/ros/ros_ws/livo_ws
colcon build --base-paths src/urbannav_livo --packages-select urbannav_livo
```

Super-LIVO B 必须使用配套子模块，不能替换成 `third_party/paper_ports/superlio` 快照：后者缺少 B 方案需要的重力回滚接口。

```bash
cd /home/ros/ros_ws/livo_ws/src/Super-LIVO
git submodule update --init --recursive third_party/Super-LIO
cd /home/ros/ros_ws/livo_ws

MAKEFLAGS=-j2 colcon --log-base log_super_native build \
  --build-base build_super_native --install-base install \
  --base-paths src/Super-LIVO/third_party/Super-LIO/src/basic \
               src/Super-LIVO/third_party/Super-LIO/src/super_lio \
               src/Super-LIVO/solution_b/super_livo_visual_b \
  --packages-select basic super_lio super_livo_visual_b \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

限制 `--base-paths` 可避开研究仓库里的同名 `fast_livo` / `super_lio` 包。由于本工作区已存在从历史快照生成的 `build/super_lio`，配套子模块使用独立的 `build_super_native` 构建目录，安装目录仍为当前工作区的 `install/`。

## 测试

```bash
python3 -m unittest discover \
  -s /home/ros/ros_ws/livo_ws/src/urbannav_livo/test -v
```

覆盖原始点/字段/header 保留、时间单位一致、ring 31、拒绝覆盖已有硬件时间。实际 bag 短片段验证结果见 [VALIDATION.md](VALIDATION.md)。
