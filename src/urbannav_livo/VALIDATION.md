# UrbanNav 三算法短片段验证

日期：2026-12-24；Ubuntu 22.04 / ROS 2 Humble。

输入：本机 `2020-03-14-16-45-35` ROS 2 bag 的开头约 10 秒，0.5 倍回放。
所有测试串行运行；每个测试在独立 ROS_DOMAIN_ID 中启动，结束后清理节点与播放器。
原始 bag 只读，未改写。

| 算法 | 接收到的适配扫描 | 观测到的里程计 | 点云消息 | RGB 调试图像 | SIGINT 正常退出 |
| --- | ---: | ---: | ---: | ---: | --- |
| FAST-LIVO2 | 99 | 94 | 94 | 93 | 是 |
| POINT-LIVO | 100 | 93 | 93 | 93 | 是 |
| Super-LIVO B | 97 | 80 | 77 | 不发布该调试话题 | 是 |

计数来自外部 ROS 2 订阅者，会受初始化、DDS 投递和停止时机影响，不能据此比较吞吐或精度。
Super B 自身记录了 82 行轨迹、56 次实际视觉更新，正常完成地图落盘，其中
974,698 个点获得图像颜色。其点云输出为 best-effort；验证订阅使用对应 QoS。

逐算法摘要保存在 [validation/](validation/)。完整运行日志/短测试产物位于：

- `/tmp/urbannav_fast_final`
- `/tmp/urbannav_smoke_point`
- `/tmp/urbannav_smoke_super`

这些临时目录可能在重启后清理。新建的 `test/smoke_bag.py` 可以重复进行短片段检查：

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source /home/ros/ros_ws/livo_ws/install/setup.bash
export ROS_DOMAIN_ID=183
export ROS_LOCALHOST_ONLY=1
python3 /home/ros/ros_ws/livo_ws/src/urbannav_livo/test/smoke_bag.py fast
# 分别换成 point / super；默认 0.25 倍速、约 10 秒数据，并检查正常退出。
```

## 构建与回归

- 统一输入适配器：3 个单元测试通过；额外读取实际 bag 前 5 帧验证点数、header、时间范围和单位。
- POINT-LIVO：6 个既有 ROS 2 迁移测试通过。
- FAST-LIVO2：20 个视觉/mapper 测试通过，包含新增的系统 PCL 点云释放回归。
- Super-LIVO B：使用项目固定提交 `4b7e7b0` 的配套 Super-LIO 子模块编译；
  不使用缺少重力回滚重载的 paper_ports 历史快照。
- YAML、manifest、launch 参数发现和辅助脚本语法检查通过。

## 本次发现并修复的 FAST-LIVO2 构建问题

原 x86 编译参数包含 `-march=native`。这台机器会因此启用 AVX，令 Eigen
选择不同的 aligned malloc/free 实现，和发行版二进制 PCL 的实现不一致。
实际在退出释放 `pcl::PointCloud<pcl::PointXYZINormal>` 时出现 SIGSEGV。
GDB 将崩溃定位到 `LIVMapper` 析构时的点云释放；独立 VoxelGrid 小程序在
`-march=native` 下返回 -11，去掉该参数则返回 0。

已去掉 x86 的 `-march=native`，保留 `-O3 -mtune=native -funroll-loops`，
不改估计器更新公式。新增 `SystemPclFilterOutputCanBeDestroyed` 测试验证从
系统 PCL 库分配、在本程序释放的点云。修改后测试和实际 bag 退出均通过。

## 边界

这是运行链路验证，并非完整序列评测：未跑完整 300 秒、未计算 ATE/RPE，开头还处于
近静止段。0.5 倍回放时 Super 的时序守卫曾跳过部分帧，故面向日常使用的脚本默认
0.25 倍速；没有放宽守卫来强行通过。点云没有原始逐点时间，统一估计不能替代硬件
时间；官方发布的名义外参及其文件头日期差异见 [calibration/SOURCES.md](calibration/SOURCES.md)。


## RViz2 可视化补充验证

已增加默认可选 RViz2 启动（`rviz:=false` 可关闭）以及仅连接运行中算法的独立入口。
FAST/POINT 采用 `camera_init`、RGB 点云和 `/path`；Super B 采用 `world`、
强度点云和 `/lio/path`。两套配置都包含位姿箭头、TF 和 `/urbannav/image` 图像窗口，
点云历史默认保留 20 秒。

- 已在当前桌面打开 POINT 的 RViz2，连接运行中的 ROS_DOMAIN_ID=82。
- 已通过 ROS 图验证 RViz 实际订阅点云、轨迹、位姿和相机输入，而非仅检查 YAML。
- Super 配置在独立虚拟显示中加载成功，实际订阅正确话题，点云采用 best-effort QoS。
- 虚拟显示中的发行版 RViz 在 SIGINT 退出时触发 Qt/pthread mutex 断言，单次与重复信号均曾复现；
  此处不声称该退出检查通过。临时 viewer 和虚拟显示已结束，没有修改系统 RViz。
- 当前桌面 viewer 保持运行，没有对用户原有的算法进程发送退出信号。

用户现场空白画面的检查确认：当时没有 rosbag 播放器，原始点云与相机话题都没有发布者。
随后已在桌面独立终端启动 0.25 倍回放；实时检查收到 13 帧原始点云、15 帧原图、
12 帧适配点云、15 帧缩放图，以及 8 帧已配准点云和里程计。最近一帧配准点云
含 4234 点，frame_id=camera_init，与 RViz 固定坐标系匹配。计数为短检查窗口，
回放继续进行中。
