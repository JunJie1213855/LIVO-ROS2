# ROS 2 Humble 移植与编译记录

日期：2026-12-26。按 LVI-SAM → SA-LIVO → PA-LVIO → SE3 顺序完成构建。
所有构建均限制两个编译任务，colcon 使用 sequential executor、一个 package worker。
构建脚本以 nice 10 降低优先级，SE3 的构建和测试还限制 OpenMP / OpenBLAS 为两线程。

| 项目 | 结果 | 本轮修正与验证 |
| --- | --- | --- |
| LVI-SAM | 编译、安装成功，8 个可执行程序 | 删除不存在的 rviz/ 安装源；动态库依赖解析通过 |
| SA-LIVO | 编译、安装成功 | 与 vikit 统一使用工作区旧版 Sophus；修正混用的模板类型、类型别名及方法；补全 rosbag2 等依赖；2/2 C++ 测试通过；动态库依赖解析通过 |
| PA-LVIO | ROS 2 移植后编译、安装成功 | ament、rclcpp、ROS 2 消息/发布器、Livox driver2、rosbag2 直读、Python launch；CPU 视觉路径和 Ceres 2.0 兼容层；动态库解析、launch 参数加载、错误配置退出检查通过 |
| SE3 | 独立 C++ 核心与 Python 绑定编译、安装成功 | AnyReader 同时支持 ROS 1/ROS 2 bag；Sophus target 检查修正；11/11 Python 测试、3/3 C++ 视觉检查通过；两个 CLI 的帮助入口可用 |

## 复用命令

在工作区根目录运行：

```bash
scripts/build_humble_sequential.sh lvi_sam sa_livo pa_lvio
scripts/build_humble_sequential.sh se3_livo_ros
```

脚本逐包构建，出错即停止。Humble 构建脚本直接调用 Snap 内的 CMake 二进制，
避开当前环境中不能启动的 snap-confine；先加载独立的 Livox 驱动工作区和共用 vikit。
PA-LVIO 还固定当前主机上匹配的 Eigen、Abseil、oneTBB 配置路径，换机器需更新。

SE3 原 Python 虚拟环境已删除，现使用原生 C++ 节点：

```bash
scripts/run_hku.sh se3
```

当前原生 SE3 包使用 R3Live HKU 标定和话题，通过 ros2 bag play 在线运行；不再提供原 Python 离线脚本入口。

## 验证边界

本轮完成编译、安装、依赖和所列测试，没有回放完整真实数据集或验证轨迹精度。
PA-LVIO 使用 CPU 光流，与原 CUDA 路径不保证数值一致；原 CUDA 路径保留但本轮未编译验证。
当前 OpenCV 依赖旧版 `libtbb.so.2`，PA-LVIO 使用 `libtbb.so.12`，链接器有共存警告；
错误配置启动退出检查通过，正常数据处理下的稳定性仍需进一步运行验证。

最终构建日志保存在 `log/humble_port/`。详细用法见：

- `src/PA-LVIO/ROS2_HUMBLE.md`
- `src/se3-livom-comfort/ROS2_OFFLINE.md`

## SE3 在线链路后续更新

先前 Python 构建/离线脚本已移除，旧命令仅属历史记录，现用：

```bash
scripts/build_humble_sequential.sh se3_livo_ros
scripts/run_hku.sh se3
```

新节点直接链接 C++ core/visual/pipeline，不再使用 pybind11 或 `build/se3_venv`。
