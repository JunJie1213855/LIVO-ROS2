# 脚本入口

从工作区根目录执行。默认数据为 `/home/ros/dataset/R3Live/hku_campus_seq_00`。

| 文件 | 用途 | 示例 |
| --- | --- | --- |
| `run_hku.sh` | 仅启动一个算法和 RViz | `./scripts/run_hku.sh fast` |
| `play_hku.sh` | 仅以 1× 播放 bag | `./scripts/play_hku.sh` |
| `measure_hku.py` | 自动启动、播放、采样一次；不改 README | `python3 scripts/measure_hku.py fast` |
| `summarize_hku.py` | 从结果生成 Markdown / CSV 表格 | `python3 scripts/summarize_hku.py output/hku_measurements` |
| `build_humble_sequential.sh` | ROS 包逐个构建，每包最多两个编译任务 | `./scripts/build_humble_sequential.sh lvi_sam sa_livo pa_lvio` |

## 手动运行

终端 1：

```bash
./scripts/run_hku.sh fast
```

终端 2：

```bash
./scripts/play_hku.sh
```

`fast` 可替换为 `point`、`instant`、`lvi`、`sa`、`pa`、`se3`。运行入口中的 case 分支直接列出各自命令。
`--dry-run` 只打印命令。Ctrl+C 会关闭该入口启动的节点；不会通过进程名称批量杀其他任务。
需要桌面显示环境时使用当前终端的 DISPLAY/XAUTHORITY，不再硬编码某次登录的认证文件。

## 单次测量

```bash
source /opt/ros/humble/setup.bash
python3 scripts/measure_hku.py fast
```

不要同时手动启动算法或播放 bag。默认每秒采样，回放后观察 10 秒。
新目录包含 `algorithm.log`、`bag.log`、`resources.csv`、`result.json`。
已有输出目录会报错，避免覆盖原始记录。可用 `--bag`、`--output`、`--settle` 指定参数。
RSS 排除 RViz、播放和解压节点；系统可用内存低于 1 GiB 或算法 RSS 超过 5500 MiB 时停止。
回放完成不等于处理完成或轨迹正确，仍须检查原始日志和末段覆盖；汇总脚本保留原始状态。

## 配置与内部文件

- `config/hku/`：SA、PA、LVI 的 YAML 与 RViz 配置，直接编辑即可。
- `lib/ros_env.sh`：加载本机 ROS / Livox / 工作区环境。
- `lib/hku_imu_adapter.py`：LVI 六轴姿态适配，初始 yaw=0，不能提供磁力计航向。

测量工具不再生成配置、截取桌面或自动改写 README，也没有隐藏的暂停文件、后台批量调度或自动切换第二个数据集。
历史结果仍保留在 `docs/`；旧试验脚本已经删除。

## SE3 原生 C++

```bash
./scripts/build_humble_sequential.sh se3_livo_ros
./scripts/run_hku.sh se3
# 另一终端：
./scripts/play_hku.sh
```

直接启动节点也可用 `ros2 launch se3_livo_ros mapping_avia_r3live.launch.xml`。
数据接收、同步、点云转换、图像解码/去畸变、估计、位姿/点云/轨迹/TF 发布全部在 C++ 中完成。
配置位于 `src/se3_livo_ros/config/r3live.yaml`；不需要 SE3 Python 虚拟环境或 pybind11。
