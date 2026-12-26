# ROS 2 Humble port

Build from the workspace root with `scripts/build_humble_sequential.sh pa_lvio`.
The helper processes one package at a time and limits compilation to two jobs.

Run online:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source install/setup.bash
ros2 launch pa_lvio mapping.launch.py config:=/absolute/path/to/config.yaml
```

Direct ROS 2 bag reading:

```bash
ros2 launch pa_lvio mapping.launch.py config:=/absolute/path/to/config.yaml \
  is_read_bag:=true bagfile:=/absolute/path/to/ros2_bag
```

The algorithm YAML is the upstream PA-LVIO schema, not a ROS parameter YAML.
Set dataset-specific topics, sensor models, extrinsics and output paths before running.
ROS 1 `.bag` files require conversion before using the direct reader.
Sensor subscriptions use SensorDataQoS and a single-threaded executor to preserve
ordered access to the algorithm's existing buffers. Visualization uses the node
clock, including `use_sim_time` when explicitly enabled. Direct bag mode does not
publish `/clock`; leave `use_sim_time` false unless an external clock is provided.

Humble's system OpenCV is supported through CPU CLAHE, corner detection and LK
flow. The original CUDA code is retained behind `-DPA_LVIO_USE_CUDA=ON`, requiring
an OpenCV build with CUDA modules. CPU and GPU feature tracking need not produce
identical trajectories. Ceres 2.0 uses LocalParameterization with the upstream
Plus and PlusJacobian; Ceres 2.1+ uses the original Manifold interface.

This host has multiple CMake package registries. The workspace helper explicitly
selects system Eigen, the installed modern Abseil (with `absl::log`), and the
`/usr/local` oneTBB library matching `/usr/local/include/oneapi/tbb`. These paths
are environment-specific; update the helper when moving the workspace.
