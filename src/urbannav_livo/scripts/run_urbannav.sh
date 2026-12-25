#!/usr/bin/env bash
set -eo pipefail
script_dir=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
workspace=$(cd "$script_dir/../../.." && pwd)
algorithm=${1:-point}
if [[ "$algorithm" != fast && "$algorithm" != point && "$algorithm" != super ]]; then
  echo 'Usage: run_urbannav.sh [fast|point|super] [launch arguments...]' >&2
  exit 2
fi
if (( $# )); then shift; fi
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-82}
echo "UrbanNav $algorithm; ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "请在另一终端启动数据回放：bash $script_dir/play_urbannav.sh"
exec ros2 launch urbannav_livo run.launch.py "algorithm:=$algorithm" "$@"
