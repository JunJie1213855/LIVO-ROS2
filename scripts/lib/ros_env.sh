# Shared ROS environment. Source this file from a script, not from a login shell.
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
for package in vikit_common vikit_ros fast_livo point_livo instant_livo lvi_sam sa_livo pa_lvio se3_livo_ros; do
    setup="$WORKSPACE/install/$package/share/$package/local_setup.bash"
    if [[ -f "$setup" ]]; then source "$setup"; fi
done
