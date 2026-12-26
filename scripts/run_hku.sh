#!/usr/bin/env bash
# Start ONE algorithm and RViz. Play the bag in a second terminal.
set -eo pipefail
usage() {
    echo "Usage: $0 {fast|point|instant|lvi|sa|pa|se3} [--dry-run]"
    echo "Start the algorithm only. Then run ./scripts/play_hku.sh separately."
}
if [[ $# == 0 || $1 == --help || $1 == -h ]]; then usage; exit 0; fi
if [[ $# -gt 2 || ( $# -eq 2 && $2 != --dry-run ) ]]; then usage; exit 2; fi
algorithm="$1"
dry_run=false
if [[ ${2:-} == --dry-run ]]; then dry_run=true; fi
case "$algorithm" in fast|point|instant|lvi|sa|pa|se3) ;; *) usage; exit 2 ;; esac
source "$(dirname "$0")/lib/ros_env.sh"
cd "$WORKSPACE"
config="$WORKSPACE/config/hku"
children=()
cleanup() {
    trap - EXIT INT TERM
    for pid in "${children[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    for attempt in {1..8}; do
        alive=false
        for pid in "${children[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then alive=true; fi
        done
        if ! "$alive"; then break; fi
        sleep 1
    done
    for pid in "${children[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM
start() {
    printf '+ '; printf '%q ' "$@"; printf '\n'
    if ! "$dry_run"; then setsid "$@" & children+=("$!"); fi
}
republish() {
    start ros2 run image_transport republish compressed raw --ros-args \
        -r in/compressed:=/camera/image_color/compressed -r out:=/camera/image_raw
}
case "$algorithm" in
    fast)
        start ros2 launch fast_livo mapping_avia_r3live.launch.py use_rviz:=True
        ;;
    point)
        start ros2 launch point_livo mapping_avia_r3live.launch.py
        ;;
    instant)
        start ros2 launch instant_livo mapping_avia_r3live.launch.py
        ;;
    lvi)
        republish
        start python3 scripts/lib/hku_imu_adapter.py
        start ros2 run lvi_sam lvi_sam_livox_converter
        start ros2 launch lvi_sam run.launch.py \
            "config_lidar:=$config/lvi_lidar.yaml" "config_camera:=$config/lvi_camera.yaml"
        start ros2 run rviz2 rviz2 -d "$config/lvi.rviz"
        ;;
    sa)
        republish
        start ros2 launch sa_livo mapping_avia.launch.py \
            "avia_params_file:=$config/sa.yaml" \
            "camera_params_file:=$WORKSPACE/src/FAST-LIVO2-ROS2/FAST-LIVO2/config/camera_R3LIVE.yaml" \
            use_rviz:=false
        start ros2 run rviz2 rviz2 -d "$config/sa.rviz"
        ;;
    pa)
        if ! "$dry_run"; then mkdir -p output/pa_lvio; fi
        start ros2 launch pa_lvio mapping.launch.py "config:=$config/pa.yaml"
        start ros2 run rviz2 rviz2 -d "$config/pa.rviz"
        ;;
    se3)
        echo "SE3 native C++ frontend: fixed 0.5 m downsampling."
        republish
        start ros2 launch se3_livo_ros mapping_avia_r3live.launch.xml
        start ros2 run rviz2 rviz2 -d "$config/se3.rviz"
        ;;
esac
if ! "$dry_run"; then wait -n "${children[@]}"; fi
