#!/usr/bin/env bash
# Play the first HKU dataset at normal speed.
set -eo pipefail
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "Usage: $0 [bag_directory] [ros2 bag play options...]"
    exit 0
fi
source "$(dirname "$0")/lib/ros_env.sh"
bag="${1:-/home/ros/dataset/R3Live/hku_campus_seq_00}"
if [[ $# -gt 0 ]]; then shift; fi
exec ros2 bag play "$bag" --rate 1 "$@"
