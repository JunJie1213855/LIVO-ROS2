#!/usr/bin/env bash
# Prepare the same runtime output layout as the ROS 2 node, without deleting data.
set -euo pipefail
point_livo_output="${1:-${HOME}/.ros/point_livo}"
mkdir -p -- "$point_livo_output/Log/Colmap/images" \
  "$point_livo_output/Log/Colmap/sparse/0"
