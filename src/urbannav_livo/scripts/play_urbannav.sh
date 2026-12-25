#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-82}
rate=${1:-0.25}
echo "UrbanNav playback at $rate; ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
exec ros2 bag play /home/ros/dataset/UrbanNav/2020-03-14-16-45-35 \
  --clock 100 --rate "$rate" --read-ahead-queue-size 100 \
  --topics /velodyne_points /imu/data /camera/image_color
