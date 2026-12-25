#!/usr/bin/env python3
"""Short, real-bag integration check. Run one algorithm at a time after sourcing ROS.

This checks interfaces, finite output and graceful shutdown, not trajectory accuracy.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('algorithm', choices=['fast', 'point', 'super'])
    parser.add_argument('--bag', default='/home/ros/dataset/UrbanNav/2020-03-14-16-45-35')
    parser.add_argument('--rate', type=float, default=0.25)
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    if args.rate <= 0 or args.duration <= 0:
        parser.error('rate and duration must be positive')
    out = Path(args.output or ('/tmp/urbannav_check_' + args.algorithm + '_' +
                              time.strftime('%Y%m%d_%H%M%S')))
    out.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('urbannav_smoke_observer')
    odom, clouds, images, adapted = [], [], [], []
    node.create_subscription(Odometry,
        '/lio/odom' if args.algorithm == 'super' else '/aft_mapped_to_init',
        odom.append, 100)
    node.create_subscription(PointCloud2,
        '/lio/cloud_world' if args.algorithm == 'super' else '/cloud_registered',
        lambda msg: clouds.append(msg.width), qos_profile_sensor_data)
    node.create_subscription(Image, '/rgb_img',
        lambda msg: images.append((msg.width, msg.height)), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/urbannav/points',
        lambda msg: adapted.append(msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9),
        qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    player = None
    with (out / 'launch.log').open('w') as log, (out / 'bag.log').open('w') as bag_log:
        mapper = subprocess.Popen([
            'ros2', 'launch', 'urbannav_livo', 'run.launch.py',
            'algorithm:=' + args.algorithm, 'rviz:=false', 'output_dir:=' + str(out / 'output')],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 20
            ready = False
            while time.monotonic() < deadline and mapper.poll() is None:
                spin(0.1)
                ready = (node.count_subscribers('/urbannav/points') >= 2 and
                         node.count_subscribers('/urbannav/image') > 0 and
                         node.count_subscribers('/velodyne_points') > 0)
                if ready:
                    break
            assert ready, 'Startup failed; see ' + str(out / 'launch.log')
            spin(1)
            player = subprocess.Popen([
                'ros2', 'bag', 'play', args.bag, '--clock', '100', '--rate', str(args.rate),
                '--read-ahead-queue-size', '100', '--disable-keyboard-controls',
                '--topics', '/velodyne_points', '/imu/data', '/camera/image_color'],
                stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + args.duration / args.rate + 15
            while time.monotonic() < deadline and mapper.poll() is None and player.poll() is None:
                spin(0.1)
                if len(adapted) > 2 and adapted[-1] - adapted[0] >= args.duration:
                    break
            assert mapper.poll() is None, 'Mapper exited during playback'
            assert player.poll() is None, 'Bag exited early; see bag.log'
            os.killpg(player.pid, signal.SIGINT)
            player.wait(timeout=10)
            player = None
            spin(3)
            assert len(odom) > 2 and any(n > 0 for n in clouds), 'Missing odometry/cloud output'
            if args.algorithm != 'super':
                assert images, 'Visual frontend did not publish images'
            assert all(math.isfinite(v) for msg in odom for v in (
                msg.pose.pose.position.x, msg.pose.pose.position.y,
                msg.pose.pose.position.z, msg.pose.pose.orientation.w)), 'Nonfinite pose'
        finally:
            if player is not None and player.poll() is None:
                os.killpg(player.pid, signal.SIGINT)
                player.wait(timeout=10)
            if mapper.poll() is None:
                os.killpg(mapper.pid, signal.SIGINT)
            code = mapper.wait(timeout=30)
            node.destroy_node()
            rclpy.shutdown()
    assert code == 0, 'Launch failed; see launch.log'
    assert 'process has died' not in (out / 'launch.log').read_text(), 'Child process failed'
    result = {'algorithm': args.algorithm, 'rate': args.rate, 'adapted_scans': len(adapted),
              'odom_messages': len(odom), 'cloud_messages': len(clouds),
              'rgb_debug_images': len(images), 'clean_shutdown': True}
    if args.algorithm == 'super':
        completion = json.loads((out / 'output/recording_complete.json').read_text())
        assert completion['complete'] and completion['colored_points'] > 0
        frames = list(csv.DictReader((out / 'output/runtime_frames.csv').open()))
        result['visual_updates_applied'] = sum(int(r['applied']) for r in frames)
        assert result['visual_updates_applied'] > 0, 'No visual update was applied'
        result['colored_points'] = completion['colored_points']
    (out / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    print('Evidence:', out)


if __name__ == '__main__':
    main()
