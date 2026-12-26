#!/usr/bin/env python3
"""Measure one HKU run. No configuration generation or README rewriting."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import psutil
import yaml

WORKSPACE = Path(__file__).resolve().parents[1]
ALGORITHMS = ('fast', 'point', 'instant', 'lvi', 'sa', 'pa', 'se3')
# These processes are required for running/displaying data, not algorithm RSS.
EXCLUDED = {'bash', 'ros2', 'rviz2', 'republish', 'hku_imu_adapter.py'}


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('algorithm', choices=ALGORITHMS)
    parser.add_argument('--bag', type=Path, default=Path('/home/ros/dataset/R3Live/hku_campus_seq_00'))
    parser.add_argument('--output', type=Path, help='New output directory; existing results are never overwritten')
    parser.add_argument('--settle', type=float, default=10, help='Observation time after playback, seconds')
    parser.add_argument('--max-rss-mib', type=float, default=5500)
    args = parser.parse_args()
    if args.settle < 0 or args.max_rss_mib <= 0:
        parser.error('--settle must be nonnegative and --max-rss-mib must be positive')
    return args


def start(command, log):
    return subprocess.Popen(command, cwd=WORKSPACE, stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def resources(root_pid):
    rss = 0
    cpu = 0
    try:
        processes = psutil.Process(root_pid).children(recursive=True)
    except psutil.Error:
        return rss, cpu
    for process in processes:
        try:
            if process.name() in EXCLUDED:
                continue
            if any('hku_imu_adapter.py' in word for word in process.cmdline()):
                continue
            rss += process.memory_info().rss
            times = process.cpu_times()
            cpu += times.user + times.system
        except psutil.Error:
            continue
    return rss / 1024**2, cpu


def main():
    args = arguments()
    metadata = yaml.safe_load((args.bag / 'metadata.yaml').read_text())
    duration = metadata['rosbag2_bagfile_information']['duration']['nanoseconds'] / 1e9
    timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    output = args.output or WORKSPACE / 'output/hku_measurements' / f'{timestamp}_{args.algorithm}'
    output.mkdir(parents=True, exist_ok=False)
    algorithm = playback = None
    samples = []
    reason = 'timeout'
    print(f'Results: {output}', flush=True)
    with (output / 'algorithm.log').open('w') as algorithm_log, \
            (output / 'bag.log').open('w') as bag_log, \
            (output / 'resources.csv').open('w') as resource_log:
        writer = csv.writer(resource_log)
        writer.writerow(['wall_s', 'rss_mib', 'cpu_s', 'system_available_mib'])
        try:
            algorithm = start(['bash', 'scripts/run_hku.sh', args.algorithm], algorithm_log)
            time.sleep(3)
            if algorithm.poll() is not None:
                raise RuntimeError('Algorithm launch failed; see algorithm.log')
            playback = start(['bash', 'scripts/play_hku.sh', str(args.bag)], bag_log)
            begin = time.monotonic()
            playback_end = None
            while time.monotonic() - begin < duration + 65:
                now = time.monotonic()
                rss, cpu = resources(algorithm.pid)
                available = psutil.virtual_memory().available / 1024**2
                sample = [now - begin, rss, cpu, available]
                samples.append(sample)
                writer.writerow(sample)
                resource_log.flush()
                print(f'{sample[0]:6.1f} s  RSS {rss:7.1f} MiB', flush=True)
                if available < 1024 or rss > args.max_rss_mib:
                    reason = 'memory_limit'
                    break
                if algorithm.poll() is not None:
                    reason = 'algorithm_exit'
                    break
                if playback.poll() is not None:
                    if playback.returncode != 0:
                        reason = 'playback_failed'
                        break
                    playback_end = playback_end or now
                    if now - playback_end >= args.settle:
                        reason = 'playback_finished_check_processing_coverage'
                        break
                time.sleep(1)
            result = {
                'algorithm': args.algorithm,
                'bag': str(args.bag),
                'wall_s': time.monotonic() - begin,
                'requested_duration': duration,
                'peak_rss_mib': max(row[1] for row in samples),
                'mean_rss_mib': sum(row[1] for row in samples) / len(samples),
                'end_reason': reason,
                'note': 'Playback completion is not proof of processing completion or trajectory accuracy.',
            }
            (output / 'result.json').write_text(json.dumps(result, indent=2))
        finally:
            stop(playback)
            stop(algorithm)


if __name__ == '__main__':
    main()
