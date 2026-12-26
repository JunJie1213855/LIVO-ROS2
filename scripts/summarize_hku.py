#!/usr/bin/env python3
"""Read saved results and produce a Markdown/CSV table; never edit README."""
import argparse
import csv
import json
from pathlib import Path
import re

NAMES = {'fast': 'FAST-LIVO2', 'point': 'POINT-LIVO', 'instant': 'Instant-LIVO',
         'lvi': 'LVI-SAM', 'sa': 'SA-LIVO', 'pa': 'PA-LVIO', 'se3': 'SE3-LIVOM'}
HEADERS = ['算法', 'LIO 平均耗时', 'VIO 平均耗时', '墙钟', '峰值 RSS', '平均 RSS', '状态/待核验']


def average(log, title):
    values = re.findall(re.escape(title) + r'.*?Average Total Time\s*\|\s*([0-9.]+)', log, re.S)
    return f'{float(values[-1]) * 1000:.1f} ms' if values else '—'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path, help='Parent directory containing run directories')
    parser.add_argument('--output', type=Path, default=Path('output/hku_summary'))
    args = parser.parse_args()
    rows = []
    for file in sorted(args.results.glob('*/result.json')):
        result = json.loads(file.read_text())
        key = result['algorithm']
        log = '\n'.join(path.read_text(errors='replace') for path in file.parent.glob('*.log'))
        log = re.sub(r'\x1b\[[0-9;]*m', '', log)
        lio = vio = '—'
        if key in ('fast', 'point', 'instant'):
            lio = average(log, 'LIO Mapping Time')
            vio = average(log, 'VIO Time')
        elif key == 'lvi':
            values = re.findall(r'LIO scan avg ([0-9.]+) ms', log)
            if values:
                lio = f'{values[-1]} ms（回调，含跳帧）'
        status = result.get('status', result['end_reason'])
        if status == 'drained' or status == 'playback_finished_check_processing_coverage':
            status = '回放结束，处理/轨迹待核验'
        elif status == 'memory_limit':
            status = '未完成：内存保护停止'
        rows.append([NAMES.get(key, key), lio, vio, f"{result['wall_s']:.1f} s",
                     f"{result['peak_rss_mib'] / 1024:.2f} GiB",
                     f"{result['mean_rss_mib'] / 1024:.2f} GiB", status])
    if not rows:
        parser.error('No */result.json found')
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / 'comparison.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADERS)
        writer.writerows(rows)
    markdown = '| ' + ' | '.join(HEADERS) + ' |\n'
    markdown += '| ' + ' | '.join(['---'] * len(HEADERS)) + ' |\n'
    markdown += '\n'.join('| ' + ' | '.join(row) + ' |' for row in rows)
    markdown += '\n\n— 表示没有可比的独立计时。回放结束不等于处理完成；请检查轨迹、末段覆盖和错误日志。\n'
    (args.output / 'comparison.md').write_text(markdown)
    print(markdown)


if __name__ == '__main__':
    main()
