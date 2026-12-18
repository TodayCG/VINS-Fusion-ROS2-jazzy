#!/usr/bin/env python3
"""Check an explicitly stationary interval using only the VINS text log."""
import argparse
from itertools import combinations
import math
import re
import statistics
import time
from pathlib import Path


POSE = re.compile(r'^time: ([^,]+), t: (\S+) (\S+) (\S+) q:')
SOLVE = re.compile(r'\[INFO\] \[([\d.]+)\].*solver costs:')


def read_poses(lines):
    poses = []
    initialized = False
    solve = None
    for line in lines:
        if line.startswith('VINS_SCALE ') and 'state=HOLD' in line:
            raise ValueError(line.strip())
        if 'Initialization finish!' in line or 'system reboot!' in line:
            initialized = 'Initialization finish!' in line
            poses.clear()
            solve = None
        if not initialized:
            continue
        match = SOLVE.search(line)
        if match:
            solve = float(match[1])
        match = POSE.match(line)
        if match:
            stamp, *xyz = map(float, match.groups())
            if not all(map(math.isfinite, (stamp, *xyz))):
                raise ValueError('存在非有限位姿')
            if poses and stamp <= poses[-1][0]:
                raise ValueError('位姿时间戳未递增')
            poses.append((stamp, xyz, solve))
            solve = None
    return poses


def check(poses, seconds, drift_mm, gap_ms, age_ms=None, end=None, radius_m=None):
    if not poses:
        raise ValueError('未完成初始化或没有位姿')
    # Measure freshness at the log snapshot, before the O(n²) distance check.
    if age_ms is not None:
        snapshot_time = time.time()
    end = poses[-1][0] if end is None else end
    if poses[0][0] > end - seconds or poses[-1][0] < end:
        raise ValueError('静置窗口未被日志完整覆盖')
    window = [p for p in poses if end - seconds <= p[0] <= end]
    if len(window) < 2 or any(p[2] is None for p in window):
        raise ValueError('静置样本或对应的优化日志不足')
    stamps = [end - seconds, *(p[0] for p in window), end]
    solves = [p[2] for p in window]
    gaps = [b - a for seq in (stamps, solves) for a, b in zip(seq, seq[1:])]
    if min(gaps) < 0 or any(b <= a for a, b in zip(solves, solves[1:])):
        raise ValueError('优化日志时间未递增')
    longest = max(gaps) * 1000
    distance = 1000 * max(math.dist(a[1], b[1]) for a, b in combinations(window, 2))
    print(f'{len(window)} 条，三维最大间距 {distance:.2f} mm，时间戳或优化日志最大间隔 {longest:.1f} ms')
    ok = distance <= drift_mm and longest <= gap_ms
    if radius_m is not None:
        # A diverged estimate may look stationary again, far from its origin.
        peak = max(math.hypot(*xyz) for stamp, xyz, _ in poses if stamp <= end)
        print(f'本次初始化后距原点最远 {peak:.3f} m，台架范围 {radius_m:g} m')
        ok = ok and peak <= radius_m
    if age_ms is not None:
        ages = [(solve - stamp) * 1000 for stamp, _, solve in window]
        latest = (snapshot_time - window[-1][0]) * 1000
        print(f'优化完成时年龄：中位 {statistics.median(ages):.1f} ms，最大 {max(ages):.1f} ms；读完日志时最新位姿年龄 {latest:.1f} ms')
        ok = ok and 0 <= min(ages) and max(ages) <= age_ms and 0 <= latest <= age_ms
    return ok


def positive(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('必须为有限正数')
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--seconds', type=positive, required=True)
    parser.add_argument('--drift-mm', type=positive, required=True)
    parser.add_argument('--gap-ms', type=positive, required=True)
    parser.add_argument('--radius-m', type=positive, help='从本次初始化开始检查整个台架范围（米）')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--live-age-ms', type=positive, help='实时：同时检查积压及最后一条位姿的新鲜度')
    mode.add_argument('--replay-end', type=positive, help='离线：已知静置段结束的图像时间戳，不检查实时性')
    args = parser.parse_args()
    try:
        with args.log.open(errors='replace') as lines:
            poses = read_poses(lines)
        ok = check(poses, args.seconds, args.drift_mm, args.gap_ms, args.live_age_ms,
                   args.replay_end, args.radius_m)
    except (ValueError, OSError) as exc:
        parser.exit(2, f'无法判定：{exc}\n')
    print('本段日志符合指定范围' if ok else '未通过：请保持静止并排查，勿据此开始量距')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
