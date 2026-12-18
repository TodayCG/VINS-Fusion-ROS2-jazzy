#!/usr/bin/env python3
"""Check a recorded horizontal A-B-A movement using three known still intervals."""
import argparse
from itertools import combinations
import math
from pathlib import Path
from statistics import median

from check_stationary import POSE, positive, read_poses


def single_run(lines):
    started = False
    for line in lines:
        if 'system reboot!' in line or 'Linear solver failure' in line:
            raise ValueError('reboot or linear solver failure')
        if 'Initialization finish!' in line:
            if started:
                raise ValueError('multiple initializations')
            started = True
        if started and line.startswith('time:') and not POSE.match(line):
            raise ValueError('incomplete pose')
        yield line


def measure(lines, origin, windows):
    if len(windows) != 6 or not all(map(math.isfinite, (origin, *windows))) or any(
            b <= a for a, b in zip(windows, windows[1:])):
        raise ValueError('expected six increasing times')
    poses = [(t - origin, xyz) for t, xyz, _ in read_poses(single_run(lines))]
    if not poses or poses[0][0] > windows[0] or poses[-1][0] < windows[-1]:
        raise ValueError('recording does not cover all three intervals')
    # Include gaps crossing either end of the entire test, not just gaps at rest.
    gap = max(b - a for (a, _), (b, _) in zip(poses, poses[1:])
              if b > windows[0] and a < windows[-1])
    centres, diameters = [], []
    for start, stop in zip(windows[::2], windows[1::2]):
        points = [xyz for t, xyz in poses if start <= t < stop]
        if len(points) < 2:
            raise ValueError('too few samples in a still interval')
        centres.append(tuple(map(median, zip(*points))))
        diameters.append(max(math.dist(p, q) for p, q in combinations(points, 2)))
    a, b, c = [p[:2] for p in centres]
    return (100 * math.dist(a, b), 100 * math.dist(b, c), 100 * math.dist(a, c),
            1000 * max(diameters), 1000 * gap)


def passes(result, target_cm, leg_error_cm, closure_cm, drift_mm, gap_ms):
    ab, bc, ac, drift, gap = result
    return (max(abs(ab - target_cm), abs(bc - target_cm)) <= leg_error_cm
            and ac <= closure_cm and drift <= drift_mm and gap <= gap_ms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--origin', type=float, required=True, help='source time at t=0 (seconds)')
    parser.add_argument('--windows', nargs=6, type=float, required=True,
                        help='start/end offsets for A, B and return to A (seconds)')
    parser.add_argument('--target-cm', type=positive, required=True)
    parser.add_argument('--leg-error-cm', type=positive, required=True)
    parser.add_argument('--closure-cm', type=positive, default=2)
    parser.add_argument('--drift-mm', type=positive, default=20)
    parser.add_argument('--gap-ms', type=positive, default=200)
    args = parser.parse_args()
    if args.leg_error_cm >= args.target_cm:
        parser.error('leg tolerance must be smaller than the requested distance')
    try:
        with args.log.open(errors='replace') as lines:
            result = measure(lines, args.origin, args.windows)
    except (ValueError, OSError) as exc:
        parser.exit(2, f'Invalid test: {exc}\n')
    print('out %.2f cm, back %.2f cm, closure %.2f cm, max still diameter %.2f mm, '
          'max source gap %.2f ms' % result)
    ok = passes(result, args.target_cm, args.leg_error_cm, args.closure_cm,
                args.drift_mm, args.gap_ms)
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
