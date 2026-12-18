#!/usr/bin/env python3
"""Screen one DCW2 bench run for scale-risk signals, not distance accuracy."""
import argparse
from collections import deque
import math
from pathlib import Path
from statistics import median


class ScaleHold(ValueError):
    """The online guard has already latched a failure for this run."""


def depth_frame(line):
    """Read one DepthTrace::emit record, retaining only active, kept IDs."""
    _, stamp, count, *items = line.split()
    if not stamp.startswith('stamp=') or count != f'count={len(items)}':
        raise ValueError('incomplete depth trace')
    seen, active = set(), {}
    for item in items:
        key, length, _, before, tri, depth, rejected, kept, shifted = item.split(',')
        key = int(key)
        if key in seen or (rejected, kept) not in [('0', '0'), ('0', '1'), ('1', '0')]:
            raise ValueError('invalid or duplicate depth track')
        seen.add(key)
        if kept == '1' and int(length) >= 4 and 0 < float(depth) < math.inf:
            active[key] = (before, tri, depth, shifted)
    return float(stamp[6:]), active


def retained_ids(line):
    stamp, tracks = depth_frame(line)
    return stamp, set(tracks)


def screen(lines, *, require_support=False):
    # Only compare the two endpoint ID sets. A track can be absent in between.
    history = deque()
    biases = []
    initialized = False
    first = last = pending = None
    minimum = math.inf
    low_since = first_loss = None
    shallow_since = first_shallow = None
    support = weak_since = None
    ready = False
    for line in lines:
        if line.startswith('VINS_SCALE ') and 'state=HOLD' in line:
            raise ScaleHold(line.strip())
        if 'system reboot!' in line or 'Linear solver failure' in line:
            raise ValueError('reboot or solver error')
        if 'Initialization finish!' in line:
            if initialized:
                raise ValueError('multiple initializations')
            initialized = True
        if not initialized:
            continue
        if line.startswith('VINS_SCALE ') and 'state=READY' in line:
            ready = True
        if line.startswith('VINS_SUPPORT '):
            if support is not None or pending is not None:
                raise ValueError('unpaired depth support')
            row = dict(pair.split('=', 1) for pair in line.split()[1:])
            support = float(row['stamp']), int(row['active']), int(row['solved'])
        elif line.startswith('VINS_STATE '):
            if pending is not None:
                raise ValueError('missing depth trace')
            row = dict(pair.split('=', 1) for pair in line.split()[1:])
            pending = float(row['stamp'])
            bias = math.hypot(*(float(row[k]) for k in ('bax', 'bay', 'baz')))
            depth = float(row['d50_m'])
            if not all(map(math.isfinite, (pending, bias, depth))):
                raise ValueError('non-finite timestamp, depth or bias')
            if first is None:
                first = pending
            if pending - first < 5:
                biases.append(bias)
        elif line.startswith('VINS_DEPTH '):
            stamp, ids = retained_ids(line)
            if stamp != pending or (last is not None and not 0 < stamp - last <= .2):
                raise ValueError('unpaired trace or source gap outside (0, 200 ms]')
            if support is not None:
                source, active, solved = support
                if stamp != source or active != len(ids) or not 0 <= solved <= active:
                    raise ValueError('inconsistent depth support')
                if solved >= 10 and 3 * solved >= active:
                    weak_since = None
                elif weak_since is None:
                    weak_since = stamp
                elif stamp - weak_since >= 1:
                    raise ScaleHold(f'Weak depth support from +{weak_since - first:.2f} s')
                support = None
            elif require_support:
                raise ValueError('missing VINS_SUPPORT; old logs cannot verify solved depths')
            else:
                weak_since = None
            pending = None
            last = stamp
            if depth > 0.1:
                shallow_since = None
            elif shallow_since is None:
                shallow_since = stamp
            elif stamp - shallow_since >= .2 and first_shallow is None:
                first_shallow = shallow_since - first
            while len(history) >= 2 and history[1][0] <= stamp - 1:
                history.popleft()
            if history and history[0][0] <= stamp - 1:
                shared = len(ids & history[0][1])
                minimum = min(minimum, shared)
                if shared >= 10:
                    low_since = None
                elif low_since is None:
                    low_since = stamp
                elif stamp - low_since >= .2 and first_loss is None:
                    first_loss = low_since - first
            history.append((stamp, ids))
    if support is not None or (require_support and not ready):
        raise ValueError('incomplete depth support or missing READY')
    if pending is not None or last is None or last - first < 5:
        raise ValueError('need at least 5 s of paired VINS_STATE and VINS_DEPTH')
    return median(biases), minimum, first_loss, first_shallow


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--require-support', action='store_true',
                        help='require READY and exact per-frame solved counts (new bench logs)')
    args = parser.parse_args()
    try:
        with args.log.open(errors='replace') as stream:
            bias, minimum, loss, shallow = screen(stream, require_support=args.require_support)
    except ScaleHold as exc:
        print(f'HOLD: {exc}')
        return 1
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f'INCONCLUSIVE: {exc}\n')
    print(f'First 5 s median accel bias: {bias:.3f} m/s^2; minimum 1 s ID overlap: {minimum}')
    if bias >= 1.0:
        print('High initial accelerometer bias estimate')
    if loss is not None:
        print(f'Low feature overlap from +{loss:.2f} s')
    if shallow is not None:
        print(f'Invalid or shallow median feature depth from +{shallow:.2f} s')
    if bias >= 1.0 or loss is not None or shallow is not None:
        print('HOLD: do not use this run for distance validation')
        return 1
    print('No flagged risk; distance still requires a measured round trip')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
