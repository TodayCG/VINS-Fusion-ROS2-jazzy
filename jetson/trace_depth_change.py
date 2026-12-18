#!/usr/bin/env python3
"""Separate depth changes for continuously retained DCW2 tracks, not metric truth."""
import argparse
import math
from pathlib import Path
from statistics import median

from check_scale_support import depth_frame


def measure(lines, start, end):
    if not (math.isfinite(start) and math.isfinite(end) and start < end):
        raise ValueError('expected two increasing source timestamps')
    previous = first = None
    frames = 0
    tracks = {}
    for line in lines:
        if ('system reboot!' in line or 'Linear solver failure' in line or
                line.startswith('VINS_DEPTH_ERROR') or
                (line.startswith('VINS_SCALE ') and 'state=HOLD' in line) or
                (previous is not None and 'Initialization finish!' in line)):
            raise ValueError('interrupted run or bad depth trace')
        if not line.startswith('VINS_DEPTH '):
            continue
        stamp, entries = depth_frame(line)
        if not math.isfinite(stamp) or (previous is not None and not 0 < stamp - previous <= .2):
            raise ValueError('invalid source time or gap over 200 ms')
        if previous is None and stamp > start:
            raise ValueError('start not covered')
        previous = stamp
        if stamp < start:
            continue
        frames += 1
        if first is None:
            first = stamp
            for key, values in entries.items():
                depth = float(values[-1])
                if .1 < depth < math.inf:
                    tracks[key] = (depth, depth, 0., 0., 0.)
        else:
            for key in list(tracks):
                if key not in entries:
                    del tracks[key]
                    continue
                initial, last, seed, solve, slide = tracks[key]
                before, tri, optimized, shifted = map(float, entries[key])
                # A reset or missing step breaks the chain, even if the ID reappears.
                if before != last or not all(.1 < d < math.inf for d in (tri, optimized, shifted)):
                    del tracks[key]
                    continue
                tracks[key] = (initial, shifted, seed + math.log(tri / before),
                               solve + math.log(optimized / tri), slide + math.log(shifted / optimized))
        if stamp >= end:
            if frames < 2 or not tracks:
                raise ValueError('need two frames and at least one continuous track')
            # Multiply per-step factors per ID before taking medians across IDs.
            rows = [(b / a, math.exp(t), math.exp(o), math.exp(s))
                    for a, b, t, o, s in tracks.values()]
            return first, stamp, frames, len(rows), tuple(map(median, zip(*rows)))
    raise ValueError('end not covered')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--start', type=float, required=True, help='source seconds at A')
    parser.add_argument('--end', type=float, required=True, help='source seconds after returning to A')
    args = parser.parse_args()
    try:
        with args.log.open(errors='replace') as lines:
            first, last, frames, count, ratios = measure(lines, args.start, args.end)
    except (OSError, ValueError, OverflowError) as exc:
        parser.exit(2, f'Invalid trace: {exc}\n')
    print(f'{first:.6f} to {last:.6f}: {frames} frames, {count} continuous tracks')
    print('Median depth ratios: total %.5f, triangulation %.5f, solve %.5f, slide %.5f' % ratios)
