#!/usr/bin/env python3
"""Offline only: screen projected landmarks, never transfer depth or change VINS."""
import argparse
from collections import Counter
import json

import cv2
import numpy as np


# Fixed before evaluation. Use the larger search area to reject ambiguity,
# not to accept a larger displacement than the projected location allows.
HALF, SEARCH = 8, 12


def crop(image, centre, radius):
    if not np.isfinite(centre).all():
        return None
    x, y = map(round, centre)
    if min(x, y, image.shape[1] - 1 - x, image.shape[0] - 1 - y) < radius:
        return None
    return image[y-radius:y+radius+1, x-radius:x+radius+1]


def locate(src, dst, uv, predicted):
    patch = crop(src, uv, HALF)
    area = crop(dst, predicted, HALF + SEARCH)
    if patch is None or area is None:
        return 'outside', None
    if patch.std() < 12:
        return 'flat', None
    scores = cv2.matchTemplate(area, patch, cv2.TM_CCOEFF_NORMED)
    _, score, _, (x, y) = cv2.minMaxLoc(scores)
    if not np.isfinite(scores).all() or score < .92:
        return 'appearance', None
    xy = np.rint(predicted) + [x - SEARCH, y - SEARCH]
    if np.linalg.norm(xy - predicted) > 3:
        return 'geometry', None
    yy, xx = np.ogrid[:scores.shape[0], :scores.shape[1]]
    if score - scores[(xx-x)**2 + (yy-y)**2 > 9].max() < .08:
        return 'ambiguous', None
    return 'candidate', xy


def match(src, dst, uv, predicted):
    reason, xy = locate(src, dst, uv, predicted)
    if xy is None:
        return reason, None
    _, back = locate(dst, src, xy, uv)
    if back is None or np.linalg.norm(back - np.rint(uv)) > 1:
        return 'reverse', None
    return 'candidate', xy


def screen(images, source, projected, active):
    """One reference + three subsequent frames. No feature identity is assumed.

    source: N x 2 pixels of lost, previously solved tracks. projected: 3 x N x 2
    predicted pixels. active: 3 x M x 2 current pixels, same IDs in each frame.
    Only provide destination IDs without solved depth. Exclude other nearby IDs
    before considering any candidate for further study.
    """
    if (images.ndim != 3 or images.shape[0] != 4 or images.dtype != np.uint8 or
            source.ndim != 2 or source.shape[1] != 2 or
            projected.shape != (3, len(source), 2) or active.ndim != 3 or
            active.shape[0] != 3 or active.shape[2] != 2 or not np.isfinite(active).all()):
        raise ValueError('invalid grayscale frames or point arrays')
    reasons = Counter()
    candidates, pairs = [], []
    for i, uv in enumerate(source):
        track = []
        for frame, expected in zip(images[1:], projected[:, i]):
            reason, xy = match(images[0], frame, uv, expected)
            if xy is None:
                reasons[reason] += 1
                break
            track.append(xy)
        else:
            residual = np.asarray(track) - projected[:, i]
            if np.max(np.linalg.norm(residual - residual[0], axis=1)) > 1.5:
                reasons['inconsistent'] += 1
                continue
            candidates.append(i)
            dist = np.linalg.norm(active - np.asarray(track)[:, None, :], axis=2)
            near = np.flatnonzero(np.max(dist, axis=0) <= 2)
            if len(near) == 1:
                pairs.append((i, int(near[0])))
    counts = Counter(j for _, j in pairs)
    unique = [(i, j) for i, j in pairs if counts[j] == 1]
    return dict(lost=len(source), rejected=dict(reasons), appearance_candidates=candidates,
                unique_pairs=unique, duplicate_claims=len(pairs)-len(unique))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample', help='NPZ with images, source, projected, active')
    with np.load(parser.parse_args().sample, allow_pickle=False) as data:
        print(json.dumps(screen(*(data[k] for k in ('images', 'source', 'projected', 'active')))))
