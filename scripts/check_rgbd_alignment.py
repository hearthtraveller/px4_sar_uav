#!/usr/bin/env python3
"""Compare RGB edge distances for two projections of the same depth discontinuities."""

import argparse
import json

import cv2
import numpy as np
from perception.geometry import scale_pixel


def evaluate(bgr, depth):
    h, w = bgr.shape[:2]
    dh, dw = depth.shape
    # Measure both projections on an RGB grid with the depth image's width.
    rh = round(h * dw / w)
    edges = cv2.Canny(cv2.resize(bgr, (dw, rh), interpolation=cv2.INTER_AREA), 60, 130)
    if not edges.any():
        raise ValueError('No color edges')
    distance = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 5)
    gy, gx = np.gradient(np.log(np.maximum(depth, 0.01)))
    y, x = np.where(np.hypot(gy, gx) > 0.07)
    _, mapped = scale_pixel(x, y, (dw, dh), (dw, rh))
    old = y * rh / dh
    # Remove borders and the central band where the two models coincide.
    keep = ((mapped >= 5) & (mapped < rh - 5) & (old >= 1) & (old < rh - 1)
            & (x >= 4) & (x < dw - 4) & (abs(y - dh / 2) > 15))
    if not keep.any():
        raise ValueError('No off-axis depth edges in the common field of view')
    stats = {'upper': int(sum(y[keep] < dh / 2)), 'lower': int(sum(y[keep] > dh / 2))}
    for label, rows in [('stretch', old), ('shared_hfov', mapped)]:
        errors = distance[np.rint(rows[keep]).astype(int), x[keep]]
        stats[label] = dict(median_px=float(np.median(errors)),
                            within_2px=float(np.mean(errors <= 2)))
    return stats


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', nargs='+', help='NPZ containing bgr and depth arrays')
    for path in parser.parse_args().frames:
        with np.load(path) as frame:
            print(json.dumps(dict(path=path, **evaluate(frame['bgr'], frame['depth']))))
