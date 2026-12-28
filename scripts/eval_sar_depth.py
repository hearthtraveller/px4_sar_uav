#!/usr/bin/env python3
"""Replay accepted preview boxes on the matching UE4 SceneDepth captures."""

import argparse
import json
import math
from pathlib import Path

import cv2

from check_rgbd_alignment import evaluate
from eval_sar_previews import AREA, K, score
from mission.search_evaluation import outside_distance
from perception.geometry import depth_bbox_mode, pixel_to_world_enu, scale_pixel


def localize(box, depth, shared_hfov):
    def project(u, v):
        if shared_hfov:
            return scale_pixel(u, v, (1280, 720), (640, 480))
        return u * 640 / 1280, v * 480 / 720

    x1, y1, x2, y2 = box['bbox']
    rect = (*project(x1, y1), *project(x2, y2))
    distance = depth_bbox_mode(depth, rect, stride=2, bin_width_m=0.5, min_points=8)
    if distance is None:
        return None
    world = pixel_to_world_enu(*box['center'], distance, K, math.pi / 2,
                               (0, 0, 2.5), pitch_rad=math.radians(-10))
    return list(world[:2])


def replay(directory, row, truth):
    base = directory / row['scene']
    image = cv2.imread(str(base.with_suffix('.png')))
    hdr = cv2.imread(str(base.with_suffix('.hdr')), cv2.IMREAD_UNCHANGED)
    if image is None or image.shape != (720, 1280, 3) or hdr is None or hdr.shape != (480, 640, 3):
        raise ValueError(f'Invalid RGB/SceneDepth pair for {base}')
    # UE4 stores SceneDepth in red, in centimetres. OpenCV returns BGR.
    depth = hdr[:, :, 2] * 0.01
    out = dict(scene=row['scene'], prompt=row['prompt'], edges=evaluate(image, depth))
    for method in ('stretch', 'shared_hfov'):
        points = []
        for item in row['detections']:
            if item['accepted']:
                point = localize(item['box'], depth, method == 'shared_hfov')
                points.append(dict(accepted=True, en_m=point,
                                   inside=outside_distance(point, AREA) == 0))
        out[method] = dict(points=points, metrics=score(points, truth[row['scene']]))
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('project', type=Path)
    parser.add_argument('detections', type=Path, help='eval_sar_previews.py JSONL output')
    args = parser.parse_args()
    labels = json.loads((args.project / 'sar_layout_check.json').read_text())['levels']
    with args.detections.open() as handle:
        for line in handle:
            print(json.dumps(replay(args.project / 'Saved/SARPreviews', json.loads(line), labels)))
