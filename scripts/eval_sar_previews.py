#!/usr/bin/env python3
"""Offline single-image benchmark for the fixed cameras in capture_sar_levels.py."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

from mission.search_evaluation import outside_distance
from perception.detectors import DinoDetector
from perception.geometry import CameraIntrinsics, pixel_to_world_enu
from perception.qwen_verify import crop_bgr_to_jpeg, verify_crop

# ENU rectangle relative to PlayerStart. Scene annotations are only used after inference.
AREA = [(-3, 5), (3, 5), (3, 11), (-3, 11)]
K = CameraIntrinsics.from_hfov(1280, 720, 90.0)


def foot_position(box):
    """Intersect a box's bottom-centre ray with the flat floor, camera 2.5 m up."""
    if box.y2 >= 719:
        return None
    ray = pixel_to_world_enu(box.center[0], box.y2, 1.0, K, math.pi / 2,
                             (0, 0, 0), pitch_rad=math.radians(-10))
    if ray[2] >= -1e-6:
        return None
    return list(ray[:2] * (-2.5 / ray[2]))


def infer(path, prompt):
    with Image.open(path) as im:
        if im.size != (1280, 720):
            raise ValueError('Expected the 1280x720 static SAR camera')
        image = np.ascontiguousarray(np.asarray(im.convert('RGB'))[:, :, ::-1])
    dino = DinoDetector(prompt=prompt, timeout_s=12)
    results = []
    for box in dino.detect(image):
        crop = crop_bgr_to_jpeg(image, (box.x1, box.y1, box.x2, box.y2),
                                margin_ratio=0.5, upscale_min_px=224)
        check = verify_crop('http://127.0.0.1:18081/v1/chat/completions',
                            crop, prompt, timeout_s=15)
        point = foot_position(box)
        results.append(dict(box=box.to_dict(), en_m=point, verification=check,
                            accepted=check['match'] and check['confidence'] >= 0.5,
                            inside=None if point is None else outside_distance(point, AREA) == 0))
    return results


def score(detections, annotations):
    """One-to-one association by distance, up to 1 m. Keep rejected boxes for audit."""
    remaining = [point[:2] for point in annotations]
    errors = []
    accepted = [d for d in detections if d['accepted']]
    for item in accepted:
        if item['en_m'] is None or not remaining:
            continue
        error, index = min((math.dist(item['en_m'], p), i) for i, p in enumerate(remaining))
        if error <= 1.0:
            errors.append(round(error, 3))
            remaining.pop(index)
    return dict(expected=len(annotations), matched=len(errors), missed=len(remaining),
                unmatched=len(accepted) - len(errors), errors_m=errors,
                expected_inside=sum(outside_distance(p[:2], AREA) == 0 for p in annotations),
                confirmed_inside=sum(d['inside'] is True for d in accepted))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('project', type=Path, help='UE4 project copy directory')
    args = parser.parse_args()
    for prompt in ('person', 'mannequin'):
        predictions = {}
        for case in ('SAR_Empty', 'SAR_Inside', 'SAR_Outside', 'SAR_Mixed'):
            path = args.project / 'Saved/SARPreviews' / (case + '.png')
            predictions[case] = infer(path, prompt)
        truth = json.loads((args.project / 'sar_layout_check.json').read_text())['levels']
        for case, boxes in predictions.items():
            print(json.dumps(dict(scene=case, prompt=prompt, detections=boxes,
                                  metrics=score(boxes, truth[case])), ensure_ascii=False),
                  flush=True)


if __name__ == '__main__':
    main()
