"""检测内核单测（不需要 ROS 运行）。"""

import numpy as np
import pytest

from perception.detectors import (Detection, DinoDetector, bgr_to_hsv,
                                  bbox_area_ratio, bbox_aspect_ratio,
                                  bbox_clipped, color_blob_detect,
                                  filter_detection_gates, make_detector)


def _image_with_rect(color_bgr, rect, size=(640, 480)):
    width, height = size
    image = np.zeros((height, width, 3), np.uint8)
    x1, y1, x2, y2 = rect
    image[y1:y2, x1:x2] = color_bgr
    return image


def test_hsv_pure_red():
    image = np.zeros((1, 1, 3), np.uint8)
    image[0, 0] = (0, 0, 255)                    # BGR 纯红
    hsv = bgr_to_hsv(image)
    hue = float(hsv[0, 0, 0])
    assert hue < 1e-3 or hue > 359.0
    assert hsv[0, 0, 1] == pytest.approx(1.0, abs=1e-3)
    assert hsv[0, 0, 2] == pytest.approx(1.0, abs=1e-3)


def test_hsv_orange():
    image = np.zeros((1, 1, 3), np.uint8)
    image[0, 0] = (0, 128, 255)                  # BGR 橙
    hsv = bgr_to_hsv(image)
    assert 20.0 <= float(hsv[0, 0, 0]) <= 40.0


def test_color_blob_finds_orange_rect():
    image = _image_with_rect((0, 128, 255), (100, 100, 200, 220))
    detections = color_blob_detect(image, (15.0, 0.5, 0.4), (40.0, 1.0, 1.0),
                                   min_area=200.0)
    assert len(detections) == 1
    box = detections[0]
    assert box.x1 == pytest.approx(100, abs=1)
    assert box.y1 == pytest.approx(100, abs=1)
    assert box.x2 == pytest.approx(200, abs=1)
    assert box.y2 == pytest.approx(220, abs=1)
    assert 0.0 < box.score <= 1.0


def test_color_blob_ignores_small_noise():
    image = _image_with_rect((0, 128, 255), (100, 100, 105, 105))   # 5x5 = 25 px
    detections = color_blob_detect(image, (15.0, 0.5, 0.4), (40.0, 1.0, 1.0),
                                   min_area=200.0)
    assert detections == []


def test_color_blob_ignores_wrong_color():
    image = _image_with_rect((255, 0, 0), (100, 100, 300, 300))     # 纯蓝
    detections = color_blob_detect(image, (15.0, 0.5, 0.4), (40.0, 1.0, 1.0),
                                   min_area=200.0)
    assert detections == []


def test_detection_properties():
    box = Detection(10, 20, 30, 60, score=0.5, label='person')
    assert box.center == (20, 40)
    assert box.width == 20 and box.height == 40
    assert box.area == 800
    payload = box.to_dict()
    assert payload['label'] == 'person'
    assert payload['bbox'] == [10.0, 20.0, 30.0, 60.0]


def test_make_detector_unknown():
    with pytest.raises(ValueError):
        make_detector('nope')


def test_make_detector_color_requires_bounds():
    with pytest.raises(ValueError):
        make_detector('color')


def test_hog_on_blank_image():
    pytest.importorskip('cv2')
    from perception.detectors import HogPersonDetector

    detector = HogPersonDetector()
    blank = np.zeros((480, 640, 3), np.uint8)
    assert detector.detect(blank) == []


# ----------------------------------------------------------------------
# 检测框合理性门（纯函数）
# ----------------------------------------------------------------------

def test_bbox_area_ratio_and_aspect():
    wall = Detection(14, 22, 1197, 464, score=0.59, label='cone')
    assert bbox_area_ratio(wall, 1280, 720) == pytest.approx(0.567, abs=0.01)
    assert bbox_aspect_ratio(wall) == pytest.approx(2.68, abs=0.01)
    target = Detection(600, 300, 640, 360, score=0.6, label='cone')
    assert bbox_area_ratio(target, 1280, 720) < 0.01
    assert bbox_aspect_ratio(target) == pytest.approx(0.667, abs=0.01)


def test_bbox_clipped():
    assert bbox_clipped(Detection(1157, 173, 1279, 362), 1280, 720)
    assert bbox_clipped(Detection(0, 100, 40, 200), 1280, 720)
    assert not bbox_clipped(Detection(600, 300, 640, 360), 1280, 720)


def test_gate_rejects_wall_sized_bbox():
    wall = Detection(14, 22, 1197, 464, score=0.59, label='cone')
    accepted, rejected = filter_detection_gates([wall], 1280, 720)
    assert accepted == []
    assert len(rejected) == 1
    assert 'area_ratio' in rejected[0][1]


def test_gate_rejects_clipped_bbox():
    clipped = Detection(1157, 173, 1279, 362, score=0.8, label='orange ball')
    accepted, rejected = filter_detection_gates([clipped], 1280, 720)
    assert accepted == []
    assert rejected[0][1] == 'clipped_bbox'


def test_gate_accepts_normal_target():
    target = Detection(600, 300, 640, 360, score=0.6, label='cone')
    accepted, rejected = filter_detection_gates([target], 1280, 720)
    assert accepted == [target]
    assert rejected == []


def test_gate_can_disable_clip_rejection():
    clipped = Detection(1157, 173, 1279, 362, score=0.8, label='orange ball')
    accepted, rejected = filter_detection_gates(
        [clipped], 1280, 720, reject_clipped=False)
    assert accepted == [clipped]
    assert rejected == []


# ----------------------------------------------------------------------
# DINO HTTP client（不发网络请求，只测解析/工厂）
# ----------------------------------------------------------------------

def test_dino_parse_response_sorts_and_skips_bad_boxes():
    data = {'boxes': [
        {'x1': 10, 'y1': 20, 'x2': 30, 'y2': 50, 'score': 0.4, 'label': 'cone'},
        {'x1': 5, 'y1': 5, 'x2': 5, 'y2': 25, 'score': 0.9},   # 宽度 0 → 丢弃
        {'x1': 40, 'y1': 50, 'x2': 80, 'y2': 90, 'score': 0.8, 'label': 'cone'},
    ]}
    detections = DinoDetector.parse_response(data, 'fallback')
    assert [round(d.score, 2) for d in detections] == [0.8, 0.4]
    assert detections[0].label == 'cone'
    assert detections[1].x1 == 10


def test_make_detector_dino_requires_prompt():
    with pytest.raises(ValueError):
        DinoDetector(prompt='')
    with pytest.raises(ValueError):
        make_detector('dino')


def test_make_detector_dino_returns_client():
    detector = make_detector('dino', prompt='orange ball', url='http://x/detect')
    assert isinstance(detector, DinoDetector)
    assert detector.prompt == 'orange ball'
    assert detector.label == 'orange ball'


def test_gate_rejects_wide_wall_by_aspect():
    # 面积 0.456 < 0.5，但长宽比 2.625 > 2.5：靠长宽比拦截
    wall = Detection(100, 50, 1150, 450, score=0.5, label='cone')
    accepted, rejected = filter_detection_gates([wall], 1280, 720)
    assert accepted == []
    assert 'aspect' in rejected[0][1]


def test_gate_accepts_close_target_area_028():
    # 近距目标 bbox 可占 28%；不应被 0.25 旧阈值误杀
    target = Detection(380, 100, 900, 600, score=0.8, label='orange ball')
    accepted, rejected = filter_detection_gates([target], 1280, 720)
    assert accepted == [target]
    assert rejected == []


def test_gate_accepts_large_clipped_close_target():
    # 近距目标 bbox 占 43%、贴右边：允许（只拒绝小且贴边的框）
    target = Detection(500, 100, 1280, 650, score=0.8, label='orange ball')
    accepted, rejected = filter_detection_gates([target], 1280, 720)
    assert accepted == [target]
    assert rejected == []
