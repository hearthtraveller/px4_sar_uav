"""Qwen 语义复核的解析/裁剪单测（不需要 ROS/Qwen 服务）。"""

import io

import numpy as np
import pytest
from PIL import Image

from perception.qwen_verify import (crop_bgr_to_jpeg, crop_bounds,
                                     parse_verification)


def test_parse_verification_true():
    match, conf, reason, bbox = parse_verification(
        '{"match": true, "confidence": 0.82, "reason": "cone visible",'
        ' "bbox": [100, 200, 300, 400]}')
    assert match is True
    assert conf == pytest.approx(0.82)
    assert reason == 'cone visible'
    assert bbox == [100.0, 200.0, 300.0, 400.0]


def test_parse_verification_string_no():
    match, conf, _, bbox = parse_verification('{"match": "no", "confidence": 0.9}')
    assert match is False
    assert conf == pytest.approx(0.9)
    assert bbox is None


def test_parse_verification_fenced_json():
    match, conf, _, bbox = parse_verification(
        '```json\n{"match": "yes", "confidence": 1.2}\n```')
    assert match is True
    assert conf == pytest.approx(1.0)
    assert bbox is None


def test_parse_verification_invalid():
    with pytest.raises(ValueError):
        parse_verification('not json')
    with pytest.raises(ValueError):
        parse_verification('{"match": "maybe"}')


def test_crop_bgr_to_jpeg_encodes_jpeg():
    image = np.zeros((100, 120, 3), dtype=np.uint8)
    image[:, :, 2] = 255                                  # BGR 红
    data = crop_bgr_to_jpeg(image, (20, 20, 80, 60), margin_ratio=0.2)
    assert data[:2] == b'\xff\xd8'                       # JPEG SOI
    assert len(data) > 100


def test_crop_bgr_to_jpeg_rejects_empty_bbox():
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    with pytest.raises(ValueError):
        crop_bgr_to_jpeg(image, (50, 50, 50, 60))


def test_crop_bgr_to_jpeg_upscales_small_bbox():
    image = np.zeros((120, 120, 3), dtype=np.uint8)
    data = crop_bgr_to_jpeg(image, (40, 40, 52, 52), margin_ratio=0.0,
                            upscale_min_px=224)
    opened = Image.open(io.BytesIO(data))
    assert min(opened.size) == 224


def test_parse_verification_invalid_bbox_is_ignored():
    match, conf, _, bbox = parse_verification(
        '{"match": true, "confidence": 0.7, "bbox": [300, 0, 200, 50]}')
    assert match is True
    assert bbox is None


def test_crop_bounds_clips_and_expands():
    bounds = crop_bounds((100, 200), (50, 40, 150, 80), margin_ratio=0.2)
    assert bounds == (30, 32, 170, 88)
    assert crop_bounds((100, 200), (-20, -20, 50, 50)) == (0, 0, 64, 64)


@pytest.mark.parametrize('content', [
    '{}', '[]', 'no', '{"match":"yes","confidence":0.9}',
    '{"match":true,"match":false,"confidence":1}',
    '{"match":true,"confidence":NaN}', '{"match":true,"confidence":false}',
    '{"match":true,"confidence":1.01}', '{"match":true,"confidence":-0.1}',
])
def test_short_person_decision_rejects_uncertain_payload(content):
    from perception.qwen_verify import parse_people_verification
    with pytest.raises(ValueError):
        parse_people_verification(content)


@pytest.mark.parametrize('match', [True, False])
def test_compact_person_request(monkeypatch, match):
    import json
    from perception import qwen_verify

    def receive(req, timeout):
        payload = json.loads(req.data)
        assert payload['max_tokens'] == 32
        assert 'mannequin' in payload['messages'][0]['content'][0]['text']
        answer = json.dumps(dict(match=match, confidence=.91))
        return io.BytesIO(json.dumps(dict(choices=[dict(message=dict(content=answer))])).encode())

    monkeypatch.setattr(qwen_verify.urllib.request, 'urlopen', receive)
    reply = qwen_verify.verify_crop('http://localhost/test', b'test', 'mannequin',
                                    compact_people=True)
    assert reply['match'] is match and reply['confidence'] == .91 and reply['bbox'] is None
    with pytest.raises(ValueError):
        qwen_verify.verify_crop('http://localhost/test', b'test', 'cone', compact_people=True)
