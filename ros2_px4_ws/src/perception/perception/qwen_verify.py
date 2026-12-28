"""Qwen3-VL 语义复核：判断 DINO bbox 里是否真的是目标。

复用项目现有 Qwen chat completions 接口（见 scripts/qwen_target.py /
scripts/visual_target_verify.py），只增加一个“是/否”复核 prompt。
纯 Python + urllib，不依赖 ROS；解析函数可单测。

Qwen 只做语义复核。人员记录要求正向复核，不能用异常兜底结果。
"""

import base64
import io
import json
import re
import time
import urllib.request

import numpy as np

VERIFY_PROMPT = (
    'You are a UAV perception verifier. Look at the image and decide whether '
    'it clearly contains the object described as "{target}". The object may be '
    'small or partially visible. Return ONLY a JSON object with keys '
    '"match" (true/false), "confidence" (0-1), "bbox" ([x1,y1,x2,y2] '
    'normalized to [0,1000] around the object if match=true, otherwise null) '
    'and "reason" (short string). Do not use markdown.'
)


PEOPLE_PROMPT = (
    'Is the centered object clearly a "{target}"? It may be partially visible. '
    'Ignore nearby objects. Reject simple geometric shapes, posts and shadows. '
    'Reply ONLY with a JSON object with "match" (boolean) and '
    '"confidence" (number between 0 and 1).'
)


def parse_people_verification(content):
    """Require an unambiguous decision and a finite probability."""
    def unique_fields(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError('Duplicate verification field')
        return obj

    data = json.loads(content, object_pairs_hook=unique_fields)
    if (not isinstance(data, dict) or type(data.get('match')) is not bool
            or type(data.get('confidence')) not in (float, int)
            or not 0 <= data['confidence'] <= 1):
        raise ValueError('Invalid person verification')
    return data['match'], float(data['confidence']), '', None


def parse_bbox(raw):
    """解析归一化 bbox；无效返回 None（不因 bbox 坏掉而丢掉语义结果）。"""
    if raw is None:
        return None
    try:
        values = [float(v) for v in raw]
    except (TypeError, ValueError):
        return None
    if len(values) != 4 or not all(0.0 <= v <= 1000.0 for v in values):
        return None
    x1, y1, x2, y2 = values
    if x2 <= x1 or y2 <= y1:
        return None
    return values


def parse_verification(content: str):
    """解析 Qwen 的 JSON 回复 → ``(match, confidence, reason, bbox)``。

    接受 ``true/false``、``"true"/"false"``、``"yes"/"no"``；坏 JSON 抛 ValueError。
    bbox 为 ``[0,1000]`` 归一化坐标或 None。
    """
    text = (content or '').strip()
    text = re.sub(r'^```(?:json)?\s*|```$', '', text, flags=re.IGNORECASE).strip()
    start, end = text.find('{'), text.rfind('}')
    if start < 0 or end <= start:
        raise ValueError(f'Qwen 没有返回 JSON：{text[:160]!r}')
    data = json.loads(text[start:end + 1])
    raw = data.get('match')
    if isinstance(raw, str):
        value = raw.strip().lower()
        if value in ('true', 'yes', '1'):
            match = True
        elif value in ('false', 'no', '0'):
            match = False
        else:
            raise ValueError(f'Qwen match 不是布尔：{raw!r}')
    else:
        match = bool(raw)
    try:
        confidence = float(data.get('confidence', 0.0))
    except (TypeError, ValueError):
        confidence = 0.0
    confidence = max(0.0, min(1.0, confidence))
    reason = str(data.get('reason', ''))[:200]
    bbox = parse_bbox(data.get('bbox')) if match else None
    return match, confidence, reason, bbox


def verify_crop(url: str, jpeg: bytes, target: str, *,
                model: str = 'Qwen3-VL-8B-Instruct',
                timeout_s: float = 10.0, compact_people: bool = False):
    """调用 Qwen 判断 crop 是否包含 target；返回 dict（含延迟）。"""
    if compact_people and target.strip().lower() not in ('person', 'mannequin'):
        raise ValueError('Compact verification requires a person target')
    prompt = (PEOPLE_PROMPT if compact_people else VERIFY_PROMPT).format(target=str(target))
    payload = json.dumps({
        'model': model,
        'messages': [{'role': 'user', 'content': [
            {'type': 'text', 'text': prompt},
            {'type': 'image_url', 'image_url': {
                'url': 'data:image/jpeg;base64,'
                       + base64.b64encode(jpeg).decode('ascii')}},
        ]}],
        'temperature': 0.0,
        'max_tokens': 32 if compact_people else 128,
    }).encode('utf-8')
    request = urllib.request.Request(
        url, data=payload, method='POST',
        headers={'Content-Type': 'application/json'})
    started = time.monotonic()
    with urllib.request.urlopen(request, timeout=float(timeout_s)) as response:
        body = response.read().decode('utf-8')
    latency_ms = (time.monotonic() - started) * 1000.0
    content = json.loads(body)['choices'][0]['message']['content']
    parse = parse_people_verification if compact_people else parse_verification
    match, confidence, reason, bbox = parse(content)
    return {'match': match, 'confidence': confidence, 'reason': reason,
            'bbox': bbox, 'latency_ms': latency_ms}


def crop_bounds(image_shape, bbox, *, margin_ratio: float = 0.2):
    """返回裁剪矩形 ``(x1, y1, x2, y2)``（像素，已裁剪到图像范围内）。"""
    height, width = int(image_shape[0]), int(image_shape[1])
    x1, y1, x2, y2 = [float(v) for v in bbox]
    mx = max(0.0, (x2 - x1) * float(margin_ratio))
    my = max(0.0, (y2 - y1) * float(margin_ratio))
    x1 = max(0, int(round(x1 - mx)))
    y1 = max(0, int(round(y1 - my)))
    x2 = min(width, int(round(x2 + mx)))
    y2 = min(height, int(round(y2 + my)))
    if x2 <= x1 or y2 <= y1:
        raise ValueError('bbox 裁剪为空')
    return x1, y1, x2, y2


def crop_bgr_to_jpeg(bgr: np.ndarray, bbox, *, margin_ratio: float = 0.2,
                     quality: int = 85, upscale_min_px: int = 0) -> bytes:
    """按 bbox（可外扩 margin）裁剪 BGR 图并编码 JPEG。

    ``upscale_min_px`` > 0 时把短边放大到至少该像素（远距小目标对 VLM 更友好）。
    """
    from PIL import Image  # noqa: PLC0415 - 可选依赖

    x1, y1, x2, y2 = crop_bounds(bgr.shape[:2], bbox,
                                 margin_ratio=margin_ratio)
    crop = np.ascontiguousarray(bgr[y1:y2, x1:x2, ::-1])   # BGR → RGB
    image = Image.fromarray(crop)
    min_px = max(int(upscale_min_px), 0)
    if min_px > 0 and min(image.size) < min_px:
        scale = min_px / float(min(image.size))
        size = (max(1, int(round(image.width * scale))),
                max(1, int(round(image.height * scale))))
        # Ubuntu 22.04 的 Pillow 9.0 还没有 Resampling 枚举。
        image = image.resize(size, getattr(Image, 'Resampling', Image).LANCZOS)
    buffer = io.BytesIO()
    image.save(buffer, format='JPEG', quality=int(quality))
    return buffer.getvalue()
