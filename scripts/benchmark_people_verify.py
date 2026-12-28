"""Compare two prompts on the same recorded simulation crops, in alternating order."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/perception'))
from perception.qwen_verify import crop_bgr_to_jpeg, verify_crop  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('samples', type=Path)
    parser.add_argument('--verify', action='store_true', help='Send crops to the project Qwen endpoint')
    args = parser.parse_args()
    for i, line in enumerate(args.samples.read_text().splitlines()):
        row = json.loads(line)
        path = (args.root / row['case'] / 'frames' / row['source']).resolve()
        if not path.is_relative_to(args.root.resolve()) or path.suffix != '.jpg':
            raise ValueError('Expected a recorded simulation JPEG')
        with Image.open(path) as image:
            bgr = np.asarray(image.convert('RGB'))[:, :, ::-1]
            jpeg = crop_bgr_to_jpeg(bgr, row['bbox'], margin_ratio=.5, upscale_min_px=224)
        if args.verify:
            for compact in ([True, False] if i % 2 else [False, True]):
                key = 'compact' if compact else 'full'
                try:
                    row[key] = verify_crop('http://127.0.0.1:18081/v1/chat/completions', jpeg,
                                           'mannequin', timeout_s=3., compact_people=compact)
                except (ValueError, OSError, KeyError, IndexError, TypeError) as exc:
                    row[key] = dict(error=str(exc))
        print(json.dumps(row, allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
