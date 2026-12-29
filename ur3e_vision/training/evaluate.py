#!/usr/bin/env python3
"""Measures the exported network on the validation images, with the code the robot uses.

    python3 evaluate.py --data ~/tools_dataset --model ../models/tools.onnx

A detection counts if it has the right name and lies within 10 px of the true grasp point.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ur3e_vision.camera import Camera  # noqa: E402
from ur3e_vision.detector import ToolDetector  # noqa: E402
from ur3e_vision.settings import load_settings  # noqa: E402
from ur3e_vision.tools import NAMES  # noqa: E402


def validation(root):
    for file in sorted(root.rglob('labels.json')):
        samples = sorted(json.loads(file.read_text()).items())
        for name, labels in samples[int(0.85 * len(samples)):]:
            yield file.parent / 'images' / name, labels


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--border', type=int, default=0,
                        help='leave out tools whose grasp point is this close to the edge [px]')
    args = parser.parse_args()
    settings = load_settings()
    camera, (cu, cv, w, h) = Camera.load(settings['camera_file']), settings['crop']
    detector = ToolDetector(args.model, (0, 0, w, h), settings['threshold'])
    z = settings['table_z'] + 0.004

    def inside(u, v):
        b = args.border
        return b <= u < w - b and b <= v < h - b

    real = dict.fromkeys(NAMES, 0)
    found = dict.fromkeys(NAMES, 0)
    extra = images = 0
    distances, angles = [], []
    for path, labels in validation(args.data):
        images += 1
        detections = detector(cv2.imread(str(path)))
        for c, u, v, du, dv in labels:
            match = next((d for d in detections if d.name == NAMES[c]
                          and np.hypot(*(d.pixel - (u, v))) < 10), None)
            if match is not None:
                detections.remove(match)
            if not inside(u, v):
                continue
            real[NAMES[c]] += 1
            if match is not None:
                found[NAMES[c]] += 1
                a = camera.on_plane((u + cu, v + cv), z)
                b = camera.on_plane(match.pixel + (cu, cv), z)
                distances.append(np.linalg.norm(a - b) * 1000)
                angles.append(np.degrees(np.arccos(np.clip(match.direction @ (du, dv), -1, 1))))
        extra += sum(inside(*d.pixel) for d in detections)

    print(f'{images} images')
    for name in NAMES:
        print(f'  {name:9s} found {found[name]} of {real[name]}')
    print(f'  detections that match no tool: {extra}')
    for what, values, unit in (('position', distances, 'mm'), ('direction', angles, 'deg')):
        print(f'  {what} error: median {np.median(values):.2f}, 95 % below '
              f'{np.percentile(values, 95):.2f}, largest {max(values):.2f} {unit}')


if __name__ == '__main__':
    main()
