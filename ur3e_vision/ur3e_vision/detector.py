"""Finds tools in the camera image with the trained network (OpenCV only, no PyTorch).

The network looks at a fixed crop of the image and returns, on a grid with 4 px cells,
  heatmap    one channel per tool, a peak where the grasp point is
  direction  unit vector from the grasp point towards the tip
  offset     position of the grasp point inside its cell
"""

from dataclasses import dataclass

import cv2
import numpy as np

from .tools import NAMES

STRIDE = 4


@dataclass
class Detection:
    name: str
    score: float
    pixel: np.ndarray        # grasp point in the full image (u, v)
    direction: np.ndarray    # unit vector (du, dv) towards the tip


def preprocess(crop_bgr):
    """uint8 BGR crop -> float32 NCHW blob in [-1, 1]."""
    return (crop_bgr.astype(np.float32).transpose(2, 0, 1)[None] - 127.5) / 127.5


def decode(heatmap, direction, offset, threshold, min_distance_px=20):
    """Peaks of the heatmaps as (class, score, u, v, du, dv), in crop pixels.

    Two peaks closer than min_distance_px cannot be two tools: the better one stays."""
    peaks = []
    for c, channel in enumerate(heatmap):
        is_peak = channel == cv2.dilate(channel, np.ones((3, 3), np.uint8))
        for row, col in zip(*np.nonzero(is_peak & (channel >= threshold))):
            d = direction[:, row, col]
            du, dv = d / max(np.linalg.norm(d), 1e-6)
            u = (col + offset[0, row, col]) * STRIDE
            v = (row + offset[1, row, col]) * STRIDE
            peaks.append((c, float(channel[row, col]), u, v, du, dv))
    peaks.sort(key=lambda p: -p[1])
    kept = []
    for p in peaks:
        if all(np.hypot(p[2] - k[2], p[3] - k[3]) >= min_distance_px for k in kept):
            kept.append(p)
    return kept


class ToolDetector:
    def __init__(self, model_path, crop, threshold=0.4):
        """crop: (u, v, width, height) of the part of the image the network sees."""
        self.net = cv2.dnn.readNetFromONNX(str(model_path))
        self.crop, self.threshold = tuple(crop), threshold

    def __call__(self, image_bgr):
        u, v, w, h = self.crop
        self.net.setInput(preprocess(image_bgr[v:v + h, u:u + w]))
        heatmap, direction, offset = self.net.forward(['heatmap', 'direction', 'offset'])
        return [Detection(NAMES[c], score, np.array([pu + u, pv + v]), np.array([du, dv]))
                for c, score, pu, pv, du, dv in
                decode(heatmap[0], direction[0], offset[0], self.threshold)]


def draw(image, detections, camera_scale=60):
    """The image with every detection marked."""
    colours = {'hemostat': (60, 60, 230), 'scissors': (60, 170, 40), 'forceps': (220, 110, 30),
               'scalpel': (190, 50, 170), 'needle_holder': (20, 130, 240)}
    out = image.copy()
    for d in detections:
        colour = colours[d.name]
        p = tuple(int(round(x)) for x in d.pixel)
        tip = tuple(int(round(x)) for x in d.pixel + camera_scale * d.direction)
        cv2.arrowedLine(out, p, tip, colour, 2, cv2.LINE_AA, tipLength=0.2)
        cv2.circle(out, p, 5, colour, -1, cv2.LINE_AA)
        cv2.putText(out, f'{d.name.replace("_", " ")} {d.score:.2f}', (p[0] + 10, p[1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    return out
