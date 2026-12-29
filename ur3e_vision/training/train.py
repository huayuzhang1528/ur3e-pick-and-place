#!/usr/bin/env python3
"""Trains the tool network on a recorded dataset and exports it to ONNX.

    python3 train.py --data ~/tools_dataset --out ../models/tools.onnx

Needs PyTorch, OpenCV and onnx. --data is searched for labels.json files, so several
recordings can be used together. The last 15 % of each one are kept for validation.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from network import ToolNet  # noqa: E402
from ur3e_vision.detector import STRIDE, preprocess  # noqa: E402
from ur3e_vision.tools import NAMES  # noqa: E402


def turn(image, labels, rng):
    """Random rotation, scale and shift of the whole image, with its labels."""
    h, w = image.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), rng.uniform(-180, 180), rng.uniform(0.92, 1.08))
    M[:, 2] += rng.uniform(-30, 30, 2)
    image = cv2.warpAffine(image, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    out = []
    for c, u, v, du, dv in labels:
        u, v = M @ (u, v, 1)
        d = M[:, :2] @ (du, dv)
        out.append((c, u, v, *(d / np.linalg.norm(d))))
    return image, out


def disturb(image, rng):
    """Light, colour, shadows, blur and noise that the simulation does not have."""
    x = image.astype(np.float32)
    h, w = x.shape[:2]
    if rng.random() < 0.5:                                    # soft shadow
        mask = np.zeros((h, w), np.float32)
        corners = rng.uniform((-50, -50), (w + 50, h + 50), (rng.integers(3, 7), 2))
        cv2.fillPoly(mask, [cv2.convexHull(corners.astype(np.int32))], 1.0)
        mask = cv2.GaussianBlur(mask, (0, 0), rng.uniform(1, 8))
        x *= 1 - rng.uniform(0.2, 0.6) * mask[..., None]
    x *= rng.uniform(0.8, 1.2, 3).astype(np.float32)          # colour of the light
    x = (x - 127) * rng.uniform(0.7, 1.3) + 127 + rng.uniform(-30, 30)
    if rng.random() < 0.3:
        x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.4, 1.0))
    x += rng.normal(0, rng.uniform(0, 8), x.shape)
    return np.clip(x, 0, 255).astype(np.uint8)


def targets(labels, h, w):
    """Heatmap, direction, offset and the mask of cells where the last two count."""
    gh, gw = h // STRIDE, w // STRIDE
    heat = np.zeros((len(NAMES), gh, gw), np.float32)
    direction, offset = np.zeros((2, gh, gw), np.float32), np.zeros((2, gh, gw), np.float32)
    mask = np.zeros((1, gh, gw), np.float32)
    rows, cols = np.mgrid[:gh, :gw]
    for c, u, v, du, dv in labels:
        gu, gv = u / STRIDE, v / STRIDE
        col, row = int(round(gu)), int(round(gv))
        if not (0 <= col < gw and 0 <= row < gh):
            continue
        heat[c] = np.maximum(heat[c], np.exp(-((cols - col)**2 + (rows - row)**2) / (2 * 1.5**2)))
        near = slice(max(row - 1, 0), row + 2), slice(max(col - 1, 0), col + 2)
        direction[0][near], direction[1][near] = du, dv
        offset[0][near], offset[1][near] = gu - cols[near], gv - rows[near]
        mask[0][near] = 1
    return heat, direction, offset, mask


class Tools(Dataset):
    def __init__(self, samples, augment):
        self.images = [cv2.imread(str(path)) for path, _ in samples]
        self.labels = [labels for _, labels in samples]
        self.augment = augment

    def __len__(self):
        return len(self.images)

    def __getitem__(self, k):
        image, labels = self.images[k], self.labels[k]
        if self.augment:
            rng = np.random.default_rng(torch.randint(2**31, (1,)).item())
            image, labels = turn(image, labels, rng)
            image = disturb(image, rng)
        return (preprocess(image)[0], *targets(labels, *image.shape[:2]))


def load(root):
    """(training, validation) lists of (image path, labels)."""
    train, valid = [], []
    for file in sorted(root.rglob('labels.json')):
        samples = [(file.parent / 'images' / n, v)
                   for n, v in sorted(json.loads(file.read_text()).items())]
        split = int(0.85 * len(samples))
        train += samples[:split]
        valid += samples[split:]
    return train, valid


def loss_of(outputs, truth):
    heat, direction, offset = outputs
    t_heat, t_direction, t_offset, mask = truth
    heat = heat.clamp(1e-4, 1 - 1e-4)
    peak = t_heat == 1
    focal = -torch.where(peak, (1 - heat)**2 * heat.log(),
                         (1 - t_heat)**4 * heat**2 * (1 - heat).log()).sum() / peak.sum().clamp(1)
    cells = mask.sum().clamp(1)
    return (focal + ((direction - t_direction).abs() * mask).sum() / cells
            + ((offset - t_offset).abs() * mask).sum() / cells)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=60)
    parser.add_argument('--batch', type=int, default=16)
    args = parser.parse_args()
    torch.manual_seed(0)
    cv2.setNumThreads(0)

    train_samples, valid_samples = load(args.data)
    train = DataLoader(Tools(train_samples, True), args.batch, shuffle=True,
                       num_workers=6, persistent_workers=True, drop_last=True)
    valid = DataLoader(Tools(valid_samples, False), args.batch)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    net = ToolNet(len(NAMES)).to(device)
    print(f'{sum(p.numel() for p in net.parameters()) / 1e6:.2f} M weights, {len(train_samples)} images, {device}')
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-4)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 2e-3, args.epochs * len(train))

    start = time.time()
    for epoch in range(args.epochs):
        net.train()
        total = 0.0
        for x, *truth in train:
            loss = loss_of(net(x.to(device)), [t.to(device) for t in truth])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            schedule.step()
            total += loss.item()
        if epoch % 5 == 4 or epoch == args.epochs - 1:
            net.eval()
            with torch.no_grad():
                v = np.mean([loss_of(net(x.to(device)), [t.to(device) for t in truth]).item()
                             for x, *truth in valid])
            print(f'epoch {epoch + 1}: train {total / len(train):.3f}, valid {v:.3f}, '
                  f'{time.time() - start:.0f} s', flush=True)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    example = torch.zeros(1, 3, *cv2.imread(str(valid_samples[0][0])).shape[:2])
    torch.onnx.export(net.cpu().eval(), example, str(args.out), opset_version=12, dynamo=False,
                      input_names=['image'], output_names=['heatmap', 'direction', 'offset'])
    print('wrote', args.out)


if __name__ == '__main__':
    main()
