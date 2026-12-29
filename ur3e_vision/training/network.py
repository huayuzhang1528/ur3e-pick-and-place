"""A small U-shaped convolutional network, about 0.8 million weights.

Input: the camera crop. Output, on a grid with 4 px cells: one heatmap per tool with a
peak at the grasp point, the direction of the tip, and the offset inside the cell.
"""

import torch
from torch import nn


def block(inputs, outputs, stride=1):
    return nn.Sequential(
        nn.Conv2d(inputs, outputs, 3, stride, 1, bias=False), nn.BatchNorm2d(outputs), nn.ReLU(),
        nn.Conv2d(outputs, outputs, 3, 1, 1, bias=False), nn.BatchNorm2d(outputs), nn.ReLU())


class ToolNet(nn.Module):
    def __init__(self, classes=3):
        super().__init__()
        self.down1 = block(3, 24, 2)          # 1/2
        self.down2 = block(24, 48, 2)         # 1/4
        self.down3 = block(48, 96, 2)         # 1/8
        self.down4 = block(96, 128, 2)        # 1/16
        self.up3 = block(128 + 96, 96)
        self.up2 = block(96 + 48, 64)
        self.upsample = nn.Upsample(scale_factor=2, mode='nearest')
        self.heatmap = nn.Conv2d(64, classes, 1)
        self.direction = nn.Conv2d(64, 2, 1)
        self.offset = nn.Conv2d(64, 2, 1)
        nn.init.constant_(self.heatmap.bias, -4.0)   # start by predicting "no tool"

    def forward(self, x):
        x2 = self.down2(self.down1(x))
        x3 = self.down3(x2)
        x4 = self.down4(x3)
        y = self.up3(torch.cat([self.upsample(x4), x3], 1))
        y = self.up2(torch.cat([self.upsample(y), x2], 1))
        return torch.sigmoid(self.heatmap(y)), self.direction(y), self.offset(y)
