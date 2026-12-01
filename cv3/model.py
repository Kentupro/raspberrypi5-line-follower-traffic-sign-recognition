"""Compact CNN for the 43 GTSRB sign classes, downstream of a detector."""

import torch
from torch import nn

from .data import CLASSES


class TrafficSignCNN(nn.Module):
    def __init__(self, num_classes=len(CLASSES)):
        super().__init__()
        blocks = []
        for incoming, outgoing in ((3, 16), (16, 32), (32, 64)):
            blocks += [nn.Conv2d(incoming, outgoing, 3, padding=1, bias=False),
                       nn.BatchNorm2d(outgoing), nn.ReLU(), nn.MaxPool2d(2)]
        self.features = nn.Sequential(*blocks)
        self.classifier = nn.Sequential(
            nn.AdaptiveAvgPool2d((4, 4)), nn.Flatten(),
            nn.Linear(64 * 4 * 4, 64), nn.ReLU(), nn.Dropout(0.2),
            nn.Linear(64, num_classes))

    def forward(self, images):
        return self.classifier(self.features(images))


def build_model(num_classes=len(CLASSES)):
    return TrafficSignCNN(num_classes)


if __name__ == "__main__":
    model = build_model()
    print(model)
    print("Parameters:", sum(p.numel() for p in model.parameters()))
    print("Input [2,3,64,64] ->", tuple(model(torch.zeros(2, 3, 64, 64)).shape))
