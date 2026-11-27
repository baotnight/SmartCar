"""Round 2: fixed labels and identical OpenCV/NCNN preprocessing."""
from pathlib import Path
import cv2
import numpy as np
import torch
from torch import nn
from torchvision.models import mobilenet_v3_small, MobileNet_V3_Small_Weights

ROOT = Path(__file__).resolve().parent
LABELS = ["武器", "物资", "交通工具"]
ALIASES = {"武器": 0, "物资": 1, "载具": 2, "交通工具": 2}
SIZE = 64
MEAN = np.array([123.675, 116.28, 103.53], np.float32)
NORM = np.array([1/(255*.229), 1/(255*.224), 1/(255*.225)], np.float32)

class Classifier(nn.Module):
    def __init__(self, pretrained=False):
        super().__init__()
        base = mobilenet_v3_small(weights=MobileNet_V3_Small_Weights.DEFAULT if pretrained else None)
        self.features = base.features
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Sequential(nn.Dropout(.15), nn.Linear(576, 3))

    def forward(self, x):
        return self.head(self.pool(self.features(x)).flatten(1))

def read_rgb(path):
    bgr = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None: raise ValueError(f"Unreadable image: {path}")
    return cv2.cvtColor(cv2.resize(bgr, (SIZE, SIZE), interpolation=cv2.INTER_LANCZOS4), cv2.COLOR_BGR2RGB)

def tensor(rgb):
    return torch.from_numpy(((rgb.astype(np.float32)-MEAN)*NORM).transpose(2,0,1).copy())

def load_model(path, device="cpu"):
    state = torch.load(path, map_location="cpu", weights_only=False)
    if state["labels"] != LABELS: raise ValueError("Label order mismatch")
    net = Classifier(); net.load_state_dict(state["model"])
    return net.to(device).eval()
