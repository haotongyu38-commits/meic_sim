# -*- coding: utf-8 -*-
"""导入用户的 R9 三模型视觉（复用 nvwa_update/r9 的参考管线）。

三模型（与 nvwa_132_clean / test_r9_three_yolo_live.py 一致）：
  1. detect  R9_Detect_640.pt   640 检测框 + 8 关键点（3 类 block350_red/block350_blue/top200）
  2. seg     R9_Seg_640.pt      640 实例分割（同 3 类）
  3. pose    R9_Pose_Kpt8_384.pt 384 立方体 8 关键点（单类 cube），在分割 ROI 上推理

本模块只吃相机图像（观测），绝不吃仿真真值/塔位。类别名与 nvwa_133 一致。
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np

R9_DIR = Path(os.environ.get("MEIC_R9_DIR", str(Path(__file__).resolve().parents[1] / "weights/R9_Three_Models_B131"))).expanduser()
DETECT_MODEL = R9_DIR / "R9_Detect_640.pt"
SEG_MODEL = R9_DIR / "R9_Seg_640.pt"
POSE_MODEL = R9_DIR / "R9_Pose_Kpt8_384.pt"

CLASS_NAMES = ["block350_red", "block350_blue", "top200"]
EDGES = [(i, (i + 1) % 4) for i in range(4)] + [(i + 4, (i + 1) % 4 + 4) for i in range(4)] + [(i, i + 4) for i in range(4)]


def crop_roi(im: np.ndarray, mask: np.ndarray, size: int = 384):
    """按参考脚本的像素边仿射约定裁剪分割 ROI。返回 (patch, 逆仿射)。"""
    yy, xx = np.nonzero(mask)
    if not len(xx):
        raise ValueError("empty mask")
    box = np.array([xx.min(), yy.min(), xx.max() + 1, yy.max() + 1], float)
    side = max(box[2:] - box[:2]) * 1.30
    f = size / side
    t = np.array([size / 2, size / 2]) - f * (box[:2] + box[2:]) / 2
    E = np.array([[f, 0, t[0]], [0, f, t[1]]], dtype=float)
    A = E.copy()
    A[:, 2] += (f - 1) / 2
    m = cv2.dilate(mask.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    isolated = np.where(m[..., None] > 0, im, 114).astype(np.uint8)
    patch = cv2.warpAffine(isolated, A, (size, size), flags=cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=(114, 114, 114))
    return patch, cv2.invertAffineTransform(E)


class R9Vision:
    """加载 R9 三模型，提供 detect / segment / pose_roi。"""

    def __init__(self, detect_conf: float = 0.45, seg_conf: float = 0.30, pose_conf: float = 0.25):
        from ultralytics import YOLO
        self.detect = YOLO(str(DETECT_MODEL))
        self.seg = YOLO(str(SEG_MODEL))
        self.pose = YOLO(str(POSE_MODEL))
        self.detect_conf = detect_conf
        self.seg_conf = seg_conf
        self.pose_conf = pose_conf

    @property
    def names(self):
        return self.detect.names

    def detect_boxes(self, image_bgr: np.ndarray) -> List[dict]:
        """检测框 + 关键点。"""
        r = self.detect(image_bgr, conf=self.detect_conf, verbose=False)
        out = []
        for res in r:
            if res.boxes is None:
                continue
            kpt = res.keypoints.xy if res.keypoints is not None else None
            for i, b in enumerate(res.boxes):
                out.append({
                    "class": res.names.get(int(b.cls[0]), str(int(b.cls[0]))),
                    "class_id": int(b.cls[0]),
                    "confidence": float(b.conf[0]),
                    "xyxy": [round(float(v), 1) for v in b.xyxy[0].tolist()],
                    "keypoints": kpt[i].tolist() if kpt is not None else None,
                })
        return out

    def segment_masks(self, image_bgr: np.ndarray) -> List[dict]:
        """实例分割掩膜。"""
        r = self.seg(image_bgr, conf=self.seg_conf, verbose=False)
        out = []
        for res in r:
            if res.masks is None or res.boxes is None:
                continue
            for i, b in enumerate(res.boxes):
                mask = res.masks.data[i].cpu().numpy() > 0.5
                out.append({
                    "class": res.names.get(int(b.cls[0]), str(int(b.cls[0]))),
                    "class_id": int(b.cls[0]),
                    "confidence": float(b.conf[0]),
                    "mask": mask,
                })
        return out

    def pose_roi(self, image_bgr: np.ndarray, mask: np.ndarray) -> List[float]:
        """对分割 ROI 跑立方体 8 关键点，返回原图坐标（xy 列表）。"""
        patch, inv = crop_roi(image_bgr, mask)
        r = self.pose(patch, conf=self.pose_conf, verbose=False)
        res = r[0]
        if res.keypoints is None or res.boxes is None or len(res.boxes) == 0:
            return []
        kpt = res.keypoints.xy[0].cpu().numpy()
        xy = np.asarray(kpt) @ inv[:2, :2].T + inv[:2, 2]
        return xy.tolist()


if __name__ == "__main__":
    import sys
    from PIL import Image
    img = np.array(Image.open(sys.argv[1]).convert("RGB"))[:, :, ::-1]
    v = R9Vision()
    print("names:", v.names)
    for d in v.detect_boxes(img):
        print("detect:", d["class"], round(d["confidence"], 2), d["xyxy"])
