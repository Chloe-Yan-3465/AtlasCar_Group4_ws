from typing import Dict, Tuple

import cv2
import numpy as np


def preprocess_lanenet(frame_bgr: np.ndarray, input_size: Tuple[int, int]) -> Tuple[np.ndarray, Dict]:
    """OpenCV BGR frame -> RGB NCHW float32 normalized to [-1, 1]."""
    in_h, in_w = frame_bgr.shape[:2]
    tar_w, tar_h = int(input_size[0]), int(input_size[1])
    frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    resized = cv2.resize(frame_rgb, (tar_w, tar_h), interpolation=cv2.INTER_LINEAR)
    normalized = resized.astype(np.float32) / 127.5 - 1.0
    chw = np.transpose(normalized, (2, 0, 1))
    tensor = np.expand_dims(chw, axis=0)
    meta = {
        "orig_shape": (in_h, in_w),
        "input_shape": (tar_h, tar_w),
        "scale_x": float(in_w / max(tar_w, 1)),
        "scale_y": float(in_h / max(tar_h, 1)),
    }
    return np.ascontiguousarray(tensor), meta

