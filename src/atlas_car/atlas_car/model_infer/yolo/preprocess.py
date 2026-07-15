from typing import Dict, Tuple

import numpy as np

from atlas_car.model_infer.common.image_utils import letterbox


def preprocess_yolo(frame_bgr: np.ndarray, input_size: Tuple[int, int]) -> Tuple[np.ndarray, Dict]:
    """BGR frame -> NCHW float32 tensor in [0,1]."""
    boxed, meta = letterbox(frame_bgr, target_size=input_size)
    rgb = boxed[:, :, ::-1]
    chw = np.transpose(rgb, (2, 0, 1)).astype(np.float32) / 255.0
    input_tensor = np.expand_dims(chw, axis=0)
    return np.ascontiguousarray(input_tensor), meta

