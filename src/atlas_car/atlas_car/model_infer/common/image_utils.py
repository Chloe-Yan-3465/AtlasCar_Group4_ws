from typing import Dict, Tuple

import cv2
import numpy as np


def letterbox(
    image_bgr: np.ndarray,
    target_size: Tuple[int, int],
    color: Tuple[int, int, int] = (114, 114, 114),
) -> Tuple[np.ndarray, Dict]:
    """Resize with unchanged aspect ratio and padding."""
    in_h, in_w = image_bgr.shape[:2]
    tar_w, tar_h = int(target_size[0]), int(target_size[1])
    ratio = min(tar_w / max(in_w, 1), tar_h / max(in_h, 1))
    new_w, new_h = int(round(in_w * ratio)), int(round(in_h * ratio))

    resized = cv2.resize(image_bgr, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    pad_w = tar_w - new_w
    pad_h = tar_h - new_h
    left = int(round(pad_w / 2.0 - 0.1))
    right = int(round(pad_w / 2.0 + 0.1))
    top = int(round(pad_h / 2.0 - 0.1))
    bottom = int(round(pad_h / 2.0 + 0.1))
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)

    meta = {
        "orig_shape": (in_h, in_w),
        "input_shape": (tar_h, tar_w),
        "scale": ratio,
        "pad": (left, top),
    }
    return padded, meta


def clip_boxes_xyxy(boxes: np.ndarray, image_shape_hw: Tuple[int, int]) -> np.ndarray:
    h, w = image_shape_hw
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, max(w - 1, 0))
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, max(h - 1, 0))
    return boxes


def scale_boxes_back(boxes_xyxy: np.ndarray, meta: Dict) -> np.ndarray:
    """Map boxes from letterboxed input back to original frame coordinates."""
    if boxes_xyxy.size == 0:
        return boxes_xyxy
    ratio = float(meta["scale"])
    pad_x, pad_y = meta["pad"]
    orig_h, orig_w = meta["orig_shape"]
    out = boxes_xyxy.astype(np.float32).copy()
    out[:, [0, 2]] -= float(pad_x)
    out[:, [1, 3]] -= float(pad_y)
    out[:, :4] /= max(ratio, 1e-6)
    out = clip_boxes_xyxy(out, (orig_h, orig_w))
    return out


def bbox_iou_xyxy(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax1, ay1, ax2, ay2 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    bx1, by1, bx2, by2 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    inter_x1 = np.maximum(ax1, bx1)
    inter_y1 = np.maximum(ay1, by1)
    inter_x2 = np.minimum(ax2, bx2)
    inter_y2 = np.minimum(ay2, by2)
    inter_w = np.maximum(inter_x2 - inter_x1, 0.0)
    inter_h = np.maximum(inter_y2 - inter_y1, 0.0)
    inter = inter_w * inter_h
    area_a = np.maximum(ax2 - ax1, 0.0) * np.maximum(ay2 - ay1, 0.0)
    area_b = np.maximum(bx2 - bx1, 0.0) * np.maximum(by2 - by1, 0.0)
    union = area_a + area_b - inter + 1e-6
    return inter / union


def nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float) -> np.ndarray:
    if boxes.size == 0:
        return np.array([], dtype=np.int64)
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        ious = bbox_iou_xyxy(boxes[i : i + 1], boxes[rest]).reshape(-1)
        order = rest[ious < iou_threshold]
    return np.array(keep, dtype=np.int64)

