from typing import Dict, List, Sequence, Tuple

import numpy as np

from atlas_car.model_infer.common.image_utils import nms_xyxy, scale_boxes_back


def _xywh_to_xyxy(xywh: np.ndarray) -> np.ndarray:
    out = np.zeros_like(xywh, dtype=np.float32)
    out[:, 0] = xywh[:, 0] - xywh[:, 2] / 2.0
    out[:, 1] = xywh[:, 1] - xywh[:, 3] / 2.0
    out[:, 2] = xywh[:, 0] + xywh[:, 2] / 2.0
    out[:, 3] = xywh[:, 1] + xywh[:, 3] / 2.0
    return out


def parse_outputs(outputs: Sequence[np.ndarray]) -> np.ndarray:
    """
    Parse model outputs into unified Nx(6+) array:
      [x, y, w, h, obj_conf, cls0, cls1, ...]

    TODO:
    - If your ONNX output layout differs, adapt this function only.
    """
    if not outputs:
        return np.zeros((0, 6), dtype=np.float32)

    pred = outputs[0]
    if pred is None:
        return np.zeros((0, 6), dtype=np.float32)

    arr = np.array(pred)
    if arr.ndim == 3:
        arr = arr[0]
    if arr.ndim != 2:
        return np.zeros((0, 6), dtype=np.float32)

    # Common already-decoded case: [x1,y1,x2,y2,score,cls]
    if arr.shape[1] == 6:
        converted = np.zeros((arr.shape[0], 6), dtype=np.float32)
        x1y1x2y2 = arr[:, :4].astype(np.float32)
        xywh = np.zeros_like(x1y1x2y2, dtype=np.float32)
        xywh[:, 0] = (x1y1x2y2[:, 0] + x1y1x2y2[:, 2]) / 2.0
        xywh[:, 1] = (x1y1x2y2[:, 1] + x1y1x2y2[:, 3]) / 2.0
        xywh[:, 2] = x1y1x2y2[:, 2] - x1y1x2y2[:, 0]
        xywh[:, 3] = x1y1x2y2[:, 3] - x1y1x2y2[:, 1]
        converted[:, :4] = xywh
        converted[:, 4] = arr[:, 4]
        class_ids = arr[:, 5].astype(np.int32)
        max_class = max(int(class_ids.max()), 0) + 1 if class_ids.size > 0 else 1
        cls_probs = np.zeros((arr.shape[0], max_class), dtype=np.float32)
        cls_probs[np.arange(arr.shape[0]), class_ids] = 1.0
        return np.concatenate([converted[:, :5], cls_probs], axis=1)

    # Expected YOLO format: [x,y,w,h,obj_conf,cls...]
    if arr.shape[1] >= 6:
        return arr.astype(np.float32)

    return np.zeros((0, 6), dtype=np.float32)


def postprocess_yolo(
    outputs: Sequence[np.ndarray],
    meta: Dict,
    labels: List[str],
    conf_threshold: float,
    iou_threshold: float,
) -> List[Dict]:
    parsed = parse_outputs(outputs)
    if parsed.size == 0:
        return []

    xywh = parsed[:, :4]
    obj_conf = parsed[:, 4]
    cls_scores = parsed[:, 5:]
    if cls_scores.size == 0:
        return []

    cls_ids = np.argmax(cls_scores, axis=1)
    cls_conf = cls_scores[np.arange(cls_scores.shape[0]), cls_ids]
    conf = obj_conf * cls_conf
    keep = conf >= conf_threshold
    if np.count_nonzero(keep) == 0:
        return []

    xywh = xywh[keep]
    conf = conf[keep]
    cls_ids = cls_ids[keep]
    boxes_xyxy = _xywh_to_xyxy(xywh)
    boxes_xyxy = scale_boxes_back(boxes_xyxy, meta)

    out_dets: List[Dict] = []
    for class_id in np.unique(cls_ids):
        cls_mask = cls_ids == class_id
        cls_boxes = boxes_xyxy[cls_mask]
        cls_scores_keep = conf[cls_mask]
        kept_idx = nms_xyxy(cls_boxes, cls_scores_keep, iou_threshold=iou_threshold)
        for idx in kept_idx:
            box = cls_boxes[idx]
            score = cls_scores_keep[idx]
            cid = int(class_id)
            class_name = labels[cid] if 0 <= cid < len(labels) else f"class_{cid}"
            out_dets.append(
                {
                    "class_name": class_name,
                    "confidence": float(score),
                    "bbox": [int(box[0]), int(box[1]), int(box[2]), int(box[3])],
                }
            )

    out_dets.sort(key=lambda item: item["confidence"], reverse=True)
    return out_dets

