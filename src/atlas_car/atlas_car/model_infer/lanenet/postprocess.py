from typing import Dict, List, Sequence, Tuple

import cv2
import numpy as np


def _extract_binary_mask(outputs: Sequence[np.ndarray]) -> np.ndarray:
    if not outputs:
        return np.zeros((0, 0), dtype=np.uint8)
    arr = np.array(outputs[0])

    # Common LaneNet output: [N, C, H, W] logits.
    if arr.ndim == 4 and arr.shape[0] >= 1:
        if arr.shape[1] > 1:
            return np.argmax(arr[0], axis=0).astype(np.uint8)
        return (arr[0, 0] > 0.5).astype(np.uint8)
    # Alternate: [N, H, W]
    if arr.ndim == 3 and arr.shape[0] >= 1:
        return (arr[0] > 0.5).astype(np.uint8)
    # Already [H, W]
    if arr.ndim == 2:
        return (arr > 0.5).astype(np.uint8)
    return np.zeros((0, 0), dtype=np.uint8)


def _fit_lane_lines(binary_mask: np.ndarray, min_pixels: int = 500) -> List[Tuple[float, float, int]]:
    """Return lane fits as (k, b, confidence_pixels) for x = k*y + b."""
    if binary_mask.size == 0:
        return []
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(binary_mask.astype(np.uint8), connectivity=4)
    lane_results: List[Tuple[float, float, int]] = []
    for label in range(1, num_labels):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < min_pixels:
            continue
        ys, xs = np.where(labels == label)
        if len(xs) < 2:
            continue
        A = np.vstack([ys, np.ones(len(ys))]).T
        try:
            k, b = np.linalg.lstsq(A, xs, rcond=None)[0]
            lane_results.append((float(k), float(b), area))
        except np.linalg.LinAlgError:
            continue
    lane_results.sort(key=lambda item: item[2], reverse=True)
    return lane_results[:2]


def _compute_lane_metrics(
    lane_fits: List[Tuple[float, float, int]],
    frame_width: int,
    frame_height: int,
) -> Dict:
    if not lane_fits:
        return {"lane_visible": False, "center_offset": 0.0, "heading_error": 0.0, "confidence": 0.0}

    left_line = None
    right_line = None
    for k, b, conf in lane_fits:
        if k > 0 and left_line is None:
            left_line = (k, b, conf)
        elif k < 0 and right_line is None:
            right_line = (k, b, conf)

    y_ref = float(frame_height - 1)
    img_center_x = frame_width * 0.5
    confidence = float(min(1.0, sum(item[2] for item in lane_fits) / 6000.0))

    if left_line and right_line:
        lx = left_line[0] * y_ref + left_line[1]
        rx = right_line[0] * y_ref + right_line[1]
        lane_center_x = (lx + rx) * 0.5
        center_offset = (lane_center_x - img_center_x) / max(frame_width, 1)
        avg_k = (left_line[0] + right_line[0]) * 0.5
        heading_error = float(np.arctan(avg_k))
        return {
            "lane_visible": True,
            "center_offset": float(center_offset),
            "heading_error": float(heading_error),
            "confidence": confidence,
        }

    k, b, _ = lane_fits[0]
    line_x = k * y_ref + b
    center_offset = (line_x - img_center_x) / max(frame_width, 1)
    heading_error = float(np.arctan(k))
    return {
        "lane_visible": True,
        "center_offset": float(center_offset),
        "heading_error": float(heading_error),
        "confidence": confidence * 0.7,
    }


def postprocess_lanenet(outputs: Sequence[np.ndarray], meta: Dict) -> Dict:
    binary_mask = _extract_binary_mask(outputs)
    lane_fits = _fit_lane_lines(binary_mask, min_pixels=500)
    return _compute_lane_metrics(
        lane_fits=lane_fits,
        frame_width=int(meta["orig_shape"][1]),
        frame_height=int(meta["orig_shape"][0]),
    )

