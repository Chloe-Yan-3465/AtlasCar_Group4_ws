from typing import Any, Dict, List


def build_yolo_result(seq: int, stamp_ns: int, valid: bool, detections: List[Dict[str, Any]]) -> Dict[str, Any]:
    return {
        "seq": int(seq),
        "stamp_ns": int(stamp_ns),
        "valid": bool(valid),
        "detections": detections if isinstance(detections, list) else [],
    }


def build_lane_result(
    seq: int,
    stamp_ns: int,
    valid: bool,
    lane_visible: bool,
    center_offset: float,
    heading_error: float,
    confidence: float,
) -> Dict[str, Any]:
    return {
        "seq": int(seq),
        "stamp_ns": int(stamp_ns),
        "valid": bool(valid),
        "lane_visible": bool(lane_visible),
        "center_offset": float(center_offset),
        "heading_error": float(heading_error),
        "confidence": float(confidence),
    }

