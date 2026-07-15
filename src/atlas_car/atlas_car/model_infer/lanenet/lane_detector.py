from typing import Dict, Tuple

import numpy as np

from atlas_car.model_infer.common.onnx_backend import create_infer_session
from atlas_car.model_infer.lanenet.postprocess import postprocess_lanenet
from atlas_car.model_infer.lanenet.preprocess import preprocess_lanenet


class LaneDetector:
    def __init__(
        self,
        model_path: str,
        input_size: Tuple[int, int] = (512, 256),
        backend: str = "auto",
        device_id: int = 0,
    ) -> None:
        self.model_path = model_path
        self.input_size = input_size
        self.backend = backend
        self.device_id = int(device_id)
        self.session = None

    def load(self) -> None:
        self.session = create_infer_session(
            model_path=self.model_path,
            backend=self.backend,
            providers=["CPUExecutionProvider"],
            device_id=self.device_id,
        )
        self.session.load()

    def infer(self, frame_bgr: np.ndarray) -> Dict:
        default = {
            "lane_visible": False,
            "center_offset": 0.0,
            "heading_error": 0.0,
            "confidence": 0.0,
            "left_line": None,
            "right_line": None,
        }
        try:
            if self.session is None:
                raise RuntimeError("LaneDetector not loaded")
            input_tensor, meta = preprocess_lanenet(frame_bgr, self.input_size)
            outputs = self.session.infer(input_tensor)
            result = postprocess_lanenet(outputs, meta)
            return {
                "lane_visible": bool(result.get("lane_visible", False)),
                "center_offset": float(result.get("center_offset", 0.0)),
                "heading_error": float(result.get("heading_error", 0.0)),
                "confidence": float(result.get("confidence", 0.0)),
                "left_line": result.get("left_line"),
                "right_line": result.get("right_line"),
            }
        except Exception as exc:
            print(f"[LANE_DETECTOR] infer error: {exc}")
            return default
