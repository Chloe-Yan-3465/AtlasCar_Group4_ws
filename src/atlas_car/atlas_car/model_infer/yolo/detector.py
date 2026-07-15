from typing import List, Optional, Tuple

import numpy as np

from atlas_car.model_infer.common.onnx_backend import create_infer_session
from atlas_car.model_infer.yolo.labels import load_labels
from atlas_car.model_infer.yolo.postprocess import postprocess_yolo
from atlas_car.model_infer.yolo.preprocess import preprocess_yolo


class YoloDetector:
    def __init__(
        self,
        model_path: str,
        label_path: Optional[str] = None,
        input_size: Tuple[int, int] = (640, 640),
        conf_threshold: float = 0.4,
        iou_threshold: float = 0.45,
        backend: str = "auto",
        device_id: int = 0,
    ) -> None:
        self.model_path = model_path
        self.label_path = label_path
        self.input_size = input_size
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        self.backend = backend
        self.device_id = int(device_id)

        self.session = None
        self.labels: List[str] = []

    def load(self) -> None:
        self.session = create_infer_session(
            model_path=self.model_path,
            backend=self.backend,
            providers=["CPUExecutionProvider"],
            device_id=self.device_id,
        )
        self.session.load()
        self.labels = load_labels(self.label_path) if self.label_path else []

    def infer(self, frame_bgr: np.ndarray) -> List[dict]:
        try:
            if self.session is None:
                raise RuntimeError("YoloDetector not loaded")
            input_tensor, meta = preprocess_yolo(frame_bgr, self.input_size)
            outputs = self.session.infer(input_tensor)
            return postprocess_yolo(
                outputs=outputs,
                meta=meta,
                labels=self.labels,
                conf_threshold=self.conf_threshold,
                iou_threshold=self.iou_threshold,
            )
        except Exception as exc:
            print(f"[YOLO_DETECTOR] infer error: {exc}")
            return []
