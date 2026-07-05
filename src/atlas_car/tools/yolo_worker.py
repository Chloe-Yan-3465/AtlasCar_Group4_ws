#!/usr/bin/env python3
import argparse
import json
import os
import random
import sys
import time
from typing import Any, Dict, List

import cv2
import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.abspath(os.path.join(THIS_DIR, ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from atlas_car.shm_utils import ImageSharedMemoryReader, JsonSharedMemoryWriter


class YoloWorker:
    def __init__(self, output_name: str) -> None:
        self.model = self.load_model()
        self.seq = 0
        self.out_writer = JsonSharedMemoryWriter(output_name, size=65536)

    def load_model(self) -> Any:
        # Reserved for future real YOLO model loading.
        return None

    def infer(self, frame: np.ndarray) -> List[Dict[str, Any]]:
        # Mock detections for integration testing before real model is attached.
        h, w = frame.shape[:2]
        dets: List[Dict[str, Any]] = []
        if random.random() > 0.65:
            x1 = int(0.2 * w)
            y1 = int(0.2 * h)
            x2 = int(0.45 * w)
            y2 = int(0.6 * h)
            dets.append(
                {
                    "class_name": "cone",
                    "confidence": round(random.uniform(0.70, 0.98), 3),
                    "bbox": [x1, y1, x2, y2],
                }
            )
        return dets

    def close(self) -> None:
        self.out_writer.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="YOLO worker (non-ROS)")
    parser.add_argument("--image-shm-name", default="atlas_camera_frame")
    parser.add_argument("--result-shm-name", default="atlas_yolo_result")
    parser.add_argument("--rate", type=float, default=15.0)
    args = parser.parse_args()

    image_reader = ImageSharedMemoryReader(args.image_shm_name)
    worker = YoloWorker(args.result_shm_name)
    period = 1.0 / max(1.0, args.rate)

    try:
        while True:
            loop_start = time.time()
            ok, frame, meta = image_reader.read()
            stamp_ns = time.time_ns()
            worker.seq += 1
            if not ok or frame is None:
                obj = {
                    "seq": worker.seq,
                    "stamp_ns": stamp_ns,
                    "valid": False,
                    "detections": [],
                }
                worker.out_writer.write(obj, stamp_ns=stamp_ns)
            else:
                detections = worker.infer(frame)
                obj = {
                    "seq": worker.seq,
                    "stamp_ns": int(meta.get("stamp_ns", stamp_ns)),
                    "valid": True,
                    "detections": detections,
                }
                worker.out_writer.write(json.dumps(obj, ensure_ascii=False), stamp_ns=stamp_ns)

            elapsed = time.time() - loop_start
            sleep_s = period - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        image_reader.close()
        worker.close()


if __name__ == "__main__":
    main()
