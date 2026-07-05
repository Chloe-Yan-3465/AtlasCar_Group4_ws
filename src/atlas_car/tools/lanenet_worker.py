#!/usr/bin/env python3
import argparse
import os
import random
import sys
import time
from typing import Any, Dict

import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.abspath(os.path.join(THIS_DIR, ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from atlas_car.shm_utils import ImageSharedMemoryReader, JsonSharedMemoryWriter


class LaneNetWorker:
    def __init__(self, output_name: str) -> None:
        self.model = self.load_model()
        self.seq = 0
        self.out_writer = JsonSharedMemoryWriter(output_name, size=65536)

    def load_model(self) -> Any:
        # Reserved for future real LaneNet model loading.
        return None

    def infer(self, frame: np.ndarray) -> Dict[str, Any]:
        # Mock lane output for interface validation.
        lane_visible = random.random() > 0.1
        return {
            "lane_visible": lane_visible,
            "center_offset": round(random.uniform(-0.15, 0.15), 4) if lane_visible else 0.0,
            "heading_error": round(random.uniform(-0.10, 0.10), 4) if lane_visible else 0.0,
            "confidence": round(random.uniform(0.75, 0.95), 3) if lane_visible else 0.0,
        }

    def close(self) -> None:
        self.out_writer.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="LaneNet worker (non-ROS)")
    parser.add_argument("--image-shm-name", default="atlas_camera_frame")
    parser.add_argument("--result-shm-name", default="atlas_lane_result")
    parser.add_argument("--rate", type=float, default=15.0)
    args = parser.parse_args()

    image_reader = ImageSharedMemoryReader(args.image_shm_name)
    worker = LaneNetWorker(args.result_shm_name)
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
                    "lane_visible": False,
                    "center_offset": 0.0,
                    "heading_error": 0.0,
                    "confidence": 0.0,
                }
            else:
                lane = worker.infer(frame)
                obj = {
                    "seq": worker.seq,
                    "stamp_ns": int(meta.get("stamp_ns", stamp_ns)),
                    "valid": True,
                    "lane_visible": bool(lane["lane_visible"]),
                    "center_offset": float(lane["center_offset"]),
                    "heading_error": float(lane["heading_error"]),
                    "confidence": float(lane["confidence"]),
                }
            worker.out_writer.write(obj, stamp_ns=stamp_ns)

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
