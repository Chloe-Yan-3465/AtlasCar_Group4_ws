#!/usr/bin/env python3
import argparse
import os
import sys
import time
from typing import Optional

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.abspath(os.path.join(THIS_DIR, ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from atlas_car.model_infer.common.result_schema import build_yolo_result  # noqa: E402
from atlas_car.model_infer.yolo.detector import YoloDetector  # noqa: E402
from atlas_car.shm_utils import (  # noqa: E402
    ImageSharedMemoryReader,
    JsonSharedMemoryWriter,
)


class YoloWorker:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.seq = 0
        self.reader = ImageSharedMemoryReader(args.shm_image_name)
        self.writer = JsonSharedMemoryWriter(args.shm_result_name, size=65536)
        self.detector: Optional[YoloDetector] = None

    def load_model(self) -> None:
        self.detector = YoloDetector(
            model_path=self.args.model_path,
            label_path=self.args.label_path,
            input_size=(self.args.input_width, self.args.input_height),
            conf_threshold=self.args.conf_threshold,
            iou_threshold=self.args.iou_threshold,
            backend=self.args.backend,
            device_id=self.args.device_id,
        )
        self.detector.load()
        print(f"[YOLO_WORKER] model loaded: {self.args.model_path}")

    def run(self) -> None:
        if self.detector is None:
            raise RuntimeError("Detector not loaded")
        period = 1.0 / max(1.0, self.args.rate)
        stale_timeout = 1.0 / max(1.0, self.args.rate) * 2.0

        try:
            while True:
                loop_start = time.time()
                self.seq += 1
                now_ns = time.time_ns()
                ok, frame, meta = self.reader.read()
                if isinstance(meta, dict):
                    frame_stamp_ns = int(meta.get("stamp_ns", now_ns))
                else:
                    frame_stamp_ns = now_ns
                age_sec = (now_ns - frame_stamp_ns) / 1e9

                if (not ok) or frame is None or age_sec > stale_timeout:
                    payload = build_yolo_result(self.seq, now_ns, False, [])
                    self.writer.write(payload, stamp_ns=now_ns)
                else:
                    try:
                        detections = self.detector.infer(frame)
                        payload = build_yolo_result(
                            self.seq,
                            frame_stamp_ns,
                            True,
                            detections,
                        )
                    except Exception as exc:
                        print(f"[YOLO_WORKER] infer loop error: {exc}")
                        payload = build_yolo_result(self.seq, now_ns, False, [])
                    self.writer.write(payload, stamp_ns=now_ns)

                elapsed = time.time() - loop_start
                sleep_s = period - elapsed
                if sleep_s > 0:
                    time.sleep(sleep_s)
        except KeyboardInterrupt:
            print("[YOLO_WORKER] stopped by keyboard interrupt")

    def close(self) -> None:
        self.reader.close()
        self.writer.close()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="YOLO worker (shared-memory, non-ROS)"
    )
    parser.add_argument(
        "--model_path",
        default="src/atlas_car/models/yolo.onnx",
    )
    parser.add_argument(
        "--label_path",
        default="src/atlas_car/configs/labels.txt",
    )
    parser.add_argument("--input_width", type=int, default=640)
    parser.add_argument("--input_height", type=int, default=640)
    parser.add_argument("--conf_threshold", type=float, default=0.4)
    parser.add_argument("--iou_threshold", type=float, default=0.45)
    parser.add_argument("--backend", default="auto")
    parser.add_argument("--device_id", type=int, default=0)
    parser.add_argument("--shm_image_name", default="atlas_camera_frame")
    parser.add_argument("--shm_result_name", default="atlas_yolo_result")
    parser.add_argument("--rate", type=float, default=15.0)
    return parser


def main() -> None:
    args = build_arg_parser().parse_args()
    worker = YoloWorker(args)
    try:
        worker.load_model()
    except Exception as exc:
        print(f"[YOLO_WORKER] model load failed: {exc}")
        raise SystemExit(1)

    try:
        worker.run()
    finally:
        worker.close()


if __name__ == "__main__":
    main()
