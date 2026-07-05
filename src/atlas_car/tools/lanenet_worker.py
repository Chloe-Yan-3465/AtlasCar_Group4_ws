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

from atlas_car.model_infer.common.result_schema import build_lane_result
from atlas_car.model_infer.lanenet.lane_detector import LaneDetector
from atlas_car.shm_utils import ImageSharedMemoryReader, JsonSharedMemoryWriter


class LaneWorker:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.seq = 0
        self.reader = ImageSharedMemoryReader(args.shm_image_name)
        self.writer = JsonSharedMemoryWriter(args.shm_result_name, size=65536)
        self.detector: Optional[LaneDetector] = None

    def load_model(self) -> None:
        self.detector = LaneDetector(
            model_path=self.args.model_path,
            input_size=(self.args.input_width, self.args.input_height),
            backend=self.args.backend,
            device_id=self.args.device_id,
        )
        self.detector.load()
        print(f"[LANE_WORKER] model loaded: {self.args.model_path}")

    def run(self) -> None:
        if self.detector is None:
            raise RuntimeError("LaneDetector not loaded")
        period = 1.0 / max(1.0, self.args.rate)
        stale_timeout = 1.0 / max(1.0, self.args.rate) * 2.0

        try:
            while True:
                loop_start = time.time()
                self.seq += 1
                now_ns = time.time_ns()
                ok, frame, meta = self.reader.read()
                frame_stamp_ns = int(meta.get("stamp_ns", now_ns)) if isinstance(meta, dict) else now_ns
                age_sec = (now_ns - frame_stamp_ns) / 1e9

                if (not ok) or frame is None or age_sec > stale_timeout:
                    payload = build_lane_result(self.seq, now_ns, False, False, 0.0, 0.0, 0.0)
                    self.writer.write(payload, stamp_ns=now_ns)
                else:
                    try:
                        lane = self.detector.infer(frame)
                        payload = build_lane_result(
                            self.seq,
                            frame_stamp_ns,
                            True,
                            bool(lane.get("lane_visible", False)),
                            float(lane.get("center_offset", 0.0)),
                            float(lane.get("heading_error", 0.0)),
                            float(lane.get("confidence", 0.0)),
                        )
                    except Exception as exc:
                        print(f"[LANE_WORKER] infer loop error: {exc}")
                        payload = build_lane_result(self.seq, now_ns, False, False, 0.0, 0.0, 0.0)
                    self.writer.write(payload, stamp_ns=now_ns)

                elapsed = time.time() - loop_start
                sleep_s = period - elapsed
                if sleep_s > 0:
                    time.sleep(sleep_s)
        except KeyboardInterrupt:
            print("[LANE_WORKER] stopped by keyboard interrupt")

    def close(self) -> None:
        self.reader.close()
        self.writer.close()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="LaneNet worker (shared-memory, non-ROS)")
    parser.add_argument("--model_path", default="src/atlas_car/models/lanenet.onnx")
    parser.add_argument("--input_width", type=int, default=512)
    parser.add_argument("--input_height", type=int, default=256)
    parser.add_argument("--backend", default="auto")
    parser.add_argument("--device_id", type=int, default=0)
    parser.add_argument("--shm_image_name", default="atlas_camera_frame")
    parser.add_argument("--shm_result_name", default="atlas_lane_result")
    parser.add_argument("--rate", type=float, default=15.0)
    return parser


def main() -> None:
    args = build_arg_parser().parse_args()
    worker = LaneWorker(args)
    try:
        worker.load_model()
    except Exception as exc:
        print(f"[LANE_WORKER] model load failed: {exc}")
        raise SystemExit(1)

    try:
        worker.run()
    finally:
        worker.close()


if __name__ == "__main__":
    main()
