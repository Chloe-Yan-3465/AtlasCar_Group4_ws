import json
import time
from typing import Any, Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from atlas_car.shm_utils import JsonSharedMemoryReader


class PerceptionBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("perception_bridge_node")
        self.declare_parameter("yolo_shm_name", "atlas_yolo_result")
        self.declare_parameter("lane_shm_name", "atlas_lane_result")
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("stale_timeout", 0.5)

        yolo_name = str(self.get_parameter("yolo_shm_name").value)
        lane_name = str(self.get_parameter("lane_shm_name").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout").value)

        self.yolo_reader = JsonSharedMemoryReader(yolo_name)
        self.lane_reader = JsonSharedMemoryReader(lane_name)

        self.det_pub = self.create_publisher(String, "/perception/detections_json", 10)
        self.lane_pub = self.create_publisher(String, "/perception/lane_json", 10)
        self.status_pub = self.create_publisher(String, "/perception/status_json", 10)

        self.last_yolo_obj: Optional[Dict[str, Any]] = None
        self.last_yolo_stamp_ns: int = 0
        self.last_lane_obj: Optional[Dict[str, Any]] = None
        self.last_lane_stamp_ns: int = 0

        timer_period = 1.0 / max(1.0, publish_rate)
        self.timer = self.create_timer(timer_period, self._timer_cb)
        self.get_logger().info("Perception bridge started")

    def _read_or_default(
        self,
        reader: JsonSharedMemoryReader,
        last_obj: Optional[Dict[str, Any]],
        default_obj: Dict[str, Any],
    ) -> Dict[str, Any]:
        ok, obj, meta = reader.read_json()
        if ok and isinstance(obj, dict):
            obj.setdefault("stamp_ns", int(meta.get("stamp_ns", time.time_ns())))
            obj.setdefault("valid", True)
            return obj
        if last_obj is not None:
            return last_obj
        return default_obj

    def _is_stale(self, stamp_ns: int) -> bool:
        if stamp_ns <= 0:
            return True
        age = (time.time_ns() - stamp_ns) / 1e9
        return age > self.stale_timeout

    def _timer_cb(self) -> None:
        now_ns = time.time_ns()
        yolo_default = {"seq": -1, "stamp_ns": now_ns, "valid": False, "detections": []}
        lane_default = {
            "seq": -1,
            "stamp_ns": now_ns,
            "valid": False,
            "lane_visible": False,
            "center_offset": 0.0,
            "heading_error": 0.0,
            "confidence": 0.0,
        }

        yolo_obj = self._read_or_default(self.yolo_reader, self.last_yolo_obj, yolo_default)
        lane_obj = self._read_or_default(self.lane_reader, self.last_lane_obj, lane_default)

        yolo_stamp = int(yolo_obj.get("stamp_ns", 0))
        lane_stamp = int(lane_obj.get("stamp_ns", 0))
        yolo_stale = self._is_stale(yolo_stamp)
        lane_stale = self._is_stale(lane_stamp)
        if yolo_stale:
            yolo_obj["valid"] = False
        if lane_stale:
            lane_obj["valid"] = False
            lane_obj["lane_visible"] = False

        self.last_yolo_obj = yolo_obj
        self.last_lane_obj = lane_obj
        self.last_yolo_stamp_ns = yolo_stamp
        self.last_lane_stamp_ns = lane_stamp

        self.det_pub.publish(String(data=json.dumps(yolo_obj, ensure_ascii=False)))
        self.lane_pub.publish(String(data=json.dumps(lane_obj, ensure_ascii=False)))

        status = {
            "stamp_ns": now_ns,
            "yolo_valid": bool(yolo_obj.get("valid", False)),
            "yolo_stale": yolo_stale,
            "lane_valid": bool(lane_obj.get("valid", False)),
            "lane_stale": lane_stale,
            "yolo_stamp_ns": yolo_stamp,
            "lane_stamp_ns": lane_stamp,
        }
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

        if yolo_stale or lane_stale:
            self.get_logger().warning(
                f"Perception stale status: yolo_stale={yolo_stale}, lane_stale={lane_stale}",
                throttle_duration_sec=1.0,
            )

    def destroy_node(self) -> bool:
        self.yolo_reader.close()
        self.lane_reader.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
