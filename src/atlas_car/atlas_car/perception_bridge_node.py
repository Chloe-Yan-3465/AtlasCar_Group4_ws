import json
import time
from typing import Any, Dict, Optional

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from atlas_car.shm_utils import ImageSharedMemoryReader, JsonSharedMemoryReader


class PerceptionBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("perception_bridge_node")
        self.declare_parameter("yolo_shm_name", "atlas_yolo_result")
        self.declare_parameter("lane_shm_name", "atlas_lane_result")
        self.declare_parameter("image_shm_name", "atlas_camera_frame")
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("stale_timeout", 0.5)

        yolo_name = str(self.get_parameter("yolo_shm_name").value)
        lane_name = str(self.get_parameter("lane_shm_name").value)
        image_name = str(self.get_parameter("image_shm_name").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout").value)

        self.yolo_reader = JsonSharedMemoryReader(yolo_name)
        self.lane_reader = JsonSharedMemoryReader(lane_name)
        self.image_reader = ImageSharedMemoryReader(image_name)
        self.bridge = CvBridge()

        self.det_pub = self.create_publisher(
            String, "/perception/detections_json", 10
        )
        self.lane_pub = self.create_publisher(
            String, "/perception/lane_json", 10
        )
        self.status_pub = self.create_publisher(
            String, "/perception/status_json", 10
        )
        self.overlay_pub = self.create_publisher(
            Image, "/perception/overlay_image", 10
        )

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
            obj.setdefault(
                "stamp_ns", int(meta.get("stamp_ns", time.time_ns()))
            )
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

    @staticmethod
    def _draw_detections(frame, detections) -> None:
        class_styles = {
            "person": ((0, 0, 255), "person"),
            "back": ((255, 128, 0), "back landmark"),
            "cross": ((0, 255, 255), "crosswalk"),
            "right": ((255, 0, 255), "right landmark"),
            "left": ((255, 255, 0), "left landmark"),
            "p": ((0, 165, 255), "parking landmark"),
        }
        height, width = frame.shape[:2]
        for det in detections:
            try:
                bbox = det.get("bbox", [])
                if not isinstance(bbox, list) or len(bbox) != 4:
                    continue
                x1, y1, x2, y2 = [int(v) for v in bbox]
                class_name = str(det.get("class_name", ""))
                confidence = float(det.get("confidence", 0.0))
            except Exception:
                continue
            x1 = max(0, min(width - 1, x1))
            x2 = max(0, min(width - 1, x2))
            y1 = max(0, min(height - 1, y1))
            y2 = max(0, min(height - 1, y2))
            color, display_name = class_styles.get(
                class_name, ((0, 255, 0), class_name)
            )
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            label = f"{display_name} {confidence:.2f}"
            (text_w, text_h), baseline = cv2.getTextSize(
                label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1
            )
            label_top = max(0, y1 - text_h - baseline - 4)
            cv2.rectangle(
                frame,
                (x1, label_top),
                (min(width - 1, x1 + text_w + 6), y1),
                color,
                -1,
            )
            cv2.putText(
                frame,
                label,
                (x1 + 3, max(text_h, y1 - baseline - 2)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 0),
                1,
                cv2.LINE_AA,
            )

    @staticmethod
    def _draw_lane(frame, lane_obj: Dict[str, Any]) -> None:
        height, width = frame.shape[:2]
        y_ref = height - 1
        y_top = int(height * 0.35)

        def draw_model_line(line_obj: Any, color) -> None:
            if not isinstance(line_obj, dict):
                return
            try:
                points = line_obj.get("points")
                if isinstance(points, list) and len(points) >= 2:
                    # Points are original-image pixels published by the model
                    # postprocessor. Draw those output coordinates directly.
                    p1 = (int(round(float(points[0][0]))), int(round(float(points[0][1]))))
                    p2 = (int(round(float(points[1][0]))), int(round(float(points[1][1]))))
                else:
                    # Backward compatibility with old shared-memory results.
                    k_val = float(line_obj["k"])
                    b_val = float(line_obj["b"])
                    p1 = (int(round(k_val * y_ref + b_val)), y_ref)
                    p2 = (int(round(k_val * y_top + b_val)), y_top)
            except (IndexError, KeyError, TypeError, ValueError):
                return
            visible, clipped_p1, clipped_p2 = cv2.clipLine(
                (0, 0, width, height), p1, p2
            )
            if visible:
                cv2.line(
                    frame,
                    clipped_p1,
                    clipped_p2,
                    color,
                    3,
                    cv2.LINE_AA,
                )

        if bool(lane_obj.get("lane_visible", False)):
            draw_model_line(lane_obj.get("left_line"), (0, 255, 255))
            draw_model_line(lane_obj.get("right_line"), (0, 255, 255))

        # Vehicle heading is defined by the image centre line, independent of
        # the inferred lane centre/heading. Draw it even when no lane is seen.
        center_x = width // 2
        heading_top = int(height * 0.45)
        heading_color = (255, 0, 0)
        cv2.arrowedLine(
            frame,
            (center_x, y_ref),
            (center_x, heading_top),
            heading_color,
            3,
            cv2.LINE_AA,
            tipLength=0.08,
        )
        cv2.putText(
            frame,
            "vehicle heading",
            (min(center_x + 8, width - 150), heading_top + 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            heading_color,
            1,
            cv2.LINE_AA,
        )

    def _publish_overlay(
        self, yolo_obj: Dict[str, Any], lane_obj: Dict[str, Any]
    ) -> None:
        ok, frame, _ = self.image_reader.read()
        if not ok or frame is None:
            return
        overlay = frame.copy()
        if bool(yolo_obj.get("valid", False)):
            detections = yolo_obj.get("detections", [])
            if isinstance(detections, list):
                self._draw_detections(overlay, detections)
        # The vehicle heading remains useful when lane inference is invalid;
        # model lane lines themselves are gated by lane_visible.
        self._draw_lane(overlay, lane_obj)
        msg = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        self.overlay_pub.publish(msg)

    def _timer_cb(self) -> None:
        now_ns = time.time_ns()
        yolo_default = {
            "seq": -1,
            "stamp_ns": now_ns,
            "valid": False,
            "detections": [],
        }
        lane_default = {
            "seq": -1,
            "stamp_ns": now_ns,
            "valid": False,
            "lane_visible": False,
            "center_offset": 0.0,
            "heading_error": 0.0,
            "confidence": 0.0,
        }

        yolo_obj = self._read_or_default(
            self.yolo_reader, self.last_yolo_obj, yolo_default
        )
        lane_obj = self._read_or_default(
            self.lane_reader, self.last_lane_obj, lane_default
        )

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

        self.det_pub.publish(
            String(data=json.dumps(yolo_obj, ensure_ascii=False))
        )
        self.lane_pub.publish(
            String(data=json.dumps(lane_obj, ensure_ascii=False))
        )
        self._publish_overlay(yolo_obj, lane_obj)

        status = {
            "stamp_ns": now_ns,
            "yolo_valid": bool(yolo_obj.get("valid", False)),
            "yolo_stale": yolo_stale,
            "lane_valid": bool(lane_obj.get("valid", False)),
            "lane_stale": lane_stale,
            "yolo_stamp_ns": yolo_stamp,
            "lane_stamp_ns": lane_stamp,
        }
        self.status_pub.publish(
            String(data=json.dumps(status, ensure_ascii=False))
        )

        if yolo_stale or lane_stale:
            self.get_logger().warning(
                (
                    "Perception stale status: "
                    f"yolo_stale={yolo_stale}, lane_stale={lane_stale}"
                ),
                throttle_duration_sec=1.0,
            )

    def destroy_node(self) -> bool:
        self.yolo_reader.close()
        self.lane_reader.close()
        self.image_reader.close()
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
