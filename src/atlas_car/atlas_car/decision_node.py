import json
import time
from typing import Dict, List

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("decision_node")
        self.declare_parameter("base_speed", 0.25)
        self.declare_parameter("max_speed", 0.5)
        self.declare_parameter("max_angular", 1.5)
        self.declare_parameter("kp_offset", 1.0)
        self.declare_parameter("kp_heading", 0.8)
        self.declare_parameter("stop_classes", ["stop_sign", "person", "obstacle"])
        self.declare_parameter("stop_conf_threshold", 0.6)
        self.declare_parameter("stale_timeout", 0.5)
        self.declare_parameter("control_rate", 20.0)

        self.base_speed = float(self.get_parameter("base_speed").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.kp_offset = float(self.get_parameter("kp_offset").value)
        self.kp_heading = float(self.get_parameter("kp_heading").value)
        self.stop_classes = set(self.get_parameter("stop_classes").value)
        self.stop_conf_threshold = float(self.get_parameter("stop_conf_threshold").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout").value)
        control_rate = float(self.get_parameter("control_rate").value)

        self.last_det: Dict = {"valid": False, "detections": []}
        self.last_lane: Dict = {"valid": False, "lane_visible": False}
        self.last_det_time_ns = 0
        self.last_lane_time_ns = 0

        self.create_subscription(String, "/perception/detections_json", self._det_cb, 10)
        self.create_subscription(String, "/perception/lane_json", self._lane_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.timer = self.create_timer(1.0 / max(control_rate, 1.0), self._timer_cb)
        self.get_logger().info("Decision node started")

    def _det_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_det = obj
                self.last_det_time_ns = time.time_ns()
        except Exception as exc:
            self.get_logger().warning(f"detections_json parse failed: {exc}")

    def _lane_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_lane = obj
                self.last_lane_time_ns = time.time_ns()
        except Exception as exc:
            self.get_logger().warning(f"lane_json parse failed: {exc}")

    def _stale(self, recv_ns: int) -> bool:
        if recv_ns <= 0:
            return True
        return (time.time_ns() - recv_ns) / 1e9 > self.stale_timeout

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _need_stop_from_detections(self, detections: List[Dict]) -> bool:
        for det in detections:
            try:
                class_name = str(det.get("class_name", ""))
                confidence = float(det.get("confidence", 0.0))
                if class_name in self.stop_classes and confidence >= self.stop_conf_threshold:
                    return True
            except Exception:
                continue
        return False

    def _timer_cb(self) -> None:
        cmd = Twist()
        det_stale = self._stale(self.last_det_time_ns)
        lane_stale = self._stale(self.last_lane_time_ns)
        if det_stale or lane_stale:
            self.cmd_pub.publish(cmd)
            return

        lane_valid = bool(self.last_lane.get("valid", False))
        lane_visible = bool(self.last_lane.get("lane_visible", False))
        if not lane_valid or not lane_visible:
            self.cmd_pub.publish(cmd)
            return

        det_valid = bool(self.last_det.get("valid", False))
        detections = self.last_det.get("detections", []) if det_valid else []
        if self._need_stop_from_detections(detections):
            self.cmd_pub.publish(cmd)
            return

        center_offset = float(self.last_lane.get("center_offset", 0.0))
        heading_error = float(self.last_lane.get("heading_error", 0.0))
        linear_x = self._clamp(self.base_speed, 0.0, self.max_speed)
        angular_z = -self.kp_offset * center_offset - self.kp_heading * heading_error
        angular_z = self._clamp(angular_z, -self.max_angular, self.max_angular)

        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
