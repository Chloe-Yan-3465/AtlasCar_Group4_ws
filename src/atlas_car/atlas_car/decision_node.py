import json
import time
from typing import Any, Dict

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import String

from atlas_car.decision_core import DecisionEngine


DEFAULT_PARAMS: Dict[str, Any] = {
    "control_rate": 20.0,
    "stale_timeout": 0.5,
    "image_width": 1280,
    "image_height": 720,
    "max_linear_x": 0.5,
    "max_linear_y": 0.5,
    "max_angular_z": 1.5,
    "initial_lane_side": "inner",
    "lane_cruise_speed": 0.25,
    "lane_enter_y": 360.0,
    "lane_exit_y": 320.0,
    "lane_min_angular": 0.08,
    "lane_max_angular": 1.0,
    "lane_max_angular_step": 0.08,
    "person_confidence": 0.6,
    "person_confirm_frames": 3,
    "person_clear_frames": 8,
    "person_slow_bottom_y": 0.50,
    "person_stop_bottom_y": 0.72,
    "person_slow_speed": 0.10,
    "person_min_stop_time": 1.0,
    "person_corridor_margin": 0.03,
    "person_fallback_roi_half_width": 0.20,
    "maneuver_stable_lane_frames": 5,
    "maneuver_recover_speed": 0.08,
    "maneuver_recover_timeout": 2.5,
    "left_confidence": 0.6,
    "left_confirm_frames": 3,
    "left_rearm_missing_frames": 8,
    "left_cooldown": 3.0,
    "left_approach_speed": 0.14,
    "left_approach_time": 0.8,
    "left_commit_bottom_y": 0.68,
    "left_turn_speed": 0.10,
    "left_angular_z": 0.8,
    "left_turn_time": 1.0,
    "right_confidence": 0.6,
    "right_confirm_frames": 3,
    "right_rearm_missing_frames": 8,
    "right_cooldown": 3.0,
    "right_approach_speed": 0.14,
    "right_approach_time": 0.8,
    "right_commit_bottom_y": 0.68,
    "right_turn_speed": 0.10,
    "right_angular_z": 0.8,
    "right_turn_time": 1.0,
    "back_confidence": 0.6,
    "back_confirm_frames": 3,
    "back_rearm_missing_frames": 8,
    "back_cooldown": 5.0,
    "back_approach_speed": 0.10,
    "back_approach_time": 0.8,
    "back_commit_bottom_y": 0.68,
    "back_turn_speed": 0.05,
    "back_angular_z": 1.0,
    "back_turn_time": 2.0,
    "cross_confidence": 0.6,
    "cross_confirm_frames": 3,
    "cross_rearm_missing_frames": 8,
    "cross_cooldown": 3.0,
    "cross_approach_speed": 0.14,
    "cross_approach_time": 0.8,
    "cross_commit_bottom_y": 0.65,
    "cross_passing_speed": 0.08,
    "cross_passing_time": 2.0,
    "p_confidence": 0.6,
    "p_confirm_frames": 3,
    "p_rearm_missing_frames": 8,
    "p_cooldown": 10.0,
    "p_approach_speed": 0.08,
    "p_approach_time": 1.0,
    "p_commit_bottom_y": 0.70,
    "p_shift_in_speed": 0.15,
    "p_shift_in_time": 1.5,
    "p_wait_time": 3.0,
    "p_shift_out_speed": -0.15,
    "p_shift_out_time": 1.5,
}


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("decision_node")
        for name, value in DEFAULT_PARAMS.items():
            self.declare_parameter(name, value)
        self.params = {
            name: self.get_parameter(name).value for name in DEFAULT_PARAMS
        }
        self.engine = DecisionEngine(self.params.copy())

        self.last_det: Dict[str, Any] = {"valid": False, "detections": []}
        self.last_lane: Dict[str, Any] = {"valid": False, "lane_visible": False}
        self.last_det_recv_ns = 0
        self.last_lane_recv_ns = 0

        self.create_subscription(
            String, "/perception/detections_json", self._det_cb, 10
        )
        self.create_subscription(
            String, "/perception/lane_json", self._lane_cb, 10
        )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(
            String, "/decision/status_json", 10
        )
        self.add_on_set_parameters_callback(self._parameters_cb)
        self.timer = self.create_timer(
            1.0 / max(float(self.params["control_rate"]), 1.0),
            self._timer_cb,
        )
        self.get_logger().info("Decision state machine started")

    def _parameters_cb(self, parameters) -> SetParametersResult:
        updates: Dict[str, Any] = {}
        for parameter in parameters:
            if parameter.name not in DEFAULT_PARAMS:
                continue
            value = parameter.value
            default = DEFAULT_PARAMS[parameter.name]
            if isinstance(default, (int, float)) and not isinstance(value, (int, float)):
                return SetParametersResult(
                    successful=False,
                    reason=f"{parameter.name} must be numeric",
                )
            updates[parameter.name] = value
        self.params.update(updates)
        self.engine.update_params(updates)
        return SetParametersResult(successful=True)

    def _det_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_det = obj
                self.last_det_recv_ns = time.time_ns()
        except Exception as exc:
            self.get_logger().warning(f"detections_json parse failed: {exc}")

    def _lane_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_lane = obj
                self.last_lane_recv_ns = time.time_ns()
        except Exception as exc:
            self.get_logger().warning(f"lane_json parse failed: {exc}")

    def _fresh(self, recv_ns: int) -> bool:
        if recv_ns <= 0:
            return False
        age = (time.time_ns() - recv_ns) / 1e9
        return age <= float(self.params["stale_timeout"])

    def _timer_cb(self) -> None:
        det_ok = self._fresh(self.last_det_recv_ns) and bool(
            self.last_det.get("valid", False)
        )
        lane_stream_ok = self._fresh(self.last_lane_recv_ns)
        lane_ok = lane_stream_ok and bool(
            self.last_lane.get("valid", False)
        ) and bool(self.last_lane.get("lane_visible", False))
        detections = self.last_det.get("detections", []) if det_ok else []
        if not isinstance(detections, list):
            detections = []

        command, status = self.engine.step(
            detections=detections,
            lane=self.last_lane,
            now=time.monotonic(),
            perception_ok=lane_stream_ok,
        )
        msg = Twist()
        msg.linear.x = float(command.linear_x)
        msg.linear.y = float(command.linear_y)
        msg.angular.z = float(command.angular_z)
        self.cmd_pub.publish(msg)

        status.update(
            {
                "stamp_ns": time.time_ns(),
                "detections_ok": det_ok,
                "lane_ok": lane_ok,
                "lane_stream_ok": lane_stream_ok,
                "cmd": {
                    "linear_x": command.linear_x,
                    "linear_y": command.linear_y,
                    "angular_z": command.angular_z,
                },
            }
        )
        self.status_pub.publish(
            String(data=json.dumps(status, ensure_ascii=False))
        )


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
