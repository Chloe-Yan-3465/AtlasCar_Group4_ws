# flake8: noqa
import json
import time
from typing import Any, Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LlmAgentNode(Node):
    """Low-frequency advisory node. Never publishes /cmd_vel."""

    def __init__(self) -> None:
        super().__init__("llm_agent_node")
        self.declare_parameter("advice_rate", 1.0)
        self.declare_parameter("source_name", "rule_or_llm_agent")
        self.advice_rate = float(self.get_parameter("advice_rate").value)
        self.source_name = str(self.get_parameter("source_name").value)

        self.last_state: Dict[str, Any] = {}
        self.last_det: Dict[str, Any] = {}
        self.last_lane: Dict[str, Any] = {}

        self.create_subscription(String, "/mission/state_json", self._state_cb, 10)
        self.create_subscription(String, "/perception/detections_json", self._det_cb, 10)
        self.create_subscription(String, "/perception/lane_json", self._lane_cb, 10)
        self.advice_pub = self.create_publisher(String, "/agent/advice_json", 10)
        self.timer = self.create_timer(1.0 / max(self.advice_rate, 0.1), self._timer_cb)
        self.get_logger().info("LLM agent advisory node started")

    def _state_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_state = obj
        except Exception as exc:
            self.get_logger().warning(f"mission_state_json parse failed: {exc}")

    def _det_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_det = obj
        except Exception as exc:
            self.get_logger().warning(f"detections_json parse failed: {exc}")

    def _lane_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_lane = obj
        except Exception as exc:
            self.get_logger().warning(f"lane_json parse failed: {exc}")

    def _build_advice(self) -> Dict[str, Any]:
        state = str(self.last_state.get("state", "INIT"))
        suggested_state = state
        suggested_action = "KEEP"
        reason = "状态正常，保持当前策略"
        safe_to_execute = True

        lane_valid = bool(self.last_lane.get("valid", False))
        lane_visible = bool(self.last_lane.get("lane_visible", self.last_lane.get("visible", False)))
        dets = self.last_det.get("detections", [])
        labels = []
        if isinstance(dets, list):
            for det in dets[:5]:
                if isinstance(det, dict):
                    for key in ["class_name", "label", "name", "cls", "category"]:
                        if key in det:
                            labels.append(str(det.get(key)).lower())
                            break

        if state == "WAIT_PEDESTRIAN":
            suggested_action = "STOP"
            reason = "检测到斑马线行人场景，建议继续等待。"
        elif (not lane_valid) or (not lane_visible):
            suggested_state = "SEARCH_LANE"
            suggested_action = "SEARCH"
            reason = "车道线不稳定，建议优先恢复车道。"
        elif any(item in {"person", "pedestrian", "human", "行人", "小人"} for item in labels):
            suggested_state = "WAIT_PEDESTRIAN"
            suggested_action = "STOP"
            reason = "检测到行人目标，建议停驶并观察。"
        elif any(item in {"end", "finish", "parking", "p"} for item in labels):
            suggested_state = "APPROACH_PARKING"
            suggested_action = "SLOW_FOLLOW"
            reason = "检测到终点/停车地标，建议进入减速靠近。"

        return {
            "schema_version": "1.0",
            "source": self.source_name,
            "decision_type": "advisory",
            "suggested_state": suggested_state,
            "suggested_action": suggested_action,
            "reason": reason,
            "safe_to_execute": safe_to_execute,
            "timestamp": time.time(),
        }

    def _timer_cb(self) -> None:
        advice = self._build_advice()
        self.advice_pub.publish(String(data=json.dumps(advice, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LlmAgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
