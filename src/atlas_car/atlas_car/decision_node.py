import json
import time
from typing import Any, Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, String

from atlas_car.actions import Stop
from atlas_car.decision_core import DEFAULT_DECISION_PARAMS, DecisionEngine


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("decision_node")
        for name, default in DEFAULT_DECISION_PARAMS.items():
            self.declare_parameter(name, default)
        self.params = {
            name: self.get_parameter(name).value
            for name in DEFAULT_DECISION_PARAMS
        }
        self.engine = DecisionEngine(self.params)
        self.engine.start()

        self.last_det: Dict[str, Any] = {"valid": False, "detections": []}
        self.last_lane: Dict[str, Any] = {
            "valid": False,
            "lane_visible": False,
        }
        self.last_det_recv_mono = 0.0
        self.last_lane_recv_mono = 0.0

        self.create_subscription(
            String, "/perception/detections_json", self._det_cb, 10
        )
        self.create_subscription(
            String, "/perception/lane_json", self._lane_cb, 10
        )
        self.command_pub = self.create_publisher(
            Int16MultiArray, "/decision/action_command", 10
        )
        self.status_pub = self.create_publisher(
            String, "/decision/status_json", 10
        )
        period = 1.0 / max(1.0, float(self.params["control_rate"]))
        self.timer = self.create_timer(period, self._timer_cb)
        self.get_logger().info("Action decision node started")

    def _det_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_det = obj
                self.last_det_recv_mono = time.monotonic()
        except Exception as exc:
            self.get_logger().warning(f"detections_json parse failed: {exc}")

    def _lane_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_lane = obj
                self.last_lane_recv_mono = time.monotonic()
        except Exception as exc:
            self.get_logger().warning(f"lane_json parse failed: {exc}")

    def _fresh(self, received_at: float, now: float) -> bool:
        return (
            received_at > 0.0
            and now - received_at
            <= float(self.params["perception_timeout"])
        )

    def _publish_command(self, state) -> None:
        if state is None:
            return
        self.command_pub.publish(
            Int16MultiArray(data=[int(value) for value in state])
        )

    def _timer_cb(self) -> None:
        now = time.monotonic()
        detections_fresh = self._fresh(self.last_det_recv_mono, now)
        lane_fresh = self._fresh(self.last_lane_recv_mono, now)

        detections = []
        if detections_fresh and bool(self.last_det.get("valid", False)):
            candidate = self.last_det.get("detections", [])
            if isinstance(candidate, list):
                detections = candidate

        lane = self.last_lane if lane_fresh else {
            "valid": False,
            "lane_visible": False,
        }
        command, status = self.engine.step(detections, lane, now)
        self._publish_command(command)

        status.update(
            {
                "stamp_ns": time.time_ns(),
                "detections_fresh": detections_fresh,
                "lane_fresh": lane_fresh,
                "command_published": command is not None,
            }
        )
        self.status_pub.publish(
            String(data=json.dumps(status, ensure_ascii=False))
        )

    def destroy_node(self) -> bool:
        try:
            self.engine.executor.cancel()
            self._publish_command(self.engine.executor.execute_now(Stop()))
        except Exception as exc:
            self.get_logger().warning(
                f"Failed to publish shutdown stop: {exc}"
            )
        return super().destroy_node()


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
