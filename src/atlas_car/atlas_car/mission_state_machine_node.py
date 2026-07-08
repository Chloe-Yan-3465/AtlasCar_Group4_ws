# flake8: noqa
import json
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class MissionState:
    INIT = "INIT"
    START_ALIGN = "START_ALIGN"
    LANE_FOLLOW = "LANE_FOLLOW"
    APPROACH_CROSSWALK = "APPROACH_CROSSWALK"
    WAIT_PEDESTRIAN = "WAIT_PEDESTRIAN"
    PASS_CROSSWALK = "PASS_CROSSWALK"
    HANDLE_TURN_MARKER = "HANDLE_TURN_MARKER"
    APPROACH_PARKING = "APPROACH_PARKING"
    PARKING_ALIGN = "PARKING_ALIGN"
    FINISH_STOP = "FINISH_STOP"
    SEARCH_LANE = "SEARCH_LANE"
    STOP_SAFE = "STOP_SAFE"


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class MissionStateMachineNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_state_machine_node")
        self._declare_params()
        self._load_params()

        self.state = MissionState.INIT
        self.previous_state = MissionState.INIT
        self.state_reason = "node startup"
        self.state_enter_time = self.now_sec()

        self.last_detections: List[Dict[str, Any]] = []
        self.last_det_json: Dict[str, Any] = {}
        self.last_lane_json: Dict[str, Any] = {}
        self.last_perception_status: Dict[str, Any] = {}
        self.last_serial_status: Dict[str, Any] = {}
        self.last_agent_advice: Dict[str, Any] = {}

        self.last_det_recv_sec = 0.0
        self.last_lane_recv_sec = 0.0
        self.last_status_recv_sec = 0.0
        self.last_serial_recv_sec = 0.0

        self.lane_stable_count = 0
        self.person_clear_count = 0
        self.crosswalk_pass_start_time = 0.0
        self.turn_start_time = 0.0
        self.search_start_time = 0.0
        self.parking_start_time = 0.0
        self.current_turn_marker: Optional[str] = None
        self.marker_cooldown_until: Dict[str, float] = {}

        self.last_center_offset = 0.0
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0

        self.create_subscription(
            String,
            "/perception/detections_json",
            self._detections_cb,
            10,
        )
        self.create_subscription(
            String,
            "/perception/lane_json",
            self._lane_cb,
            10,
        )
        self.create_subscription(
            String,
            "/perception/status_json",
            self._status_cb,
            10,
        )
        self.create_subscription(
            String,
            "/serial/status_json",
            self._serial_cb,
            10,
        )
        self.create_subscription(
            String,
            "/agent/advice_json",
            self._agent_advice_cb,
            10,
        )

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/mission/state_json", 10)
        self.event_pub = self.create_publisher(String, "/mission/event_json", 10)

        self.control_timer = self.create_timer(
            1.0 / max(self.control_rate, 1.0),
            self.control_loop,
        )
        self.get_logger().info("Mission state machine node started")

    def _declare_params(self) -> None:
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("base_speed", 0.20)
        self.declare_parameter("slow_speed", 0.10)
        self.declare_parameter("start_align_speed", 0.10)
        self.declare_parameter("turn_speed", 0.08)
        self.declare_parameter("uturn_speed", 0.04)
        self.declare_parameter("search_speed", 0.03)
        self.declare_parameter("parking_approach_speed", 0.08)
        self.declare_parameter("parking_align_speed", 0.05)
        self.declare_parameter("k_offset", 1.0)
        self.declare_parameter("k_heading", 0.8)
        self.declare_parameter("max_angular", 1.5)
        self.declare_parameter("turn_angular", 0.50)
        self.declare_parameter("uturn_angular", 0.65)
        self.declare_parameter("search_angular", 0.25)

        self.declare_parameter("lane_stable_frames", 5)
        self.declare_parameter("person_clear_frames", 5)
        self.declare_parameter("crosswalk_pass_duration", 1.2)
        self.declare_parameter("turn_left_duration", 1.0)
        self.declare_parameter("turn_right_duration", 1.0)
        self.declare_parameter("u_turn_duration", 1.8)
        self.declare_parameter("search_timeout", 3.0)
        self.declare_parameter("marker_cooldown_s", 2.0)
        self.declare_parameter("perception_timeout_s", 0.5)
        self.declare_parameter("parking_approach_timeout", 2.0)
        self.declare_parameter("parking_align_duration", 0.8)
        self.declare_parameter("parking_bbox_area_threshold", 15000.0)
        self.declare_parameter("det_conf_threshold", 0.5)
        self.declare_parameter("auto_recover_from_stop_safe", False)

    def _load_params(self) -> None:
        self.control_rate = float(self.get_parameter("control_rate").value)
        self.base_speed = float(self.get_parameter("base_speed").value)
        self.slow_speed = float(self.get_parameter("slow_speed").value)
        self.start_align_speed = float(self.get_parameter("start_align_speed").value)
        self.turn_speed = float(self.get_parameter("turn_speed").value)
        self.uturn_speed = float(self.get_parameter("uturn_speed").value)
        self.search_speed = float(self.get_parameter("search_speed").value)
        self.parking_approach_speed = float(self.get_parameter("parking_approach_speed").value)
        self.parking_align_speed = float(self.get_parameter("parking_align_speed").value)
        self.k_offset = float(self.get_parameter("k_offset").value)
        self.k_heading = float(self.get_parameter("k_heading").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.turn_angular = float(self.get_parameter("turn_angular").value)
        self.uturn_angular = float(self.get_parameter("uturn_angular").value)
        self.search_angular = float(self.get_parameter("search_angular").value)

        self.lane_stable_frames = int(self.get_parameter("lane_stable_frames").value)
        self.person_clear_frames = int(self.get_parameter("person_clear_frames").value)
        self.crosswalk_pass_duration = float(self.get_parameter("crosswalk_pass_duration").value)
        self.turn_left_duration = float(self.get_parameter("turn_left_duration").value)
        self.turn_right_duration = float(self.get_parameter("turn_right_duration").value)
        self.u_turn_duration = float(self.get_parameter("u_turn_duration").value)
        self.search_timeout = float(self.get_parameter("search_timeout").value)
        self.marker_cooldown_s = float(self.get_parameter("marker_cooldown_s").value)
        self.perception_timeout_s = float(self.get_parameter("perception_timeout_s").value)
        self.parking_approach_timeout = float(self.get_parameter("parking_approach_timeout").value)
        self.parking_align_duration = float(self.get_parameter("parking_align_duration").value)
        self.parking_bbox_area_threshold = float(self.get_parameter("parking_bbox_area_threshold").value)
        self.det_conf_threshold = float(self.get_parameter("det_conf_threshold").value)
        self.auto_recover_from_stop_safe = bool(self.get_parameter("auto_recover_from_stop_safe").value)

    def now_sec(self) -> float:
        return time.time()

    def _detections_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if not isinstance(obj, dict):
                return
            self.last_det_json = obj
            dets = obj.get("detections", [])
            self.last_detections = dets if isinstance(dets, list) else []
            self.last_det_recv_sec = self.now_sec()
        except Exception as exc:
            self.get_logger().warning(f"detections_json parse failed: {exc}")

    def _lane_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if not isinstance(obj, dict):
                return
            self.last_lane_json = obj
            self.last_lane_recv_sec = self.now_sec()
            self.last_center_offset = self._get_lane_center_offset()
        except Exception as exc:
            self.get_logger().warning(f"lane_json parse failed: {exc}")

    def _status_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if not isinstance(obj, dict):
                return
            self.last_perception_status = obj
            self.last_status_recv_sec = self.now_sec()
        except Exception as exc:
            self.get_logger().warning(f"status_json parse failed: {exc}")

    def _serial_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if not isinstance(obj, dict):
                return
            self.last_serial_status = obj
            self.last_serial_recv_sec = self.now_sec()
        except Exception as exc:
            self.get_logger().warning(f"serial_status_json parse failed: {exc}")

    def _agent_advice_cb(self, msg: String) -> None:
        try:
            obj = json.loads(msg.data)
            if isinstance(obj, dict):
                self.last_agent_advice = obj
                self.get_logger().info(
                    f"[AGENT] suggested_state={obj.get('suggested_state')}, "
                    f"action={obj.get('suggested_action')}, reason={obj.get('reason')}",
                    throttle_duration_sec=2.0,
                )
        except Exception as exc:
            self.get_logger().warning(f"agent_advice_json parse failed: {exc}")

    def _norm_label(self, label: str) -> str:
        return str(label).strip().lower()

    def get_detection_label(self, det: Dict[str, Any]) -> str:
        for key in ["class_name", "label", "name", "cls", "category"]:
            if key in det:
                return self._norm_label(det.get(key))
        return ""

    def get_detection_conf(self, det: Dict[str, Any]) -> float:
        for key in ["confidence", "conf", "score", "prob"]:
            if key in det:
                try:
                    return float(det.get(key))
                except Exception:
                    return 0.0
        return 0.0

    def get_detection_bbox(self, det: Dict[str, Any]) -> Optional[List[float]]:
        for key in ["bbox", "box", "xyxy"]:
            raw = det.get(key)
            if isinstance(raw, list) and len(raw) == 4:
                try:
                    return [float(raw[0]), float(raw[1]), float(raw[2]), float(raw[3])]
                except Exception:
                    return None
        return None

    def has_detection(self, names: List[str], min_conf: float = 0.5) -> bool:
        target = {self._norm_label(item) for item in names}
        for det in self.last_detections:
            if not isinstance(det, dict):
                continue
            label = self.get_detection_label(det)
            conf = self.get_detection_conf(det)
            if label in target and conf >= min_conf:
                return True
        return False

    def detect_crosswalk(self) -> bool:
        names = ["crosswalk", "zebra", "zebra_crossing", "gray_line", "zebra_line"]
        return self.has_detection(names, min_conf=self.det_conf_threshold)

    def detect_person(self) -> bool:
        names = ["person", "pedestrian", "people", "human", "小人", "行人"]
        return self.has_detection(names, min_conf=self.det_conf_threshold)

    def detect_person_near_crosswalk(self) -> bool:
        return self.detect_person() and self.detect_crosswalk()

    def detect_turn_marker(self) -> Optional[str]:
        marker_map = {
            "left": {"turn_left", "left", "left_arrow", "arrow_left"},
            "right": {"turn_right", "right", "right_arrow", "arrow_right"},
            "uturn": {"u_turn", "uturn", "turn_back", "back_arrow"},
        }
        best: Tuple[str, float] = ("", 0.0)
        for det in self.last_detections:
            if not isinstance(det, dict):
                continue
            label = self.get_detection_label(det)
            conf = self.get_detection_conf(det)
            if conf < self.det_conf_threshold:
                continue
            for marker, labels in marker_map.items():
                if label in labels and conf > best[1]:
                    best = (marker, conf)
        return best[0] if best[0] else None

    def detect_end_or_parking(self) -> bool:
        names = ["p", "parking", "parking_area", "end", "finish", "terminal"]
        return self.has_detection(names, min_conf=self.det_conf_threshold)

    def parking_marker_close_enough(self) -> bool:
        names = {"p", "parking", "parking_area", "end", "finish", "terminal"}
        for det in self.last_detections:
            if not isinstance(det, dict):
                continue
            label = self.get_detection_label(det)
            if label not in names:
                continue
            conf = self.get_detection_conf(det)
            if conf < self.det_conf_threshold:
                continue
            bbox = self.get_detection_bbox(det)
            if bbox is None:
                continue
            area = max(0.0, bbox[2] - bbox[0]) * max(0.0, bbox[3] - bbox[1])
            if area >= self.parking_bbox_area_threshold:
                return True
        return False

    def _get_lane_bool(self, keys: List[str], default: bool = False) -> bool:
        for key in keys:
            if key in self.last_lane_json:
                return bool(self.last_lane_json.get(key))
        return default

    def _get_lane_float(self, keys: List[str], default: float = 0.0) -> float:
        for key in keys:
            if key in self.last_lane_json:
                try:
                    return float(self.last_lane_json.get(key))
                except Exception:
                    return default
        return default

    def _get_lane_center_offset(self) -> float:
        return self._get_lane_float(["center_offset", "offset"], default=0.0)

    def _get_lane_heading_error(self) -> float:
        return self._get_lane_float(["heading_error", "angle_error"], default=0.0)

    def lane_is_valid(self) -> bool:
        valid = self._get_lane_bool(["valid", "lane_valid"], default=False)
        visible = self._get_lane_bool(["lane_visible", "visible"], default=False)
        return bool(valid and visible)

    def lane_is_stable(self) -> bool:
        if self.lane_is_valid():
            self.lane_stable_count += 1
        else:
            self.lane_stable_count = 0
        return self.lane_stable_count >= self.lane_stable_frames

    def serial_is_ok(self) -> bool:
        keys = ["connected", "is_connected", "ok", "port_open"]
        for key in keys:
            if key in self.last_serial_status:
                return bool(self.last_serial_status.get(key))
        return (self.now_sec() - self.last_serial_recv_sec) < self.perception_timeout_s

    def perception_is_stale(self) -> bool:
        now = self.now_sec()
        if (now - self.last_det_recv_sec) > self.perception_timeout_s:
            return True
        if (now - self.last_lane_recv_sec) > self.perception_timeout_s:
            return True
        status = self.last_perception_status
        for key in ["stale", "is_stale"]:
            if key in status and bool(status.get(key)):
                return True
        if "ok" in status and not bool(status.get("ok")):
            return True
        if "valid" in status and not bool(status.get("valid")):
            return True
        return False

    def in_marker_cooldown(self, marker: str) -> bool:
        until = self.marker_cooldown_until.get(marker, 0.0)
        return self.now_sec() < until

    def set_marker_cooldown(self, marker: str) -> None:
        self.marker_cooldown_until[marker] = self.now_sec() + self.marker_cooldown_s

    def set_state(self, new_state: str, reason: str) -> None:
        if new_state == self.state:
            self.state_reason = reason
            return
        prev = self.state
        self.previous_state = self.state
        self.state = new_state
        self.state_reason = reason
        self.state_enter_time = self.now_sec()
        self.get_logger().info(f"[STATE] {prev} -> {new_state}, reason={reason}")
        self.event_pub.publish(
            String(
                data=json.dumps(
                    {
                        "schema_version": "1.0",
                        "event": "state_transition",
                        "from": prev,
                        "to": new_state,
                        "reason": reason,
                        "timestamp": self.now_sec(),
                    },
                    ensure_ascii=False,
                )
            )
        )

    def publish_cmd(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(clamp(angular, -self.max_angular, self.max_angular))
        self.last_cmd_linear = msg.linear.x
        self.last_cmd_angular = msg.angular.z
        self.cmd_pub.publish(msg)

    def publish_stop(self) -> None:
        self.publish_cmd(0.0, 0.0)

    def publish_lane_follow_cmd(self, speed: Optional[float] = None) -> None:
        if not self.lane_is_valid():
            self.publish_stop()
            return
        center_offset = self._get_lane_center_offset()
        heading_error = self._get_lane_heading_error()
        v = self.base_speed if speed is None else speed
        angular = -self.k_offset * center_offset - self.k_heading * heading_error
        self.publish_cmd(v, angular)

    def _detection_summary(self) -> List[Dict[str, Any]]:
        summary: List[Dict[str, Any]] = []
        for det in self.last_detections[:5]:
            if not isinstance(det, dict):
                continue
            summary.append(
                {
                    "label": self.get_detection_label(det),
                    "confidence": self.get_detection_conf(det),
                }
            )
        return summary

    def publish_mission_state(self) -> None:
        state_json = {
            "schema_version": "1.0",
            "state": self.state,
            "previous_state": self.previous_state,
            "state_enter_time": self.state_enter_time,
            "now": self.now_sec(),
            "reason": self.state_reason,
            "lane": {
                "valid": self._get_lane_bool(["valid", "lane_valid"], False),
                "visible": self._get_lane_bool(["lane_visible", "visible"], False),
                "center_offset": self._get_lane_center_offset(),
                "heading_error": self._get_lane_heading_error(),
                "confidence": self._get_lane_float(
                    ["confidence", "lane_confidence"],
                    default=0.0,
                ),
            },
            "detections_summary": self._detection_summary(),
            "serial_ok": self.serial_is_ok(),
            "cmd": {
                "linear": self.last_cmd_linear,
                "angular": self.last_cmd_angular,
            },
            "agent_advice": self.last_agent_advice,
        }
        self.state_pub.publish(String(data=json.dumps(state_json, ensure_ascii=False)))

    def handle_init(self) -> None:
        self.publish_stop()
        self.lane_stable_count = 0
        if self.serial_is_ok() and (not self.perception_is_stale()) and self.lane_is_valid():
            self.set_state(MissionState.START_ALIGN, "systems ready")

    def handle_start_align(self) -> None:
        self.publish_lane_follow_cmd(speed=self.start_align_speed)
        if self.lane_is_stable():
            self.set_state(MissionState.LANE_FOLLOW, "lane stable, start lane following")

    def handle_lane_follow(self) -> None:
        if self.detect_end_or_parking():
            self.set_state(MissionState.APPROACH_PARKING, "parking/end marker detected")
            return
        if self.detect_crosswalk():
            self.set_state(MissionState.APPROACH_CROSSWALK, "crosswalk detected")
            return
        if self.detect_person_near_crosswalk():
            self.set_state(MissionState.WAIT_PEDESTRIAN, "person near crosswalk")
            self.publish_stop()
            return

        marker = self.detect_turn_marker()
        if marker is not None and not self.in_marker_cooldown(marker):
            self.current_turn_marker = marker
            self.turn_start_time = self.now_sec()
            self.set_state(MissionState.HANDLE_TURN_MARKER, f"turn marker detected: {marker}")
            return

        if not self.lane_is_valid():
            self.search_start_time = self.now_sec()
            self.set_state(MissionState.SEARCH_LANE, "lane lost")
            return

        self.publish_lane_follow_cmd(speed=self.base_speed)

    def handle_approach_crosswalk(self) -> None:
        if self.detect_person():
            self.person_clear_count = 0
            self.set_state(MissionState.WAIT_PEDESTRIAN, "pedestrian on crosswalk")
            self.publish_stop()
            return
        self.crosswalk_pass_start_time = self.now_sec()
        self.set_state(MissionState.PASS_CROSSWALK, "crosswalk clear")
        self.publish_lane_follow_cmd(speed=self.slow_speed)

    def handle_wait_pedestrian(self) -> None:
        self.publish_stop()
        if self.detect_person():
            self.person_clear_count = 0
            return
        self.person_clear_count += 1
        if self.person_clear_count >= self.person_clear_frames:
            self.crosswalk_pass_start_time = self.now_sec()
            self.set_state(MissionState.PASS_CROSSWALK, "pedestrian cleared")

    def handle_pass_crosswalk(self) -> None:
        self.publish_lane_follow_cmd(speed=self.slow_speed)
        if (self.now_sec() - self.crosswalk_pass_start_time) >= self.crosswalk_pass_duration:
            self.set_state(MissionState.LANE_FOLLOW, "crosswalk passed")

    def handle_turn_marker(self) -> None:
        marker = self.current_turn_marker
        duration = 0.0
        if marker == "left":
            self.publish_cmd(self.turn_speed, abs(self.turn_angular))
            duration = self.turn_left_duration
        elif marker == "right":
            self.publish_cmd(self.turn_speed, -abs(self.turn_angular))
            duration = self.turn_right_duration
        elif marker == "uturn":
            self.publish_cmd(self.uturn_speed, abs(self.uturn_angular))
            duration = self.u_turn_duration
        else:
            self.publish_stop()

        if (self.now_sec() - self.turn_start_time) >= duration:
            if marker:
                self.set_marker_cooldown(marker)
            self.search_start_time = self.now_sec()
            self.set_state(MissionState.SEARCH_LANE, "turn finished, recovering lane")

    def handle_approach_parking(self) -> None:
        self.publish_lane_follow_cmd(speed=self.parking_approach_speed)
        if self.parking_marker_close_enough() or (
            self.now_sec() - self.state_enter_time >= self.parking_approach_timeout
        ):
            self.parking_start_time = self.now_sec()
            self.set_state(MissionState.PARKING_ALIGN, "parking area close or timeout")

    def handle_parking_align(self) -> None:
        if (self.now_sec() - self.parking_start_time) < self.parking_align_duration:
            self.publish_cmd(self.parking_align_speed, 0.0)
            return
        self.set_state(MissionState.FINISH_STOP, "arrived at End/P")
        self.publish_stop()

    def handle_search_lane(self) -> None:
        if self.lane_is_stable():
            self.set_state(MissionState.LANE_FOLLOW, "lane recovered")
            return
        if (self.now_sec() - self.search_start_time) > self.search_timeout:
            self.set_state(MissionState.STOP_SAFE, "search lane timeout")
            self.publish_stop()
            return
        angular = abs(self.search_angular)
        if self.last_center_offset > 0:
            angular = -abs(self.search_angular)
        self.publish_cmd(self.search_speed, angular)

    def handle_stop_safe(self) -> None:
        self.publish_stop()
        if self.auto_recover_from_stop_safe:
            if self.serial_is_ok() and (not self.perception_is_stale()) and self.lane_is_stable():
                self.set_state(MissionState.START_ALIGN, "auto recover from stop safe")

    def control_loop(self) -> None:
        if not self.serial_is_ok():
            self.set_state(MissionState.STOP_SAFE, "serial disconnected")
            self.publish_stop()
            self.publish_mission_state()
            return

        if self.perception_is_stale():
            self.set_state(MissionState.STOP_SAFE, "perception stale")
            self.publish_stop()
            self.publish_mission_state()
            return

        if self.state == MissionState.FINISH_STOP:
            self.publish_stop()
            self.publish_mission_state()
            return

        if self.state == MissionState.INIT:
            self.handle_init()
        elif self.state == MissionState.START_ALIGN:
            self.handle_start_align()
        elif self.state == MissionState.LANE_FOLLOW:
            self.handle_lane_follow()
        elif self.state == MissionState.APPROACH_CROSSWALK:
            self.handle_approach_crosswalk()
        elif self.state == MissionState.WAIT_PEDESTRIAN:
            self.handle_wait_pedestrian()
        elif self.state == MissionState.PASS_CROSSWALK:
            self.handle_pass_crosswalk()
        elif self.state == MissionState.HANDLE_TURN_MARKER:
            self.handle_turn_marker()
        elif self.state == MissionState.APPROACH_PARKING:
            self.handle_approach_parking()
        elif self.state == MissionState.PARKING_ALIGN:
            self.handle_parking_align()
        elif self.state == MissionState.SEARCH_LANE:
            self.handle_search_lane()
        elif self.state == MissionState.STOP_SAFE:
            self.handle_stop_safe()
        else:
            self.set_state(MissionState.STOP_SAFE, "unknown state")
            self.publish_stop()

        self.publish_mission_state()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionStateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
