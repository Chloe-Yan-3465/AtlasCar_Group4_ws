import math
from collections import deque
from typing import Any, Deque, Dict, Iterable, List, Optional, Tuple

from atlas_car.actions import (
    Advance,
    Parking,
    SetServo,
    Sleep,
    SpinAntiClockwise,
    SpinClockwise,
    Stop,
    TurnLeft,
    TurnRight,
    TurnAround,
)
from atlas_car.actions.base_action import BaseAction


DEFAULT_DECISION_PARAMS: Dict[str, Any] = {
    "control_rate": 10.0,
    "perception_timeout": 0.5,
    "image_width": 1280,
    "image_height": 720,
    "min_confidence": 0.30,
    "rearm_missing_frames": 5,
    "person_confidence": 0.80,
    "person_clear_frames": 3,
    "person_center_x": 680.0,
    "person_center_y": 320.0,
    "person_roi_half_width": 260.0,
    "person_roi_half_height": 150.0,
    "parking_confidence": 0.80,
    "parking_approach_min_x": 640.0,
    "parking_approach_max_y": 330.0,
    "parking_min_bbox_width": 0.0,
    "parking_min_bbox_height": 0.0,
    "parking_min_bbox_area": 0.0,
    "parking_approach_speed": 30,
    "parking_approach_time": 0.5,
    "left_min_x": 420.0,
    "left_max_x": 950.0,
    "left_min_y": 190.0,
    "right_min_x": 420.0,
    "right_max_x": 950.0,
    "right_min_y": 210.0,
    "back_min_x": 420.0,
    "back_max_x": 950.0,
    "back_min_y": 180.0,
    "lane_filter_alpha": 0.80,
    "lane_offset_gain": 2.0,
    "lane_heading_gain": 0.35,
    "lane_turn_threshold_deg": 30.0,
    "lane_advance_speed": 26,
    "lane_start_boost_speed": 40,
    "lane_start_boost_time": 0.15,
    "lane_turn_speed": 15,
    "left_approach_speed": 28,
    "left_approach_time": 0.5,
    "left_spin_speed": 32,
    "left_spin_time": 0.5,
    "left_stop_time": 0.2,
    "right_approach_speed": 28,
    "right_approach_time": 0.5,
    "right_spin_speed": 33,
    "right_spin_time": 0.7,
    "right_stop_time": 0.2,
    "back_stop_time": 1.0,
    "back_advance_speed": 30,
    "back_advance_time": 0.5,
    "back_turn_speed": 10,
    "back_turn_degree": 3.2,
    "back_turn_time": 1.6,
    "parking_enter_advance_speed": 30,
    "parking_enter_advance_time": 0.9,
    "parking_enter_spin_speed": 40,
    "parking_enter_spin_time": 0.43,
    "parking_wait_time": 2.0,
    "parking_turnaround_speed": 50,
    "parking_turnaround_time": 0.75,
    "parking_turnaround_settle_time": 0.2,
    "parking_exit_advance_speed": 30,
    "parking_exit_advance_time": 0.9,
    "parking_exit_spin_speed": 40,
    "parking_exit_spin_time": 0.43,
    "parking_recover_speed": 30,
    "parking_recover_time": 0.5,
}


class ActionExecutor:
    """Execute BaseAction sequences without blocking the ROS executor."""

    def __init__(self) -> None:
        self.speed = 0
        self.servo_angle = [90, 65]
        self.current_state = [0, 0, 0, 0, 90, 65]
        self.active_name: Optional[str] = None
        self.wait_until: Optional[float] = None
        self._queue: Deque[BaseAction] = deque()

    @property
    def active(self) -> bool:
        return self.active_name is not None

    @property
    def queued_steps(self) -> int:
        return len(self._queue)

    def cancel(self) -> None:
        self._queue.clear()
        self.wait_until = None
        self.active_name = None

    def start_sequence(
        self, name: str, actions: Iterable[BaseAction]
    ) -> None:
        self.cancel()
        self._queue.extend(actions)
        self.active_name = name

    def execute_now(self, action: BaseAction) -> List[int]:
        state = action(self.speed, self.servo_angle)
        if state is None or len(state) != 6:
            raise ValueError(
                f"{action.__class__.__name__} did not produce "
                "a six-field state"
            )
        state = [int(value) for value in state]
        update_speed = getattr(action, "update_controller_speed", True)
        if update_speed and action.speed != -1:
            self.speed = action.speed
        if action.servo_angle != [-1, -1]:
            self.servo_angle = list(action.servo_angle)
        self.current_state = state
        return state

    def tick(self, now: float) -> Optional[List[int]]:
        if not self.active:
            return None
        if self.wait_until is not None:
            if now < self.wait_until:
                return None
            self.wait_until = None

        if not self._queue:
            self.active_name = None
            return None

        action = self._queue.popleft()
        if isinstance(action, Sleep):
            self.wait_until = now + max(0.0, float(action.sleep_time))
            return None

        state = self.execute_now(action)
        if self._queue and isinstance(self._queue[0], Sleep):
            delay = self._queue.popleft()
            self.wait_until = now + max(0.0, float(delay.sleep_time))
        elif not self._queue:
            self.active_name = None
        return state

    def status(self, now: float) -> Dict[str, Any]:
        wait_remaining = 0.0
        if self.wait_until is not None:
            wait_remaining = max(0.0, self.wait_until - now)
        return {
            "active_sequence": self.active_name,
            "queued_steps": self.queued_steps,
            "wait_remaining": wait_remaining,
            "speed": self.speed,
            "servo": list(self.servo_angle),
            "current_state": list(self.current_state),
        }


class DecisionEngine:
    LANDMARK_PRIORITY = ("p", "back", "left", "right")

    def __init__(self, params: Optional[Dict[str, Any]] = None) -> None:
        self.params = DEFAULT_DECISION_PARAMS.copy()
        if params:
            self.params.update(params)
        self.executor = ActionExecutor()
        self.previous_steering: Optional[float] = None
        self.latched_landmarks = set()
        self.missing_counts = {
            name: 0 for name in self.LANDMARK_PRIORITY
        }
        self.person_active = False
        self.person_missing_frames = 0
        self.lane_start_boost_until = 0.0

    def start(self) -> None:
        self.executor.start_sequence(
            "startup",
            [SetServo(servo=[90, 65]), Sleep(0.05), Stop()],
        )

    @staticmethod
    def _center(detection: Dict[str, Any]) -> Optional[Tuple[float, float]]:
        bbox = detection.get("bbox")
        if not isinstance(bbox, list) or len(bbox) != 4:
            return None
        try:
            x1, y1, x2, y2 = [float(value) for value in bbox]
        except (TypeError, ValueError):
            return None
        return (x1 + x2) * 0.5, (y1 + y2) * 0.5

    def _best_detections(
        self, detections: List[Dict[str, Any]]
    ) -> Dict[str, Dict[str, Any]]:
        best: Dict[str, Dict[str, Any]] = {}
        minimum = float(self.params["min_confidence"])
        for detection in detections:
            if not isinstance(detection, dict):
                continue
            try:
                name = str(detection["class_name"])
                confidence = float(detection["confidence"])
            except (KeyError, TypeError, ValueError):
                continue
            if confidence < minimum or self._center(detection) is None:
                continue
            previous = (
                float(best[name]["confidence"]) if name in best else -1.0
            )
            if confidence > previous:
                best[name] = detection
        return best

    def _person_in_stop_roi(
        self, detection: Optional[Dict[str, Any]]
    ) -> bool:
        if detection is None:
            return False
        try:
            confidence = float(detection["confidence"])
        except (KeyError, TypeError, ValueError):
            return False
        if confidence < float(self.params["person_confidence"]):
            return False
        center = self._center(detection)
        if center is None:
            return False
        x, y = center
        return (
            abs(x - float(self.params["person_center_x"]))
            < float(self.params["person_roi_half_width"])
            and abs(y - float(self.params["person_center_y"]))
            < float(self.params["person_roi_half_height"])
        )

    def _person_should_stop(
        self, detections: List[Dict[str, Any]]
    ) -> bool:
        for detection in detections:
            if not isinstance(detection, dict):
                continue
            if detection.get("class_name") != "person":
                continue
            if self._person_in_stop_roi(detection):
                return True
        return False

    def _update_person(self, detected: bool) -> bool:
        if detected:
            self.person_missing_frames = 0
            return True
        if not self.person_active:
            return False
        self.person_missing_frames += 1
        return self.person_missing_frames < int(
            self.params["person_clear_frames"]
        )

    def _update_landmark_latches(
        self, best: Dict[str, Dict[str, Any]]
    ) -> None:
        rearm_frames = max(1, int(self.params["rearm_missing_frames"]))
        for name in self.LANDMARK_PRIORITY:
            if name in best:
                self.missing_counts[name] = 0
                continue
            self.missing_counts[name] += 1
            if (
                name != "p"
                and self.missing_counts[name] >= rearm_frames
            ):
                self.latched_landmarks.discard(name)

    def _landmark_matches(
        self, name: str, detection: Dict[str, Any]
    ) -> bool:
        center = self._center(detection)
        if center is None:
            return False
        x, y = center
        if name == "p":
            x1, y1, x2, y2 = [
                float(value) for value in detection["bbox"]
            ]
            width = max(0.0, x2 - x1)
            height = max(0.0, y2 - y1)
            area = width * height
            return (
                float(detection["confidence"])
                >= float(self.params["parking_confidence"])
                and x > float(self.params["parking_approach_min_x"])
                and y <= float(self.params["parking_approach_max_y"])
                and width >= float(self.params["parking_min_bbox_width"])
                and height >= float(self.params["parking_min_bbox_height"])
                and area >= float(self.params["parking_min_bbox_area"])
            )
        return (
            x > float(self.params[f"{name}_min_x"])
            and x < float(self.params[f"{name}_max_x"])
            and y >= float(self.params[f"{name}_min_y"])
        )

    def _select_landmark(
        self, best: Dict[str, Dict[str, Any]]
    ) -> Optional[str]:
        for name in self.LANDMARK_PRIORITY:
            detection = best.get(name)
            if (
                detection is not None
                and name not in self.latched_landmarks
                and self._landmark_matches(name, detection)
            ):
                return name
        return None

    def _landmark_sequence(self, name: str) -> List[BaseAction]:
        p = self.params
        if name == "p":
            return [
                Advance(speed=int(p["parking_approach_speed"])),
                Sleep(float(p["parking_approach_time"])),
            ] + Parking(
                enter_advance_speed=int(
                    p["parking_enter_advance_speed"]
                ),
                enter_advance_time=float(p["parking_enter_advance_time"]),
                enter_spin_speed=int(p["parking_enter_spin_speed"]),
                enter_spin_time=float(p["parking_enter_spin_time"]),
                parking_wait_time=float(p["parking_wait_time"]),
                turnaround_speed=int(p["parking_turnaround_speed"]),
                turnaround_time=float(p["parking_turnaround_time"]),
                turnaround_settle_time=float(
                    p["parking_turnaround_settle_time"]
                ),
                exit_advance_speed=int(p["parking_exit_advance_speed"]),
                exit_advance_time=float(p["parking_exit_advance_time"]),
                exit_spin_speed=int(p["parking_exit_spin_speed"]),
                exit_spin_time=float(p["parking_exit_spin_time"]),
                recover_speed=int(p["parking_recover_speed"]),
                recover_time=float(p["parking_recover_time"]),
            ).action_seq
        if name == "left":
            return [
                Advance(speed=int(p["left_approach_speed"])),
                Sleep(float(p["left_approach_time"])),
                SpinAntiClockwise(speed=int(p["left_spin_speed"])),
                Sleep(float(p["left_spin_time"])),
                Stop(),
                Sleep(float(p["left_stop_time"])),
            ]
        if name == "right":
            return [
                Advance(speed=int(p["right_approach_speed"])),
                Sleep(float(p["right_approach_time"])),
                SpinClockwise(speed=int(p["right_spin_speed"])),
                Sleep(float(p["right_spin_time"])),
                Stop(),
                Sleep(float(p["right_stop_time"])),
            ]
        if name == "back":
            return [
                # Stop(),
                # Sleep(float(p["back_stop_time"])),
                Advance(speed=int(p["back_advance_speed"])),
                Sleep(float(p["back_advance_time"])),
            ] + TurnAround().action_seq
        raise ValueError(f"unsupported landmark: {name}")

    @staticmethod
    def _line_coefficients(line: Any) -> Optional[Tuple[float, float]]:
        if not isinstance(line, dict):
            return None
        try:
            k = float(line["k"])
            b = float(line["b"])
        except (KeyError, TypeError, ValueError):
            return None
        if not math.isfinite(k) or not math.isfinite(b):
            return None
        return k, b

    def _steering_angle(self, lane: Dict[str, Any]) -> float:
        left = self._line_coefficients(lane.get("left_line"))
        right = self._line_coefficients(lane.get("right_line"))
        lines = [line for line in (left, right) if line is not None]
        if len(lines) >= 2:
            k1, b1 = lines[0]
            k2, b2 = lines[1]
            if abs(k1 - k2) < 1e-9:
                return 0.0
            intersection_y = (b2 - b1) / (k1 - k2)
            intersection_x = k1 * intersection_y + b1
            dx = intersection_x - float(self.params["image_width"]) * 0.5
            dy = intersection_y - float(self.params["image_height"])
            norm = math.hypot(dx, dy)
            if norm < 1e-9:
                return 0.0
            cosine = max(-1.0, min(1.0, -dy / norm))
            angle = math.acos(cosine)
            return -angle if dx < 0.0 else angle
        if len(lines) == 1:
            k, _ = lines[0]
            angle = math.acos(1.0 / math.sqrt(k * k + 1.0))
            return angle if k < 0.0 else -angle
        return 0.0

    def _lane_start_boost_active(self, now: float) -> bool:
        if now < self.lane_start_boost_until:
            return True
        if float(self.params["lane_start_boost_time"]) <= 0.0:
            return False
        return all(value == 0 for value in self.executor.current_state[:4])

    def _lane_action(
        self, lane: Dict[str, Any], now: float
    ) -> Tuple[BaseAction, Dict[str, Any]]:
        try:
            center_offset = float(lane.get("center_offset", 0.0))
        except (TypeError, ValueError):
            center_offset = 0.0
        try:
            heading_error = float(lane.get("heading_error", 0.0))
        except (TypeError, ValueError):
            heading_error = 0.0

        offset_component = (
            float(self.params["lane_offset_gain"]) * center_offset
        )
        heading_component = (
            float(self.params["lane_heading_gain"]) * heading_error
        )
        raw_steering = offset_component + heading_component
        if self.previous_steering is None:
            self.previous_steering = raw_steering
        alpha = max(0.0, min(1.0, float(self.params["lane_filter_alpha"])))
        filtered = (
            alpha * raw_steering
            + (1.0 - alpha) * self.previous_steering
        )
        self.previous_steering = raw_steering
        threshold = math.radians(float(self.params["lane_turn_threshold_deg"]))
        boost_active = False
        if -threshold <= filtered <= threshold:
            boost_active = self._lane_start_boost_active(now)
            speed_key = (
                "lane_start_boost_speed"
                if boost_active
                else "lane_advance_speed"
            )
            if boost_active and now >= self.lane_start_boost_until:
                self.lane_start_boost_until = (
                    now + float(self.params["lane_start_boost_time"])
                )
            action: BaseAction = Advance(
                speed=int(self.params[speed_key])
            )
        elif filtered > threshold:
            action = TurnRight(
                speed=int(self.params["lane_turn_speed"]),
                degree=filtered,
            )
        else:
            action = TurnLeft(
                speed=int(self.params["lane_turn_speed"]),
                degree=-filtered,
            )
        return action, {
            "raw_steering": raw_steering,
            "filtered_steering": filtered,
            "threshold": threshold,
            "center_offset": center_offset,
            "heading_error": heading_error,
            "offset_component": offset_component,
            "heading_component": heading_component,
            "start_boost_active": boost_active,
            "start_boost_until": self.lane_start_boost_until,
        }

    def step(
        self,
        detections: List[Dict[str, Any]],
        lane: Dict[str, Any],
        now: float,
    ) -> Tuple[Optional[List[int]], Dict[str, Any]]:
        best = self._best_detections(detections)
        self._update_landmark_latches(best)
        person_detected = self._person_should_stop(detections)
        person_should_stop = self._update_person(person_detected)
        trigger: Optional[str] = None
        lane_debug: Dict[str, Any] = {}

        if person_should_stop:
            if not self.person_active:
                self.executor.cancel()
                command = self.executor.execute_now(Stop())
                trigger = "person"
            else:
                command = None
            self.person_active = True
            mode = "PERSON_STOP"
        else:
            self.person_active = False
            command = self.executor.tick(now)
            if command is not None or self.executor.active:
                mode = "LANDMARK"
            else:
                landmark = self._select_landmark(best)
                if landmark is not None:
                    self.latched_landmarks.add(landmark)
                    self.executor.start_sequence(
                        landmark, self._landmark_sequence(landmark)
                    )
                    trigger = landmark
                    command = self.executor.tick(now)
                    mode = "LANDMARK"
                elif bool(
                    lane.get("valid", False)
                    and lane.get("lane_visible", False)
                ):
                    action, lane_debug = self._lane_action(lane, now)
                    command = self.executor.execute_now(action)
                    mode = "LANE_FOLLOW"
                else:
                    command = self.executor.execute_now(Stop())
                    mode = "SAFE_STOP"

        status = {
            "mode": mode,
            "trigger": trigger,
            "person_active": self.person_active,
            "visible_classes": sorted(best),
            "latched_landmarks": sorted(self.latched_landmarks),
            "lane": lane_debug,
        }
        status.update(self.executor.status(now))
        return command, status
