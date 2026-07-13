import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple


@dataclass
class MotionCommand:
    linear_x: float = 0.0
    linear_y: float = 0.0
    angular_z: float = 0.0


class LaneController:
    """Dead-band lane controller based on vehicle-heading/lane intersections."""

    def __init__(self, params: Dict[str, Any]) -> None:
        self.params = params
        self.correcting_side: Optional[str] = None
        self.last_angular = 0.0

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    @staticmethod
    def _cross_y(line: Any, center_x: float) -> Optional[float]:
        if not isinstance(line, dict):
            return None
        try:
            k = float(line["k"])
            b = float(line["b"])
        except (KeyError, TypeError, ValueError):
            return None
        if not math.isfinite(k) or not math.isfinite(b) or abs(k) < 1e-6:
            return None
        return (center_x - b) / k

    def compute(self, lane: Dict[str, Any]) -> Tuple[MotionCommand, Dict[str, Any]]:
        width = int(self.params["image_width"])
        height = int(self.params["image_height"])
        center_x = width * 0.5
        enter_y = float(self.params["lane_enter_y"])
        exit_y = float(self.params["lane_exit_y"])

        risks: Dict[str, Tuple[float, float]] = {}
        for side, key in (("left", "left_line"), ("right", "right_line")):
            cross_y = self._cross_y(lane.get(key), center_x)
            if cross_y is None or cross_y < 0.0 or cross_y > height:
                continue
            threshold = exit_y if self.correcting_side == side else enter_y
            risk = self._clamp(
                (cross_y - threshold) / max(height - threshold, 1.0), 0.0, 1.0
            )
            if risk > 0.0:
                risks[side] = (risk, cross_y)

        if self.correcting_side and self.correcting_side not in risks:
            self.correcting_side = None
        if risks:
            self.correcting_side = max(risks, key=lambda side: risks[side][0])

        risk = risks.get(self.correcting_side, (0.0, -1.0))[0] if self.correcting_side else 0.0
        cross_y = risks.get(self.correcting_side, (0.0, -1.0))[1] if self.correcting_side else -1.0
        smooth = risk * risk * (3.0 - 2.0 * risk)
        magnitude = 0.0
        if risk > 0.0:
            min_angular = float(self.params["lane_min_angular"])
            max_angular = float(self.params["lane_max_angular"])
            magnitude = min_angular + (max_angular - min_angular) * smooth

        # ROS convention is positive angular.z = left turn. Verify on the chassis.
        target = magnitude if self.correcting_side == "right" else -magnitude
        if self.correcting_side is None:
            target = 0.0
        max_step = float(self.params["lane_max_angular_step"])
        delta = self._clamp(target - self.last_angular, -max_step, max_step)
        self.last_angular += delta

        cmd = MotionCommand(
            linear_x=float(self.params["lane_cruise_speed"]),
            angular_z=self.last_angular,
        )
        return cmd, {
            "risk": risk,
            "cross_y": cross_y,
            "correcting_side": self.correcting_side,
            "target_angular": target,
        }

    def reset(self) -> None:
        self.correcting_side = None
        self.last_angular = 0.0


class DetectionInterpreter:
    CLASSES = ("person", "back", "cross", "right", "left", "p")

    def __init__(self, params: Dict[str, Any]) -> None:
        self.params = params
        self.visible_counts = {name: 0 for name in self.CLASSES}
        self.missing_counts = {name: 0 for name in self.CLASSES}

    @staticmethod
    def _best_by_class(detections: List[Dict[str, Any]]) -> Dict[str, Dict[str, Any]]:
        best: Dict[str, Dict[str, Any]] = {}
        for det in detections:
            try:
                name = str(det["class_name"])
                confidence = float(det["confidence"])
                bbox = [float(v) for v in det["bbox"]]
                if len(bbox) != 4:
                    continue
            except (KeyError, TypeError, ValueError):
                continue
            if name not in DetectionInterpreter.CLASSES:
                continue
            if name not in best or confidence > float(best[name]["confidence"]):
                best[name] = {"class_name": name, "confidence": confidence, "bbox": bbox}
        return best

    @staticmethod
    def _line_x(line: Any, y: float) -> Optional[float]:
        if not isinstance(line, dict):
            return None
        try:
            return float(line["k"]) * y + float(line["b"])
        except (KeyError, TypeError, ValueError):
            return None

    def _person_in_corridor(self, det: Dict[str, Any], lane: Dict[str, Any]) -> bool:
        width = float(self.params["image_width"])
        height = float(self.params["image_height"])
        x1, _, x2, y2 = det["bbox"]
        foot_x = (x1 + x2) * 0.5
        left_x = self._line_x(lane.get("left_line"), y2)
        right_x = self._line_x(lane.get("right_line"), y2)
        margin = width * float(self.params["person_corridor_margin"])
        if left_x is not None and right_x is not None:
            low, high = sorted((left_x, right_x))
            return low - margin <= foot_x <= high + margin
        roi_half = width * float(self.params["person_fallback_roi_half_width"])
        return width * 0.5 - roi_half <= foot_x <= width * 0.5 + roi_half

    def update(self, detections: List[Dict[str, Any]], lane: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
        best = self._best_by_class(detections)
        events: Dict[str, Dict[str, Any]] = {}
        height = float(self.params["image_height"])
        image_area = float(self.params["image_width"] * self.params["image_height"])

        for name in self.CLASSES:
            det = best.get(name)
            threshold = float(self.params[f"{name}_confidence"])
            visible = det is not None and float(det["confidence"]) >= threshold
            if visible:
                self.visible_counts[name] += 1
                self.missing_counts[name] = 0
                x1, y1, x2, y2 = det["bbox"]
                det["bottom_y"] = y2 / max(height, 1.0)
                det["area_ratio"] = max(0.0, (x2 - x1) * (y2 - y1)) / max(image_area, 1.0)
                det["confirmed"] = self.visible_counts[name] >= int(self.params[f"{name}_confirm_frames"])
                if name == "person":
                    det["in_corridor"] = self._person_in_corridor(det, lane)
                events[name] = det
            else:
                self.visible_counts[name] = 0
                self.missing_counts[name] += 1
        return events


class DecisionEngine:
    """Priority task state machine producing chassis velocity commands."""

    MANEUVER_CLASSES = ("back", "p", "left", "right", "cross")

    def __init__(self, params: Dict[str, Any]) -> None:
        self.params = params
        self.lane_controller = LaneController(params)
        self.detector = DetectionInterpreter(params)
        self.state = "LANE_FOLLOW"
        self.phase = "ACTIVE"
        self.phase_started = 0.0
        self.interrupted: Optional[Tuple[str, str, float]] = None
        self.person_started = 0.0
        self.person_clear_count = 0
        self.cooldown_until = {name: 0.0 for name in self.MANEUVER_CLASSES}
        self.armed = {name: True for name in self.MANEUVER_CLASSES}
        self.lane_side = str(params.get("initial_lane_side", "inner"))
        self.parking_completed = False
        self.stable_lane_count = 0
        self.last_reason = "startup"

    def update_params(self, params: Dict[str, Any]) -> None:
        self.params.update(params)
        self.lane_controller.params = self.params
        self.detector.params = self.params

    def _set_state(self, state: str, phase: str, now: float, reason: str) -> None:
        self.state = state
        self.phase = phase
        self.phase_started = now
        self.stable_lane_count = 0
        self.last_reason = reason

    def _lane_stable(self, lane: Dict[str, Any]) -> bool:
        stable = bool(lane.get("valid", False) and lane.get("lane_visible", False))
        stable = stable and isinstance(lane.get("left_line"), dict) and isinstance(lane.get("right_line"), dict)
        self.stable_lane_count = self.stable_lane_count + 1 if stable else 0
        return self.stable_lane_count >= int(self.params["maneuver_stable_lane_frames"])

    def _finish_task(self, now: float, class_name: str, reason: str) -> None:
        self.cooldown_until[class_name] = now + float(self.params[f"{class_name}_cooldown"])
        self.armed[class_name] = False
        if class_name == "back":
            self.lane_side = "outer" if self.lane_side == "inner" else "inner"
        if class_name == "p":
            self.parking_completed = True
        self._set_state("LANE_FOLLOW", "ACTIVE", now, reason)

    def _person_active(self, events: Dict[str, Dict[str, Any]]) -> bool:
        person = events.get("person")
        return bool(person and person.get("confirmed") and person.get("in_corridor"))

    def _handle_person(self, events: Dict[str, Dict[str, Any]], now: float) -> Optional[MotionCommand]:
        person = events.get("person")
        active = self._person_active(events)
        if active:
            self.person_clear_count = 0
            if self.state != "PERSON_STOP":
                elapsed = max(0.0, now - self.phase_started)
                self.interrupted = (self.state, self.phase, elapsed)
                self.person_started = now
                self._set_state("PERSON_STOP", "BRAKING", now, "person in lane corridor")
            bottom_y = float(person.get("bottom_y", 1.0)) if person else 1.0
            stop_y = float(self.params["person_stop_bottom_y"])
            slow_y = float(self.params["person_slow_bottom_y"])
            if bottom_y >= stop_y:
                self.phase = "WAITING"
                return MotionCommand()
            ratio = max(0.0, min(1.0, (stop_y - bottom_y) / max(stop_y - slow_y, 1e-6)))
            return MotionCommand(linear_x=float(self.params["person_slow_speed"]) * ratio)

        if self.state != "PERSON_STOP":
            return None
        self.person_clear_count += 1
        if now - self.person_started < float(self.params["person_min_stop_time"]):
            return MotionCommand()
        if self.person_clear_count < int(self.params["person_clear_frames"]):
            self.phase = "CLEAR_CONFIRM"
            return MotionCommand()

        if self.interrupted:
            state, phase, elapsed = self.interrupted
            self.state = state
            self.phase = phase
            self.phase_started = now - elapsed
            self.last_reason = "person cleared; resumed interrupted task"
        else:
            self._set_state("LANE_FOLLOW", "ACTIVE", now, "person cleared")
        self.interrupted = None
        return None

    def _rearm_landmarks(self, now: float) -> None:
        for name in self.MANEUVER_CLASSES:
            if self.detector.missing_counts[name] >= int(self.params[f"{name}_rearm_missing_frames"]):
                if now >= self.cooldown_until[name]:
                    self.armed[name] = True

    def _try_start_task(self, events: Dict[str, Dict[str, Any]], now: float) -> None:
        if self.state != "LANE_FOLLOW":
            return
        for name in self.MANEUVER_CLASSES:
            event = events.get(name)
            if not event or not event.get("confirmed") or not self.armed[name]:
                continue
            if now < self.cooldown_until[name]:
                continue
            if name == "p" and (self.lane_side != "inner" or self.parking_completed):
                continue
            state = {"back": "U_TURN", "p": "PARKING", "left": "LEFT_TURN", "right": "RIGHT_TURN", "cross": "CROSSWALK"}[name]
            self.armed[name] = False
            self._set_state(state, "APPROACH", now, f"confirmed {name} landmark")
            return

    def _turn_command(self, lane: Dict[str, Any], event: Optional[Dict[str, Any]], now: float, side: str) -> MotionCommand:
        key = side.lower()
        elapsed = now - self.phase_started
        if self.phase == "APPROACH":
            cmd, _ = self.lane_controller.compute(lane)
            cmd.linear_x = float(self.params[f"{key}_approach_speed"])
            reached = bool(event and float(event.get("bottom_y", 0.0)) >= float(self.params[f"{key}_commit_bottom_y"]))
            if reached or elapsed >= float(self.params[f"{key}_approach_time"]):
                self._set_state(self.state, "TURNING", now, f"{key} turn committed")
            return cmd
        if self.phase == "TURNING":
            if elapsed >= float(self.params[f"{key}_turn_time"]):
                self._set_state(self.state, "RECOVER", now, f"{key} turn core complete")
            sign = 1.0 if side == "LEFT" else -1.0
            return MotionCommand(float(self.params[f"{key}_turn_speed"]), 0.0, sign * float(self.params[f"{key}_angular_z"]))
        if self._lane_stable(lane) or elapsed >= float(self.params["maneuver_recover_timeout"]):
            self._finish_task(now, key, f"{key} turn complete")
        return MotionCommand(linear_x=float(self.params["maneuver_recover_speed"]))

    def _uturn_command(self, lane: Dict[str, Any], event: Optional[Dict[str, Any]], now: float) -> MotionCommand:
        elapsed = now - self.phase_started
        if self.phase == "APPROACH":
            reached = bool(event and float(event.get("bottom_y", 0.0)) >= float(self.params["back_commit_bottom_y"]))
            if reached or elapsed >= float(self.params["back_approach_time"]):
                self._set_state("U_TURN", "ROTATING", now, "u-turn committed")
            return MotionCommand(linear_x=float(self.params["back_approach_speed"]))
        if self.phase == "ROTATING":
            if elapsed >= float(self.params["back_turn_time"]):
                self._set_state("U_TURN", "RECOVER", now, "u-turn rotation complete")
            return MotionCommand(float(self.params["back_turn_speed"]), 0.0, float(self.params["back_angular_z"]))
        if self._lane_stable(lane) or elapsed >= float(self.params["maneuver_recover_timeout"]):
            self._finish_task(now, "back", "u-turn complete")
        return MotionCommand(linear_x=float(self.params["maneuver_recover_speed"]))

    def _crosswalk_command(self, lane: Dict[str, Any], event: Optional[Dict[str, Any]], now: float) -> MotionCommand:
        elapsed = now - self.phase_started
        cmd, _ = self.lane_controller.compute(lane)
        if self.phase == "APPROACH":
            cmd.linear_x = float(self.params["cross_approach_speed"])
            reached = bool(event and float(event.get("bottom_y", 0.0)) >= float(self.params["cross_commit_bottom_y"]))
            if reached or elapsed >= float(self.params["cross_approach_time"]):
                self._set_state("CROSSWALK", "PASSING", now, "entering crosswalk")
        else:
            cmd.linear_x = float(self.params["cross_passing_speed"])
            if elapsed >= float(self.params["cross_passing_time"]):
                self._finish_task(now, "cross", "crosswalk passed")
        return cmd

    def _parking_command(self, lane: Dict[str, Any], event: Optional[Dict[str, Any]], now: float) -> MotionCommand:
        elapsed = now - self.phase_started
        if self.phase == "APPROACH":
            reached = bool(event and float(event.get("bottom_y", 0.0)) >= float(self.params["p_commit_bottom_y"]))
            if reached or elapsed >= float(self.params["p_approach_time"]):
                self._set_state("PARKING", "SHIFT_IN", now, "parking shift in")
            return MotionCommand(linear_x=float(self.params["p_approach_speed"]))
        if self.phase == "SHIFT_IN":
            if elapsed >= float(self.params["p_shift_in_time"]):
                self._set_state("PARKING", "WAITING", now, "parked")
            return MotionCommand(linear_y=float(self.params["p_shift_in_speed"]))
        if self.phase == "WAITING":
            if elapsed >= float(self.params["p_wait_time"]):
                self._set_state("PARKING", "SHIFT_OUT", now, "parking shift out")
            return MotionCommand()
        if self.phase == "SHIFT_OUT":
            if elapsed >= float(self.params["p_shift_out_time"]):
                self._set_state("PARKING", "RECOVER", now, "parking lane recovery")
            return MotionCommand(linear_y=float(self.params["p_shift_out_speed"]))
        if self._lane_stable(lane) or elapsed >= float(self.params["maneuver_recover_timeout"]):
            self._finish_task(now, "p", "parking complete")
        return MotionCommand()

    def step(
        self,
        detections: List[Dict[str, Any]],
        lane: Dict[str, Any],
        now: float,
        perception_ok: bool,
    ) -> Tuple[MotionCommand, Dict[str, Any]]:
        if not perception_ok:
            self.lane_controller.reset()
            self.last_reason = "perception stale or invalid"
            return MotionCommand(), self.status({}, {})

        events = self.detector.update(detections, lane)
        self._rearm_landmarks(now)
        person_cmd = self._handle_person(events, now)
        if person_cmd is not None:
            return person_cmd, self.status(events, {})

        self._try_start_task(events, now)
        lane_available = bool(
            lane.get("valid", False) and lane.get("lane_visible", False)
        )
        lane_required = (
            self.state in {"LANE_FOLLOW", "CROSSWALK"}
            or self.phase in {"APPROACH", "RECOVER"}
        )
        if lane_required and not lane_available:
            self.lane_controller.reset()
            self.last_reason = "lane unavailable in lane-dependent phase"
            return MotionCommand(), self.status(events, {})

        lane_debug: Dict[str, Any] = {}
        if self.state == "LANE_FOLLOW":
            cmd, lane_debug = self.lane_controller.compute(lane)
        elif self.state == "CROSSWALK":
            cmd = self._crosswalk_command(lane, events.get("cross"), now)
        elif self.state == "LEFT_TURN":
            cmd = self._turn_command(lane, events.get("left"), now, "LEFT")
        elif self.state == "RIGHT_TURN":
            cmd = self._turn_command(lane, events.get("right"), now, "RIGHT")
        elif self.state == "U_TURN":
            cmd = self._uturn_command(lane, events.get("back"), now)
        elif self.state == "PARKING":
            cmd = self._parking_command(lane, events.get("p"), now)
        else:
            cmd = MotionCommand()

        cmd.linear_x = self._clamp(cmd.linear_x, -float(self.params["max_linear_x"]), float(self.params["max_linear_x"]))
        cmd.linear_y = self._clamp(cmd.linear_y, -float(self.params["max_linear_y"]), float(self.params["max_linear_y"]))
        cmd.angular_z = self._clamp(cmd.angular_z, -float(self.params["max_angular_z"]), float(self.params["max_angular_z"]))
        return cmd, self.status(events, lane_debug)

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def status(self, events: Dict[str, Any], lane_debug: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "state": self.state,
            "phase": self.phase,
            "reason": self.last_reason,
            "lane_side": self.lane_side,
            "parking_completed": self.parking_completed,
            "interrupted_task": self.interrupted[0] if self.interrupted else None,
            "visible_events": sorted(events.keys()),
            "lane_control": lane_debug,
        }
