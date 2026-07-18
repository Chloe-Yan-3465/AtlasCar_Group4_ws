import math

from atlas_car.actions import Advance, Sleep, Stop
from atlas_car.decision_core import ActionExecutor, DecisionEngine


INVALID_LANE = {"valid": False, "lane_visible": False}
STRAIGHT_LANE = {
    "valid": True,
    "lane_visible": True,
    "left_line": {"k": -0.5, "b": 688.0},
    "right_line": {"k": 0.5, "b": 592.0},
}


def detection(name, confidence, center_x, center_y, size=20):
    half = size * 0.5
    return {
        "class_name": name,
        "confidence": confidence,
        "bbox": [
            center_x - half,
            center_y - half,
            center_x + half,
            center_y + half,
        ],
    }


def test_executor_advances_sequence_without_sleeping() -> None:
    executor = ActionExecutor()
    executor.start_sequence(
        "test", [Advance(speed=30), Sleep(1.0), Stop()]
    )

    assert executor.tick(10.0) == [30, 30, 38, 38, 90, 65]
    assert executor.tick(10.5) is None
    assert executor.active
    assert executor.tick(11.0) == [0, 0, 0, 0, 90, 65]
    assert not executor.active


def test_person_stops_and_preempts_landmark_sequence() -> None:
    engine = DecisionEngine()
    engine.executor.start_sequence(
        "left", [Advance(speed=28), Sleep(5.0), Stop()]
    )
    assert engine.executor.tick(0.0) is not None

    person = detection("person", 0.9, 640, 320)
    command, status = engine.step([person], STRAIGHT_LANE, 0.1)

    assert command == [0, 0, 0, 0, 90, 65]
    assert status["mode"] == "PERSON_STOP"
    assert status["trigger"] == "person"
    assert not engine.executor.active


def test_person_stop_requires_same_lane_roi_and_confidence() -> None:
    engine = DecisionEngine()
    same_lane_person = {
        "class_name": "person",
        "confidence": 0.9092674255371094,
        "bbox": [645, 271, 713, 383],
    }
    opposite_lane_person = {
        "class_name": "person",
        "confidence": 0.7037010192871094,
        "bbox": [129, 234, 178, 317],
    }

    _, status = engine.step([opposite_lane_person], STRAIGHT_LANE, 0.0)
    assert status["mode"] == "LANE_FOLLOW"
    assert status["trigger"] is None

    command, status = engine.step([same_lane_person], STRAIGHT_LANE, 0.1)
    assert command == [0, 0, 0, 0, 90, 65]
    assert status["mode"] == "PERSON_STOP"
    assert status["trigger"] == "person"

    mixed_engine = DecisionEngine()
    higher_confidence_opposite_lane = dict(opposite_lane_person)
    higher_confidence_opposite_lane["confidence"] = 0.95
    command, status = mixed_engine.step(
        [higher_confidence_opposite_lane, same_lane_person],
        STRAIGHT_LANE,
        0.0,
    )
    assert command == [0, 0, 0, 0, 90, 65]
    assert status["mode"] == "PERSON_STOP"


def test_parking_trigger_and_timed_sequence() -> None:
    engine = DecisionEngine()
    parking = detection("p", 0.9, 700, 100)

    command, status = engine.step([parking], INVALID_LANE, 0.0)
    assert command == [-33, -30, 33, 33, 90, 65]
    assert status["trigger"] == "p"

    command, _ = engine.step([parking], INVALID_LANE, 0.5)
    assert command == [0, 0, 0, 0, 90, 65]

    command, _ = engine.step([parking], INVALID_LANE, 0.93)
    assert command == [-44, -40, -44, -44, 90, 65]

    command, _ = engine.step([parking], INVALID_LANE, 1.83)
    assert command == [-33, -30, 33, 33, 90, 65]

    command, _ = engine.step([parking], INVALID_LANE, 3.83)
    assert command == [0, 0, 0, 0, 90, 65]

    command, _ = engine.step([parking], INVALID_LANE, 5.97)
    assert command == [0, 0, 0, 0, 90, 65]

    command, _ = engine.step([parking], INVALID_LANE, 6.41)
    assert command == [55, 50, 56, 56, 90, 65]


def test_parking_requires_upper_right_approach_region() -> None:
    engine = DecisionEngine()
    too_low = detection("p", 0.9, 700, 400)
    too_left = detection("p", 0.9, 500, 100)

    _, status = engine.step([too_low], INVALID_LANE, 0.0)
    assert status["trigger"] is None

    _, status = engine.step([too_left], INVALID_LANE, 0.1)
    assert status["trigger"] is None


def test_parking_requires_configured_bbox_size() -> None:
    engine = DecisionEngine(
        {
            "parking_min_bbox_width": 250.0,
            "parking_min_bbox_height": 80.0,
            "parking_min_bbox_area": 20000.0,
        }
    )
    small = detection("p", 0.9, 700, 100, size=70)
    large = detection("p", 0.9, 700, 100, size=260)

    _, status = engine.step([small], INVALID_LANE, 0.0)
    assert status["trigger"] is None

    _, status = engine.step([large], INVALID_LANE, 0.1)
    assert status["trigger"] == "p"


def test_left_and_right_landmarks_use_their_semantic_direction() -> None:
    left_engine = DecisionEngine()
    left = detection("left", 0.9, 640, 220)
    assert left_engine.step([left], INVALID_LANE, 0.0)[0] == [
        28,
        28,
        35,
        35,
        90,
        65,
    ]
    assert left_engine.step([left], INVALID_LANE, 0.5)[0] == [
        -32,
        -32,
        40,
        40,
        90,
        65,
    ]

    right_engine = DecisionEngine()
    right = detection("right", 0.9, 640, 240)
    assert right_engine.step([right], INVALID_LANE, 0.0)[0] == [
        28,
        28,
        35,
        35,
        90,
        65,
    ]
    assert right_engine.step([right], INVALID_LANE, 0.5)[0] == [
        33,
        33,
        -41,
        -41,
        90,
        65,
    ]


def test_back_landmark_uses_turnaround_sequence() -> None:
    engine = DecisionEngine()
    back = detection("back", 0.9, 640, 220)

    assert engine.step([back], INVALID_LANE, 0.0)[0] == [
        0,
        0,
        0,
        0,
        90,
        65,
    ]
    assert engine.step([back], INVALID_LANE, 1.0)[0] == [
        30,
        30,
        38,
        38,
        90,
        65,
    ]
    assert engine.step([back], INVALID_LANE, 1.5)[0] == [
        10,
        10,
        53,
        53,
        90,
        65,
    ]


def test_lane_actions_cover_straight_right_and_left() -> None:
    straight_engine = DecisionEngine()
    command, status = straight_engine.step([], STRAIGHT_LANE, 0.0)
    assert command == [26, 26, 33, 33, 90, 65]
    assert status["mode"] == "LANE_FOLLOW"
    assert math.isclose(status["lane"]["filtered_steering"], 0.0)

    right_engine = DecisionEngine()
    right_lane = {
        "valid": True,
        "lane_visible": True,
        "left_line": {"k": -1.0, "b": 900.0},
        "right_line": None,
    }
    command, _ = right_engine.step([], right_lane, 0.0)
    assert command == [26, 26, 19, 19, 90, 65]

    left_engine = DecisionEngine()
    left_lane = {
        "valid": True,
        "lane_visible": True,
        "left_line": {"k": 1.0, "b": 100.0},
        "right_line": None,
    }
    command, _ = left_engine.step([], left_lane, 0.0)
    assert command == [15, 15, 34, 34, 90, 65]


def test_cross_landmark_does_not_override_lane_following() -> None:
    engine = DecisionEngine()
    cross = detection("cross", 0.95, 640, 300)
    command, status = engine.step([cross], STRAIGHT_LANE, 0.0)
    assert command == [26, 26, 33, 33, 90, 65]
    assert status["mode"] == "LANE_FOLLOW"
