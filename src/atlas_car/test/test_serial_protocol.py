import pytest

from atlas_car.serial_protocol import (
    CHECK_VALUE,
    decode_action_frame,
    encode_action_frame,
    normalize_action_state,
)


def test_known_advance_frame() -> None:
    payload = encode_action_frame([30, 30, 38, 38, 90, 65])
    assert payload == bytes.fromhex(
        "1e 00 1e 00 26 00 26 00 5a 00 41 00 c7 cf"
    )
    assert decode_action_frame(payload) == [
        30,
        30,
        38,
        38,
        90,
        65,
        CHECK_VALUE,
    ]


@pytest.mark.parametrize(
    "state",
    (
        [],
        [0, 0, 0, 0, 90],
        [0, 0, 0, 0, 90, 65, 1],
        [0, 0, 0, 0, 90, 40000],
        [0, 0, 0, 0, 90, 1.5],
        [0, 0, 0, 0, 90, True],
    ),
)
def test_invalid_action_state_is_rejected(state) -> None:
    with pytest.raises(ValueError):
        normalize_action_state(state)


def test_invalid_frame_is_rejected() -> None:
    with pytest.raises(ValueError):
        decode_action_frame(bytes(12))
    with pytest.raises(ValueError):
        decode_action_frame(bytes(14))
