import struct
from typing import Iterable, List


ACTION_FIELD_COUNT = 6
FRAME_FIELD_COUNT = 7
FRAME_SIZE_BYTES = 14
CHECK_VALUE = -12345
INT16_MIN = -32768
INT16_MAX = 32767


def normalize_action_state(values: Iterable[int]) -> List[int]:
    state = list(values)
    if len(state) != ACTION_FIELD_COUNT:
        raise ValueError(
            f"action state must contain {ACTION_FIELD_COUNT} values"
        )
    normalized: List[int] = []
    for value in state:
        if isinstance(value, bool):
            raise ValueError("boolean is not a valid action state value")
        integer = int(value)
        if integer != value:
            raise ValueError(
                f"action state value is not an integer: {value!r}"
            )
        if integer < INT16_MIN or integer > INT16_MAX:
            raise ValueError(f"action state value is outside int16: {integer}")
        normalized.append(integer)
    return normalized


def encode_action_frame(values: Iterable[int]) -> bytes:
    state = normalize_action_state(values)
    return struct.pack("<7h", *state, CHECK_VALUE)


def decode_action_frame(payload: bytes) -> List[int]:
    if len(payload) != FRAME_SIZE_BYTES:
        raise ValueError(f"action frame must be {FRAME_SIZE_BYTES} bytes")
    fields = list(struct.unpack("<7h", payload))
    if fields[-1] != CHECK_VALUE:
        raise ValueError("invalid action frame check value")
    return fields
