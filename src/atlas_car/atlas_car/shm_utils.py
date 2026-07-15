import json
import struct
import time
from multiprocessing import shared_memory
from typing import Any, Dict, Optional, Tuple

import numpy as np


IMG_MAGIC = b"ATLASIMG"
JSN_MAGIC = b"ATLASJSN"
VERSION = 1
DTYPE_UINT8 = 1

# magic(8), version(I), seq(Q), stamp_ns(Q), w(I), h(I), c(I), dtype(I), data_size(I), reserved(I)
IMAGE_HEADER_STRUCT = struct.Struct("<8sIQQIIIIII")
# magic(8), version(I), seq(Q), stamp_ns(Q), json_len(I), reserved(I)
JSON_HEADER_STRUCT = struct.Struct("<8sIQQII")


def _now_ns() -> int:
    return time.time_ns()


def _create_or_attach_writer_shm(name: str, size: int) -> shared_memory.SharedMemory:
    try:
        shm = shared_memory.SharedMemory(name=name, create=True, size=size)
        return shm
    except FileExistsError:
        existing = shared_memory.SharedMemory(name=name, create=False)
        if existing.size < size:
            existing.close()
            try:
                stale = shared_memory.SharedMemory(name=name, create=False)
                stale.unlink()
                stale.close()
            except FileNotFoundError:
                pass
            return shared_memory.SharedMemory(name=name, create=True, size=size)
        return existing


class ImageSharedMemoryWriter:
    def __init__(
        self,
        name: str,
        width: int = 1280,
        height: int = 720,
        channels: int = 3,
        dtype_code: int = DTYPE_UINT8,
    ) -> None:
        self.name = name
        self.width = int(width)
        self.height = int(height)
        self.channels = int(channels)
        self.dtype_code = int(dtype_code)
        self.data_size = self.width * self.height * self.channels
        self.total_size = IMAGE_HEADER_STRUCT.size + self.data_size
        self.shm = _create_or_attach_writer_shm(self.name, self.total_size)
        self.buf = self.shm.buf
        self._seq = 0

    def write(self, frame: np.ndarray, stamp_ns: Optional[int] = None) -> bool:
        if frame is None:
            return False
        if stamp_ns is None:
            stamp_ns = _now_ns()

        if frame.shape[:2] != (self.height, self.width):
            raise ValueError(f"frame shape mismatch: got={frame.shape}, expected={(self.height, self.width, self.channels)}")
        if frame.ndim != 3 or frame.shape[2] != self.channels:
            raise ValueError(f"frame channels mismatch: got={frame.shape}, expected channels={self.channels}")
        if frame.dtype != np.uint8:
            raise ValueError("frame dtype must be uint8")

        writing_seq = self._seq + 1
        IMAGE_HEADER_STRUCT.pack_into(
            self.buf,
            0,
            IMG_MAGIC,
            VERSION,
            writing_seq,
            int(stamp_ns),
            self.width,
            self.height,
            self.channels,
            self.dtype_code,
            self.data_size,
            0,
        )

        frame_bytes = frame.reshape(-1).tobytes()
        start = IMAGE_HEADER_STRUCT.size
        self.buf[start : start + self.data_size] = frame_bytes

        committed_seq = writing_seq + 1
        IMAGE_HEADER_STRUCT.pack_into(
            self.buf,
            0,
            IMG_MAGIC,
            VERSION,
            committed_seq,
            int(stamp_ns),
            self.width,
            self.height,
            self.channels,
            self.dtype_code,
            self.data_size,
            0,
        )
        self._seq = committed_seq
        return True

    def close(self) -> None:
        self.shm.close()


class ImageSharedMemoryReader:
    def __init__(self, name: str) -> None:
        self.name = name
        self.shm: Optional[shared_memory.SharedMemory] = None

    def _attach(self) -> bool:
        if self.shm is not None:
            return True
        try:
            self.shm = shared_memory.SharedMemory(name=self.name, create=False)
            return True
        except FileNotFoundError:
            return False

    def read(self) -> Tuple[bool, Optional[np.ndarray], Dict[str, Any]]:
        if not self._attach():
            return False, None, {"reason": "shm_not_found"}

        assert self.shm is not None
        buf = self.shm.buf
        header_1 = IMAGE_HEADER_STRUCT.unpack_from(buf, 0)
        magic, version, seq_1, stamp_ns, width, height, channels, dtype_code, data_size, _ = header_1
        if magic != IMG_MAGIC or version != VERSION:
            return False, None, {"reason": "invalid_header"}
        if seq_1 % 2 == 1:
            return False, None, {"reason": "writer_busy"}
        if dtype_code != DTYPE_UINT8:
            return False, None, {"reason": "unsupported_dtype"}

        start = IMAGE_HEADER_STRUCT.size
        frame_bytes = bytes(buf[start : start + data_size])
        header_2 = IMAGE_HEADER_STRUCT.unpack_from(buf, 0)
        seq_2 = header_2[2]
        if seq_1 != seq_2 or seq_2 % 2 == 1:
            return False, None, {"reason": "seq_changed"}

        frame = np.frombuffer(frame_bytes, dtype=np.uint8).reshape((height, width, channels))
        meta = {
            "seq": int(seq_2),
            "stamp_ns": int(stamp_ns),
            "width": int(width),
            "height": int(height),
            "channels": int(channels),
            "data_size": int(data_size),
        }
        return True, frame, meta

    def close(self) -> None:
        if self.shm is not None:
            self.shm.close()
            self.shm = None


class JsonSharedMemoryWriter:
    def __init__(self, name: str, size: int = 65536) -> None:
        self.name = name
        self.total_size = int(size)
        if self.total_size <= JSON_HEADER_STRUCT.size:
            raise ValueError("json shared memory size too small")
        self.shm = _create_or_attach_writer_shm(self.name, self.total_size)
        self.buf = self.shm.buf
        self._seq = 0
        self._max_json_bytes = self.total_size - JSON_HEADER_STRUCT.size

    def write(self, obj_or_str: Any, stamp_ns: Optional[int] = None) -> bool:
        if stamp_ns is None:
            stamp_ns = _now_ns()
        if isinstance(obj_or_str, str):
            payload = obj_or_str
        else:
            payload = json.dumps(obj_or_str, ensure_ascii=False)
        payload_bytes = payload.encode("utf-8")
        if len(payload_bytes) > self._max_json_bytes:
            raise ValueError(f"json payload too large: {len(payload_bytes)} > {self._max_json_bytes}")

        writing_seq = self._seq + 1
        JSON_HEADER_STRUCT.pack_into(
            self.buf,
            0,
            JSN_MAGIC,
            VERSION,
            writing_seq,
            int(stamp_ns),
            len(payload_bytes),
            0,
        )
        start = JSON_HEADER_STRUCT.size
        self.buf[start : start + len(payload_bytes)] = payload_bytes
        if len(payload_bytes) < self._max_json_bytes:
            self.buf[start + len(payload_bytes) : start + self._max_json_bytes] = b"\x00" * (
                self._max_json_bytes - len(payload_bytes)
            )

        committed_seq = writing_seq + 1
        JSON_HEADER_STRUCT.pack_into(
            self.buf,
            0,
            JSN_MAGIC,
            VERSION,
            committed_seq,
            int(stamp_ns),
            len(payload_bytes),
            0,
        )
        self._seq = committed_seq
        return True

    def close(self) -> None:
        self.shm.close()


class JsonSharedMemoryReader:
    def __init__(self, name: str) -> None:
        self.name = name
        self.shm: Optional[shared_memory.SharedMemory] = None

    def _attach(self) -> bool:
        if self.shm is not None:
            return True
        try:
            self.shm = shared_memory.SharedMemory(name=self.name, create=False)
            return True
        except FileNotFoundError:
            return False

    def read_json(self) -> Tuple[bool, Optional[Any], Dict[str, Any]]:
        if not self._attach():
            return False, None, {"reason": "shm_not_found"}
        assert self.shm is not None
        buf = self.shm.buf

        header_1 = JSON_HEADER_STRUCT.unpack_from(buf, 0)
        magic, version, seq_1, stamp_ns, json_len, _ = header_1
        if magic != JSN_MAGIC or version != VERSION:
            return False, None, {"reason": "invalid_header"}
        if seq_1 % 2 == 1:
            return False, None, {"reason": "writer_busy"}
        if json_len < 0 or json_len > (self.shm.size - JSON_HEADER_STRUCT.size):
            return False, None, {"reason": "invalid_json_len"}

        start = JSON_HEADER_STRUCT.size
        payload = bytes(buf[start : start + json_len])
        header_2 = JSON_HEADER_STRUCT.unpack_from(buf, 0)
        seq_2 = header_2[2]
        if seq_1 != seq_2 or seq_2 % 2 == 1:
            return False, None, {"reason": "seq_changed"}

        try:
            obj = json.loads(payload.decode("utf-8"))
        except Exception as exc:
            return False, None, {"reason": f"json_decode_error:{exc}"}

        meta = {"seq": int(seq_2), "stamp_ns": int(stamp_ns), "json_len": int(json_len)}
        return True, obj, meta

    def close(self) -> None:
        if self.shm is not None:
            self.shm.close()
            self.shm = None
