import json
import time
from typing import List, Optional

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, String

from atlas_car.serial_protocol import (
    FRAME_SIZE_BYTES,
    encode_action_frame,
    normalize_action_state,
)


class SerialDriverNode(Node):
    def __init__(self) -> None:
        super().__init__("serial_driver_node")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 115200)

        self.port = str(self.get_parameter("port").value)
        self.baudrate = int(self.get_parameter("baudrate").value)

        self.serial_conn: Optional[serial.Serial] = None
        self.seq = 0
        self.tx_count = 0
        self.last_tx_stamp_ns = 0
        self.last_state: List[int] = [0, 0, 0, 0, 0, 0]
        self.last_ack_seq = -1
        self.last_ack_stamp_ns = 0
        self.last_reply_raw = ""
        self.last_error = ""

        self.create_subscription(
            Int16MultiArray,
            "/decision/action_command",
            self._action_command_cb,
            20,
        )
        self.status_pub = self.create_publisher(
            String, "/serial/status_json", 10
        )
        self.read_timer = self.create_timer(0.05, self._read_timer_cb)
        self.reconnect_timer = self.create_timer(1.0, self._reconnect_timer_cb)
        self.get_logger().info("Binary action serial driver started")

    def _open_serial(self) -> bool:
        try:
            self.serial_conn = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.02,
                write_timeout=0.05,
            )
            self.last_error = ""
            self.get_logger().info(
                f"Serial connected: {self.port}@{self.baudrate}"
            )
            self._send_state(
                [0, 0, 0, 0, self.last_state[4], self.last_state[5]]
            )
            return True
        except Exception as exc:
            self.last_error = str(exc)
            if self.serial_conn is not None:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
            self.serial_conn = None
            self.get_logger().error(
                f"Serial open failed: {exc}", throttle_duration_sec=2.0
            )
            return False

    def _is_connected(self) -> bool:
        return self.serial_conn is not None and bool(self.serial_conn.is_open)

    def _reconnect_timer_cb(self) -> None:
        if not self._is_connected():
            self._open_serial()

    def _publish_status(self, raw_ack: str = "") -> None:
        if raw_ack:
            self.last_reply_raw = raw_ack
        msg = {
            "connected": self._is_connected(),
            "protocol": "action_int16_le_v1",
            "frame_size_bytes": FRAME_SIZE_BYTES,
            "tx_count": self.tx_count,
            "last_tx_stamp_ns": self.last_tx_stamp_ns,
            "last_state": list(self.last_state),
            "last_ack_seq": self.last_ack_seq,
            "last_ack_stamp_ns": self.last_ack_stamp_ns,
            "raw": self.last_reply_raw,
            "error": self.last_error,
        }
        self.status_pub.publish(
            String(data=json.dumps(msg, ensure_ascii=False))
        )

    def _close_after_error(self, exc: Exception) -> None:
        self.last_error = str(exc)
        self.get_logger().error(f"Serial write failed: {exc}")
        if self.serial_conn is not None:
            try:
                self.serial_conn.close()
            except Exception:
                pass
        self.serial_conn = None

    def _send_state(self, state: List[int]) -> None:
        if not self._is_connected():
            raise RuntimeError("serial port is not connected")
        assert self.serial_conn is not None
        normalized = normalize_action_state(state)
        payload = encode_action_frame(normalized)
        self.serial_conn.write(payload)
        self.serial_conn.flush()
        self.seq += 1
        self.tx_count += 1
        self.last_tx_stamp_ns = time.time_ns()
        self.last_state = normalized
        self.last_error = ""

    def _action_command_cb(self, msg: Int16MultiArray) -> None:
        try:
            state = normalize_action_state(msg.data)
        except (TypeError, ValueError) as exc:
            self.last_error = str(exc)
            self.get_logger().warning(f"Invalid action command: {exc}")
            self._publish_status("")
            return

        self.last_state = state
        if not self._is_connected():
            self.last_error = "serial port is not connected"
            self._publish_status("")
            return
        try:
            self._send_state(state)
        except Exception as exc:
            self._close_after_error(exc)
        self._publish_status("")

    def _read_ack_once(self) -> None:
        if not self._is_connected():
            return
        assert self.serial_conn is not None
        try:
            if self.serial_conn.in_waiting <= 0:
                return
            raw = (
                self.serial_conn.readline()
                .decode("utf-8", errors="ignore")
                .strip()
            )
            if not raw:
                return
            if raw.startswith("$ACK,"):
                parts = raw.split(",")
                if len(parts) >= 2:
                    try:
                        self.last_ack_seq = int(parts[1])
                    except ValueError:
                        pass
                self.last_ack_stamp_ns = time.time_ns()
            elif raw in {"SUCC", "SUCCESS", "OK", "FAIL"}:
                self.last_ack_seq = self.seq
                self.last_ack_stamp_ns = time.time_ns()
            self._publish_status(raw_ack=raw)
        except Exception as exc:
            self.last_error = str(exc)
            self.get_logger().warning(f"Serial read failed: {exc}")

    def _read_timer_cb(self) -> None:
        if not self._is_connected():
            self._publish_status("")
            return
        self._read_ack_once()
        self._publish_status("")

    def _send_stop_once(self) -> None:
        if not self._is_connected():
            return
        try:
            self._send_state(
                [0, 0, 0, 0, self.last_state[4], self.last_state[5]]
            )
        except Exception as exc:
            self.get_logger().warning(f"Failed to send shutdown stop: {exc}")

    def destroy_node(self) -> bool:
        self._send_stop_once()
        if self.serial_conn is not None:
            try:
                self.serial_conn.close()
            except Exception:
                pass
            self.serial_conn = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
