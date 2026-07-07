import json
import struct
import time
from typing import Optional

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


LEGACY_CHECK_VALUE = -12345


def clamp_int(value: int, low: int, high: int) -> int:
    return max(low, min(high, int(value)))


def make_legacy_frame(
    motor_lf: int,
    motor_lb: int,
    motor_rb: int,
    motor_rf: int,
    servo_1: int,
    servo_2: int,
) -> bytes:
    state = [
        int(motor_lf),
        int(motor_lb),
        int(motor_rb),
        int(motor_rf),
        int(servo_1),
        int(servo_2),
        LEGACY_CHECK_VALUE,
    ]
    return b"".join(struct.pack("<h", item) for item in state)


class SerialDriverNode(Node):
    def __init__(self) -> None:
        super().__init__("serial_driver_node")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("send_rate", 20.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("motor_cmd_max", 60)
        self.declare_parameter("linear_scale", 120.0)
        self.declare_parameter("angular_scale", 30.0)
        self.declare_parameter("servo_1", 90)
        self.declare_parameter("servo_2", 65)
        self.declare_parameter("protocol", "legacy_binary")

        self.port = str(self.get_parameter("port").value)
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.send_rate = float(self.get_parameter("send_rate").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.motor_cmd_max = int(self.get_parameter("motor_cmd_max").value)
        self.linear_scale = float(self.get_parameter("linear_scale").value)
        self.angular_scale = float(self.get_parameter("angular_scale").value)
        self.servo_1 = int(self.get_parameter("servo_1").value)
        self.servo_2 = int(self.get_parameter("servo_2").value)
        self.protocol = str(self.get_parameter("protocol").value)

        self.serial_conn: Optional[serial.Serial] = None
        self.seq = 0
        self.latest_linear = 0.0
        self.latest_angular = 0.0
        self.last_cmd_recv_ns = 0
        self.last_ack_seq = -1
        self.last_ack_stamp_ns = 0
        self.last_reply_raw = ""

        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 20)
        self.status_pub = self.create_publisher(String, "/serial/status_json", 10)
        self.send_timer = self.create_timer(1.0 / max(self.send_rate, 1.0), self._send_timer_cb)
        self.reconnect_timer = self.create_timer(1.0, self._reconnect_timer_cb)
        self.get_logger().info("Serial driver node started")

    def _cmd_cb(self, msg: Twist) -> None:
        self.latest_linear = float(msg.linear.x)
        self.latest_angular = float(msg.angular.z)
        self.last_cmd_recv_ns = time.time_ns()

    def _open_serial(self) -> bool:
        try:
            self.serial_conn = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.02,
                write_timeout=0.05,
            )
            self.get_logger().info(f"Serial connected: {self.port}@{self.baudrate}")
            return True
        except Exception as exc:
            self.serial_conn = None
            self.get_logger().error(f"Serial open failed: {exc}", throttle_duration_sec=2.0)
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
            "last_ack_seq": self.last_ack_seq,
            "last_ack_stamp_ns": self.last_ack_stamp_ns,
            "raw": self.last_reply_raw,
            "protocol": self.protocol,
        }
        self.status_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def _read_ack_once(self) -> None:
        if not self._is_connected():
            return
        assert self.serial_conn is not None
        try:
            if self.serial_conn.in_waiting <= 0:
                return
            raw = self.serial_conn.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                return
            if raw.startswith("$ACK,"):
                parts = raw.split(",")
                if len(parts) >= 2:
                    try:
                        self.last_ack_seq = int(parts[1])
                    except Exception:
                        pass
                self.last_ack_stamp_ns = time.time_ns()
            elif raw in {"SUCC", "SUCCESS", "OK", "FAIL"}:
                self.last_ack_seq = self.seq
                self.last_ack_stamp_ns = time.time_ns()
            self._publish_status(raw_ack=raw)
        except Exception as exc:
            self.get_logger().warning(f"Serial read failed: {exc}")

    def _twist_to_motor_cmd(self, linear_x: float, angular_z: float) -> tuple[int, int, int, int]:
        base = int(round(linear_x * self.linear_scale))
        turn = int(round(angular_z * self.angular_scale))
        left = clamp_int(base - turn, -self.motor_cmd_max, self.motor_cmd_max)
        right = clamp_int(base + turn, -self.motor_cmd_max, self.motor_cmd_max)
        # Legacy order from old project: [left_front, left_back, right_back, right_front].
        return left, left, right, right

    def _send_legacy_binary(self, linear_x: float, angular_z: float) -> None:
        assert self.serial_conn is not None
        lf, lb, rb, rf = self._twist_to_motor_cmd(linear_x, angular_z)
        frame = make_legacy_frame(
            motor_lf=lf,
            motor_lb=lb,
            motor_rb=rb,
            motor_rf=rf,
            servo_1=self.servo_1,
            servo_2=self.servo_2,
        )
        self.serial_conn.write(frame)
        self.serial_conn.flush()

    def _send_timer_cb(self) -> None:
        if not self._is_connected():
            self._publish_status("")
            return
        assert self.serial_conn is not None

        now_ns = time.time_ns()
        age_sec = (now_ns - self.last_cmd_recv_ns) / 1e9 if self.last_cmd_recv_ns > 0 else 999.0
        if age_sec > self.cmd_timeout:
            linear_x = 0.0
            angular_z = 0.0
        else:
            linear_x = self.latest_linear
            angular_z = self.latest_angular

        self.seq += 1
        try:
            if self.protocol == "legacy_binary":
                self._send_legacy_binary(linear_x, angular_z)
            else:
                raise ValueError(f"Unsupported protocol: {self.protocol}")
        except Exception as exc:
            self.get_logger().error(f"Serial write failed: {exc}")
            try:
                self.serial_conn.close()
            except Exception:
                pass
            self.serial_conn = None
        self._read_ack_once()
        self._publish_status("")

    def _send_stop_once(self) -> None:
        if not self._is_connected():
            return
        assert self.serial_conn is not None
        try:
            self.seq += 1
            if self.protocol == "legacy_binary":
                self._send_legacy_binary(0.0, 0.0)
            else:
                raise ValueError(f"Unsupported protocol: {self.protocol}")
            self.get_logger().info("Stop command sent on shutdown")
        except Exception as exc:
            self.get_logger().warning(f"Failed to send stop command: {exc}")

    def destroy_node(self) -> bool:
        try:
            self._send_stop_once()
        finally:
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
