import json
import time
from typing import Optional

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class SerialDriverNode(Node):
    def __init__(self) -> None:
        super().__init__("serial_driver_node")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("send_rate", 20.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("float_precision", 3)

        self.port = str(self.get_parameter("port").value)
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.send_rate = float(self.get_parameter("send_rate").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.float_precision = int(self.get_parameter("float_precision").value)

        self.serial_conn: Optional[serial.Serial] = None
        self.seq = 0
        self.latest_linear = 0.0
        self.latest_lateral = 0.0
        self.latest_angular = 0.0
        self.last_cmd_recv_ns = 0
        self.last_ack_seq = -1
        self.last_ack_stamp_ns = 0
        self.last_reply_raw = ""

        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 20)
        self.status_pub = self.create_publisher(String, "/serial/status_json", 10)
        self.send_timer = self.create_timer(
            1.0 / max(self.send_rate, 1.0), self._send_timer_cb
        )
        self.reconnect_timer = self.create_timer(1.0, self._reconnect_timer_cb)
        self.get_logger().info("Serial driver node started")

    def _cmd_cb(self, msg: Twist) -> None:
        self.latest_linear = float(msg.linear.x)
        self.latest_lateral = float(msg.linear.y)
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
            self.get_logger().info(
                f"Serial connected: {self.port}@{self.baudrate}"
            )
            return True
        except Exception as exc:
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
            "last_ack_seq": self.last_ack_seq,
            "last_ack_stamp_ns": self.last_ack_stamp_ns,
            "raw": self.last_reply_raw,
            "protocol": "vel_ascii",
        }
        self.status_pub.publish(
            String(data=json.dumps(msg, ensure_ascii=False))
        )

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
                    except Exception:
                        pass
                self.last_ack_stamp_ns = time.time_ns()
            elif raw in {"SUCC", "SUCCESS", "OK", "FAIL"}:
                self.last_ack_seq = self.seq
                self.last_ack_stamp_ns = time.time_ns()
            self._publish_status(raw_ack=raw)
        except Exception as exc:
            self.get_logger().warning(f"Serial read failed: {exc}")

    def _send_velocity(self, v_x: float, v_y: float, angular_z: float) -> None:
        assert self.serial_conn is not None
        precision = max(0, self.float_precision)
        line = f"VEL {v_x:.{precision}f} {v_y:.{precision}f} {angular_z:.{precision}f}\r\n"
        self.serial_conn.write(line.encode("ascii"))
        self.serial_conn.flush()

    def _send_timer_cb(self) -> None:
        if not self._is_connected():
            self._publish_status("")
            return
        assert self.serial_conn is not None

        now_ns = time.time_ns()
        age_sec = (
            (now_ns - self.last_cmd_recv_ns) / 1e9
            if self.last_cmd_recv_ns > 0
            else 999.0
        )
        if age_sec > self.cmd_timeout:
            linear_x = 0.0
            linear_y = 0.0
            angular_z = 0.0
        else:
            linear_x = self.latest_linear
            linear_y = self.latest_lateral
            angular_z = self.latest_angular

        self.seq += 1
        try:
            self._send_velocity(linear_x, linear_y, angular_z)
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
            self._send_velocity(0.0, 0.0, 0.0)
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
