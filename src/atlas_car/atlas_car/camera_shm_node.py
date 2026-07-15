import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from atlas_car.shm_utils import ImageSharedMemoryWriter


class CameraShmNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_shm_node")
        self.declare_parameter("camera_id", 0)
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("shm_fps", 10.0)
        self.declare_parameter("publish_image", True)
        self.declare_parameter("shm_name", "atlas_camera_frame")

        self.camera_id = int(self.get_parameter("camera_id").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.shm_fps = float(self.get_parameter("shm_fps").value)
        self.publish_image = bool(self.get_parameter("publish_image").value)
        shm_name = str(self.get_parameter("shm_name").value)
        self.camera_candidates = [
            "/dev/video0",
            "/dev/video1",
            "/dev/video2",
            self.camera_id,
        ]

        self.bridge = CvBridge()
        self.shm_writer = ImageSharedMemoryWriter(
            name=shm_name,
            width=self.width,
            height=self.height,
            channels=3,
        )
        self.cap = None
        if not self._try_open_camera():
            self.get_logger().warning(
                "Failed to open camera from /dev/video[0-2]; will retry"
            )

        self.image_pub = (
            self.create_publisher(Image, "/camera/image_raw", 10)
            if self.publish_image
            else None
        )
        timer_period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(timer_period, self._timer_cb)
        self._shm_period_ns = int(1e9 / max(self.shm_fps, 0.1))
        self._last_shm_write_ns = 0
        self._warn_count = 0
        self.get_logger().info(
            f"Camera capture target={self.fps:.1f}Hz, "
            f"shared-memory output={self.shm_fps:.1f}Hz"
        )

    def _try_open_camera(self) -> bool:
        if self.cap is not None and self.cap.isOpened():
            return True
        for candidate in self.camera_candidates:
            cap = cv2.VideoCapture(candidate)
            if not cap.isOpened():
                cap.release()
                continue
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
            cap.set(cv2.CAP_PROP_FPS, float(self.fps))
            self.cap = cap
            self.get_logger().info(
                f"Opened camera source={candidate}, "
                f"target={self.width}x{self.height}@{self.fps:.1f}Hz"
            )
            return True
        return False

    def _timer_cb(self) -> None:
        if self.cap is None or not self.cap.isOpened():
            self._try_open_camera()
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning(
                    "Camera read failed, keeping node alive and retrying"
                )
            return

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(
                frame,
                (self.width, self.height),
                interpolation=cv2.INTER_LINEAR,
            )

        stamp_ns = time.time_ns()
        if stamp_ns - self._last_shm_write_ns >= self._shm_period_ns:
            try:
                self.shm_writer.write(frame, stamp_ns=stamp_ns)
                self._last_shm_write_ns = stamp_ns
            except Exception as exc:
                self.get_logger().error(
                    f"Failed to write camera frame to shared memory: {exc}"
                )
                return

        if self.image_pub is not None:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera"
            self.image_pub.publish(msg)

    def destroy_node(self) -> bool:
        try:
            if self.cap is not None:
                self.cap.release()
        finally:
            self.shm_writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraShmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
