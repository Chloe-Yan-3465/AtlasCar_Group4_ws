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
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 360)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("publish_image", True)
        self.declare_parameter("shm_name", "atlas_camera_frame")

        self.camera_id = int(self.get_parameter("camera_id").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.publish_image = bool(self.get_parameter("publish_image").value)
        shm_name = str(self.get_parameter("shm_name").value)

        self.bridge = CvBridge()
        self.shm_writer = ImageSharedMemoryWriter(
            name=shm_name,
            width=self.width,
            height=self.height,
            channels=3,
        )
        self.cap = cv2.VideoCapture(self.camera_id)
        if self.cap.isOpened():
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
            self.cap.set(cv2.CAP_PROP_FPS, float(self.fps))
            self.get_logger().info(f"Opened camera_id={self.camera_id}, target={self.width}x{self.height}@{self.fps:.1f}Hz")
        else:
            self.get_logger().warning(f"Failed to open camera_id={self.camera_id}; will retry in timer callback")

        self.image_pub = self.create_publisher(Image, "/camera/image_raw", 10) if self.publish_image else None
        timer_period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(timer_period, self._timer_cb)
        self._warn_count = 0

    def _try_open_camera(self) -> None:
        if self.cap is not None and self.cap.isOpened():
            return
        self.cap = cv2.VideoCapture(self.camera_id)
        if self.cap.isOpened():
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
            self.cap.set(cv2.CAP_PROP_FPS, float(self.fps))
            self.get_logger().info("Camera reopened successfully")

    def _timer_cb(self) -> None:
        if self.cap is None or not self.cap.isOpened():
            self._try_open_camera()
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning("Camera read failed, keeping node alive and retrying")
            return

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_LINEAR)

        stamp_ns = time.time_ns()
        try:
            self.shm_writer.write(frame, stamp_ns=stamp_ns)
        except Exception as exc:
            self.get_logger().error(f"Failed to write camera frame to shared memory: {exc}")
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
