import os
import time
from typing import Optional

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from atlas_car.shm_utils import ImageSharedMemoryWriter


class PicShmNode(Node):
    def __init__(self) -> None:
        super().__init__("pic_shm_node")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 360)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("publish_image", True)
        self.declare_parameter("shm_name", "atlas_camera_frame")
        self.declare_parameter("image_path", "00266.jpg")

        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.publish_image = bool(self.get_parameter("publish_image").value)
        self.image_path = str(self.get_parameter("image_path").value)
        shm_name = str(self.get_parameter("shm_name").value)

        self.bridge = CvBridge()
        self.shm_writer = ImageSharedMemoryWriter(
            name=shm_name,
            width=self.width,
            height=self.height,
            channels=3,
        )
        self.image_pub = self.create_publisher(Image, "/camera/image_raw", 10) if self.publish_image else None
        self.frame_template: Optional[object] = None
        self._warn_count = 0

        timer_period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(timer_period, self._timer_cb)
        self._try_load_image()

    def _resolve_image_path(self) -> str:
        # Support relative path while keeping default as workspace-root image.
        if os.path.isabs(self.image_path):
            return self.image_path
        return os.path.abspath(self.image_path)

    def _try_load_image(self) -> None:
        img_path = self._resolve_image_path()
        frame = cv2.imread(img_path, cv2.IMREAD_COLOR)
        if frame is None:
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning(f"Failed to read image: {img_path}, will retry")
            return

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_LINEAR)
        self.frame_template = frame
        self.get_logger().info(f"Loaded test image: {img_path}, publish at {self.width}x{self.height}@{self.fps:.1f}Hz")

    def _timer_cb(self) -> None:
        if self.frame_template is None:
            self._try_load_image()
            return

        # Clone each cycle to avoid accidental in-place mutation from downstream use.
        frame = self.frame_template.copy()
        stamp_ns = time.time_ns()
        try:
            self.shm_writer.write(frame, stamp_ns=stamp_ns)
        except Exception as exc:
            self.get_logger().error(f"Failed to write image frame to shared memory: {exc}")
            return

        if self.image_pub is not None:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera"
            self.image_pub.publish(msg)

    def destroy_node(self) -> bool:
        self.shm_writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PicShmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

