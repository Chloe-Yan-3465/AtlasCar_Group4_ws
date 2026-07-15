import os
import time
from typing import List, Optional

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from atlas_car.shm_utils import ImageSharedMemoryWriter


class PicShmNode(Node):
    def __init__(self) -> None:
        super().__init__("pic_shm_node")
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("shm_fps", 10.0)
        self.declare_parameter("publish_image", True)
        self.declare_parameter("shm_name", "atlas_camera_frame")
        self.declare_parameter("image_mode", "auto")
        self.declare_parameter("image_path", "00266.jpg")

        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.shm_fps = float(self.get_parameter("shm_fps").value)
        self.publish_image = bool(self.get_parameter("publish_image").value)
        self.image_mode = str(self.get_parameter("image_mode").value).strip().lower()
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
        self.image_files: List[str] = []
        self.image_index = 0
        self._warn_count = 0

        timer_period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(timer_period, self._timer_cb)
        self._shm_period_ns = int(1e9 / max(self.shm_fps, 0.1))
        self._last_shm_write_ns = 0
        self._prepare_image_source()

    def _resolve_image_path(self) -> str:
        # Support relative path while keeping default as workspace-root image.
        if os.path.isabs(self.image_path):
            return self.image_path
        return os.path.abspath(self.image_path)

    @staticmethod
    def _is_image_file(path: str) -> bool:
        return os.path.splitext(path)[1].lower() in {
            ".bmp",
            ".jpeg",
            ".jpg",
            ".png",
            ".tif",
            ".tiff",
            ".webp",
        }

    def _prepare_image_source(self) -> None:
        source_path = self._resolve_image_path()
        if self.image_mode not in {"auto", "single", "directory"}:
            self.get_logger().warning(
                f"Invalid image_mode={self.image_mode!r}; falling back to auto"
            )
            self.image_mode = "auto"

        use_directory = (
            self.image_mode == "directory"
            or (self.image_mode == "auto" and os.path.isdir(source_path))
        )
        if use_directory:
            self._load_image_directory(source_path)
            return

        self._try_load_single_image(source_path)

    def _load_image_directory(self, dir_path: str) -> None:
        if not os.path.isdir(dir_path):
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning(
                    f"Image directory not found: {dir_path}, will retry"
                )
            return

        image_files = [
            os.path.join(dir_path, name)
            for name in sorted(os.listdir(dir_path))
            if self._is_image_file(name)
        ]
        if not image_files:
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning(
                    f"No image files found in directory: {dir_path}, will retry"
                )
            return

        self.image_files = image_files
        self.image_index = 0
        self.frame_template = None
        self.get_logger().info(
            f"Loaded image directory: {dir_path}, {len(self.image_files)} images, "
            f"publish at {self.width}x{self.height}@{self.fps:.1f}Hz, "
            f"shared-memory output={self.shm_fps:.1f}Hz"
        )

    def _read_image_file(self, img_path: str) -> Optional[object]:
        frame = cv2.imread(img_path, cv2.IMREAD_COLOR)
        if frame is None:
            return None

        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_LINEAR)
        return frame

    def _try_load_single_image(self, img_path: str) -> None:
        frame = self._read_image_file(img_path)
        if frame is None:
            self._warn_count += 1
            if self._warn_count % 10 == 1:
                self.get_logger().warning(f"Failed to read image: {img_path}, will retry")
            return

        self.frame_template = frame
        self.get_logger().info(
            f"Loaded test image: {img_path}, publish at "
            f"{self.width}x{self.height}@{self.fps:.1f}Hz, "
            f"shared-memory output={self.shm_fps:.1f}Hz"
        )

    def _next_frame(self) -> Optional[object]:
        if self.image_files:
            attempts = 0
            while attempts < len(self.image_files):
                img_path = self.image_files[self.image_index]
                self.image_index = (self.image_index + 1) % len(self.image_files)
                frame = self._read_image_file(img_path)
                if frame is not None:
                    return frame
                attempts += 1
                self.get_logger().warning(
                    f"Failed to read image: {img_path}, skipping"
                )
            return None

        if self.frame_template is None:
            self._try_load_single_image(self._resolve_image_path())
            if self.frame_template is None:
                return None
        # Clone each cycle to avoid accidental in-place mutation from downstream use.
        return self.frame_template.copy()

    def _timer_cb(self) -> None:
        if not self.image_files and self.frame_template is None:
            self._prepare_image_source()

        frame = self._next_frame()
        if frame is None:
            return

        stamp_ns = time.time_ns()
        if stamp_ns - self._last_shm_write_ns >= self._shm_period_ns:
            try:
                self.shm_writer.write(frame, stamp_ns=stamp_ns)
                self._last_shm_write_ns = stamp_ns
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

