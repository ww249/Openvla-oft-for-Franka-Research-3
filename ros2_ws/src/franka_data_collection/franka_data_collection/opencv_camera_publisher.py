#!/usr/bin/env python3
import argparse
import array

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class OpenCVCameraPublisher(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("opencv_camera_publisher")
        self.camera = args.camera
        self.frame_id = args.frame_id
        self.encoding = args.encoding
        self.publisher = self.create_publisher(Image, args.topic, 10)
        self.camera_info_publisher = self.create_publisher(CameraInfo, args.camera_info_topic, 10)
        self.cap = cv2.VideoCapture(self.camera, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"failed to open /dev/video{self.camera}")
        if args.width:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        if args.height:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        for _ in range(max(args.warmup, 0)):
            self.cap.read()
        self.timer = self.create_timer(1.0 / args.fps, self.publish_frame)

    def publish_frame(self) -> None:
        ok, bgr = self.cap.read()
        if not ok:
            self.get_logger().warning(f"failed to read /dev/video{self.camera}")
            return
        if self.encoding == "rgb8":
            image = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        else:
            image = bgr
        image = np.ascontiguousarray(image)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = image.shape[:2]
        msg.encoding = self.encoding
        msg.is_bigendian = False
        msg.step = msg.width * 3
        data = array.array("B")
        data.frombytes(image.tobytes())
        msg.data = data
        self.publisher.publish(msg)
        info = CameraInfo()
        info.header = msg.header
        info.width = msg.width
        info.height = msg.height
        info.distortion_model = "plumb_bob"
        self.camera_info_publisher.publish(info)

    def destroy_node(self) -> bool:
        if hasattr(self, "cap"):
            self.cap.release()
        return super().destroy_node()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, default=4)
    parser.add_argument("--topic", default="/camera/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera_info")
    parser.add_argument("--frame-id", default="external_camera")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--encoding", choices=["rgb8", "bgr8"], default="rgb8")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = OpenCVCameraPublisher(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
