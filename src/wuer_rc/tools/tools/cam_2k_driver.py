#!/usr/bin/env python3
"""Read /dev/cam_2k with OpenCV, publish to /cam_2k_image + /cam_2k/camera_info."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from interfaces_vis.msg import CamInfo
from cv_bridge import CvBridge
import cv2


class Cam2KDriver(Node):
    def __init__(self):
        super().__init__("cam_2k_driver")

        # --- params ---
        self.declare_parameter("device", "/dev/cam_2k")
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 1024)
        self.declare_parameter("fps", 30)
        self.declare_parameter("fx", 340.0)
        self.declare_parameter("fy", 340.0)
        self.declare_parameter("cx", 640.0)
        self.declare_parameter("cy", 360.0)

        device = self.get_parameter("device").value
        w = self.get_parameter("width").value
        h = self.get_parameter("height").value
        fps = self.get_parameter("fps").value

        # --- open camera ---
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)

        if not self.cap.isOpened():
            self.get_logger().fatal(f"Cannot open {device}")
            raise RuntimeError(f"Cannot open {device}")

        actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        self.get_logger().info(f"Camera {device}: {actual_w:.0f}x{actual_h:.0f}")

        # --- publishers ---
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, "/cam_2k_image", 10)
        self.info_pub = self.create_publisher(CamInfo, "/cam_2k/camera_info", 10)

        # --- publish static camera info at 1Hz ---
        self.info_timer = self.create_timer(1.0, self._publish_info)

        # --- capture loop at target fps ---
        period = 1.0 / fps if fps > 0 else 0.033
        self.cap_timer = self.create_timer(period, self._capture)

        self.get_logger().info("cam_2k_driver ready")

    def _publish_info(self):
        msg = CamInfo()
        msg.fx = self.get_parameter("fx").value
        msg.fy = self.get_parameter("fy").value
        msg.cx = self.get_parameter("cx").value
        msg.cy = self.get_parameter("cy").value
        self.info_pub.publish(msg)

    def _capture(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("Frame read failed", throttle_duration_sec=2.0)
            return
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        img_msg.header.stamp = self.get_clock().now().to_msg()
        self.image_pub.publish(img_msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Cam2KDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
