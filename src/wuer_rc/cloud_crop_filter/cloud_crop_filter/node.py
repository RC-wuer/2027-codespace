#!/usr/bin/env python3
"""Crop point cloud around robot base.

Box is rotated to robot heading.  front_margin adds extra cut ahead.

Dynamic control (no restart):
  ros2 param set /cloud_crop_filter box_half_xy  1.0
  ros2 param set /cloud_crop_filter front_margin 0.5
  ros2 param set /cloud_crop_filter enabled      false
"""

import math
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener


def _yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class CloudCropFilter(Node):
    def __init__(self):
        super().__init__("cloud_crop_filter")

        self.declare_parameter("cloud_in", "/cloud_registered")
        self.declare_parameter("cloud_out", "/perception/cloud_filtered")
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("box_half_xy", 1.0)
        self.declare_parameter("front_margin", 0.5)
        self.declare_parameter("enabled", True)

        if not self.get_parameter("cloud_in").value or not self.get_parameter("robot_frame").value:
            raise ValueError("Set cloud_in and robot_frame for the current sensor and calibration")

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._sub = self.create_subscription(
            PointCloud2,
            self.get_parameter("cloud_in").value,
            self._callback,
            10,
        )
        self._pub = self.create_publisher(
            PointCloud2,
            self.get_parameter("cloud_out").value,
            10,
        )
        self.get_logger().info(
            f"CropBox: {self.get_parameter('cloud_in').value}  -> "
            f"{self.get_parameter('cloud_out').value}"
        )

    def _get_robot_pose(self, cloud_frame, stamp):
        try:
            t = self._tf_buffer.lookup_transform(
                cloud_frame,
                self.get_parameter("robot_frame").value,
                rclpy.time.Time.from_msg(stamp),
                Duration(seconds=0.1),
            )
            return (t.transform.translation.x,
                    t.transform.translation.y,
                    _yaw_from_quat(t.transform.rotation))
        except Exception as e:
            self.get_logger().warning(
                f"TF lookup failed ({cloud_frame}->{self.get_parameter('robot_frame').value}): {e}",
                throttle_duration_sec=5.0)
            return None

    def _callback(self, msg: PointCloud2):
        if not self.get_parameter("enabled").value:
            self._pub.publish(msg)
            return

        half = self.get_parameter("box_half_xy").value
        front = self.get_parameter("front_margin").value
        cloud_frame = msg.header.frame_id or "odom"
        pose = self._get_robot_pose(cloud_frame, msg.header.stamp)
        if pose is None:
            return
        rx, ry, ryaw = pose

        pts = point_cloud2.read_points(msg)
        dx = pts["x"] - rx
        dy = pts["y"] - ry
        cos_y, sin_y = math.cos(ryaw), math.sin(ryaw)

        # rotate to robot-local
        lx = dx * cos_y + dy * sin_y
        ly = -dx * sin_y + dy * cos_y

        # keep if outside box: side (|ly| > half) OR back (lx < -half) OR front (lx > half + front)
        mask = (np.abs(ly) > half) | (lx < -half) | (lx > half + front)

        if mask.all():
            self._pub.publish(msg)
            return

        out = point_cloud2.create_cloud(msg.header, msg.fields, pts[mask])
        self._pub.publish(out)


def main():
    rclpy.init()
    node = CloudCropFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
