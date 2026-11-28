#!/usr/bin/env python3
"""标定节点: 提供 /adjust/calibrate 服务，根据当前 map 位姿和用户输入的 field 坐标算出 target_offset。

用法:
    ros2 run tools calibrate_tf
    ros2 service call /adjust/calibrate interfaces_vis/srv/CalibrateTF "{field_x: 0.4, field_y: -1.4, field_yaw: -90.0}"
"""

import math
import rclpy
from rclpy.node import Node
from interfaces_vis.msg import Pose2D
from interfaces_vis.srv import CalibrateTF


class TfCalibrator(Node):
    def __init__(self):
        super().__init__("tf_calibrator")
        self._map_pose = None
        self._sub = self.create_subscription(
            Pose2D, "/navigation/robot_pose_map", self._cb, 10
        )
        self._srv = self.create_service(
            CalibrateTF, "/adjust/calibrate", self._handle_calibrate
        )
        self.get_logger().info("adjust/tf_calibrator ready (waiting for robot_pose_map)")

    def _cb(self, msg: Pose2D):
        self._map_pose = msg

    def _handle_calibrate(self, req: CalibrateTF.Request, resp: CalibrateTF.Response):
        if self._map_pose is None:
            self.get_logger().warn("No map pose available yet")
            resp.offset_x = 0.0
            resp.offset_y = 0.0
            resp.offset_yaw = 0.0
            return resp

        mx = self._map_pose.x
        my = self._map_pose.y
        myaw = self._map_pose.yaw
        fx = req.field_x
        fy = req.field_y
        fyaw = req.field_yaw * math.pi / 180.0

        off_yaw = myaw - fyaw
        cos_t = math.cos(off_yaw)
        sin_t = math.sin(off_yaw)
        off_x = cos_t * fx - sin_t * fy - mx
        off_y = sin_t * fx + cos_t * fy - my

        resp.offset_x = off_x
        resp.offset_y = off_y
        resp.offset_yaw = off_yaw * 180.0 / math.pi

        self.get_logger().info(
            f"field({fx:.3f},{fy:.3f},{req.field_yaw:.1f}deg) -> "
            f"offset({off_x:.3f},{off_y:.3f},{resp.offset_yaw:.1f}deg)"
        )
        return resp


def main():
    rclpy.init()
    node = TfCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
