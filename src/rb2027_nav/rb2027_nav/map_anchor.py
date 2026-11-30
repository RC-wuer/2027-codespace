"""把 LIO 的 odom 原点钉到场地坐标：发布 map -> odom。

BR 每次都在 700x700 启动区内、朝向大致固定，所以"已知起始位姿"是可靠的初值。
后续加视觉/点云重定位时，只需再调用 `/initialpose` 或服务重设，本节点重算即可。
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
import tf2_ros

from .util import wrap, yaw_of, quat_from_yaw


class MapAnchor(Node):
    def __init__(self):
        super().__init__("map_anchor")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("start_x", 0.0)
        self.declare_parameter("start_y", 0.0)
        self.declare_parameter("start_yaw", 0.0)
        self.declare_parameter("publish_rate", 10.0)

        self.map_frame = self.get_parameter("map_frame").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.target = (float(self.get_parameter("start_x").value),
                       float(self.get_parameter("start_y").value),
                       float(self.get_parameter("start_yaw").value))

        self.br = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.offset = None          # (yaw, x, y) of map->odom

        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial, 10)
        rate = float(self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(f"map_anchor: 起始位姿 {self.target}")

    def on_initial(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.target = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        self.offset = None
        self.get_logger().info(f"map_anchor: 收到 /initialpose，重设为 {self.target}")

    def _compute_offset(self):
        tx, ty, tyaw = self.target
        try:
            t = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        ox = t.transform.translation.x
        oy = t.transform.translation.y
        oyaw = yaw_of(t.transform.rotation)
        yaw_mo = wrap(tyaw - oyaw)
        c, s = math.cos(yaw_mo), math.sin(yaw_mo)
        return (yaw_mo, tx - (c * ox - s * oy), ty - (s * ox + c * oy))

    def publish(self):
        if self.offset is None:
            self.offset = self._compute_offset()
        if self.offset is None:
            # LIO 还没出第一帧：只在本帧用临时值兜底，绝不写回 self.offset，
            # 否则首帧晚到会把错误锚点永久固化。
            yaw, x, y = (self.target[2], self.target[0], self.target[1])
        else:
            yaw, x, y = self.offset
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.transform.translation.x = x
        msg.transform.translation.y = y
        msg.transform.translation.z = 0.0
        qx, qy, qz, qw = quat_from_yaw(yaw)
        msg.transform.rotation.x = qx
        msg.transform.rotation.y = qy
        msg.transform.rotation.z = qz
        msg.transform.rotation.w = qw
        self.br.sendTransform(msg)


def main():
    rclpy.init()
    node = MapAnchor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
