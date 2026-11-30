"""把 LIO 的 /Odometry 变成 Nav2 能吃的 odom + TF。

为什么需要：
- FAST-LIO2 发布 camera_init -> body，且 twist 恒为 0；DWB 按"车静止"预测会画龙。
- Nav2 要 odom -> base_link，并用 odom.twist 做速度前馈。

本节点：
- 订阅 /Odometry，发布 odom -> base_link TF
- 发布 /odom（twist 用相邻位姿差分，车体系）
- 可选把 LIO 自身发布的 TF 前缀改写（由 launch 参数控制，默认不管）
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LioAdapter(Node):
    def __init__(self):
        super().__init__("lio_adapter")
        self.declare_parameter("odom_in", "/Odometry")
        self.declare_parameter("odom_out", "/odom")
        self.declare_parameter("parent_frame", "odom")
        self.declare_parameter("child_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("min_dt", 1e-3)

        self.parent = self.get_parameter("parent_frame").value
        self.child = self.get_parameter("child_frame").value
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.min_dt = float(self.get_parameter("min_dt").value)

        self.pub = self.create_publisher(Odometry, self.get_parameter("odom_out").value, 20)
        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            Odometry, self.get_parameter("odom_in").value, self.on_odom, 20)

        self.prev = None
        self.last_stamp = None
        self.get_logger().info(f"lio_adapter: {self.get_parameter('odom_in').value} -> "
                               f"{self.get_parameter('odom_out').value}, TF {self.parent}->{self.child}")

    def on_odom(self, msg: Odometry):
        stamp = msg.header.stamp
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.parent
        out.child_frame_id = self.child
        out.pose = msg.pose
        out.pose.covariance = msg.pose.covariance or [0.0] * 36

        twist = out.twist.twist
        if self.prev is not None and self.last_stamp is not None:
            dt = (stamp.sec - self.last_stamp.sec) + (stamp.nanosec - self.last_stamp.nanosec) * 1e-9
            if dt > self.min_dt:
                dx = p.x - self.prev[0]
                dy = p.y - self.prev[1]
                yaw = yaw_from_quat(q)
                c, s = math.cos(yaw), math.sin(yaw)
                twist.linear.x = (c * dx + s * dy) / dt
                twist.linear.y = (-s * dx + c * dy) / dt
                dyaw = math.atan2(math.sin(yaw - self.prev[2]), math.cos(yaw - self.prev[2]))
                twist.angular.z = dyaw / dt
                self.prev = (p.x, p.y, yaw)
                self.last_stamp = stamp
        else:
            self.prev = (p.x, p.y, yaw_from_quat(q))
            self.last_stamp = stamp

        out.twist.covariance = [0.0] * 36
        self.pub.publish(out)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.parent
            t.child_frame_id = self.child
            t.transform.translation.x = p.x
            t.transform.translation.y = p.y
            t.transform.translation.z = p.z
            t.transform.rotation = q
            self.br.sendTransform(t)


def main():
    rclpy.init()
    node = LioAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
