"""规则级地理围栏。

与 costmap 无关：按机器人外廓采样 8 点，逐点判断是否在该层允许区内，
并检查"是否进入对方专属半场"（规则 6.2.2）。
越界即向底盘话题发零速度并置 /rb2027/safety/stop。
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import tf2_ros

from rb2027_field.field_model import Field
from rb2027_interfaces.msg import LevelState
from rb2027_interfaces.srv import SetFootprint

from .util import yaw_of


class Geofence(Node):
    def __init__(self):
        super().__init__("geofence")
        self.declare_parameter("team", "red")
        self.declare_parameter("field_yaml", "")
        self.declare_parameter("radius", 0.36)
        self.declare_parameter("half_length", 0.33)
        self.declare_parameter("half_width", 0.33)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("stop_topics", ["/cmd_vel", "/nav_cmd_vel"])

        self.team = self.get_parameter("team").value
        self.field = Field.load(self.get_parameter("field_yaml").value or None)
        self.radius = float(self.get_parameter("radius").value)
        self.hl = float(self.get_parameter("half_length").value)
        self.hw = float(self.get_parameter("half_width").value)
        self.level = "ground"
        self.violation = False
        self.last_ok = True

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.stop_pubs = [self.create_publisher(Twist, t, 10)
                          for t in self.get_parameter("stop_topics").value]
        self.stop_pub = self.create_publisher(Bool, "/rb2027/safety/stop", 10)
        self.create_subscription(LevelState, "/rb2027/level", self.on_level, 10)
        self.create_service(SetFootprint, "/rb2027/set_footprint", self.on_set_footprint)
        self.create_timer(0.05, self.tick)

    def on_set_footprint(self, req, res):
        """作业时外廓展开（规则 11.7）；夹在 0.10~1.00 m 之间防误设。"""
        self.hl = max(0.10, min(1.00, float(req.half_length)))
        self.hw = max(0.10, min(1.00, float(req.half_width)))
        res.success = True
        res.message = f"hl={self.hl:.2f} hw={self.hw:.2f}"
        return res

    def on_level(self, msg: LevelState):
        if msg.confirmed and msg.level in ("ground", "l1", "l2"):
            self.level = msg.level

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value,
                self.get_parameter("base_frame").value, Time())
            p = t.transform.translation
            return p.x, p.y, yaw_of(t.transform.rotation)
        except Exception:
            return None

    def check(self, x, y, yaw) -> bool:
        """按真实外廓（矩形四角 + 四边中点）判断，不用外接圆避免过度保守。"""
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for lx, ly in ((self.hl, self.hw), (self.hl, -self.hw),
                       (-self.hl, self.hw), (-self.hl, -self.hw),
                       (self.hl, 0.0), (-self.hl, 0.0), (0.0, self.hw), (0.0, -self.hw)):
            pts.append((x + c * lx - s * ly, y + s * lx + c * ly))
        for sx, sy in pts:
            if not self.field.zone_of(self.team, sx, sy, self.level):
                return False
            if not self.field.team_side_ok(self.team, sx, sy, self.level):
                return False
        return True

    def tick(self):
        pose = self.pose()
        if pose is None:
            return
        ok = self.check(*pose)
        if ok != self.last_ok:
            if ok:
                self.get_logger().info("围栏：已回到允许区")
            else:
                self.get_logger().error("围栏：越界！立即停车")
            self.last_ok = ok

        msg = Bool()
        msg.data = not ok
        self.stop_pub.publish(msg)

        if not ok:
            zero = Twist()
            for pub in self.stop_pubs:
                pub.publish(zero)


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = Geofence()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
