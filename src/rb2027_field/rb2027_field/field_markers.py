"""在 RViz 里画出场地边界、建塔处、站点。调试用，不参与控制。"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from .field_model import Field, rect_to_xywh


class FieldMarkers(Node):
    def __init__(self):
        super().__init__("field_markers")
        self.declare_parameter("field_yaml", "")
        self.declare_parameter("team", "red")
        path = self.get_parameter("field_yaml").value or None
        self.field = Field.load(path)
        self.team = self.get_parameter("team").value

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/rb2027/field_markers", qos)
        self.create_timer(2.0, self.publish)
        self.publish()

    def _rect(self, mid, ns, rect, z, color):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = ns, mid, Marker.CUBE, Marker.ADD
        x, y, w, h = rect_to_xywh(rect)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x + w / 2, y + h / 2, z
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = w, h, 0.01
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def publish(self):
        arr = MarkerArray()
        i = 0
        h = self.field.half
        arr.markers.append(self._rect(i, "field", [-h, -h, h, h], -0.01, (0.6, 0.6, 0.6, 0.15)))
        i += 1
        for r in self.field.l1_rects():
            arr.markers.append(self._rect(i, "l1", r, 0.61, (0.4, 0.6, 1.0, 0.25)))
            i += 1
        arr.markers.append(self._rect(i, "l2", self.field.l2_rect(), 0.91, (0.9, 0.7, 0.3, 0.25)))
        i += 1
        t = self.field.team(self.team)
        for key in ("ramp", "transfer", "stairs"):
            arr.markers.append(self._rect(i, key, t[key]["rect"], 0.05, (0.9, 0.2, 0.2, 0.25)))
            i += 1
        for s in self.field.cfg["build_sites"]["list"]:
            size = float(self.field.cfg["build_sites"]["size"])
            cx, cy = s["center"]
            rect = [cx - size / 2, cy - size / 2, cx + size / 2, cy + size / 2]
            z = self.field.level_z(s["level"]) + 0.005
            arr.markers.append(self._rect(i, "site_" + s["id"], rect, z, (0.1, 0.9, 0.2, 0.5)))
            i += 1
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = FieldMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
