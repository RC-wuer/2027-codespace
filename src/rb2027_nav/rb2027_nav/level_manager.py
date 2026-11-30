"""层级管理：按高度切换 ground / L1 / L2 的地图与代价地图。

2D Nav2 没有 z，所以三层各一张同原点地图，切换时调用 map_server 的 load_map
并清空两张代价地图。任务层也可以用 `/rb2027/set_level` 强制指定。
"""

from __future__ import annotations

import os

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from nav2_msgs.srv import LoadMap
import tf2_ros

from rb2027_interfaces.msg import LevelState
from rb2027_interfaces.srv import SetLevel

from .util import wait_future


class LevelManager(Node):
    def __init__(self):
        super().__init__("level_manager")
        self.declare_parameter("team", "red")
        self.declare_parameter("map_dir", "")
        self.declare_parameter("map_server_service", "/map_server/load_map")
        self.declare_parameter("auto_detect", True)
        self.declare_parameter("z_l1_enter", 0.30)
        self.declare_parameter("z_l1_exit", 0.22)
        self.declare_parameter("z_l2_enter", 0.75)
        self.declare_parameter("z_l2_exit", 0.68)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_frame", "map")

        self.team = self.get_parameter("team").value
        self.map_dir = self.get_parameter("map_dir").value or self._default_map_dir()
        self.base_frame = self.get_parameter("base_frame").value
        self.map_frame = self.get_parameter("map_frame").value

        self.level = "ground"
        self.confirmed = False
        self.last_switch = 0.0
        self.pending_level = None

        self.pub = self.create_publisher(LevelState, "/rb2027/level", 10)
        self.cli_map = self.create_client(LoadMap, self.get_parameter("map_server_service").value)
        self.cli_clear = [
            self.create_client(Empty, "/global_costmap/clear_entirely_global_costmap"),
            self.create_client(Empty, "/local_costmap/clear_entirely_local_costmap"),
        ]
        self.create_service(SetLevel, "/rb2027/set_level", self.on_set_level)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.tick)

        self.get_logger().info(f"level_manager: team={self.team} maps={self.map_dir}")
        self.startup_done = False

    @staticmethod
    def _default_map_dir():
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory("rb2027_bringup"), "maps")
        except Exception:
            return ""

    # -- 高度检测 --------------------------------------------------------
    def current_z(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            return t.transform.translation.z
        except Exception:
            return None

    def tick(self):
        if not self.startup_done:
            self.startup_done = self.switch("ground", force=True)
            return
        z = self.current_z()
        if z is not None and bool(self.get_parameter("auto_detect").value):
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_switch > 1.0:
                target = self.level
                if self.level == "ground" and z > float(self.get_parameter("z_l1_enter").value):
                    target = "l1"
                elif self.level == "l1":
                    if z < float(self.get_parameter("z_l1_exit").value):
                        target = "ground"
                    elif z > float(self.get_parameter("z_l2_enter").value):
                        target = "l2"
                elif self.level == "l2" and z < float(self.get_parameter("z_l2_exit").value):
                    target = "l1"
                if target != self.level:
                    self.switch(target)
        self.publish()

    # -- 切换 ------------------------------------------------------------
    def on_set_level(self, req, res):
        ok = self.switch(req.level, force=True)
        res.success = ok
        res.message = f"level={self.level}"
        return res

    def switch(self, level: str, force: bool = False) -> bool:
        if level not in ("ground", "l1", "l2"):
            self.get_logger().error(f"非法层级 {level}")
            return False
        if level == self.level and self.confirmed and not force:
            return True

        path = os.path.join(self.map_dir, f"map_{self.team}_{level}.yaml")
        if not os.path.exists(path):
            self.get_logger().error(f"地图不存在: {path}")
            return False

        if not self.cli_map.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("map_server 不可用，无法切换地图")
            return False

        req = LoadMap.Request()
        req.map_url = path
        if hasattr(req, "map_id"):
            req.map_id = level
        fut = self.cli_map.call_async(req)
        if not wait_future(fut, 5.0):
            self.get_logger().error("load_map 超时")
            return False
        result = fut.result()
        if result is not None and hasattr(result, "result") and not result.result:
            self.get_logger().error("load_map 返回失败")
            return False

        for cli in self.cli_clear:
            if cli.wait_for_service(timeout_sec=1.0):
                cli.call_async(Empty.Request())

        self.level = level
        self.confirmed = True
        self.last_switch = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(f"层级切换 -> {level}  ({os.path.basename(path)})")
        self.publish()
        return True

    def publish(self):
        msg = LevelState()
        msg.level = self.level
        z = self.current_z()
        msg.z = float(z) if z is not None else 0.0
        msg.confirmed = self.confirmed
        msg.detail = f"team={self.team}"
        self.pub.publish(msg)


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = LevelManager()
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
