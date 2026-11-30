"""精确对接：Nav2 粗定位 + 本体速度闭环。

传递区计分要求整件物品"完全在传递区内"（规则 8.1.1），建塔要求投影不超 500x500
（规则 3.5.1），所以最终 2~3 cm 必须由闭环保证，Nav2 只负责送到附近。
"""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
import tf2_ros

from rb2027_interfaces.action import Dock
from rb2027_interfaces.msg import PauseState

from .util import wrap, yaw_of, clamp, wait_future


class DockServer(Node):
    def __init__(self):
        super().__init__("docking")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("kp_xy", 1.5)
        self.declare_parameter("kp_yaw", 2.0)
        self.declare_parameter("vmax", 0.18)
        self.declare_parameter("wmax", 0.45)
        self.declare_parameter("settle_sec", 0.4)

        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.paused = False
        self.pub = self.create_publisher(Twist, self.get_parameter("cmd_topic").value, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(PauseState, "/rb2027/pause_state", self.on_pause, 10)
        self.cb_group = ReentrantCallbackGroup()
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose",
                                       callback_group=self.cb_group)
        self.server = ActionServer(
            self, Dock, "/rb2027/dock", execute_callback=self.execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        self.get_logger().info("docking 就绪")

    def on_pause(self, msg: PauseState):
        self.paused = bool(msg.paused)

    def _wait_resume(self) -> bool:
        while self.paused and rclpy.ok():
            self.pub.publish(Twist())
            time.sleep(0.05)
        return rclpy.ok()

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            p = t.transform.translation
            return p.x, p.y, yaw_of(t.transform.rotation)
        except Exception:
            return None

    def stop(self):
        z = Twist()
        for _ in range(5):
            self.pub.publish(z)
            time.sleep(0.02)

    def nav_to(self, x, y, yaw, timeout=30.0) -> bool:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        while rclpy.ok():
            if not self._wait_resume():
                return False
            if not self.nav_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("Nav2 action server 不可用")
                return False
            fut = self.nav_client.send_goal_async(goal)
            if not wait_future(fut, 5.0):
                return False
            gh = fut.result().goal_handle if fut.result() else None
            if gh is None or not gh.accepted:
                return False

            rf = gh.get_result_async()
            deadline = time.monotonic() + timeout
            paused = False
            while not rf.done():
                if self.paused:                    # 暂停即取消，恢复后重发
                    gh.cancel_goal_async()
                    wait_future(rf, 1.0)
                    paused = True
                    break
                if time.monotonic() > deadline:
                    gh.cancel_goal_async()
                    return False
                time.sleep(0.02)
            if paused:
                if not self._wait_resume():
                    return False
                continue
            return rf.result().status == 4  # STATUS_SUCCEEDED
        return False

    def execute(self, goal_handle):
        g = goal_handle.request
        result = Dock.Result()
        feedback = Dock.Feedback()
        result.success = False

        if g.use_nav2:
            px = g.x - g.pre_dock_distance * math.cos(g.yaw)
            py = g.y - g.pre_dock_distance * math.sin(g.yaw)
            feedback.phase = "coarse_nav2"
            goal_handle.publish_feedback(feedback)
            if not self.nav_to(px, py, g.yaw,
                               timeout=max(10.0, g.timeout_sec * 0.6)):
                self.stop()
                result.message = "coarse nav2 failed"
                goal_handle.abort()
                return result

        deadline = time.monotonic() + max(3.0, g.timeout_sec)
        settled_since = None
        pause_started = None
        tol_xy = g.tol_xy if g.tol_xy > 0 else 0.02
        tol_yaw = g.tol_yaw if g.tol_yaw > 0 else 0.03

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop()
                goal_handle.canceled()
                result.message = "canceled"
                return result

            if self.paused:                     # 规则 11.4：原地停住，不推进计时
                if pause_started is None:
                    pause_started = time.monotonic()
                    self.stop()
                else:
                    self.pub.publish(Twist())
                settled_since = None
                time.sleep(0.05)
                continue
            if pause_started is not None:
                deadline += time.monotonic() - pause_started
                settled_since = None
                pause_started = None

            if time.monotonic() > deadline:
                self.stop()
                result.message = "timeout"
                goal_handle.abort()
                return result

            p = self.pose()
            if p is None:
                time.sleep(0.05)
                continue
            x, y, yaw = p
            ex, ey = g.x - x, g.y - y
            eyaw = wrap(g.yaw - yaw)

            if math.hypot(ex, ey) < tol_xy and abs(eyaw) < tol_yaw:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif time.monotonic() - settled_since > float(self.get_parameter("settle_sec").value):
                    self.stop()
                    result.success = True
                    result.message = f"docked e={math.hypot(ex, ey):.3f} eyaw={eyaw:.3f}"
                    goal_handle.succeed()
                    return result
            else:
                settled_since = None

            c, s = math.cos(yaw), math.sin(yaw)
            bx = c * ex + s * ey
            by = -s * ex + c * ey
            kp = float(self.get_parameter("kp_xy").value)
            vmax = float(self.get_parameter("vmax").value)
            cmd = Twist()
            cmd.linear.x = clamp(kp * bx, -vmax, vmax)
            cmd.linear.y = clamp(kp * by, -vmax, vmax)
            cmd.angular.z = clamp(float(self.get_parameter("kp_yaw").value) * eyaw,
                                  -float(self.get_parameter("wmax").value),
                                  float(self.get_parameter("wmax").value))
            self.pub.publish(cmd)

            feedback.phase = "fine"
            feedback.progress = float(clamp(1.0 - math.hypot(ex, ey) / 1.0, 0.0, 1.0))
            goal_handle.publish_feedback(feedback)
            time.sleep(0.03)

        self.stop()
        goal_handle.abort()
        result.message = "shutdown"
        return result


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = DockServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
