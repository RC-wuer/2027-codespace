"""暂停 / 恢复（规则 11.4，强制重试最短停留见规则 5.3.3）。

用法
----
    # 裁判喊停
    ros2 service call /rb2027/pause std_srvs/srv/Trigger
    # 强制重试：先暂停 15 s，裁判允许后再恢复
    ros2 service call /rb2027/set_pause rb2027_interfaces/srv/SetPause \
        "{paused: true, reason: 'forced_retry', hold_sec: 15.0}"
    ros2 service call /rb2027/resume std_srvs/srv/Trigger

暂停时以 20 Hz 向速度话题发零，立刻压住 Nav2 / docking / ramp_climb 的任何残余输出。
任务层收到 /rb2027/pause_state 后取消当前 action，恢复后重发同一步，不丢进度。
"""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from rb2027_interfaces.msg import PauseState
from rb2027_interfaces.srv import SetPause

from .pause_core import PauseController


class PauseManager(Node):
    def __init__(self):
        super().__init__("pause_manager")
        self.declare_parameter("cmd_topics", ["/cmd_vel", "/nav_cmd_vel"])
        self.declare_parameter("default_hold_sec", 0.0)
        self.declare_parameter("forced_retry_hold_sec", 15.0)
        self.declare_parameter("zero_hz", 20.0)
        self.declare_parameter("state_hz", 5.0)

        self.ctrl = PauseController()
        self.safety_latched = False
        self.cmd_pubs = [
            self.create_publisher(Twist, t, 10)
            for t in self.get_parameter("cmd_topics").value
        ]

        latched = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(PauseState, "/rb2027/pause_state", latched)

        self.create_service(SetPause, "/rb2027/set_pause", self.on_set_pause)
        self.create_service(Trigger, "/rb2027/pause", self.on_pause)
        self.create_service(Trigger, "/rb2027/resume", self.on_resume)
        self.create_service(Trigger, "/rb2027/clear_safety", self.on_clear_safety)
        self.create_subscription(Bool, "/rb2027/safety/stop", self.on_safety_stop, 10)

        zero_period = 1.0 / max(1.0, float(self.get_parameter("zero_hz").value))
        state_period = 1.0 / max(0.5, float(self.get_parameter("state_hz").value))
        self.create_timer(zero_period, self.publish_zero_if_paused)
        self.create_timer(state_period, self.publish_state)
        self.publish_state()
        self.get_logger().info("pause_manager 就绪：/rb2027/pause, /rb2027/resume, /rb2027/set_pause")

    # ------------------------------------------------------------------
    def _zero(self) -> None:
        z = Twist()
        for pub in self.cmd_pubs:
            pub.publish(z)

    def publish_zero_if_paused(self) -> None:
        if self.ctrl.paused:
            self._zero()

    def publish_state(self) -> None:
        s = self.ctrl.state()
        msg = PauseState()
        msg.paused = bool(s["paused"])
        msg.reason = str(s["reason"])
        msg.elapsed_sec = float(s["elapsed_sec"])
        msg.hold_remaining_sec = float(s["hold_remaining_sec"])
        self.state_pub.publish(msg)

    def on_safety_stop(self, msg: Bool) -> None:
        """围栏越界等安全停止：锁存，必须显式清除才能恢复（规则 4.3.3/11.4）。"""
        if msg.data and not self.safety_latched:
            self.safety_latched = True
            self._apply_pause("geofence", 0.0)
            self.get_logger().error(
                "安全停止已锁存；先排除越界，再调 /rb2027/clear_safety，然后 /rb2027/resume")

    def on_clear_safety(self, req, res):
        self.safety_latched = False
        self.get_logger().warn("安全停止已清除（仍处于暂停，需显式 resume）")
        self.publish_state()
        res.success = True
        res.message = "safety cleared; still paused, call /rb2027/resume"
        return res

    def _apply_pause(self, reason: str, hold_sec: float) -> dict:
        if reason == "forced_retry":
            # 规则 5.3.3：强制重试至少 15 s，不允许通过传 0 绕过
            hold_sec = max(float(self.get_parameter("forced_retry_hold_sec").value),
                           float(hold_sec))
        was = self.ctrl.paused
        state = self.ctrl.pause(reason, hold_sec)
        if not was:
            # 立刻连发几帧零速，别等下一个 20 Hz 周期
            for _ in range(5):
                self._zero()
                time.sleep(0.01)
            self.get_logger().warn(
                f"暂停: {reason or 'manual'}"
                + (f"，最短停留 {hold_sec:.1f}s" if hold_sec > 0 else ""))
        self.publish_state()
        return state

    # ------------------------------------------------------------------
    def on_pause(self, req, res):
        self._apply_pause("manual", float(self.get_parameter("default_hold_sec").value))
        res.success = True
        res.message = "paused"
        return res

    def on_resume(self, req, res):
        if self.safety_latched:
            self.publish_state()
            res.success = False
            res.message = "安全停止未清除：先 /rb2027/clear_safety"
            return res
        ok, msg, remaining = self.ctrl.resume()
        if ok:
            self.get_logger().info("恢复")
        else:
            self.get_logger().warn(f"拒绝恢复: {msg}")
        self.publish_state()
        res.success = bool(ok)
        res.message = msg if not ok else "resumed; mission will continue from current step"
        return res

    def on_set_pause(self, req: SetPause.Request, res: SetPause.Response):
        if req.paused:
            self._apply_pause(req.reason, float(req.hold_sec))
            res.success = True
            res.message = "paused"
            res.hold_remaining_sec = float(self.ctrl.hold_remaining())
            return res

        if self.safety_latched:
            res.success = False
            res.message = "安全停止未清除：先 /rb2027/clear_safety"
            res.hold_remaining_sec = 0.0
            return res
        ok, msg, remaining = self.ctrl.resume()
        self.publish_state()
        res.success = bool(ok)
        res.message = msg
        res.hold_remaining_sec = float(remaining)
        return res


def main():
    rclpy.init()
    node = PauseManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
