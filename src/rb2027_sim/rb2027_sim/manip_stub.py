"""机械动作桩：让整条任务链在机械节点还没写好时也能跑通。

不是抓取实现，只按固定时长返回成功。
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup

from rb2027_interfaces.action import Manipulate
from rb2027_interfaces.msg import PauseState


class ManipStub(Node):
    def __init__(self):
        super().__init__("manip_stub")
        self.declare_parameter("duration", 2.0)
        self.dt = float(self.get_parameter("duration").value)
        self.paused = False
        self.create_subscription(PauseState, "/rb2027/pause_state", self.on_pause, 10)
        self.server = ActionServer(
            self, Manipulate, "/manip/execute", self.execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(f"manip_stub 就绪，每条动作 {self.dt}s")

    def on_pause(self, msg: PauseState):
        self.paused = bool(msg.paused)

    def execute(self, goal_handle):
        g = goal_handle.request
        result = Manipulate.Result()
        feedback = Manipulate.Feedback()
        n = max(1, int(self.dt / 0.1))
        i = 0
        while i < n:
            if self.paused:                 # 规则 11.4：暂停时冻结动作进度
                time.sleep(0.05)
                continue
            i += 1
            feedback.phase = f"{g.kind}/{g.item}@{g.station} z={g.target_z:.2f}"
            feedback.progress = i / n
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)
        result.success = True
        result.message = "stub ok"
        goal_handle.succeed()
        return result


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = ManipStub()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
