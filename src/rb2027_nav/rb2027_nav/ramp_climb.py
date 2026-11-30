"""直线爬坡 / 跨台阶。

为什么不用 Nav2 走坡：坡道净宽 1.0 m，机器人 0.7 m，膨胀层会把通道判死；
且 2D 规划无法表达 600 mm 高差。这里用"直线 + 横向纠偏 + 限速"确定性通过。
"""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from geometry_msgs.msg import Twist
import tf2_ros

from rb2027_interfaces.action import Climb
from rb2027_interfaces.msg import PauseState

from .util import wrap, yaw_of, clamp


class ClimbServer(Node):
    def __init__(self):
        super().__init__("ramp_climb")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("lateral_kp", 1.2)
        self.declare_parameter("max_lateral", 0.12)
        self.declare_parameter("yaw_kp", 1.5)
        self.declare_parameter("max_yaw_rate", 0.35)
        self.declare_parameter("end_slowdown", 0.6)

        self.paused = False
        self.pub = self.create_publisher(Twist, self.get_parameter("cmd_topic").value, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(PauseState, "/rb2027/pause_state", self.on_pause, 10)
        self.cb_group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, Climb, "/rb2027/climb_ramp",
            execute_callback=self.execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        self.get_logger().info("ramp_climb 就绪")

    def on_pause(self, msg: PauseState):
        self.paused = bool(msg.paused)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value,
                self.get_parameter("base_frame").value, Time())
            p = t.transform.translation
            return p.x, p.y, p.z, yaw_of(t.transform.rotation)
        except Exception:
            return None

    def stop(self):
        z = Twist()
        for _ in range(5):
            self.pub.publish(z)
            time.sleep(0.02)

    def execute(self, goal_handle):
        g = goal_handle.request
        start = (g.start_x, g.start_y)
        end = (g.end_x, g.end_y)
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        result = Climb.Result()
        if length < 1e-3:
            result.success = False
            result.message = "起终点重合"
            goal_handle.abort()
            return result

        ux, uy = dx / length, dy / length
        path_yaw = math.atan2(uy, ux)
        speed = float(g.speed) or 0.35
        deadline = time.monotonic() + (float(g.timeout_sec) or 20.0)
        feedback = Climb.Feedback()
        last_progress = -1.0
        stuck_since = time.monotonic()
        pause_started = None
        z0 = None

        self.get_logger().info(
            f"爬坡 start={start} end={end} L={length:.2f} yaw={path_yaw:.2f} v={speed:.2f}")

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop()
                goal_handle.canceled()
                result.success = False
                result.message = "canceled"
                return result

            # 规则 11.4：暂停时原地停住（坡上靠底盘刹车保持），不推进计时
            if self.paused:
                if pause_started is None:
                    pause_started = time.monotonic()
                    self.stop()
                else:
                    self.pub.publish(Twist())
                time.sleep(0.05)
                continue
            if pause_started is not None:
                dt = time.monotonic() - pause_started
                deadline += dt
                stuck_since += dt      # 暂停不算"卡住"
                pause_started = None

            if time.monotonic() > deadline:
                self.stop()
                result.success = False
                result.message = "timeout"
                goal_handle.abort()
                return result

            pose = self.pose()
            if pose is None:
                time.sleep(0.05)
                continue
            x, y, z, yaw = pose
            if z0 is None:
                z0 = z
            rx, ry = x - start[0], y - start[1]
            s = rx * ux + ry * uy                      # 沿路径进度
            e = -rx * uy + ry * ux                      # 横向偏差（左正）
            progress = clamp(s / length, 0.0, 1.0)

            if progress > last_progress + 0.02:
                last_progress = progress
                stuck_since = time.monotonic()
            if time.monotonic() - stuck_since > 4.0:
                self.stop()
                result.success = False
                result.message = f"卡住 progress={progress:.2f}"
                goal_handle.abort()
                return result

            if s >= length - 0.05:
                # 高度校验：坡道/台阶必须真的爬上去了（rise 不再是死参数）
                dz = z - z0 if z0 is not None else 0.0
                if abs(g.rise) > 0.05 and abs(dz - g.rise) > max(0.12, 0.35 * abs(g.rise)):
                    self.stop()
                    result.success = False
                    result.message = (
                        f"高度未达预期: dz={dz:.2f} 期望={g.rise:.2f}")
                    goal_handle.abort()
                    return result
                self.stop()
                result.success = True
                result.message = f"到达 end (s={s:.2f}, dz={dz:.2f})"
                goal_handle.succeed()
                return result

            # 速度规划
            remain = length - s
            v = speed
            if remain < float(self.get_parameter("end_slowdown").value):
                v = max(0.08, speed * remain / float(self.get_parameter("end_slowdown").value))
            v_lat = clamp(-float(self.get_parameter("lateral_kp").value) * e,
                          -float(self.get_parameter("max_lateral").value),
                          float(self.get_parameter("max_lateral").value))

            # field 系速度 -> 车体系
            vf_x = ux * v - uy * v_lat
            vf_y = uy * v + ux * v_lat
            c, sny = math.cos(yaw), math.sin(yaw)
            cmd = Twist()
            cmd.linear.x = c * vf_x + sny * vf_y
            cmd.linear.y = -sny * vf_x + c * vf_y
            yaw_err = wrap(path_yaw - yaw)
            cmd.angular.z = clamp(float(self.get_parameter("yaw_kp").value) * yaw_err,
                                  -float(self.get_parameter("max_yaw_rate").value),
                                  float(self.get_parameter("max_yaw_rate").value))
            self.pub.publish(cmd)

            feedback.progress = float(progress)
            feedback.phase = f"s={s:.2f}/{length:.2f} e={e:+.2f}"
            goal_handle.publish_feedback(feedback)
            time.sleep(0.02)

        self.stop()
        goal_handle.abort()
        return result


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = ClimbServer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
