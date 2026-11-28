#!/usr/bin/env python3
"""
simple_planner.py —— 修复了退出异常和 Feedback 竞争的版本
"""

import math
import time
import traceback
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
from nav2_msgs.action import NavigateToPose

class SimplePlannerServer(Node):
    def __init__(self):
        super().__init__('simple_planner_server')
        # 使用并发回调组
        self.callback_group = ReentrantCallbackGroup()

        # 参数配置
        self.declare_parameter('x_speed', 0.5)
        self.declare_parameter('yaw_speed', 0.4)
        self.declare_parameter('dist_tolerance', 0.15)
        self.declare_parameter('angle_tolerance_deg', 3.0)
        self.declare_parameter('control_rate', 30.0)

        self.x_speed = self.get_parameter('x_speed').value
        self.yaw_speed = self.get_parameter('yaw_speed').value
        self.dist_tolerance = self.get_parameter('dist_tolerance').value
        self.angle_tolerance_rad = math.radians(self.get_parameter('angle_tolerance_deg').value)
        self.control_rate = self.get_parameter('control_rate').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self._action_server = ActionServer(
            self, NavigateToPose, 'simple_planner',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group
        )

        self.get_logger().info('✅ Planner Fixed | System Ready')

    def goal_callback(self, goal_req):
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        try:
            return self._run_control_loop(goal_handle)
        except Exception:
            self.get_logger().error(f'🔥 Execution Crash:\n{traceback.format_exc()}')
            self.publish_stop()
            if rclpy.ok():
                goal_handle.abort()
            return NavigateToPose.Result()

    def _run_control_loop(self, goal_handle):
        goal = goal_handle.request
        tx, ty = goal.pose.pose.position.x, goal.pose.pose.position.y
        q = goal.pose.pose.orientation
        target_yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

        control_period = 1.0 / self.control_rate
        
        # 检查节点是否还在运行
        if not rclpy.ok():
            return NavigateToPose.Result()

        if not self._wait_for_tf():
            if rclpy.ok(): goal_handle.abort()
            return NavigateToPose.Result()

        # ---------- 阶段 0：初始旋转 ----------
        robot = self.get_robot_pose()
        if robot:
            heading = math.atan2(ty - robot[1], tx - robot[0])
            if not self._rotate_to_yaw(goal_handle, heading, control_period):
                return NavigateToPose.Result()

        # ---------- 阶段 1：直线前进 ----------
        self.get_logger().info('📍 Phase 1: Moving...')
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.publish_stop()
                return NavigateToPose.Result()

            robot = self.get_robot_pose()
            if not robot: continue
            rx, ry, ryaw = robot
            
            dx, dy = tx - rx, ty - ry
            dist_err = math.hypot(dx, dy)

            if dist_err <= self.dist_tolerance:
                self.get_logger().info(f'🏁 Arrived: {dist_err:.2f}m')
                break

            local_dx = dx * math.cos(ryaw) + dy * math.sin(ryaw)
            twist = Twist()
            twist.linear.x = math.copysign(self.x_speed, local_dx)
            self.cmd_pub.publish(twist)

            # 关键：检查 feedback 发布者是否有效
            if rclpy.ok() and goal_handle.is_active:
                try:
                    fb = NavigateToPose.Feedback()
                    fb.distance_remaining = dist_err
                    goal_handle.publish_feedback(fb)
                except Exception:
                    pass # 忽略关机瞬间的发布失败

            time.sleep(control_period)

        self.publish_stop()

        # ---------- 阶段 2：最终旋转 ----------
        if rclpy.ok():
            self.get_logger().info('🔄 Phase 2: Aligning...')
            if not self._rotate_to_yaw(goal_handle, target_yaw, control_period):
                return NavigateToPose.Result()

        # 最终成功状态
        if rclpy.ok() and goal_handle.is_active:
            goal_handle.succeed()
            self.get_logger().info('🏁 All Done!')
        
        self.publish_stop()
        return NavigateToPose.Result()

    def _rotate_to_yaw(self, goal_handle, target_yaw, control_period):
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            
            robot = self.get_robot_pose()
            if not robot: 
                time.sleep(0.1)
                continue
            
            angle_err = math.atan2(math.sin(target_yaw - robot[2]), math.cos(target_yaw - robot[2]))
            
            if abs(angle_err) <= self.angle_tolerance_rad:
                self.publish_stop()
                return True

            twist = Twist()
            twist.angular.z = math.copysign(self.yaw_speed, angle_err)
            self.cmd_pub.publish(twist)
            
            # 在旋转中也尝试发送反馈
            if rclpy.ok() and goal_handle.is_active:
                try:
                    fb = NavigateToPose.Feedback()
                    fb.distance_remaining = math.hypot(goal_handle.request.pose.pose.position.x - robot[0], 
                                                       goal_handle.request.pose.pose.position.y - robot[1])
                    goal_handle.publish_feedback(fb)
                except:
                    pass

            time.sleep(control_period)
        return False

    def _wait_for_tf(self):
        start = self.get_clock().now()
        while rclpy.ok() and (self.get_clock().now() - start).nanoseconds < 5e9:
            if self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                return True
            time.sleep(0.1)
        return False

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            x, y = t.transform.translation.x, t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
            return (x, y, yaw)
        except:
            return None

    def publish_stop(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())

def main(args=None):
    rclpy.init(args=args)
    node = SimplePlannerServer()
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        # 优雅退出检查
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()