#!/usr/bin/env python3

import sys
import numpy as np

if not hasattr(np, 'float'):
    np.float = float

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from threading import Thread

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion

import tf2_ros
from tf_transformations import euler_from_quaternion
import math


class MultiGoalNavigator(Node):
    def __init__(self):
        super().__init__('multi_goal_navigator')

        self.goals = {
            1: (9.0,-1.5, 0.004466, 0.0, 0.0, 0.0, 1.0),
            2: (9.0,-1.5, 0.004466, 0.0, 0.0, 0.382683, 0.923880),
            3: (9.0,-1.5, 0.004466, 0.0, 0.0, 0.707107, 0.707107),
            4: (9.0,-1.5, 0.004466, 0.0, 0.0, 0.923880, 0.382683),
        }

        self.action_client = ActionClient(self, NavigateToPose, 'simple_planner')
        self.goal_handle = None
        self.current_goal_id = None
        self.cancel_in_progress = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.input_thread = Thread(target=self.user_input_loop, daemon=True)
        self.input_thread.start()

        self.get_logger().info(
            'MultiGoalNavigator 已启动。输入目标点编号 (1~{}) 发送导航目标，输入 p 查看当前位姿，输入 q 退出。'
            .format(len(self.goals))
        )

    # ---------- 修复后的 TF 查询 ----------
    def get_current_robot_pose(self):
        """获取当前机器人位姿 (x, y, yaw)，若不可用返回 None"""
        try:
            # 等待 map->base_link 变换至少可用一次（超时 2 秒）
            if not self.tf_buffer.can_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=2.0)
            ):
                self.get_logger().warn('TF 变换尚不可用 (map→base_link)')
                return False, 0.0, 0.0, 0.0

            # 获取最新的变换
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()
            )
            x = transform.transform.translation.x
            y = transform.transform.translation.y
            quat = transform.transform.rotation
            _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
            return True, x, y, yaw
        except tf2_ros.LookupException as e:
            self.get_logger().error(f'TF 查询失败: {e}')
        except tf2_ros.ExtrapolationException as e:
            self.get_logger().error(f'TF 外推失败: {e}')
        except tf2_ros.TransformException as e:
            self.get_logger().error(f'TF 异常: {e}')
        return False, 0.0, 0.0, 0.0

    # ---------- 其余函数保持不变 ----------
    def user_input_loop(self):
        while rclpy.ok():
            try:
                user_input = input("请输入命令: ").strip()
                if user_input.lower() == 'q':
                    self.get_logger().info('用户请求退出，正在关闭节点...')
                    rclpy.shutdown()
                    break
                elif user_input.lower() == 'p':
                    self.print_current_pose()
                    continue
                try:
                    goal_id = int(user_input)
                except ValueError:
                    self.get_logger().warn('输入无效，请输入数字编号、p 或 q')
                    continue
                if goal_id not in self.goals:
                    self.get_logger().warn(f'编号 {goal_id} 不存在，可选编号: {list(self.goals.keys())}')
                    continue
                self.show_deviation(goal_id)
                self.send_new_goal(goal_id)
            except Exception as e:
                self.get_logger().error(f'输入处理异常: {e}')

    def print_current_pose(self):
        ok, x, y, yaw = self.get_current_robot_pose()
        if ok:
            yaw_deg = math.degrees(yaw)
            self.get_logger().info(f'当前位姿: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad ({yaw_deg:.1f}°)')
        else:
            self.get_logger().warn('无法获取当前位姿')

    def show_deviation(self, goal_id):
        ok, curr_x, curr_y, curr_yaw = self.get_current_robot_pose()
        if not ok:
            self.get_logger().warn('无法获取当前位姿，跳过偏差计算')
            return
        x_goal, y_goal, _, qx, qy, qz, qw = self.goals[goal_id]
        _, _, goal_yaw = euler_from_quaternion([qx, qy, qz, qw])
        dx = x_goal - curr_x
        dy = y_goal - curr_y
        dyaw = math.atan2(math.sin(goal_yaw - curr_yaw), math.cos(goal_yaw - curr_yaw))
        distance = math.hypot(dx, dy)
        self.get_logger().info(
            f'当前位姿 -> 目标 #{goal_id}: Δx={dx:.3f} m, Δy={dy:.3f} m, 距离={distance:.3f} m, '
            f'Δyaw={math.degrees(dyaw):.1f}°'
        )

    def log_final_deviation(self, goal_id):
        ok, curr_x, curr_y, curr_yaw = self.get_current_robot_pose()
        if not ok:
            self.get_logger().warn('无法获取当前位姿，无法计算最终偏差')
            return
        x_goal, y_goal, _, qx, qy, qz, qw = self.goals[goal_id]
        _, _, goal_yaw = euler_from_quaternion([qx, qy, qz, qw])
        dx = x_goal - curr_x
        dy = y_goal - curr_y
        dyaw = math.atan2(math.sin(goal_yaw - curr_yaw), math.cos(goal_yaw - curr_yaw))
        distance = math.hypot(dx, dy)
        self.get_logger().info(
            f'最终偏差 (目标 #{goal_id}): Δx={dx:.3f} m, Δy={dy:.3f} m, '
            f'距离误差={distance:.3f} m, Δyaw={math.degrees(dyaw):.2f}°'
        )

    def send_new_goal(self, goal_id):
        if self.goal_handle is not None:
            self.get_logger().info(f'取消当前目标 (编号 {self.current_goal_id})，切换至编号 {goal_id}')
            self.cancel_in_progress = True
            cancel_future = self.goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda future: self.cancel_done_callback(future, goal_id)
            )
        else:
            self._send_goal(goal_id)

    def cancel_done_callback(self, future, new_goal_id):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info('当前目标已取消，准备发送新目标')
        else:
            self.get_logger().warn('取消目标未成功，仍尝试发送新目标')
        self.cancel_in_progress = False
        self.goal_handle = None
        self.current_goal_id = None
        self._send_goal(new_goal_id)

    def _send_goal(self, goal_id):
        x, y, z, qx, qy, qz, qw = self.goals[goal_id]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose = Pose(
            position=Point(x=x, y=y, z=z),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw)
        )
        self.get_logger().info(f'发送目标点 #{goal_id}: ({x}, {y}, {z}) 朝向({qx}, {qy}, {qz}, {qw})')

        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('simple_planner 动作服务器不可用，请检查是否已启动')
            return

        send_goal_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, goal_id)
        )

    def feedback_callback(self, feedback_msg):
        pass

    def goal_response_callback(self, future, goal_id):
        self.goal_handle = future.result()
        self.current_goal_id = goal_id
        if not self.goal_handle.accepted:
            self.get_logger().error(f'目标点 #{goal_id} 被拒绝')
            self.goal_handle = None
            self.current_goal_id = None
            return
        self.get_logger().info(f'目标点 #{goal_id} 已被接受，等待导航结果...')
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self.result_callback(future, goal_id)
        )

    def result_callback(self, future, goal_id):
        status = future.result().status
        if status == 4:
            self.get_logger().info(f'✅ 目标点 #{goal_id} 已成功到达！')
            self.log_final_deviation(goal_id)
        elif status == 5:
            self.get_logger().error(f'❌ 目标点 #{goal_id} 导航失败（中止）')
        elif status == 6:
            self.get_logger().warn(f'⚠️ 目标点 #{goal_id} 已被取消')
        else:
            self.get_logger().info(f'目标点 #{goal_id} 完成，状态码: {status}')
        if self.goal_handle is not None and self.goal_handle.status == status:
            self.goal_handle = None
            self.current_goal_id = None


def main(args=None):
    rclpy.init(args=args)
    node = MultiGoalNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()