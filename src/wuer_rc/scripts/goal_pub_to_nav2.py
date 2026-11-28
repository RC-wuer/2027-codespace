#!/usr/bin/env python3

import sys
import math
import time
import threading


import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from threading import Thread

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, Twist

# TF2 相关
import tf2_ros
def euler_from_quaternion(q):
    """Return (roll, pitch, yaw) from quaternion [x, y, z, w]."""
    x, y, z, w = q
    roll  = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(2.0 * (w * y - z * x))
    yaw   = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class MultiGoalNavigator(Node):
    def __init__(self):
        super().__init__('multi_goal_navigator')

        # 预定义目标点字典 {编号: (x, y, z, qx, qy, qz, qw)}
        self.goals = {
            1: (9.0, -1.5, 0.004466, 0.0, 0.0, 0.0, 1.0),
            2: (9.0, -1.5, 0.004466, 0.0, 0.0, 0.382683, 0.923880),    # 45°
            3: (0.172, 4.969, 0.004466, 0.0, 0.0, 0.707107, 0.707107),    # 90°
            4: (9.0, -1.5, 0.004466, 0.0, 0.0, 0.923880, 0.382683),    # 135°
        }

        self.action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.goal_handle = None
        self.current_goal_id = None
        self.cancel_in_progress = False

        # ----- 矫正相关参数 -----
        self.x_speed = 0.2          # 直线移动速度 (m/s)
        self.yaw_speed = 0.4        # 旋转角速度 (rad/s)
        self.dist_tolerance = 0.08  # 距离容忍误差 (m)
        self.angle_tolerance = math.radians(1.5)  # 角度容忍误差 (rad)
        # 修改话题：速度指令发布到 /nav_cmd_vel
        self.cmd_vel_pub = self.create_publisher(Twist, '/nav_cmd_vel', 10)
        self.correcting = False            # 是否正在执行矫正
        self.correction_cancel_requested = False  # 矫正取消标志
        # ----------------------

        # ----- TF2 初始化 -----
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        # ----------------------

        # 启动用户输入监听线程
        self.input_thread = Thread(target=self.user_input_loop, daemon=True)
        self.input_thread.start()

        self.get_logger().info(
            'MultiGoalNavigator 已启动。输入目标点编号 (1~{}) 发送导航目标，输入 p 查看当前位姿，输入 q 退出。'
            .format(len(self.goals))
        )

    # ======================== 用户交互 ========================
    def user_input_loop(self):
        """在后台线程中等待用户输入"""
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

                # 发送新目标前，先打印当前位置与目标点的偏差
                self.show_deviation(goal_id)

                # 处理新目标：如果正在矫正，则先取消矫正再发送导航目标
                self.send_new_goal(goal_id)
            except Exception as e:
                self.get_logger().error(f'输入处理异常: {e}')

    def send_new_goal(self, goal_id):
        """发送新目标点，如果当前有活动导航目标则先取消；如果正在矫正则先中断矫正"""
        # 处理矫正中的状态
        if self.correcting:
            self.get_logger().info('矫正进行中，取消矫正并发送新目标')
            self.correction_cancel_requested = True
            # 等待一小段时间让矫正线程退出（矫正循环频率 30Hz，0.1 秒足够）
            time.sleep(0.1)
            self.correction_cancel_requested = False
            self.correcting = False
            # 确保停止移动
            self.publish_stop()

        if self.goal_handle is not None:
            # 已有活动导航目标 -> 取消当前目标
            self.get_logger().info(f'取消当前导航目标 (编号 {self.current_goal_id})，切换至编号 {goal_id}')
            self.cancel_in_progress = True
            cancel_future = self.goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda future: self.cancel_done_callback(future, goal_id)
            )
        else:
            # 无活动目标，直接发送
            self._send_goal(goal_id)

    def cancel_done_callback(self, future, new_goal_id):
        """取消当前目标完成后的回调，发送新目标"""
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info('当前导航目标已取消，准备发送新目标')
        else:
            self.get_logger().warn('取消导航目标未成功，仍尝试发送新目标')
        self.cancel_in_progress = False
        self.goal_handle = None
        self.current_goal_id = None
        self._send_goal(new_goal_id)

    def _send_goal(self, goal_id):
        """实际发送导航目标点，构造动作消息并调用异步发送"""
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
            self.get_logger().error('导航动作服务器不可用，请检查Nav2是否运行')
            return

        send_goal_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, goal_id)
        )

    # ======================== 导航回调 ========================
    def feedback_callback(self, feedback_msg):
        """可选：打印反馈信息（例如剩余距离）"""
        pass

    def goal_response_callback(self, future, goal_id):
        """动作服务器响应后调用，保存 goal_handle"""
        self.goal_handle = future.result()
        self.current_goal_id = goal_id

        if not self.goal_handle.accepted:
            self.get_logger().error(f'目标点 #{goal_id} 被拒绝')
            self.goal_handle = None
            self.current_goal_id = None
            return

        self.get_logger().info(f'目标点 #{goal_id} 已被接受，等待导航结果...')

        # 异步等待结果
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self.result_callback(future, goal_id)
        )

    def result_callback(self, future, goal_id):
        """导航完成（成功、失败或取消）后的处理"""
        status = future.result().status

        if status == 4:
            self.get_logger().info(f'✅ 目标点 #{goal_id} 已成功到达！开始精确矫正...')
            # 启动矫正线程，避免阻塞 ROS 主线程
            correction_thread = threading.Thread(target=self.correct_pose, args=(goal_id,), daemon=True)
            correction_thread.start()
        elif status == 5:
            self.get_logger().error(f'❌ 目标点 #{goal_id} 导航失败（中止）')
            self.cleanup_after_goal()
        elif status == 6:
            self.get_logger().warn(f'⚠️ 目标点 #{goal_id} 已被取消')
            self.cleanup_after_goal()
        else:
            self.get_logger().info(f'目标点 #{goal_id} 完成，状态码: {status}')
            self.cleanup_after_goal()

    def cleanup_after_goal(self):
        """清除当前活动目标标记"""
        if self.goal_handle is not None:
            self.goal_handle = None
            self.current_goal_id = None

    # ======================== 位姿获取与显示 ========================
    def get_current_robot_pose(self):
        """
        获取机器人当前在 map 坐标系下的位姿。
        返回: (成功标志, x, y, yaw)  角度单位为弧度。
        """
        try:
            # 等待 transform 可用，超时 1 秒
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)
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

    def print_current_pose(self):
        """打印当前机器人位姿"""
        ok, x, y, yaw = self.get_current_robot_pose()
        if ok:
            yaw_deg = math.degrees(yaw)
            self.get_logger().info(f'当前位姿: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad ({yaw_deg:.1f}°)')
        else:
            self.get_logger().warn('无法获取当前位姿')

    def show_deviation(self, goal_id):
        """计算并打印当前位置与指定目标点之间的偏差 (Δx, Δy, Δyaw)。"""
        ok, curr_x, curr_y, curr_yaw = self.get_current_robot_pose()
        if not ok:
            self.get_logger().warn('无法获取当前位姿，跳过偏差计算')
            return

        x_goal, y_goal, _, qx, qy, qz, qw = self.goals[goal_id]
        _, _, goal_yaw = euler_from_quaternion([qx, qy, qz, qw])

        dx = x_goal - curr_x
        dy = y_goal - curr_y
        dyaw = goal_yaw - curr_yaw
        dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
        distance = math.hypot(dx, dy)

        self.get_logger().info(
            f'当前位姿 -> 目标 #{goal_id}: Δx={dx:.3f} m, Δy={dy:.3f} m, 距离={distance:.3f} m, '
            f'Δyaw={math.degrees(dyaw):.1f}°'
        )

    def log_final_deviation(self, goal_id):
        """矫正完成后，获取机器人实际位姿，计算与目标点的最终偏差并打印"""
        ok, curr_x, curr_y, curr_yaw = self.get_current_robot_pose()
        if not ok:
            self.get_logger().warn('无法获取当前位姿，无法计算最终偏差')
            return

        x_goal, y_goal, _, qx, qy, qz, qw = self.goals[goal_id]
        _, _, goal_yaw = euler_from_quaternion([qx, qy, qz, qw])

        dx = x_goal - curr_x
        dy = y_goal - curr_y
        dyaw = goal_yaw - curr_yaw
        dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
        distance = math.hypot(dx, dy)

        self.get_logger().info(
            f'最终偏差 (目标 #{goal_id}): Δx={dx:.3f} m, Δy={dy:.3f} m, '
            f'距离误差={distance:.3f} m, Δyaw={math.degrees(dyaw):.2f}°'
        )

    # ======================== 矫正逻辑 ========================
    def publish_stop(self):
        """发布零速度指令，停止机器人"""
        if rclpy.ok():
            self.cmd_vel_pub.publish(Twist())

    def rotate_to_absolute_yaw(self, target_yaw):
        """
        原地旋转到指定绝对角度（target_yaw 单位：弧度）。
        返回 True 表示成功（达到容忍范围内），False 表示被取消。
        """
        rate = self.create_rate(30)  # 30 Hz 控制频率
        while rclpy.ok() and not self.correction_cancel_requested:
            ok, _, _, curr_yaw = self.get_current_robot_pose()
            if not ok:
                self.get_logger().warn('旋转中获取位姿失败，重试...')
                time.sleep(0.05)
                continue

            angle_err = math.atan2(math.sin(target_yaw - curr_yaw), math.cos(target_yaw - curr_yaw))
            if abs(angle_err) <= self.angle_tolerance:
                self.publish_stop()
                return True

            twist = Twist()
            twist.angular.z = math.copysign(self.yaw_speed, angle_err)
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        # 被取消
        self.publish_stop()
        return False

    def rotate_to_heading(self, target_x, target_y):
        """
        原地旋转，使机器人前方指向目标点 (target_x, target_y)。
        返回 True 成功，False 被取消。
        """
        rate = self.create_rate(30)
        while rclpy.ok() and not self.correction_cancel_requested:
            ok, curr_x, curr_y, curr_yaw = self.get_current_robot_pose()
            if not ok:
                self.get_logger().warn('旋转指向中获取位姿失败，重试...')
                time.sleep(0.05)
                continue

            # 目标方向角
            target_heading = math.atan2(target_y - curr_y, target_x - curr_x)
            angle_err = math.atan2(math.sin(target_heading - curr_yaw), math.cos(target_heading - curr_yaw))

            if abs(angle_err) <= self.angle_tolerance:
                self.publish_stop()
                return True

            twist = Twist()
            twist.angular.z = math.copysign(self.yaw_speed, angle_err)
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        self.publish_stop()
        return False

    def move_forward_to_point(self, target_x, target_y):
        """
        直线移动（线速度固定为 self.x_speed），直到与目标点距离小于 self.dist_tolerance。
        注意：调用前应确保机器人已经对准目标点方向（否则横向误差会累积）。
        返回 True 成功，False 被取消。
        """
        rate = self.create_rate(30)
        while rclpy.ok() and not self.correction_cancel_requested:
            ok, curr_x, curr_y, _ = self.get_current_robot_pose()
            if not ok:
                self.get_logger().warn('直线移动中获取位姿失败，重试...')
                time.sleep(0.05)
                continue

            dx = target_x - curr_x
            dy = target_y - curr_y
            dist = math.hypot(dx, dy)
            if dist <= self.dist_tolerance:
                self.publish_stop()
                return True

            twist = Twist()
            twist.linear.x = self.x_speed
            # 可选：加入简单的横向修正，此处省略以保持简洁
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        self.publish_stop()
        return False

    def correct_pose(self, goal_id):
        """
        完整矫正流程：
        1. 旋转指向目标点
        2. 直线前进直到距离容忍范围内
        3. 旋转到最终预设朝向
        """
        self.correcting = True
        self.correction_cancel_requested = False
        self.get_logger().info(f'开始矫正目标 #{goal_id} 的位姿...')

        x_goal, y_goal, _, qx, qy, qz, qw = self.goals[goal_id]
        _, _, target_final_yaw = euler_from_quaternion([qx, qy, qz, qw])

        # 阶段1：旋转指向目标点
        if not self.rotate_to_heading(x_goal, y_goal):
            self.get_logger().warn('矫正被取消（指向目标点阶段）')
            self.correcting = False
            return

        # 阶段2：直线移动
        if not self.move_forward_to_point(x_goal, y_goal):
            self.get_logger().warn('矫正被取消（直线移动阶段）')
            self.correcting = False
            return

        # 阶段3：最终朝向旋转
        if not self.rotate_to_absolute_yaw(target_final_yaw):
            self.get_logger().warn('矫正被取消（最终旋转阶段）')
            self.correcting = False
            return

        # 矫正成功
        self.get_logger().info(f'🎯 矫正完成，目标 #{goal_id} 精确到达')
        self.log_final_deviation(goal_id)

        # 发布5次全0速度，确保机器人彻底停止
        for _ in range(5):
          self.publish_stop()
          time.sleep(0.05)   # 间隔50ms

        self.correcting = False
        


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