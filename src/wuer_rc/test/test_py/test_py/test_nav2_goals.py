#!/usr/bin/env python3
"""
Test mapper_vision's NavigateToPose goal sending.

Creates a mock nav2 action server, publishes test maps, triggers StartNav,
and prints every goal pose (x, y, yaw_rad, yaw_deg).

Usage:
    # Start all mapper nodes first:
    ros2 run mapper_vision mapper_vision_node --ros-args -p is_red:=true &
    ros2 run mapper_vision mapper_area1_node --ros-args -p is_red:=true &
    ros2 run mapper_vision mapper_area2_node --ros-args -p is_red:=true &
    ros2 run mapper_vision mapper_area3_node --ros-args -p is_red:=true &
    ros2 run mapper_vision mapper_main_node --ros-args -p is_red:=true &

    # Then run test:
    python3 test_nav2_goals.py
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from interfaces_vis.msg import MapArea2
from interfaces_vis.srv import StartNav


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class GoalCaptureServer(Node):
    def __init__(self):
        super().__init__("goal_capture_server")

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "/navigate_to_pose",
            execute_callback=self._execute,
            goal_callback=self._goal_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self.map_pub = self.create_publisher(MapArea2, "/task/field_map", 10)
        self.start_nav_cli = self.create_client(StartNav, "/mapper/start_nav")
        self.goal_count = 0
        self.get_logger().info("Goal capture server ready")

    def _goal_callback(self, goal_request):
        self.goal_count += 1
        p = goal_request.pose.pose
        yaw = yaw_from_quat(p.orientation)
        self.get_logger().info(
            f"\n  >>> GOAL #{self.goal_count}: "
            f"x={p.position.x:.3f}  y={p.position.y:.3f}  "
            f"yaw={yaw:.4f}rad = {math.degrees(yaw):.1f}deg"
        )
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        time.sleep(0.5)
        goal_handle.succeed()
        result = NavigateToPose.Result()
        result.result = 0
        return result

    def publish_map(self):
        msg = MapArea2()
        msg.map = [2, 2, 2, 2, 0, 1, -1, 0, 1, 1, 0, 0]
        msg.is_red = True
        self.map_pub.publish(msg)
        self.get_logger().info("Map published to /map")

    def trigger_nav(self):
        if not self.start_nav_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("/mapper/start_nav not available")
            return False
        req = StartNav.Request()
        req.area = 2
        future = self.start_nav_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        ok = future.result() and future.result().success
        self.get_logger().info(f"StartNav: {'OK' if ok else 'FAIL'}")
        return ok


def main():
    rclpy.init()
    tester = GoalCaptureServer()
    executor = MultiThreadedExecutor()
    executor.add_node(tester)

    time.sleep(1.0)
    tester.publish_map()
    time.sleep(3.0)
    tester.trigger_nav()

    try:
        for _ in range(200):
            executor.spin_once(timeout_sec=0.3)
    except KeyboardInterrupt:
        pass

    tester.get_logger().info(f"Total goals received: {tester.goal_count}")
    tester.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
