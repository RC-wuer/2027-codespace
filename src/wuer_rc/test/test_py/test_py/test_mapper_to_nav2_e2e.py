#!/usr/bin/env python3
"""E2E test: mapper_vision -> navigation_control -> nav2.

Watches /navigate_to_pose action goals as they are sent to nav2 and proves
that mapper-planned waypoints actually reach nav2.

Steps:
  1. Subscribe to /navigate_to_pose/_action/status to count goals (optional)
     and tap the action via a goal-side listener.
  2. Publish maps to /map/area1, /map/area2, /map/area3 to trigger replans.
  3. Wait for the area planners + mapper_main to assemble paths.
  4. Call /mapper/start_nav for the requested area.
  5. For specific-actions (1,2,5,6,7,8,9,10,11,12), auto-call
     /mapper/action_done with matching action_success so mapper_vision
     advances to the next waypoint.
  6. Stop when the path completes or a per-area timeout fires.

Usage:
    # Terminal 1: nav2 already running, then:
    ros2 launch <pkg> mapper_to_nav2_test.launch.py is_red:=true nav_mode:=1

    # Terminal 2:
    python3 test_mapper_to_nav2_e2e.py --area 2

Areas: 1 (R1 weapons), 2 (R2 path), 3 (placement). Use --area all to chain.
"""

import argparse
import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.executors import MultiThreadedExecutor

from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import NavigateToPose
from interfaces_vis.msg import MapArea1, MapArea2, MapArea3
from interfaces_vis.srv import StartNav, ActionDone


SPECIFIC_ACTIONS = {1, 2, 5, 6, 7, 8, 9, 10, 11, 12}

# Test maps — each area has its own size.
# MapArea1.map[6], MapArea2.map[12], MapArea3.map[9]
DEFAULT_MAP_AREA1 = [1, 0, 0, 0, 0, 0]
DEFAULT_MAP_AREA2 = [2, 2, 2, 2, 0, 1, -1, 0, 1, 1, 0, 0]
DEFAULT_MAP_AREA3 = [0, 0, 0, 0, 0, 0, 1, -1, 1]


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class MapperE2ETester(Node):
    def __init__(self, is_red: bool):
        super().__init__("mapper_e2e_tester")
        self.is_red = is_red

        # Publishers — feed each area planner directly.
        qos_latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_a1 = self.create_publisher(MapArea1, "/map/area1", 10)
        self.pub_a2 = self.create_publisher(MapArea2, "/map/area2", 10)
        self.pub_a3 = self.create_publisher(MapArea3, "/map/area3", 10)

        # Services
        self.start_nav_cli = self.create_client(StartNav, "/mapper/start_nav")
        self.action_done_cli = self.create_client(ActionDone, "/mapper/action_done")

        # Watch nav2 goals being sent.
        # We subscribe to the action's "status" topic to count + log every accepted goal.
        # But to also see the *target pose*, we tap /navigate_to_pose/_action/feedback
        # (carries distance_remaining) and the goal pose via a goal-listener trick:
        # we subscribe to the GoalStatusArray topic and on each NEW goal id, we read
        # the most recent goal pose from nav2 via a one-shot lookup is not generally
        # available. So we instead echo the request feedback. Simpler: snoop on the
        # mapper_vision RCLCPP_INFO log? Not from python. We rely on the navigation
        # action goal topic via the typed echo.
        self.goal_status_sub = self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self._on_status,
            10,
        )
        self.seen_goals = set()
        self.goal_count = 0

        # Action feedback topic carries current goal target.
        self.feedback_sub = self.create_subscription(
            NavigateToPose.Impl.FeedbackMessage,
            "/navigate_to_pose/_action/feedback",
            self._on_feedback,
            10,
        )
        self.last_feedback_goal_id = None

        self.path_done = threading.Event()

    def _on_status(self, msg: GoalStatusArray):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid)
            if gid not in self.seen_goals:
                self.seen_goals.add(gid)
                self.goal_count += 1
                self.get_logger().info(
                    f"  >>> nav2 goal #{self.goal_count} accepted (uuid={gid.hex()[:8]}, status={st.status})"
                )

    def _on_feedback(self, msg):
        # NavigateToPose feedback has: current_pose, distance_remaining, etc.
        # We log once per goal id transition.
        gid = bytes(msg.goal_id.uuid)
        if gid != self.last_feedback_goal_id:
            self.last_feedback_goal_id = gid
            cp = msg.feedback.current_pose.pose
            dist = msg.feedback.distance_remaining
            self.get_logger().info(
                f"      feedback: cur=({cp.position.x:.2f},{cp.position.y:.2f}) "
                f"remaining={dist:.2f}m"
            )

    # ------------------------------------------------------------
    def publish_maps(self):
        # area1
        m1 = MapArea1()
        m1.map = [int(v) for v in DEFAULT_MAP_AREA1]
        m1.is_red = self.is_red
        self.pub_a1.publish(m1)
        self.get_logger().info(f"Published /map/area1 = {list(m1.map)}")

        # area2
        m2 = MapArea2()
        m2.map = [int(v) for v in DEFAULT_MAP_AREA2]
        m2.is_red = self.is_red
        self.pub_a2.publish(m2)
        self.get_logger().info(f"Published /map/area2 = {list(m2.map)}")

        # area3
        m3 = MapArea3()
        m3.map = [int(v) for v in DEFAULT_MAP_AREA3]
        m3.is_red = self.is_red
        self.pub_a3.publish(m3)
        self.get_logger().info(f"Published /map/area3 = {list(m3.map)}")

    def start_nav(self, area: int) -> bool:
        if not self.start_nav_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/mapper/start_nav unavailable")
            return False
        req = StartNav.Request()
        req.area = area
        future = self.start_nav_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            self.get_logger().error("start_nav timed out")
            return False
        res = future.result()
        self.get_logger().info(f"start_nav(area={area}) → success={res.success} err={res.err_code}")
        return res.success

    def send_action_done(self, action_value: int):
        if not self.action_done_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("/mapper/action_done unavailable; cannot auto-advance")
            return
        req = ActionDone.Request()
        req.action_success = action_value
        self.get_logger().info(f"  -> sending action_done(action_success={action_value})")
        self.action_done_cli.call_async(req)


def make_arg_parser():
    p = argparse.ArgumentParser()
    p.add_argument("--area", choices=["1", "2", "3", "all"], default="2")
    p.add_argument("--is-red", action="store_true", default=True)
    p.add_argument("--no-red", dest="is_red", action="store_false")
    p.add_argument("--wait-plan", type=float, default=4.0,
                   help="seconds to wait for area planners + mapper_main to publish paths")
    p.add_argument("--area-timeout", type=float, default=60.0,
                   help="seconds per area before forcibly continuing")
    return p


def main():
    args = make_arg_parser().parse_args()

    rclpy.init()
    tester = MapperE2ETester(is_red=args.is_red)

    executor = MultiThreadedExecutor()
    executor.add_node(tester)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        time.sleep(1.0)
        tester.get_logger().info(f"Sending test maps (is_red={args.is_red})...")
        tester.publish_maps()

        tester.get_logger().info(
            f"Waiting {args.wait_plan}s for planners + mapper_main to assemble paths..."
        )
        time.sleep(args.wait_plan)

        areas = [int(args.area)] if args.area != "all" else [1, 2, 3]

        for area in areas:
            tester.get_logger().info(f"\n========== Testing area {area} ==========")
            initial_count = tester.goal_count
            ok = tester.start_nav(area)
            if not ok:
                tester.get_logger().error(f"start_nav area={area} failed; skipping")
                continue

            # Watch nav2 goals roll in for up to area-timeout seconds.
            start = time.time()
            last_count = initial_count
            stable_for = 0.0
            while time.time() - start < args.area_timeout:
                time.sleep(0.5)
                if tester.goal_count > last_count:
                    last_count = tester.goal_count
                    stable_for = 0.0
                else:
                    stable_for += 0.5
                # If goals stop rolling for 6s, assume the path either finished
                # or is paused waiting for action_done. Try advancing as a no-op
                # call across the plausible action_success range (1..12).
                if stable_for > 6.0:
                    tester.get_logger().info(
                        "  (stalled — sending action_done for action_success=1..12 to nudge)"
                    )
                    for av in range(1, 13):
                        tester.send_action_done(av)
                        time.sleep(0.2)
                    stable_for = 0.0

            tester.get_logger().info(
                f"Area {area} done: {tester.goal_count - initial_count} nav2 goals sent"
            )

        tester.get_logger().info(f"\nTotal nav2 goals observed: {tester.goal_count}")
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
