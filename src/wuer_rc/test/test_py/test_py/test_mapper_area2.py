#!/usr/bin/env python3
"""
Test mapper_area2: publish Map to /map/area2, subscribe /mapper/detail_path, print results.

Usage:
    # Terminal 1: launch mapper_area2
    ros2 run mapper_vision mapper_area2_node --ros-args -p is_red:=true

    # Terminal 2: run this script
    python3 test_mapper_area2.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from interfaces_vis.msg import MapArea2 as Map, DetailPointsMSG


class MapperTester(Node):
    def __init__(self):
        super().__init__("mapper_tester")
        self.pub = self.create_publisher(Map, "/map/area2", 10)
        self.sub = self.create_subscription(
            DetailPointsMSG,
            "/mapper/detail_path",
            self.on_path,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.received = False

    def on_path(self, msg):
        self.received = True
        n = len(msg.detail_points)
        print(f"\n{'='*70}")
        print(f"Received {n} waypoints:")
        print(f"{'='*70}")
        print(f"{'#':>3} {'act':>4} {'type':>4} {'id':>4} {'step':>4} "
              f"{'x':>8} {'y':>8} {'yaw':>8} {'h':>5}")
        print(f"{'-'*70}")
        for i, dp in enumerate(msg.detail_points):
            print(f"{i:>3} {dp.action:>4} {dp.point_type:>4} {dp.point_id:>4} "
                  f"{dp.step:>4} {dp.rel_x:>8.0f} {dp.rel_y:>8.0f} "
                  f"{dp.rel_yaw:>8.1f} {dp.height:>5}")
        print(f"{'='*70}")

    def send_map(self, map_data, is_red=True):
        msg = Map()
        msg.map = [int(x) for x in map_data]
        msg.is_red = is_red
        team = "RED" if is_red else "BLUE"
        print(f"\n>>> Publishing map={map_data}, is_red={is_red} ({team})")
        self.pub.publish(msg)


def test_maps():
    """Return list of (map_data, is_red, description) tuples."""
    # fmt: off
    return [
        # map 值: 2=R2, 1=R1, 0=空地, -1=不可通行
        # 台阶索引: 0  1  2  3  4  5   6  7  8  9 10 11
        (
            [2, 2, 2, 2, 0, 1, -1, 0, 1, 1, 0, 0],
            True,
            "RED: 第一排全R2, 混合场地"
        ),
        (
            [2, 2, 2, 2, 0, 1, -1, 0, 1, 1, 0, 0],
            False,
            "BLUE: 第一排全R2, 混合场地"
        ),
        (
            [2, 2, 1, 0, 2, 0, 0, 1, 0, 0, 2, 1],
            True,
            "RED: 分散R2"
        ),
        (
            [1, 0, 0, 2, 1, 0, 0, 2, 0, 1, 2, 0],
            True,
            "RED: 稀疏R2"
        ),
    ]
    # fmt: on


def main():
    rclpy.init()
    tester = MapperTester()

    import time

    for map_data, is_red, desc in test_maps():
        print(f"\n{'#'*70}")
        print(f"# Test: {desc}")
        print(f"{'#'*70}")

        tester.received = False
        tester.send_map(map_data, is_red)

        # Spin with timeout
        start = time.time()
        while not tester.received and time.time() - start < 3.0:
            rclpy.spin_once(tester, timeout_sec=0.1)

        if not tester.received:
            print("  *** TIMEOUT: no response from mapper_area2 ***")

        time.sleep(0.5)  # Pause between tests

    tester.destroy_node()
    rclpy.shutdown()
    print("\nAll tests done.")


if __name__ == "__main__":
    main()
