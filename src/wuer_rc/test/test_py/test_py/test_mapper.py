#!/usr/bin/env python3
"""Test mapper_vision: publish a 12-block map and print R2/R1 paths.

Usage (must source install/setup.bash first):
  python3 -m test_py.test_mapper 0,0,0,0,0,0,0,0,0,2,2,2
  python3 -m test_py.test_mapper 1,2,0,1,0,2,-1,0,1,2,0,1

Block types: -1=fake(blocked), 0=empty, 1=R1, 2=R2
"""

import sys
import rclpy
from rclpy.node import Node
from interfaces_vis.msg import MapArea2 as Map, Position


class MapperTest(Node):
    def __init__(self, blocks):
        super().__init__('mapper_test')
        self.blocks = blocks

        self.waypoints = []
        self.r1_waypoints = []

        self.pub = self.create_publisher(Map, '/task/field_map', 10)
        self.waypoint_sub = self.create_subscription(
            Position, '/mapper/waypoint', self._waypoint_cb, 10)
        self.r1_sub = self.create_subscription(
            Position, '/mapper/r1_waypoint', self._r1_cb, 10)

        self.timer = self.create_timer(0.5, self._publish_map)
        self._sent = False

    def _publish_map(self):
        if self._sent:
            return
        msg = Map()
        msg.map = [int(b) for b in self.blocks]
        self.pub.publish(msg)

        nums = ' | '.join(f'{i+1:2d}' for i in range(12))
        vals = ' | '.join(f'{self.blocks[i]:2d}' for i in range(12))
        self.get_logger().info(f'Map published:\n  Step: {nums}\n  Type: {vals}')
        self._sent = True

        self._print_timer = self.create_timer(0.3, self._print_results)

    def _waypoint_cb(self, msg):
        self.waypoints.append((msg.x, msg.y))

    def _r1_cb(self, msg):
        self.r1_waypoints.append((msg.x, msg.y))

    def _print_results(self):
        self._print_timer.cancel()

        print()
        print('=' * 60)
        print('R2 Path Waypoints:')
        if self.waypoints:
            for i, (x, y) in enumerate(self.waypoints):
                print(f'  {i:2d}: ({x:8.1f}, {y:8.1f})')
        else:
            print('  (none)')

        print()
        print('R1 Perimeter Path:')
        if self.r1_waypoints:
            for i, (x, y) in enumerate(self.r1_waypoints):
                print(f'  {i:2d}: ({x:8.1f}, {y:8.1f})')
        else:
            print('  (none)')
        print('=' * 60)
        print()


def main():
    if len(sys.argv) < 2:
        blocks = [0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2]
        print("No blocks provided, using default: 0,0,0,0,0,0,0,0,0,2,2,2")
    else:
        blocks = [int(x.strip()) for x in sys.argv[1].split(',')]
        if len(blocks) != 12:
            print(f"ERROR: need 12 block values, got {len(blocks)}", file=sys.stderr)
            sys.exit(1)

    print(f"Blocks: {blocks}")
    rclpy.init()
    node = MapperTest(blocks)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
