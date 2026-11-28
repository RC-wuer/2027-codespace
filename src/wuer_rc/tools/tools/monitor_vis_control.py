#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from interfaces_vis.msg import VisControl


class VisControlMonitor(Node):
    def __init__(self):
        super().__init__('vis_control_monitor')
        self.sub = self.create_subscription(
            VisControl, '/vis_control', self.callback, 10)
        self.last_values = None

    def callback(self, msg):
        values = (msg.hand_tight, msg.autoclimb, msg.is_edge,
                  msg.allow_to_enter, msg.use_lidar)
        names = ['hand_tight', 'autoclimb', 'is_edge', 'allow_to_enter', 'use_lidar']

        if self.last_values is None:
            print(f'初始值: {values}')
        else:
            changed = [names[i] for i in range(5) if values[i] != self.last_values[i]]
            if changed:
                print(f'变化: {changed} -> {values}')
        self.last_values = values


def main(args=None):
    rclpy.init(args=args)
    node = VisControlMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()