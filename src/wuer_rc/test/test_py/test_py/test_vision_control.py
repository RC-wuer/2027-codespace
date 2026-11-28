#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math


class TestTFPublisher(Node):
    def __init__(self):
        super().__init__('test_tf_publisher')
        self.broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.publish_tf)

        # 固定目标位置：相对于 gripper_frame
        self.target_x = 0.1
        self.target_y = 0.05
        self.target_yaw = 0.0

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'gripper_frame'
        t.child_frame_id = 'target_frame'
        t.transform.translation.x = self.target_x
        t.transform.translation.y = self.target_y
        t.transform.translation.z = 0.0
        q = self.quaternion_from_euler(0, 0, self.target_yaw)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.broadcaster.sendTransform(t)
        self.get_logger().info(f'Publishing TF: x={self.target_x}, y={self.target_y}')

    def quaternion_from_euler(self, roll, pitch, yaw):
        cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
        cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
        cr, sr = math.cos(roll*0.5), math.sin(roll*0.5)
        return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]


def main(args=None):
    rclpy.init(args=args)
    node = TestTFPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
