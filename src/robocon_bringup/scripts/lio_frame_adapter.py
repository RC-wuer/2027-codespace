#!/usr/bin/env python3
"""Convert IMU-origin LIO estimates to the measured chassis origin.

T_base_imu maps IMU coordinates into base_link. Without calibration only the
world cloud is forwarded; no chassis pose, body cloud or TF is fabricated.
"""
import copy
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster


def quaternion_product(a, b):
    av, bv = np.asarray(a[:3]), np.asarray(b[:3])
    return np.r_[a[3] * bv + b[3] * av + np.cross(av, bv),
                 a[3] * b[3] - np.dot(av, bv)]


def rpy_quaternion(roll, pitch, yaw):
    q = np.array([0., 0., 0., 1.])
    for axis, angle in ((2, yaw), (1, pitch), (0, roll)):
        part = np.zeros(4)
        part[axis], part[3] = math.sin(angle / 2), math.cos(angle / 2)
        q = quaternion_product(q, part)
    return q


def rotation(q):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def xyz(v):
    return np.array([v.x, v.y, v.z])


def set_xyz(v, values):
    v.x, v.y, v.z = map(float, values)


def transform_odometry(msg, translation, quaternion):
    """Pose composition, lever-arm velocity and first-order covariance transform."""
    out = copy.deepcopy(msg)
    q = msg.pose.pose.orientation
    q_oi = np.array([q.x, q.y, q.z, q.w])
    r_bi = rotation(quaternion)
    q_ib = np.r_[-quaternion[:3], quaternion[3]]
    q_ob = quaternion_product(q_oi, q_ib)
    r_ob = rotation(q_ob)
    set_xyz(out.pose.pose.position, xyz(msg.pose.pose.position) - r_ob @ translation)
    out.pose.pose.orientation.x, out.pose.pose.orientation.y, \
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = map(float, q_ob)
    omega = r_bi @ xyz(msg.twist.twist.angular)
    set_xyz(out.twist.twist.angular, omega)
    set_xyz(out.twist.twist.linear,
            r_bi @ xyz(msg.twist.twist.linear) + np.cross(translation, omega))
    jp = np.eye(6)
    jp[:3, 3:] = skew(r_ob @ translation)
    jt = np.zeros((6, 6))
    jt[:3, :3] = jt[3:, 3:] = r_bi
    jt[:3, 3:] = skew(translation) @ r_bi
    for cov, j in ((out.pose, jp), (out.twist, jt)):
        cov.covariance = (j @ np.array(cov.covariance).reshape(6, 6) @ j.T).ravel().tolist()
    out.header.frame_id = 'odom'
    out.child_frame_id = 'base_link'
    return out


def transform_cloud(msg, translation, quaternion):
    """Preserve point fields, byte order, organization and row/point padding."""
    out = copy.deepcopy(msg)
    data = bytearray(msg.data)
    coords = []
    fields = {field.name: field for field in msg.fields}
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype not in (7, 8) or field.count != 1:
            raise ValueError('Point cloud xyz must be scalar float32/float64')
        dtype = ('>' if msg.is_bigendian else '<') + ('f4' if field.datatype == 7 else 'f8')
        coords.append(np.ndarray((msg.height, msg.width), dtype=dtype, buffer=data,
                                 offset=field.offset, strides=(msg.row_step, msg.point_step)))
    points = np.stack(coords, axis=-1)
    points = points @ rotation(quaternion).T + translation
    for i, coord in enumerate(coords):
        coord[:] = points[..., i]
    out.data = bytes(data)
    out.header.frame_id = 'base_link'
    return out


class LioFrameAdapter(Node):
    def __init__(self):
        super().__init__('lio_frame_adapter')
        self.enabled = self.declare_parameter('mount_enabled', False).value
        values = [self.declare_parameter(name, 0.0).value
                  for name in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Mounting values must be finite')
        self.translation = np.array(values[:3])
        self.quaternion = rpy_quaternion(*values[3:])
        self.odom = self.create_publisher(Odometry, '/Odometry', 10)
        self.world = self.create_publisher(PointCloud2, '/cloud_registered', 10)
        self.body = self.create_publisher(PointCloud2, '/cloud_registered_body', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/lio/raw/odometry', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lio/raw/cloud_world', self.on_world, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lio/raw/cloud_body', self.on_body, qos_profile_sensor_data)
        if not self.enabled:
            self.get_logger().warning('MID360 mounting is unmeasured: chassis odometry, body cloud '
                                      'and odom->base_link TF are withheld. Configure mounting_file.')

    def on_world(self, msg):
        if msg.header.frame_id == 'odom':
            self.world.publish(msg)

    def on_body(self, msg):
        if self.enabled and msg.header.frame_id == 'mid360_imu':
            self.body.publish(transform_cloud(msg, self.translation, self.quaternion))

    def on_odom(self, msg):
        if not self.enabled or msg.header.frame_id != 'odom' or msg.child_frame_id != 'mid360_imu':
            return
        out = transform_odometry(msg, self.translation, self.quaternion)
        self.odom.publish(out)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = out.header, out.child_frame_id
        set_xyz(tf.transform.translation, xyz(out.pose.pose.position))
        tf.transform.rotation = out.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = LioFrameAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
