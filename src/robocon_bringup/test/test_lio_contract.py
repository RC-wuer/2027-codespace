"""Calibrated output geometry and launch isolation, without hardware or ROS spin."""
import importlib.util
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

from test_resources import CapturedNode, load

spec = importlib.util.spec_from_file_location('adapter', Path(get_package_prefix('robocon_bringup')) /
                                             'lib/robocon_bringup/lio_frame_adapter.py')
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def test_nonzero_mount_pose_twist_and_covariance():
    msg = Odometry()
    # IMU at (1,2,0) in odom, rotation 90deg. Mount is +1m along base x,
    # and rotated +90deg relative to base: base must be at (0,2,0), no rotation.
    msg.pose.pose.position.x, msg.pose.pose.position.y = 1., 2.
    msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = math.sqrt(0.5)
    msg.twist.twist.linear.y = -1.  # base-frame IMU velocity +x
    msg.twist.twist.angular.z = 2.
    msg.pose.covariance = msg.twist.covariance = np.eye(6).ravel().tolist()
    q = adapter.rpy_quaternion(0., 0., math.pi / 2)
    out = adapter.transform_odometry(msg, np.array([1., 0., 0.]), q)
    np.testing.assert_allclose(adapter.xyz(out.pose.pose.position), [0., 2., 0.], atol=1e-12)
    assert out.pose.pose.orientation.w == pytest.approx(1.)
    np.testing.assert_allclose(adapter.xyz(out.twist.twist.linear), [1., -2., 0.], atol=1e-12)
    assert out.child_frame_id == 'base_link' and out.header.frame_id == 'odom'
    for cov in (out.pose.covariance, out.twist.covariance):
        matrix = np.array(cov).reshape(6, 6)
        np.testing.assert_allclose(matrix, matrix.T, atol=1e-12)
        assert np.linalg.eigvalsh(matrix).min() > 0
    assert msg.pose.pose.position.x == 1.  # input was not mutated


@pytest.mark.parametrize('bigendian', [False, True])
def test_cloud_transform_preserves_fields_and_padding(bigendian):
    msg = PointCloud2(height=2, width=1, point_step=16, row_step=20,
                      is_bigendian=bigendian, is_dense=True)
    msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z'))]
    msg.fields.append(PointField(name='intensity', offset=12, datatype=PointField.UINT16, count=1))
    data = bytearray([17] * 40)
    dtype = '>f4' if bigendian else '<f4'
    values = np.ndarray((2, 3), dtype=dtype, buffer=data, strides=(20, 4))
    values[:] = [[1., 0., 0.], [0., 1., 0.]]
    msg.data = bytes(data)
    out = adapter.transform_cloud(msg, np.array([1., 2., 3.]),
                                  adapter.rpy_quaternion(0., 0., math.pi / 2))
    result = np.ndarray((2, 3), dtype=dtype, buffer=bytes(out.data), strides=(20, 4))
    np.testing.assert_allclose(result, [[1., 3., 3.], [0., 2., 3.]], atol=1e-6)
    assert bytes(out.data)[12:20] == bytes(msg.data)[12:20]
    assert bytes(out.data)[32:40] == bytes(msg.data)[32:40]
    assert out.header.frame_id == 'base_link'


@pytest.mark.parametrize('algorithm', ['fast_lio', 'point_lio', 'super_lio'])
def test_lio_selection_is_exclusive(algorithm):
    module = load('robocon_bringup', 'navigation_mid360.launch.py')
    actions = module.generate_launch_description().entities
    group = next(a for a in actions if isinstance(a, GroupAction))
    includes = [a for a in group.get_sub_entities() if isinstance(a, IncludeLaunchDescription)]
    context = LaunchContext()
    context.launch_configurations['lio_algo'] = algorithm
    assert len(includes) == 3
    assert sum(a.condition.evaluate(context) for a in includes) == 1


def test_unmeasured_mount_has_no_static_tf(tmp_path):
    module = load('robocon_bringup', 'navigation_mid360.launch.py')
    context = LaunchContext()
    config = Path(get_package_share_directory('robocon_bringup')) / 'config/hardware/mid360_mounting.yaml'
    context.launch_configurations.update(mounting_file=str(config), use_sim_time='true')
    with patch.object(module, 'Node', CapturedNode):
        result = module.mounting(context)
        assert len(result) == 1
        assert result[0].config['parameters'][0]['mount_enabled'] is False
        calibrated = yaml.safe_load(config.read_text())
        calibrated.update(enabled=True, x=0.25, y=-0.1, z=0.3, yaw=0.2)
        measured = tmp_path / 'mount.yaml'
        measured.write_text(yaml.safe_dump(calibrated))
        context.launch_configurations['mounting_file'] = str(measured)
        result = module.mounting(context)
        assert len(result) == 3
        assert result[1].config['name'] == 'base_to_mid360_imu'
        assert result[2].config['name'] == 'mid360_imu_to_lidar'


def test_unmeasured_adapter_withholds_chassis_outputs():
    # Exercise the actual callbacks without starting a ROS node.
    from types import SimpleNamespace
    from unittest.mock import Mock
    instance = SimpleNamespace(enabled=False, odom=Mock(), body=Mock(), tf=Mock())
    adapter.LioFrameAdapter.on_odom(instance, Odometry())
    adapter.LioFrameAdapter.on_body(instance, PointCloud2())
    instance.odom.publish.assert_not_called()
    instance.body.publish.assert_not_called()
    instance.tf.sendTransform.assert_not_called()


def test_unified_defaults_and_driver_disable():
    from launch.actions import DeclareLaunchArgument
    module = load('robocon_bringup', 'navigation_mid360.launch.py')
    actions = module.generate_launch_description().entities
    defaults = {a.name: ''.join(x.text for x in a.default_value)
                for a in actions if isinstance(a, DeclareLaunchArgument)}
    assert {key: defaults[key] for key in ('lio_algo', 'use_sim_time', 'rviz', 'enable_driver')} == {
        'lio_algo': 'super_lio', 'use_sim_time': 'false', 'rviz': 'true', 'enable_driver': 'true'}
    driver = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    context = LaunchContext()
    context.launch_configurations['enable_driver'] = 'false'
    assert not driver.condition.evaluate(context)


def test_crop_keeps_mixed_fields_and_drops_cloud_without_tf():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from std_msgs.msg import Header
    from sensor_msgs_py import point_cloud2
    from cloud_crop_filter.node import CloudCropFilter
    fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z'))]
    fields.append(PointField(name='intensity', offset=12, datatype=PointField.UINT16, count=1))
    cloud = point_cloud2.create_cloud(Header(frame_id='odom'), fields, [(0., 0., 0., 1), (2., 0., 0., 42)])
    values = dict(enabled=True, box_half_xy=0.5, front_margin=0.5)
    instance = SimpleNamespace(get_parameter=lambda name: SimpleNamespace(value=values[name]),
                               _get_robot_pose=Mock(return_value=(0., 0., 0.)), _pub=Mock())
    CloudCropFilter._callback(instance, cloud)
    output = instance._pub.publish.call_args.args[0]
    points = point_cloud2.read_points(output)
    assert len(points) == 1 and points['intensity'][0] == 42
    instance._pub.reset_mock()
    instance._get_robot_pose.return_value = None
    CloudCropFilter._callback(instance, cloud)
    instance._pub.publish.assert_not_called()
