"""Resource integrity and launch control-contract tests; never execute Node actions."""
import importlib.util
from pathlib import Path
from unittest.mock import patch
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchContext


def load(package, launch_name):
    path = Path(get_package_share_directory(package)) / 'launch' / launch_name
    spec = importlib.util.spec_from_file_location('checked_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class CapturedNode(Action):
    def __init__(self, **kwargs):
        super().__init__()
        self.config = kwargs


def nodes(module):
    with patch.object(module, 'Node', CapturedNode):
        return [action.config for action in module.generate_launch_description().entities
                if isinstance(action, CapturedNode)]


@pytest.mark.parametrize('package,entry', [
    ('robocon_bringup', 'map.launch.py'),
    ('robot_navigation2', 'navigation2.launch.py'),
])
def test_map_must_be_supplied(package, entry):
    context = LaunchContext()
    context.launch_configurations['map'] = ''
    with pytest.raises(ValueError, match='old maps were removed'):
        load(package, entry).validate_map(context)


@pytest.mark.parametrize('format_name,xfer,lidar_type', [('custom', 1, 1), ('pointcloud2', 0, 4)])
def test_driver_and_lio_formats_are_paired(format_name, xfer, lidar_type):
    context = LaunchContext()
    context.launch_configurations['lidar_format'] = format_name
    lidar = nodes(load('robocon_bringup', 'lidar.launch.py'))[0]
    lio = nodes(load('robocon_bringup', 'mapping.launch.py'))[0]
    assert lidar['parameters'][1]['xfer_format'].evaluate(context) == xfer
    assert lio['parameters'][1]['preprocess.lidar_type'].evaluate(context) == lidar_type


def test_navigation_output_never_targets_chassis():
    configs = nodes(load('robocon_nav', 'navigation.launch.py'))
    by_name = {node['name']: node for node in configs}
    for name in ('controller_server', 'behavior_server'):
        assert dict(by_name[name]['remappings'])['cmd_vel'] == '/navigation/cmd_vel_raw'
    smoother = dict(by_name['velocity_smoother']['remappings'])
    assert smoother == {'cmd_vel': '/navigation/cmd_vel_raw', 'cmd_vel_smoothed': '/navigation/cmd_vel'}
    assert not any(target == '/cmd_vel' for node in configs for _, target in node.get('remappings', []))
    managed = by_name['lifecycle_manager_navigation']['parameters'][0]['node_names']
    assert set(managed) == set(by_name) - {'lifecycle_manager_navigation'}


def test_hardware_and_navigation_defaults():
    from launch.actions import DeclareLaunchArgument
    module = load('robocon_bringup', 'bringup.launch.py')
    defaults = {a.name: ''.join(x.text for x in a.default_value)
                for a in module.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    assert defaults['start_chassis'] == 'false'
    assert defaults['start_navigation'] == 'false'


def test_br_launch_loads_yaml_and_only_explicit_overrides():
    module = load('chassis_driver_BR', 'chassis_driver.launch.py')
    context = LaunchContext()
    params = Path(get_package_share_directory('chassis_driver_BR'))/'config/chassis_driver.yaml'
    context.launch_configurations['chassis_params'] = str(params)
    for name in ('device', 'dry_run', 'swap_xy', 'invert_x', 'invert_y', 'invert_z'):
        context.launch_configurations[name] = ''
    with patch.object(module, 'Node', CapturedNode):
        node = module.create_node(context)[0].config
        assert node['parameters'] == [str(params), {}]
        context.launch_configurations.update(dry_run='true', device='/not/a/device', swap_xy='true')
        node = module.create_node(context)[0].config
        assert node['parameters'][1] == {
            'dry_run': True, 'device': '/not/a/device', 'swap_xy': True}


def test_retired_drivers_cannot_be_discovered_or_group_started():
    from ament_index_python.packages import get_packages_with_prefixes
    retired = {'pc_chassis_driver', 'odin_ros_driver', 'stm32'}
    assert retired.isdisjoint(get_packages_with_prefixes())
    import os
    paths = [Path(get_package_share_directory('wuer_config'))/'config/init_node.yaml',
             Path(os.environ['ROBOCON_ROOT'])/'runtime/wuer/config/init_node.yaml']
    for path in paths:
        groups = yaml.safe_load(path.read_text())['node_server']['groups']
        assert all(groups[name] == [] for name in ('core', 'state', 'external', 'mapper'))
        assert all(entry['package'] not in retired for group in groups.values() for entry in group)


def test_cloud_projection_requires_explicit_frames_without_invented_tf():
    module = load('pointcloud_to_laserscan', 'pointcloud_to_laserscan_launch.py')
    context = LaunchContext()
    context.launch_configurations.update(cloud_in='', target_frame='')
    with pytest.raises(ValueError, match='Provide cloud_in and target_frame'):
        module.create_node(context)
    context.launch_configurations.update(
        cloud_in='/cloud_registered_body', target_frame='body',
        min_height='0.2', max_height='1.0', use_sim_time='true')
    with patch.object(module, 'Node', CapturedNode):
        configs = [node.config for node in module.create_node(context)]
    assert len(configs) == 1
    assert configs[0]['executable'] == 'pointcloud_to_laserscan_node'
    assert configs[0]['parameters'][0]['target_frame'] == 'body'


def test_wuer_navigation_command_route_and_map():
    configs = nodes(load('robot_navigation2', 'navigation2.launch.py'))
    by_name = {node['name']: node for node in configs}
    for name in ('controller_server', 'behavior_server'):
        assert dict(by_name[name]['remappings'])['cmd_vel'] == '/wuer/nav_cmd_vel_raw'
    assert dict(by_name['velocity_smoother']['remappings']) == {
        'cmd_vel': '/wuer/nav_cmd_vel_raw', 'cmd_vel_smoothed': '/nav_cmd_vel'}
    assert not any(target == '/cmd_vel' for node in configs for _, target in node.get('remappings', []))
    assert 'map_server' in by_name['lifecycle_manager_navigation']['parameters'][0]['node_names']


def test_wuer_groups_resolve_to_installed_resources():
    from ament_index_python.packages import get_package_prefix
    from ament_index_python.resources import get_resource
    share = Path(get_package_share_directory('wuer_config'))
    config = yaml.safe_load((share/'config/init_node.yaml').read_text())['node_server']
    assert config['init_groups'] == []
    assert config['groups']['mapper'] == []
    for entries in config['groups'].values():
        for entry in entries:
            package = entry['package']
            prefix = Path(get_package_prefix(package))
            if 'launch_file' in entry:
                assert (Path(get_package_share_directory(package))/'launch'/entry['launch_file']).is_file()
            elif entry['plugin']:
                resource, _ = get_resource('rclcpp_components', package)
                plugins = dict(line.split(';') for line in resource.splitlines())
                assert (prefix/plugins[entry['node']]).is_file()
            else:
                assert (prefix/'lib'/package/entry['node']).is_file()


def test_wuer_config_override_and_runtime_paths(monkeypatch, tmp_path):
    from wuer_config import config_path, runtime_path
    monkeypatch.delenv('ROBOCON_WUER_CONFIG_DIR', raising=False)
    assert Path(config_path('init_node.yaml')).is_file()
    monkeypatch.setenv('ROBOCON_WUER_CONFIG_DIR', str(tmp_path/'config'))
    assert config_path('init_node.yaml') == str(tmp_path/'config/init_node.yaml')
    monkeypatch.setenv('ROBOCON_RUNTIME_DIR', str(tmp_path))
    assert runtime_path('temp_map.yaml') == str(tmp_path/'wuer/temp_map.yaml')


def test_pcd_launch_rejects_missing_input():
    context = LaunchContext()
    context.launch_configurations['pcd_file'] = ''
    with pytest.raises(ValueError, match='existing .pcd'):
        load('pcd2pgm', 'pcd2pgm.launch.py').create_node(context)


def test_old_task_scene_data_is_not_loaded():
    share = Path(get_package_share_directory('wuer_config'))
    mapper = yaml.safe_load((share/'config/mapper_vision.yaml').read_text())['mapper_vision']
    assert mapper['scene_id'] == 'r2027' and mapper['scene_configured'] is False
    assert not {'target_offset', 'map_area1', 'map_area2', 'map_area3'}.intersection(mapper)
    routes = yaml.safe_load((share/'config/mapper_main.yaml').read_text())['mapper_main']
    assert all(not points for points in routes.values())


def test_r2027_models_resolve_from_installed_package():
    import xml.etree.ElementTree as ET
    share = Path(get_package_share_directory('robocon_gazebo'))
    files = list((share/'worlds').glob('*.world')) + list((share/'models').rglob('*.sdf'))
    assert files
    for path in files:
        for uri in ET.parse(path).getroot().iter('uri'):
            if uri.text.startswith('model://'):
                target = share/'models'/uri.text[len('model://'):]
                assert target.exists(), (path, target)
    assert not (Path(get_package_share_directory('robocon_bringup'))/'maps').exists()
    assert not (Path(get_package_share_directory('robot_navigation2'))/'maps').exists()
