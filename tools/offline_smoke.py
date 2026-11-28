#!/usr/bin/env python3
"""Check LIO modes or configure map/Nav2 offline; never start drivers or publish commands/goals."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=['fast_lio', 'wuer', 'lio'], default='fast_lio')
    parser.add_argument('--map', help='R2027-derived Nav2 map YAML')
    arguments = parser.parse_args()
    profile = arguments.profile
    if profile == 'lio':
        from offline_lio_smoke import run
        run()
        return
    if not arguments.map:
        parser.error('--map is required for Nav2 profiles')
    map_path = Path(arguments.map).expanduser().resolve()
    if not map_path.is_file():
        parser.error('Map YAML does not exist')
    root = Path(__file__).resolve().parents[1]
    os.environ['ROS_DOMAIN_ID'] = '163'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    directory = root / ('runtime/validation_wuer' if profile == 'wuer' else 'runtime/validation')
    directory.mkdir(parents=True, exist_ok=True)
    processes, streams, result = [], [], {}
    node = None
    try:
        entries = [
            ('mapping', ['mapping.launch.py', 'start_lidar:=false', 'save_map:=true', 'rviz:=false']),
            ('navigation', ['fast_lio_navigation.launch.py', 'autostart:=false', 'rviz:=false']),
        ] if profile == 'fast_lio' else [
            ('navigation', ['navigation.launch.py', 'autostart:=false']),
        ]
        for name, arguments in entries:
            stream = (directory / (name + '.log')).open('w')
            streams.append(stream)
            processes.append(subprocess.Popen(['ros2', 'launch', 'robocon_bringup', *arguments, 'map:=' + str(map_path)],
                                              stdout=stream, stderr=subprocess.STDOUT, start_new_session=True))
        rclpy.init()
        node = rclpy.create_node('robocon_offline_check')
        maps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
        def call(service_type, name, request):
            client = node.create_client(service_type, name)
            if not client.wait_for_service(timeout_sec=25.0):
                raise RuntimeError('Missing service ' + name)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=25.0)
            if not future.done(): raise RuntimeError('Timeout ' + name)
            response = future.result()
            node.destroy_client(client)
            return response
        servers = ['controller_server', 'planner_server', 'smoother_server', 'behavior_server',
                   'bt_navigator', 'waypoint_follower', 'velocity_smoother']
        for server in servers:
            request = ChangeState.Request()
            request.transition.id = 1  # configure only; no Nav2 activation or motion
            response = call(ChangeState, '/' + server + '/change_state', request)
            if not response.success: raise RuntimeError('Configure failed: ' + server)
            print('Configured:', server, flush=True)
        result['configured_nav2_nodes'] = servers
        if profile == 'wuer':
            for transition in (1, 3):  # Only the map server is activated; never control nodes.
                request = ChangeState.Request()
                request.transition.id = transition
                assert call(ChangeState, '/map_server/change_state', request).success
        deadline = time.monotonic() + 10
        while not maps and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not maps: raise RuntimeError('Map server did not publish /map')
        result['map'] = [maps[-1].info.width, maps[-1].info.height, maps[-1].info.resolution]
        assert all(value > 0 for value in result['map'])
        if profile == 'fast_lio':
            response = call(Trigger, '/map_save', Trigger.Request())
            assert not response.success and 'No map points' in response.message, response
            result['empty_map_save_rejected'] = response.message
        time.sleep(1)  # Allow DDS endpoint discovery, no command messages.
        for _ in range(5): rclpy.spin_once(node, timeout_sec=0.2)
        publishers = node.get_publishers_info_by_topic('/cmd_vel')
        assert not publishers, 'Navigation unexpectedly publishes /cmd_vel'
        result['cmd_vel_publishers'] = len(publishers)
        result['navigation_output_publishers'] = [p.node_name for p in
            node.get_publishers_info_by_topic('/nav_cmd_vel' if profile == 'wuer' else '/navigation/cmd_vel')]
        assert 'velocity_smoother' in result['navigation_output_publishers']
        names = {name for name, _ in node.get_node_names_and_namespaces()}
        assert 'chassis_driver' not in names and 'livox_lidar_publisher' not in names
        assert not names.intersection({'stm32_bridge', 'host_sdk_sample', 'node_server', 'gui_server'})
        result['profile'] = profile
        assert all(p.poll() is None for p in processes), 'A launched process exited early'
        result['status'] = 'PASS'
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    except Exception as error:
        result['status'] = 'FAIL'
        result['error'] = str(error)
        raise
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        for process in processes:
            # Let ros2 launch signal its own children exactly once.
            if process.poll() is None: process.send_signal(signal.SIGINT)
        for process in processes:
            try: process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        for stream in streams: stream.close()
        (directory / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
