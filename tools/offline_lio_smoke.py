"""Three-second empty LIO checks, called by offline_smoke.py --profile lio.

No measurement, clock, velocity or goal is published. Uses domain 163 only.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rcl_interfaces.srv import GetParameters


def run():
    root = Path(__file__).resolve().parents[1]
    directory = root / 'runtime/lio_migration/smoke'
    directory.mkdir(parents=True, exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='163', ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    observer = rclpy.create_node('lio_offline_observer')
    results = {}
    expected = {'fast_lio': 'laser_mapping', 'point_lio': 'laserMapping',
                'super_lio': 'super_lio_node'}
    try:
        for algo, name in expected.items():
            nodes_before = {n for n, _ in observer.get_node_names_and_namespaces()}
            if nodes_before - {'lio_offline_observer'}:
                raise RuntimeError('Domain 163 must be idle before smoke: ' + str(nodes_before))
            result = results[algo] = {'empty_dwell_seconds': 3, 'measurement_messages_sent': 0}
            log = directory / (algo + '.log')
            with log.open('w') as output:
                process = subprocess.Popen([
                    'ros2', 'launch', 'robocon_bringup', 'navigation_mid360.launch.py',
                    'lio_algo:=' + algo, 'use_sim_time:=true', 'rviz:=false',
                    'enable_driver:=false', 'enable_navigation:=false',
                ], stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
                forced = False
                try:
                    deadline = time.monotonic() + 25
                    required = {name, 'lio_frame_adapter', 'cloud_crop_filter'}
                    while time.monotonic() < deadline:
                        rclpy.spin_once(observer, timeout_sec=0.1)
                        names = {n for n, _ in observer.get_node_names_and_namespaces()}
                        if required.issubset(names):
                            break
                        if process.poll() is not None:
                            raise RuntimeError('Launch exited before discovery; see ' + str(log))
                    else:
                        raise RuntimeError('Missing nodes: ' + str(required - names))
                    # Explicit 3-second dwell after startup/discovery, using wall time.
                    start = time.monotonic()
                    while time.monotonic() - start < 3:
                        rclpy.spin_once(observer, timeout_sec=0.1)
                    result['observed_dwell_seconds'] = round(time.monotonic() - start, 3)
                    result['nodes'] = sorted(names - {'lio_offline_observer'})
                    assert not (set(expected.values()) - {name}).intersection(names), 'Multiple LIO algorithms running'
                    assert not {'livox_lidar_publisher', 'chassis_driver', 'chassis_driver_node',
                                'node_server', 'gui_server', 'rviz2'}.intersection(names)
                    topics = dict(observer.get_topic_names_and_types())
                    result['topics'] = {t: topics.get(t) for t in (
                        '/livox/lidar', '/livox/imu', '/Odometry', '/cloud_registered',
                        '/cloud_registered_body', '/lio/raw/odometry', '/lio/raw/cloud_world',
                        '/lio/raw/cloud_body', '/tf', '/perception/cloud_filtered')}
                    assert topics.get('/livox/lidar') == ['livox_ros_driver2/msg/CustomMsg']
                    assert topics.get('/livox/imu') == ['sensor_msgs/msg/Imu']
                    assert topics.get('/Odometry') == ['nav_msgs/msg/Odometry']
                    for topic in ('/cloud_registered', '/cloud_registered_body', '/perception/cloud_filtered'):
                        assert topics.get(topic) == ['sensor_msgs/msg/PointCloud2'], topic
                    result['publishers'] = {}
                    for topic in ('/Odometry', '/cloud_registered', '/cloud_registered_body',
                                  '/lio/raw/odometry', '/lio/raw/cloud_world', '/lio/raw/cloud_body',
                                  '/livox/lidar', '/livox/imu', '/cmd_vel', '/tf_static'):
                        result['publishers'][topic] = [i.node_name for i in observer.get_publishers_info_by_topic(topic)]
                    for topic in ('/Odometry', '/cloud_registered', '/cloud_registered_body'):
                        assert result['publishers'][topic] == ['lio_frame_adapter']
                    for topic in ('/lio/raw/odometry', '/lio/raw/cloud_world', '/lio/raw/cloud_body'):
                        assert result['publishers'][topic] == [name], (topic, result['publishers'][topic])
                    for topic in ('/livox/lidar', '/livox/imu', '/cmd_vel', '/tf_static'):
                        assert not result['publishers'][topic], topic
                    result['use_sim_time'] = {}
                    for node_name in required:
                        client = observer.create_client(GetParameters, '/' + node_name + '/get_parameters')
                        assert client.wait_for_service(timeout_sec=2)
                        req = GetParameters.Request(names=['use_sim_time'])
                        future = client.call_async(req)
                        rclpy.spin_until_future_complete(observer, future, timeout_sec=2)
                        assert future.done() and future.result().values[0].bool_value
                        result['use_sim_time'][node_name] = True
                        observer.destroy_client(client)
                    assert process.poll() is None
                    result['status'] = 'PASS'
                except Exception as error:
                    result.update(status='FAIL', error=str(error))
                    raise
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        forced = True
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
                    # Launch may fail while an asynchronous child is starting. Reap
                    # only this test's session, even if the launch parent already exited.
                    try:
                        os.killpg(process.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        try:
                            os.killpg(process.pid, 0)
                        except ProcessLookupError:
                            break
                        time.sleep(0.1)
                    else:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                            forced = True
                        except ProcessLookupError:
                            pass
                    result['launch_exit_code'] = process.returncode
                    result['forced_kill'] = forced
            content = log.read_text()
            if forced or process.returncode != 0 or 'process has died' in content or 'Traceback' in content:
                result['status'] = 'FAIL'
                raise RuntimeError('Unclean node/launch exit: ' + str(log))
            # Wait for DDS to remove departed nodes, without running a ros2 daemon.
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=0.2)
                remaining = {n for n, _ in observer.get_node_names_and_namespaces()} - {'lio_offline_observer'}
                if not remaining:
                    break
            result['remaining_nodes'] = sorted(remaining)
            assert not remaining, remaining
            print(algo + ': PASS', flush=True)
    finally:
        observer.destroy_node()
        rclpy.shutdown()
        (directory / 'result.json').write_text(json.dumps(results, indent=2) + '\n')
    return results
