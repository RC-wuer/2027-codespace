#!/usr/bin/env python3
"""Load only the paused R2027 field. No robot, drivers, velocity or goal publishers."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from gazebo_msgs.srv import GetEntityState


def main():
    root = Path(__file__).resolve().parents[1]
    directory = root / 'runtime/validation_r2027'
    directory.mkdir(parents=True, exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='163', ROS_LOCALHOST_ONLY='1',
                      GAZEBO_MASTER_URI='http://127.0.0.1:11347',
                      GAZEBO_MODEL_DATABASE_URI='')
    result = {}
    node = None
    process = None
    with (directory/'scene.log').open('w') as stream:
        try:
            rclpy.init()
            node = rclpy.create_node('r2027_scene_check')
            process = subprocess.Popen(
                ['ros2', 'launch', 'robocon_gazebo', 'robocon_gazebo.launch.py',
                 'gui:=false', 'placement_gui:=false', 'tower_base_gui:=false', 'paused:=true'],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            client = node.create_client(GetEntityState, '/gazebo/get_entity_state')
            deadline = time.monotonic() + 45
            while not client.wait_for_service(timeout_sec=1):
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('R2027 scene service unavailable; inspect scene.log')
            request = GetEntityState.Request()
            request.name = 'robocon_ground_full'
            request.reference_frame = 'world'
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            if not future.done():
                raise RuntimeError('GetEntityState timed out')
            response = future.result()
            assert response.success, 'R2027 field entity was not loaded'
            request.name = 'r2027_robot'
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            assert future.done() and not future.result().success, 'Unexpected robot entity'
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.2)
            assert not node.get_publishers_info_by_topic('/cmd_vel')
            result = {'status': 'PASS', 'field_entity': 'robocon_ground_full',
                      'robot_spawned': False, 'cmd_vel_publishers': 0,
                      'ros_domain_id': 163, 'gazebo_port': 11347, 'paused': True}
            print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
        except Exception as error:
            result = {'status': 'FAIL', 'error': str(error)}
            raise
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            (directory/'result.json').write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
