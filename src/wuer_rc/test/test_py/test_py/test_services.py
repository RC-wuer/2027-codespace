#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import random
import time
from std_srvs.srv import SetBool


class ServiceTester(Node):
    def __init__(self):
        super().__init__('service_tester')
        self.service_names = [
            '/simple_movement/set_use_lidar',
        ]
        self.service_clients = {}
        for svc in self.service_names:
            self.service_clients[svc] = self.create_client(SetBool, svc)

        self._timer = self.create_timer(0.5, self.call_all_concurrently)
        self._call_count = 0

    def call_all_concurrently(self):
        self._call_count += 1
        print(f'\n=== 测试轮次 {self._call_count} ===')

        futures = {}
        for svc in self.service_names:
            req = SetBool.Request()
            req.data = random.choice([True, False])
            send_time = time.time()
            future = self.service_clients[svc].call_async(req)
            futures[future] = (svc, req.data, send_time)
            print(f'  [发送] {svc.split("/")[-1]} = {req.data}')

        # 等待100ms后检查结果
        time.sleep(0.1)
        for future in list(futures.keys()):
            if future.done():
                elapsed = time.time() - futures[future][2]
                result = future.result()
                status = '成功' if result.success else '失败'
                print(f'  [应答] {futures[future][0].split("/")[-1]} = {futures[future][1]} '
                      f'{status} 延迟: {elapsed*1000:.1f}ms')


def main(args=None):
    rclpy.init(args=args)
    node = ServiceTester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
