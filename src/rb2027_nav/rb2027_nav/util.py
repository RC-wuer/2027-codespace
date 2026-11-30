"""节点共用的小工具。"""

from __future__ import annotations

import math
import threading
import time

from geometry_msgs.msg import Twist


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float):
    """返回 (x, y, z, w)。"""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def zero_twist() -> Twist:
    return Twist()


def wait_future(future, timeout: float, stop_event: threading.Event | None = None) -> bool:
    """等 rclpy future；返回 True=完成。执行器必须在别处 spin。"""
    deadline = time.monotonic() + timeout
    while not future.done():
        if stop_event is not None and stop_event.is_set():
            return False
        if time.monotonic() > deadline:
            return False
        time.sleep(0.01)
    return True
