"""暂停/恢复状态机（纯 Python，可单测）。

规则依据
--------
11.4  BR 必须能远程暂停/恢复；暂停只停作动器，恢复后继续自主运行，
      不算人工干预。
5.3.3 强制重试后，机器人回重试区 15 s 后、经裁判允许才能重新启动。

与 `safety_stop` 的区别：暂停是可恢复状态；围栏越界的 safety_stop 是锁存的，
必须显式清除。

时间全部用注入的 `now_fn`，便于测试。
"""

from __future__ import annotations

import time
from typing import Callable, Dict, Optional


class PauseController:
    def __init__(self, now_fn: Callable[[], float] = time.monotonic) -> None:
        self._now = now_fn
        self.paused = False
        self.reason = ""
        self._paused_at: Optional[float] = None
        self._hold_until: Optional[float] = None

    # -- 操作 ---------------------------------------------------------
    def pause(self, reason: str = "", hold_sec: float = 0.0) -> Dict:
        now = self._now()
        if not self.paused:
            self.paused = True
            self._paused_at = now
            self.reason = reason or "manual"
        else:
            # 已在暂停中再次暂停：可以延长最短停留，不能缩短
            if reason:
                self.reason = reason
        if hold_sec and hold_sec > 0:
            until = now + float(hold_sec)
            self._hold_until = max(self._hold_until or 0.0, until)
        return self.state()

    def resume(self) -> tuple[bool, str, float]:
        """返回 (是否允许, 说明, 最短停留剩余秒数)。"""
        if not self.paused:
            return True, "already running", 0.0
        now = self._now()
        remaining = max(0.0, (self._hold_until or now) - now)
        if remaining > 1e-6:
            return (False,
                    f"强制重试未满 15 s 最短停留，还需 {remaining:.1f} s", remaining)
        self.paused = False
        self.reason = ""
        self._paused_at = None
        self._hold_until = None
        return True, "resumed", 0.0

    # -- 查询 ---------------------------------------------------------
    def elapsed(self) -> float:
        if not self.paused or self._paused_at is None:
            return 0.0
        return max(0.0, self._now() - self._paused_at)

    def hold_remaining(self) -> float:
        if not self.paused or self._hold_until is None:
            return 0.0
        return max(0.0, self._hold_until - self._now())

    def state(self) -> Dict:
        return {
            "paused": self.paused,
            "reason": self.reason,
            "elapsed_sec": self.elapsed(),
            "hold_remaining_sec": self.hold_remaining(),
        }
