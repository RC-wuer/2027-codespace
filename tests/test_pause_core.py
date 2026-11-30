"""pause_core 单元测试：不需要 ROS。

    python -m pytest tests -q
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rb2027_nav"))

from rb2027_nav.pause_core import PauseController  # noqa: E402


class Clock:
    def __init__(self, t=100.0):
        self.t = float(t)

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += float(dt)


def make(hold=0.0):
    clk = Clock()
    return PauseController(now_fn=clk), clk


def test_initial_state():
    ctrl, _ = make()
    s = ctrl.state()
    assert s["paused"] is False
    assert s["elapsed_sec"] == 0.0
    ok, msg, remaining = ctrl.resume()
    assert ok and remaining == 0.0


def test_pause_and_resume_immediately():
    ctrl, _ = make()
    s = ctrl.pause("judge")
    assert s["paused"] is True and s["reason"] == "judge"
    ok, msg, remaining = ctrl.resume()
    assert ok, msg
    assert ctrl.state()["paused"] is False


def test_hold_blocks_resume_until_expired():
    ctrl, clk = make()
    ctrl.pause("forced_retry", hold_sec=15.0)

    ok, msg, remaining = ctrl.resume()
    assert not ok
    assert 14.9 < remaining <= 15.0

    clk.advance(10.0)
    ok, msg, remaining = ctrl.resume()
    assert not ok and 4.9 < remaining <= 5.0

    clk.advance(5.0)
    ok, msg, remaining = ctrl.resume()
    assert ok, msg
    assert ctrl.state()["paused"] is False


def test_elapsed_grows_while_paused():
    ctrl, clk = make()
    ctrl.pause("judge")
    clk.advance(3.5)
    s = ctrl.state()
    assert 3.4 < s["elapsed_sec"] <= 3.5


def test_hold_never_shrinks_on_repause():
    ctrl, clk = make()
    ctrl.pause("a", hold_sec=15.0)
    clk.advance(5.0)
    ctrl.pause("b", hold_sec=2.0)     # 更短的 hold 不能缩短已有停留
    ok, msg, remaining = ctrl.resume()
    assert not ok
    assert 9.9 < remaining <= 10.0
    assert ctrl.state()["reason"] == "b"


def test_resume_after_expiry_then_repause_resets_elapsed():
    ctrl, clk = make()
    ctrl.pause("a", hold_sec=1.0)
    clk.advance(1.5)
    assert ctrl.resume()[0] is True
    assert ctrl.state()["elapsed_sec"] == 0.0

    ctrl.pause("b")
    assert ctrl.state()["paused"] is True
    clk.advance(2.0)
    assert 1.9 < ctrl.state()["elapsed_sec"] <= 2.0


def test_repeated_pause_keeps_first_elapsed():
    ctrl, clk = make()
    ctrl.pause("a")
    clk.advance(2.0)
    ctrl.pause("a")                   # 重复暂停不重置计时
    assert 1.9 < ctrl.state()["elapsed_sec"] <= 2.0
