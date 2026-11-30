"""MissionProgress 单元测试：不需要 ROS。"""

import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rb2027_nav"))

from rb2027_nav.progress import MissionProgress  # noqa: E402

SITES = ["L2_NW", "L2_SW"]


def test_mark_and_cap():
    p = MissionProgress(required_per_site=3)
    assert p.count("L2_NW") == 0
    assert p.mark("L2_NW") == 1
    assert p.mark("L2_NW") == 2
    assert p.mark("L2_NW") == 3
    assert p.mark("L2_NW") == 3          # 不超过 required
    assert p.is_done("L2_NW")
    assert not p.is_done("L2_SW")


def test_pending_total_all_done():
    p = MissionProgress(required_per_site=3)
    for _ in range(3):
        p.mark("L2_NW")
    assert p.pending(SITES) == ["L2_SW"]
    assert p.total(SITES) == 3
    assert not p.all_done(SITES)

    for _ in range(3):
        p.mark("L2_SW")
    assert p.all_done(SITES)
    assert p.total(SITES) == 6


def test_reset_keep_vs_clear():
    p = MissionProgress(required_per_site=3)
    p.mark("L2_NW")
    p.reset(keep=True)
    assert p.count("L2_NW") == 1         # 规则 5.3.2：重试不撤销
    p.reset(keep=False)
    assert p.count("L2_NW") == 0


def test_save_load_roundtrip():
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "sub", "progress.json")
        p = MissionProgress(required_per_site=3, path=path)
        p.mark("L2_NW")
        p.mark("L2_NW")
        assert p.save() is True
        assert os.path.exists(path)

        q = MissionProgress(required_per_site=3, path=path)
        assert q.load() is True
        assert q.required == 3
        assert q.count("L2_NW") == 2


def test_load_missing_file_is_false():
    with tempfile.TemporaryDirectory() as tmp:
        p = MissionProgress(path=os.path.join(tmp, "nope.json"))
        assert p.load() is False
        assert p.count("X") == 0


def test_save_without_path_is_false():
    p = MissionProgress()
    p.mark("X")
    assert p.save() is False


def test_required_comes_from_launch_not_file():
    """required 以 launch 为准；旧文件计数按当前 required 截断。"""
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "p.json")
        a = MissionProgress(required_per_site=3, path=path)
        a.mark("S")
        a.mark("S")
        a.mark("S")
        a.save()

        b = MissionProgress(required_per_site=4, path=path)
        b.load()
        assert b.required == 4
        assert b.count("S") == 3
        assert not b.is_done("S")      # 改为 4 块后必须继续建

        c = MissionProgress(required_per_site=2, path=path)
        c.load()
        assert c.required == 2
        assert c.count("S") == 2
        assert c.is_done("S")


def test_protection_latching():
    """规则 3.6.1 / 3.6.2：两座全塔且一座在公共区；满足后永久有效。"""
    p = MissionProgress(required_per_site=3)
    pub = {"L1_PUB_N", "L2_NW"}
    sites = ["L1_R_NW", "L1_PUB_N", "L2_NW"]

    for _ in range(3):
        p.mark("L1_R_NW")
    assert not p.protection_satisfied(sites, pub)     # 只有一座

    for _ in range(3):
        p.mark("L1_PUB_N")
    assert p.protection_satisfied(sites, pub)         # 两座，含公共区
    assert p.protection_latched

    p.reset(keep=False)
    assert not p.protection_latched


def test_protection_needs_public_site():
    p = MissionProgress(required_per_site=2)
    pub = {"L2_NW"}
    sites = ["L1_R_NW", "L1_R_SW"]
    for s in sites:
        for _ in range(2):
            p.mark(s)
    assert not p.protection_satisfied(sites, pub)     # 两座但都不在公共区


def test_latched_state_persists():
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "p.json")
        a = MissionProgress(required_per_site=3, path=path)
        a.protection_latched = True
        a.entered_l1 = True
        a.mark("X")
        a.save()

        b = MissionProgress(required_per_site=3, path=path)
        b.load()
        assert b.protection_latched is True
        assert b.entered_l1 is True
