"""场地模型单元测试。不需要 ROS。

    python -m pytest tests -q
"""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rb2027_field"))

from rb2027_field.field_model import (  # noqa: E402
    Field, mirror_x, rasterize, rect_center, rect_contains,
)


def field():
    return Field.load(ROOT / "src" / "rb2027_field" / "config" / "field.yaml")


def test_mirror_rect_and_point():
    assert mirror_x([-4.0, -0.8, -3.0, 2.7]) == [3.0, -0.8, 4.0, 2.7]
    assert mirror_x([-3.5, 1.2]) == [3.5, 1.2]


def test_team_mirroring():
    f = field()
    red, blue = f.team("red"), f.team("blue")
    assert red["ramp"]["rect"] == [-4.0, -0.8, -3.0, 2.7]
    assert blue["ramp"]["rect"] == [3.0, -0.8, 4.0, 2.7]
    assert red["transfer"]["rect"] == [-4.0, -1.8, -3.0, -0.8]
    assert blue["transfer"]["rect"] == [3.0, -1.8, 4.0, -0.8]


def test_start_poses():
    f = field()
    x, y, _ = f.start_pose("red", "S1")
    assert abs(x + 5.155) < 1e-3 and abs(y + 5.155) < 1e-3
    bx, by, _ = f.start_pose("blue", "S1")
    assert abs(bx - 5.155) < 1e-3 and abs(by + 5.155) < 1e-3


def test_build_sites_complete():
    f = field()
    sites = f.cfg["build_sites"]["list"]
    assert len(sites) == 10
    ids = [s["id"] for s in sites]
    assert len(set(ids)) == 10
    assert sum(1 for s in sites if s["level"] == "l2") == 4
    assert sum(1 for s in sites if s["level"] == "l1") == 6


def test_approach_is_outside_site_and_inside_level():
    f = field()
    for s in f.cfg["build_sites"]["list"]:
        ax, ay, yaw = f.approach(s)
        cx, cy = s["center"]
        d = math.hypot(ax - cx, ay - cy)
        assert d > 0.6, s["id"]
        assert f.zone_of("red", ax, ay, s["level"]), s["id"]
        # 朝向建塔处
        assert abs(math.atan2(cy - ay, cx - ax) - yaw) < 1e-6


def test_zone_membership():
    f = field()
    # 地面层：场地中心（L1 平台内）不可达
    assert not f.zone_of("red", 0.0, 0.0, "ground")
    # 西侧通道可通行
    assert f.zone_of("red", -4.7, 0.0, "ground")
    # L1 覆盖面积大部分
    assert f.zone_of("red", -2.0, 0.0, "l1")
    # 传递区在 L1 层允许
    assert f.zone_of("red", -3.5, -1.3, "l1")
    # L2 平台本身在 L1 的允许区内（规则不禁止），物理上由地图占据拦下
    assert f.zone_of("red", 0.0, 0.0, "l1")
    assert f.zone_of("red", 0.0, 0.0, "l2")


def test_team_side_rule():
    f = field()
    assert f.team_side_ok("red", -1.0, 0.0, "l1")
    assert not f.team_side_ok("red", 1.0, 0.0, "l1")
    # L1 公共区可越中线
    assert f.team_side_ok("red", 0.1, 2.5, "l1")
    # L2 全公共
    assert f.team_side_ok("red", 1.4, 0.0, "l2")


def test_zone_of_uses_union_not_single_rect():
    f = field()
    # 西侧通道与北侧条带交界处必须连续
    assert f.zone_of("red", -4.7, 3.1, "ground")
    assert f.zone_of("red", -4.7, 2.9, "ground")


def test_raster_maps():
    f = field()
    img, origin, res = rasterize(f, "red", "ground", 0.05, 6.5)
    assert img.shape == (260, 260)
    assert res == 0.05 and origin == (-6.5, -6.5)

    def at(x, y):
        col = int((x - origin[0]) / res)
        row = int((origin[1] + img.shape[0] * res - y) / res)
        return int(img[row, col])

    assert at(0.0, 0.0) == 0          # L1 平台占据
    assert at(-4.7, 0.0) == 254       # 西侧通道自由
    assert at(-3.5, 1.0) == 0         # 坡道在地面层占据
    assert at(-5.52, 0.0) == 205 or at(-5.52, 0.0) == 0   # 边界外


def test_l1_map_has_gate():
    f = field()
    img, origin, res = rasterize(f, "red", "l1", 0.05, 6.5)

    def at(x, y):
        col = int((x - origin[0]) / res)
        row = int((origin[1] + img.shape[0] * res - y) / res)
        return int(img[row, col])

    assert at(-3.0, -1.3) == 254      # 围栏缺口
    assert at(-3.0, 1.0) == 0         # 围栏本体
    assert at(-2.0, 0.0) == 254       # L1 内部
    assert at(0.0, 0.0) == 0          # L2 台阶占据


def test_rect_helpers():
    r = [-1.0, -2.0, 3.0, 4.0]
    assert rect_center(r) == (1.0, 1.0)
    assert rect_contains(r, 0.0, 0.0)
    assert not rect_contains(r, 3.5, 0.0)
