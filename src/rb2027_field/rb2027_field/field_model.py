"""场地模型：解析 field.yaml、镜像、站点计算、栅格化。

纯 Python（栅格化时才用 numpy），不依赖 ROS，可被节点、生成脚本、单元测试共用。
"""

from __future__ import annotations

import copy
import math
from pathlib import Path

import yaml

LEVELS = ("ground", "l1", "l2")
TEAMS = ("red", "blue")

DEFAULT_FIELD_YAML = Path(__file__).resolve().parent.parent / "config" / "field.yaml"


# --------------------------------------------------------------------------
# 镜像
# --------------------------------------------------------------------------

def mirror_x(obj):
    """把几何对象沿 y 轴镜像（x -> -x）。

    - 长度为 2 的数值列表视为点 [x, y]
    - 长度为 4 的数值列表视为矩形 [x1, y1, x2, y2]，镜像后重新归一化为 x1 < x2
    - 其它容器递归
    """
    if isinstance(obj, dict):
        return {k: mirror_x(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        if all(isinstance(v, (int, float)) for v in obj):
            if len(obj) == 2:
                return [-obj[0], obj[1]]
            if len(obj) == 4:
                x1, y1, x2, y2 = obj
                lo, hi = sorted((-x1, -x2))
                return [lo, y1, hi, y2]
            return list(obj)
        return [mirror_x(v) for v in obj]
    return obj


# --------------------------------------------------------------------------
# 场地
# --------------------------------------------------------------------------

class Field:
    def __init__(self, cfg: dict, source: Path | None = None):
        self.cfg = cfg
        self.source = source

    @classmethod
    def load(cls, path: str | Path | None = None) -> "Field":
        path = Path(path) if path else DEFAULT_FIELD_YAML
        with open(path, "r", encoding="utf-8") as fh:
            return cls(yaml.safe_load(fh), path)

    # -- 基础访问 --------------------------------------------------------
    @property
    def half(self) -> float:
        return float(self.cfg["field"]["half"])

    def level_z(self, level: str) -> float:
        return float(self.cfg["levels"][level]["z"])

    def team(self, team: str) -> dict:
        """返回该队的专属区域（已镜像）。公共区域原样返回。"""
        if team not in TEAMS:
            raise ValueError(f"unknown team {team!r}")
        red = {
            "ramp": self.cfg["ramp"]["red"],
            "transfer": self.cfg["transfer"]["red"],
            "stairs": self.cfg["stairs"]["red"],
            "storage": self.cfg["storage"]["red"],
            "start_zones": self.cfg["start_zones"]["red"],
            "l1_retry": self.cfg["l1_retry"]["red"],
        }
        if team == "red":
            return red
        return {k: mirror_x(v) for k, v in red.items()}

    # -- 区域 ------------------------------------------------------------
    def l1_rects(self) -> tuple[list[float], list[float]]:
        return (list(self.cfg["levels"]["l1"]["outer"]),
                list(self.cfg["levels"]["l1"]["inner"]))

    def l2_rect(self) -> list[float]:
        return list(self.cfg["levels"]["l2"]["rect"])

    def ramp_strip(self, team: str) -> list[float]:
        """坡道 + 传递区 + 阶梯 的整条 1 m 宽条带（地面层被它占住）。"""
        t = self.team(team)
        xs = [t["ramp"]["rect"][0], t["ramp"]["rect"][2]]
        ys = [t["stairs"]["rect"][1], t["ramp"]["rect"][3]]
        return [min(xs), min(ys), max(xs), max(ys)]

    # -- 站点 ------------------------------------------------------------
    def start_pose(self, team: str, zone_id: str = "S1") -> tuple[float, float, float]:
        t = self.team(team)
        for z in t["start_zones"]:
            if z["id"] == zone_id:
                cx, cy = rect_center(z["rect"])
                return cx, cy, math.pi / 2.0
        raise KeyError(f"start zone {zone_id!r} not found for {team}")

    def build_site(self, site_id: str) -> dict:
        for s in self.cfg["build_sites"]["list"]:
            if s["id"] == site_id:
                return copy.deepcopy(s)
        raise KeyError(site_id)

    def approach(self, site: dict, standoff: float | None = None) -> tuple[float, float, float]:
        """建塔处的接近位姿：从建塔处中心朝场地中心退开 standoff。"""
        cx, cy = site["center"]
        if standoff is None:
            standoff = self.approach_standoff()
        d = math.hypot(cx, cy)
        if d < 1e-6:
            return 0.0, -standoff, 0.0
        ux, uy = -cx / d, -cy / d
        ax, ay = cx + ux * standoff, cy + uy * standoff
        yaw = math.atan2(cy - ay, cx - ax)
        return ax, ay, yaw

    def approach_standoff(self) -> float:
        size = float(self.cfg["build_sites"]["size"])
        radius = float(self.cfg["robot"]["radius"])
        return size / 2.0 + radius + 0.10

    def l2_access(self, access_id: str) -> dict:
        r = self.l2_rect()
        for p in self.cfg["l2_access"]["points"]:
            if p["id"] == access_id:
                cx, cy = p["center"]
                # 由 L2 中心指向该点的方向 = 向外
                d = math.hypot(cx, cy)
                ux, uy = (cx / d, cy / d) if d > 1e-9 else (0.0, 1.0)
                out = 0.55
                inner = 0.55
                return {
                    "id": access_id,
                    "center": [cx, cy],
                    "outside": [cx + ux * out, cy + uy * out],
                    "inside": [cx - ux * inner, cy - uy * inner],
                    "outward_yaw": math.atan2(uy, ux),
                    "inward_yaw": math.atan2(-uy, -ux),
                    "step": float(self.level_z("l2") - self.level_z("l1")),
                }
        raise KeyError(access_id)

    def stations(self, team: str, start_zone: str = "S1") -> dict:
        t = self.team(team)
        sx, sy, syaw = self.start_pose(team, start_zone)
        ramp_entry = list(t["ramp"]["entry"])
        ramp_exit = list(t["ramp"]["exit"])
        transfer_dock = list(t["transfer"]["dock"])
        gate_x = -2.75 if team == "red" else 2.75
        return {
            "start": [sx, sy, syaw],
            # 坡道入口前的地面等待点：坡道条带以外 0.60 m（给 Nav2 留容差）
            "ramp_stage": [ramp_entry[0], ramp_entry[1] + 0.60, math.pi / 2.0 if team == "red" else -math.pi / 2.0],
            "ramp_bottom": [ramp_entry[0], ramp_entry[1], math.pi / 2.0],
            "ramp_top": [ramp_exit[0], ramp_exit[1], math.pi / 2.0],
            "transfer_dock": [transfer_dock[0], transfer_dock[1], math.pi],
            "l1_gate": [gate_x, -1.30, 0.0],
            "l1_center": [0.0, 0.0, 0.0] if team == "red" else [0.0, 0.0, 0.0],
        }

    # -- 地理围栏 --------------------------------------------------------
    def allowed_rects(self, team: str, level: str) -> tuple[list[list[float]], list[list[float]]]:
        """返回 (allowed, forbidden) 矩形列表，单位 m。

        allowed 用并集判断，forbidden 内部再挖掉。用于 geofence 与地图生成。
        """
        h = self.half
        outer, inner = self.l1_rects()
        if level == "ground":
            allowed = [
                [-h, inner[3], h, h],                  # 北
                [-h, -h, h, inner[1]],                 # 南
                [-h, inner[1], inner[0], inner[3]],    # 西
                [inner[2], inner[1], h, inner[3]],     # 东
            ]
            forbidden = []
            return allowed, forbidden
        if level == "l1":
            allowed = [list(inner)]
            t = self.team(team)
            allowed.append(list(t["transfer"]["rect"]))
            allowed.append(list(t["ramp"]["rect"]))      # 爬坡过程中已算 L1 层
            # 围栏缺口：传递区通往 L1
            allowed.append([-3.05, -1.80, -2.85, -0.80] if team == "red"
                           else [2.85, -1.80, 3.05, -0.80])
            forbidden = []
            return allowed, forbidden
        if level == "l2":
            allowed = [self.l2_rect()]
            w = float(self.cfg["l2_access"]["width"]) / 2.0
            for p in self.cfg["l2_access"]["points"]:
                cx, cy = p["center"]
                if abs(cy) > abs(cx):
                    allowed.append([cx - w, cy - 0.75, cx + w, cy + 0.75])
                else:
                    allowed.append([cx - 0.75, cy - w, cx + 0.75, cy + w])
            return allowed, []
        raise ValueError(level)

    def public_rects(self, level: str) -> list[list[float]]:
        """该层两队共用的区域（可越过中线）。"""
        if level == "ground":
            return [list(self.cfg["public_ground_south"]["rect"]),
                    list(self.cfg["public_ground_north"]["rect"])]
        if level == "l1":
            return [list(self.cfg["l1_public"]["north"]["rect"]),
                    list(self.cfg["l1_public"]["south"]["rect"])]
        return [self.l2_rect()]

    def team_side_ok(self, team: str, x: float, y: float, level: str) -> bool:
        """规则 6.2.2：不得进入对方专属半场；公共区例外。L2 全公共。"""
        if level == "l2":
            return True
        if any(rect_contains(r, x, y) for r in self.public_rects(level)):
            return True
        return x <= 0.02 if team == "red" else x >= -0.02

    def zone_of(self, team: str, x: float, y: float, level: str) -> bool:
        allowed, forbidden = self.allowed_rects(team, level)
        if any(rect_contains(r, x, y) for r in forbidden):
            return False
        return any(rect_contains(r, x, y) for r in allowed)


# --------------------------------------------------------------------------
# 矩形工具
# --------------------------------------------------------------------------

def rect_center(r) -> tuple[float, float]:
    return ((r[0] + r[2]) / 2.0, (r[1] + r[3]) / 2.0)


def rect_contains(r, x: float, y: float, margin: float = 0.0) -> bool:
    return (min(r[0], r[2]) - margin <= x <= max(r[0], r[2]) + margin
            and min(r[1], r[3]) - margin <= y <= max(r[1], r[3]) + margin)


def rect_to_xywh(r):
    return min(r[0], r[2]), min(r[1], r[3]), abs(r[2] - r[0]), abs(r[3] - r[1])


def rect_distance(r, x: float, y: float) -> float:
    """点到矩形的最短距离，矩形内为 0。"""
    x1, y1, x2, y2 = min(r[0], r[2]), min(r[1], r[3]), max(r[0], r[2]), max(r[1], r[3])
    dx = max(x1 - x, 0.0, x - x2)
    dy = max(y1 - y, 0.0, y - y2)
    return math.hypot(dx, dy)


# --------------------------------------------------------------------------
# 栅格化
# --------------------------------------------------------------------------

FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def rasterize(field: Field, team: str, level: str,
              resolution: float = 0.05, extent: float = 6.5):
    """生成该层 2D 占据栅格（uint8），返回 (image, origin, resolution)。

    image 行 0 在上（ROS map_server 约定），origin 为左下角世界坐标。
    """
    import numpy as np

    n = int(round(2.0 * extent / resolution))
    img = np.full((n, n), UNKNOWN, dtype=np.uint8)
    origin = (-extent, -extent)

    # 像素中心 -> 世界
    xs = origin[0] + (np.arange(n) + 0.5) * resolution
    ys = origin[1] + (np.arange(n)[::-1] + 0.5) * resolution   # 行 0 对应最大 y
    X, Y = np.meshgrid(xs, ys)

    def fill(rect, value, border=0.0):
        x1, y1, x2, y2 = rect
        lo_x, hi_x = min(x1, x2) - border, max(x1, x2) + border
        lo_y, hi_y = min(y1, y2) - border, max(y1, y2) + border
        img[(X >= lo_x) & (X <= hi_x) & (Y >= lo_y) & (Y <= hi_y)] = value

    h = field.half
    fence = field.cfg["field"]["fence"]["thickness"]

    if level == "ground":
        fill([-h, -h, h, h], FREE)
        # 外围栏
        fill([-h, h - fence, h, h], OCCUPIED)
        fill([-h, -h, h, -h + fence], OCCUPIED)
        fill([-h, -h, -h + fence, h], OCCUPIED)
        fill([h - fence, -h, h, h], OCCUPIED)
        # L1 平台（含围栏）整块占据
        fill(field.l1_rects()[0], OCCUPIED)
        # 两侧坡道条带：坡道/传递区/阶梯，交给 ramp_climb
        for tm in TEAMS:
            fill(field.ramp_strip(tm), OCCUPIED)
        # 中央隔板（公共区断开）
        d = field.cfg["divider"]
        gaps = sorted(d["gaps"])
        y = -h
        for gy1, gy2 in gaps:
            fill([d["x"] - d["thickness"] / 2, y, d["x"] + d["thickness"] / 2, gy1], OCCUPIED)
            y = gy2
        fill([d["x"] - d["thickness"] / 2, y, d["x"] + d["thickness"] / 2, h], OCCUPIED)

    elif level == "l1":
        img[:, :] = OCCUPIED          # 层外一律不可通行，避免规划掉下平台
        outer, inner = field.l1_rects()
        fill(inner, FREE)
        # 传递区 + 围栏缺口
        t = field.team(team)
        fill(t["transfer"]["rect"], FREE)
        fill([-3.05, -1.80, -2.85, -0.80] if team == "red" else [2.85, -1.80, 3.05, -0.80], FREE)
        # 中央隔板同样把 L1 分开，只在 L1 公共区（南/北 1000x750）处断开
        d = field.cfg["divider"]
        pub = field.cfg["l1_public"]
        gaps = sorted([(pub["south"]["rect"][1], pub["south"]["rect"][3]),
                       (pub["north"]["rect"][1], pub["north"]["rect"][3])])
        y = inner[1]
        for gy1, gy2 in gaps:
            gy1, gy2 = max(gy1, inner[1]), min(gy2, inner[3])
            if gy1 > y:
                fill([d["x"] - d["thickness"] / 2, y, d["x"] + d["thickness"] / 2, gy1], OCCUPIED)
            y = max(y, gy2)
        if y < inner[3]:
            fill([d["x"] - d["thickness"] / 2, y, d["x"] + d["thickness"] / 2, inner[3]], OCCUPIED)

        # L2 是 300 mm 台阶：整块占据，只留 4 个缺口
        fill(field.l2_rect(), OCCUPIED)
        w = float(field.cfg["l2_access"]["width"]) / 2.0
        for p in field.cfg["l2_access"]["points"]:
            cx, cy = p["center"]
            if abs(cy) > abs(cx):
                fill([cx - w, cy - 0.45, cx + w, cy + 0.45], FREE)
            else:
                fill([cx - 0.45, cy - w, cx + 0.45, cy + w], FREE)

    elif level == "l2":
        img[:, :] = OCCUPIED
        fill(field.l2_rect(), FREE)
        # 缺口外侧也留一点，方便规划贴近边缘
        w = float(field.cfg["l2_access"]["width"]) / 2.0 - 0.25
        for p in field.cfg["l2_access"]["points"]:
            cx, cy = p["center"]
            if abs(cy) > abs(cx):
                fill([cx - w, cy - 0.5, cx + w, cy + 0.5], FREE)
            else:
                fill([cx - 0.5, cy - w, cx + 0.5, cy + w], FREE)
    else:
        raise ValueError(level)

    return img, origin, resolution


def write_pgm(path: Path, img, resolution: float, origin) -> None:
    """写 PGM + 同名 YAML（map_server 格式）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    h, w = img.shape
    with open(path, "wb") as fh:
        fh.write(f"P5\n{w} {h}\n255\n".encode())
        fh.write(img.tobytes())
    with open(path.with_suffix(".yaml"), "w", encoding="utf-8") as fh:
        fh.write(f"image: {path.name}\n")
        fh.write("mode: trinary\n")
        fh.write(f"resolution: {resolution}\n")
        fh.write(f"origin: [{origin[0]}, {origin[1]}, 0.0]\n")
        fh.write("negate: 0\n")
        fh.write("occupied_thresh: 0.65\n")
        fh.write("free_thresh: 0.25\n")
