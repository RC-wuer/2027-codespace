#!/usr/bin/env python3
"""由 field.yaml 生成：三张分层地图 + Gazebo 场地。

用法:
    python tools/gen_assets.py            # 全部
    python tools/gen_assets.py --maps     # 只生成地图
    python tools/gen_assets.py --world    # 只生成 Gazebo world

只依赖 numpy + pyyaml，不需要 ROS。
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rb2027_field"))

from rb2027_field.field_model import (  # noqa: E402
    Field, LEVELS, TEAMS, rasterize, write_pgm, rect_to_xywh,
)

MAPS_DIR = ROOT / "src" / "rb2027_bringup" / "maps"
WORLDS_DIR = ROOT / "src" / "rb2027_sim" / "worlds"


# --------------------------------------------------------------------------
# 地图
# --------------------------------------------------------------------------

def gen_maps(field: Field) -> None:
    for team in TEAMS:
        for level in LEVELS:
            img, origin, res = rasterize(field, team, level, resolution=0.05, extent=6.5)
            out = MAPS_DIR / f"map_{team}_{level}.pgm"
            write_pgm(out, img, res, origin)
            occ = int((img == 0).sum())
            free = int((img == 254).sum())
            print(f"  map {team:4s} {level:6s} -> {out.name}  {img.shape[1]}x{img.shape[0]}  "
                  f"occ={occ} free={free}")


# --------------------------------------------------------------------------
# Gazebo world
# --------------------------------------------------------------------------

def _mat(r, g, b, a=1.0):
    return (f"<material><ambient>{r} {g} {b} {a}</ambient>"
            f"<diffuse>{r} {g} {b} {a}</diffuse></material>")


def _pose6(pose):
    if len(pose) == 3:
        return pose[0], pose[1], pose[2], 0.0, 0.0, 0.0
    return tuple(pose)


def box(name, size, pose, color, static=True):
    sx, sy, sz = size
    x, y, z, roll, pitch, yaw = _pose6(pose)
    return f"""
    <model name="{name}">
      <static>{'true' if static else 'false'}</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.5f} {pitch:.5f} {yaw:.5f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          {_mat(*color)}
        </visual>
      </link>
    </model>"""


def cylinder(name, radius, height, pose, color):
    x, y, z, roll, pitch, yaw = _pose6(pose)
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} {roll} {pitch} {yaw}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{radius:.4f}</radius><length>{height:.4f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{radius:.4f}</radius><length>{height:.4f}</length></cylinder></geometry>
          {_mat(*color)}
        </visual>
      </link>
    </model>"""


def gen_world(field: Field) -> None:
    c = field.cfg
    h = field.half
    l1z = field.level_z("l1")
    l2z = field.level_z("l2")
    l1_outer, l1_inner = field.l1_rects()
    l2r = field.l2_rect()
    fence_t = c["field"]["fence"]["thickness"]
    fence_h = c["field"]["fence"]["height"]
    rail_t = c["levels"]["l1"]["rail"]["thickness"]
    rail_h = c["levels"]["l1"]["rail"]["height"]

    parts = []

    # 地面 + 场地
    parts.append(box("floor", (30, 30, 0.10), (0, 0, -0.05), (0.35, 0.35, 0.35)))
    parts.append(box("field_ground", (2 * h, 2 * h, 0.02), (0, 0, -0.005), (0.85, 0.85, 0.80)))

    # 外围栏
    parts.append(box("fence_n", (2 * h, fence_t, fence_h), (0, h - fence_t / 2, fence_h / 2), (0.45, 0.30, 0.15)))
    parts.append(box("fence_s", (2 * h, fence_t, fence_h), (0, -h + fence_t / 2, fence_h / 2), (0.45, 0.30, 0.15)))
    parts.append(box("fence_w", (fence_t, 2 * h, fence_h), (-h + fence_t / 2, 0, fence_h / 2), (0.45, 0.30, 0.15)))
    parts.append(box("fence_e", (fence_t, 2 * h, fence_h), (h - fence_t / 2, 0, fence_h / 2), (0.45, 0.30, 0.15)))

    # L1 平台
    l1sx = l1_outer[2] - l1_outer[0]
    l1sy = l1_outer[3] - l1_outer[1]
    parts.append(box("l1_platform", (l1sx, l1sy, l1z), (0, 0, l1z / 2), (0.92, 0.70, 0.62)))

    # L1 围栏：东西两侧在传递区处留缺口
    gap_y1, gap_y2 = -1.80, -0.80
    for side, x in (("w", -3.0 + rail_t / 2), ("e", 3.0 - rail_t / 2)):
        # 南段
        seg = [(-3.0, gap_y1), (gap_y2, 3.0)]
        for i, (a, b) in enumerate(seg):
            parts.append(box(f"l1_rail_{side}_{i}", (rail_t, b - a, rail_h),
                             (x, (a + b) / 2, l1z + rail_h / 2), (0.60, 0.60, 0.60)))
    for side, y in (("n", 3.0 - rail_t / 2), ("s", -3.0 + rail_t / 2)):
        parts.append(box(f"l1_rail_{side}", (l1sx, rail_t, rail_h),
                         (0, y, l1z + rail_h / 2), (0.60, 0.60, 0.60)))

    # L2 平台
    l2sx = l2r[2] - l2r[0]
    l2sy = l2r[3] - l2r[1]
    parts.append(box("l2_platform", (l2sx, l2sy, l2z - l1z), (0, 0, (l1z + l2z) / 2), (0.75, 0.75, 0.72)))

    # L2 台阶（4 个中点）
    acc_w = float(c["l2_access"]["width"])
    rise = l2z - l1z
    for p in c["l2_access"]["points"]:
        cx, cy = p["center"]
        d = math.hypot(cx, cy)
        ux, uy = cx / d, cy / d
        # 一级 300 mm 台阶：在 L2 外侧放一个 150 mm 的踏面，再上 150
        # 一级 150 mm 台阶；L2 平台边缘本身构成第二级
        if abs(cy) > abs(cx):   # 南/北
            parts.append(box(f"l2_step_{p['id']}", (acc_w, 0.30, rise / 2),
                             (cx + ux * 0.15, cy + uy * 0.15, l1z + rise / 4), (0.55, 0.75, 0.55)))
        else:
            parts.append(box(f"l2_step_{p['id']}", (0.30, acc_w, rise / 2),
                             (cx + ux * 0.15, cy + uy * 0.15, l1z + rise / 4), (0.55, 0.75, 0.55)))

    # 坡道 / 传递区 / 阶梯（左右各一份）
    ramp = c["ramp"]["red"]
    run = ramp["rect"][3] - ramp["rect"][1]
    rise_r = ramp["rise"]
    length = math.hypot(run, rise_r)
    theta = -math.atan2(rise_r, run)
    for sign in (-1, 1):
        cx = sign * 3.5
        parts.append(box(f"ramp_{sign}", (1.0, length, 0.04),
                         (cx, (ramp["rect"][1] + ramp["rect"][3]) / 2,
                          rise_r / 2 - 0.02, theta, 0.0, 0.0),
                         (0.62, 0.45, 0.42)))
        tr = c["transfer"]["red"]["rect"]
        parts.append(box(f"transfer_{sign}", (1.0, 1.0, 0.05),
                         (cx, (tr[1] + tr[3]) / 2, l1z - 0.025), (0.95, 0.65, 0.25)))
        # 台阶：级数/踏面从 field.yaml 取，每级升高 = L1 高度 / 级数
        st = c["stairs"]["red"]
        n_steps = max(1, int(st["steps"]))
        tread = float(st["tread"])
        riser = l1z / n_steps
        for i in range(n_steps):
            y1 = st["rect"][1] + i * tread
            top = (i + 1) * riser
            parts.append(box(f"stair_{sign}_{i}", (1.0, tread, top),
                             (cx, y1 + tread / 2, top / 2), (0.55, 0.75, 0.55)))

    # 中央隔板（两处公共区断开）
    d = c["divider"]
    segs, y = [], -h
    for gy1, gy2 in sorted(d["gaps"]):
        segs.append((y, gy1)); y = gy2
    segs.append((y, h))
    for i, (a, b) in enumerate(segs):
        parts.append(box(f"divider_{i}", (d["thickness"], b - a, d["height"]),
                         (0, (a + b) / 2, d["height"] / 2), (0.55, 0.55, 0.55)))

    # 五色石立柱
    pil = c["public_ground_north"]["pillar"]
    pc = rect_to_xywh(c["public_ground_north"]["rect"])
    parts.append(cylinder("pillar", pil["diameter"] / 2, pil["height"],
                          (pc[0] + pc[2] / 2, pc[1] + pc[3] / 2, pil["height"] / 2),
                          (0.35, 0.22, 0.05)))
    parts.append(cylinder("ball", c["blocks"]["ball"]["diameter"] / 2, c["blocks"]["ball"]["diameter"],
                          (pc[0] + pc[2] / 2, pc[1] + pc[3] / 2, pil["height"] + 0.105),
                          (0.95, 0.75, 0.10)))

    # 建塔处标记（贴地薄片）
    for s in c["build_sites"]["list"]:
        cx, cy = s["center"]
        z = field.level_z(s["level"]) + 0.002
        parts.append(box(f"site_{s['id']}", (0.5, 0.5, 0.004), (cx, cy, z), (0.15, 0.55, 0.20)))

    # 地面公共区 5x5 塔顶
    g = c["public_ground_south"]["grid"]
    gc = c["public_ground_south"]["center"]
    n, pitch, blk = g["n"], g["pitch"], g["block"]
    k = 0
    for i in range(n):
        for j in range(n):
            if i == n // 2 and j == n // 2:
                continue
            if (i + j) % 2 == 0:
                continue
            x = gc[0] + (j - (n - 1) / 2) * pitch
            y = gc[1] + (i - (n - 1) / 2) * pitch
            col = (0.85, 0.10, 0.10) if k % 2 == 0 else (0.10, 0.10, 0.85)
            parts.append(box(f"top_{k}", (blk, blk, blk), (x, y, blk / 2), col))
            k += 1

    # 储存区方块（每队 10 摞 x 2）
    for sign, col in ((-1, (0.85, 0.10, 0.10)), (1, (0.10, 0.10, 0.85))):
        sx = sign * 1.0
        for i in range(10):
            x = sign * (5.5 - 0.25 - (i % 2) * 0.40)
            y = 4.6 + (i // 2) * 0.80
            parts.append(box(f"cube_{sign}_{i}_a", (0.35, 0.35, 0.35), (x, y, 0.175), col))
            parts.append(box(f"cube_{sign}_{i}_b", (0.35, 0.35, 0.35), (x, y, 0.525), col))

    xml = f"""<?xml version="1.0" ?>
<!-- 由 tools/gen_assets.py 生成，勿手改。源: src/rb2027_field/config/field.yaml -->
<sdf version="1.6">
  <world name="robocon_2027">
    <include><uri>model://sun</uri></include>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.85 0.90 0.95 1</background><shadows>true</shadows></scene>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
{''.join(parts)}
  </world>
</sdf>
"""
    WORLDS_DIR.mkdir(parents=True, exist_ok=True)
    out = WORLDS_DIR / "field.world"
    out.write_text(xml, encoding="utf-8")
    print(f"  world -> {out}  ({len(xml) // 1024} KiB, {len(parts)} models)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--maps", action="store_true")
    ap.add_argument("--world", action="store_true")
    args = ap.parse_args()
    do_all = not (args.maps or args.world)
    field = Field.load()
    if do_all or args.maps:
        print("[maps]")
        gen_maps(field)
    if do_all or args.world:
        print("[world]")
        gen_world(field)


if __name__ == "__main__":
    main()
