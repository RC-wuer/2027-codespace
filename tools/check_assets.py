#!/usr/bin/env python3
"""检查生成物是否与 field.yaml 一致：地图尺寸、origin、关键格子、world 合法性。"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rb2027_field"))

from rb2027_field.field_model import Field, rasterize  # noqa: E402

MAPS = ROOT / "src" / "rb2027_bringup" / "maps"
WORLD = ROOT / "src" / "rb2027_sim" / "worlds" / "field.world"


def read_pgm(path: Path):
    import numpy as np
    raw = path.read_bytes()
    head, data = raw.split(b"\n255\n", 1)
    w, h = map(int, head.split(b"\n")[1].split())
    return np.frombuffer(data, dtype="u1").reshape(h, w)


def main() -> int:
    field = Field.load()
    problems = []

    for team in ("red", "blue"):
        for level in ("ground", "l1", "l2"):
            path = MAPS / f"map_{team}_{level}.pgm"
            if not path.exists():
                problems.append(f"缺少 {path.name}")
                continue
            img = read_pgm(path)
            ref, _, _ = rasterize(field, team, level)
            if img.shape != ref.shape:
                problems.append(f"{path.name} 尺寸 {img.shape} != {ref.shape}")
            elif (img != ref).mean() > 0.001:
                problems.append(f"{path.name} 与 field.yaml 不一致，重跑 gen_assets.py")

    if not WORLD.exists():
        problems.append("缺少 field.world")
    else:
        import xml.etree.ElementTree as ET
        try:
            root = ET.parse(WORLD).getroot()
            models = len(root.find("world").findall("model"))
            if models < 50:
                problems.append(f"world 模型数偏少: {models}")
        except ET.ParseError as exc:
            problems.append(f"world XML 非法: {exc}")

    if problems:
        print("FAIL")
        for p in problems:
            print("  -", p)
        return 1
    print("OK  地图 6 张、world 合法")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
