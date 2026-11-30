"""建塔进度记忆（纯 Python，可单测）。

规则依据
--------
5.3.1 重试时机器人回启动/重试区；已经正确放置的比赛用品留在原地。
5.3.2 重试不撤销已完成的放置。
8.1.3 每个建塔处按"塔基 -> 中段 -> 塔顶"计分，所以每个点位要完成 N 次放置。

因此"重置"默认**保留进度**，只有显式 clear 才清零重来。
写盘用临时文件 + os.replace，掉电不会留下半截 JSON。
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional


class MissionProgress:
    def __init__(self, required_per_site: int = 3, path: Optional[str] = None) -> None:
        self.required = max(1, int(required_per_site))
        self.path = os.path.expanduser(path) if path else None
        self.counts: Dict[str, int] = {}
        self.updated_at: Optional[float] = None
        # 规则 3.6.2：一旦满足保护法则，永久满足（跨重试有效）
        self.protection_latched: bool = False
        # 规则 5.3.1：BR 至少完整进入过 L1 一次才能用 L1 重试区
        self.entered_l1: bool = False

    # -- 查询 ---------------------------------------------------------
    def count(self, site_id: str) -> int:
        return int(self.counts.get(str(site_id), 0))

    def is_done(self, site_id: str) -> bool:
        return self.count(site_id) >= self.required

    def pending(self, sites: Iterable[str]) -> List[str]:
        return [s for s in sites if not self.is_done(s)]

    def all_done(self, sites: Iterable[str]) -> bool:
        return not self.pending(sites)

    def total(self, sites: Iterable[str]) -> int:
        return sum(min(self.count(s), self.required) for s in sites)

    # -- 修改 ---------------------------------------------------------
    def mark(self, site_id: str) -> int:
        site_id = str(site_id)
        self.counts[site_id] = min(self.required, self.count(site_id) + 1)
        self.updated_at = time.time()
        return self.counts[site_id]

    def clear(self) -> None:
        self.counts.clear()
        self.protection_latched = False
        self.entered_l1 = False
        self.updated_at = time.time()

    def protection_satisfied(self, sites: Iterable[str],
                             public_sites: Iterable[str]) -> bool:
        """规则 3.6.1：至少两座全塔，且至少一座在公共区；3.6.2 锁存。"""
        if self.protection_latched:
            return True
        public = set(public_sites)
        full = [s for s in sites if self.is_done(s)]
        if len(full) >= 2 and any(s in public for s in full):
            self.protection_latched = True
            self.updated_at = time.time()
            return True
        return False

    def reset(self, keep: bool = True) -> None:
        """keep=True 只刷新时间戳（进度保留）；keep=False 等价 clear。"""
        if keep:
            self.updated_at = time.time()
        else:
            self.clear()

    # -- 序列化 -------------------------------------------------------
    def to_dict(self) -> dict:
        return {
            "version": 2,
            "required_per_site": self.required,
            "counts": dict(self.counts),
            "protection_latched": self.protection_latched,
            "entered_l1": self.entered_l1,
            "updated_at": self.updated_at,
        }

    @classmethod
    def from_dict(cls, data: dict, path: Optional[str] = None) -> "MissionProgress":
        obj = cls(required_per_site=int(data.get("required_per_site", 3)), path=path)
        counts = data.get("counts", {})
        if isinstance(counts, dict):
            obj.counts = {str(k): int(v) for k, v in counts.items()}
        obj.protection_latched = bool(data.get("protection_latched", False))
        obj.entered_l1 = bool(data.get("entered_l1", False))
        obj.updated_at = data.get("updated_at")
        return obj

    def save(self) -> bool:
        if not self.path:
            return False
        target = Path(self.path)
        tmp = target.with_suffix(target.suffix + ".tmp")
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            with tmp.open("w", encoding="utf-8") as fh:
                json.dump(self.to_dict(), fh, ensure_ascii=False, indent=2)
            os.replace(tmp, target)
            return True
        except OSError:
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass
            return False

    def load(self) -> bool:
        if not self.path or not os.path.exists(self.path):
            return False
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            other = MissionProgress.from_dict(data, path=self.path)
            # required 以 launch 参数为准（状态文件只提供派生记忆），
            # 旧文件里的计数按当前 required 截断，避免"提前完成"。
            self.counts = {
                k: min(self.required, v) for k, v in other.counts.items()
            }
            self.protection_latched = other.protection_latched
            self.entered_l1 = other.entered_l1
            self.updated_at = other.updated_at
            return True
        except (OSError, ValueError, TypeError):
            return False
