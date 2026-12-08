#!/usr/bin/env python3
"""桩测 trim_poses_by_position（与 patrol_navigate.py 逻辑一致）。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "d1_nav_bringup" / "scripts"))

from patrol_resume_util import trim_poses_by_position  # noqa: E402


class _Pt:
    def __init__(self, x: float, y: float) -> None:
        self.pose = type("P", (), {"position": type("O", (), {"x": x, "y": y})()})()


def _run() -> None:
    pts = [_Pt(0, 0), _Pt(10, 0), _Pt(20, 0), _Pt(30, 0)]
    # 在航点 2 半径内 → 从航点 3 起
    s, rest = trim_poses_by_position(pts, 9.9, 0.2, 0.6)
    assert s == 3 and len(rest) == 2, (s, len(rest))
    # 在路段上（几何兜底，无进度文件）
    s2, rest2 = trim_poses_by_position(pts, 15.0, 0.0, 0.6)
    assert s2 == 2 and len(rest2) == 3, (s2, len(rest2))
    # 末点半径内视为已完成
    s3, rest3 = trim_poses_by_position(pts, 29.9, 0.1, 0.6)
    assert s3 == 0 and rest3 == [], (s3, rest3)
    print("OK trim_poses_by_position")


if __name__ == "__main__":
  _run()