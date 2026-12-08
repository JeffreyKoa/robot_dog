"""续巡航点裁剪（无 ROS 依赖，便于本地桩测）。"""
from __future__ import annotations

import math
from typing import Any


def trim_poses_by_position(
    poses: list[Any],
    px: float,
    py: float,
    radius: float,
) -> tuple[int, list[Any]]:
    """无进度文件时的几何兜底（稳健版，2026-12-01 优化）。

    按「距当前最近的航点」判断，而非旧版的两条脆弱规则：
    - 最近航点已在到达半径内 → 视为已访问，从下一航点续走；
    - 否则从最近航点续走（最坏多走一小段，不会跳错点）。

    旧版问题：
    ① `max(within)+1` 在折返/环线航线上会把「中间未访问」的航点误跳过；
    ② 「距离首次递减」启发式在非单调路线上可能选错起点。
    本实现保守且确定性，返回 (1-based 起点序号, 裁剪后的航点列表)。
    """
    n = len(poses)
    if n == 0:
        return 0, []
    dists = [
        math.hypot(px - wp.pose.position.x, py - wp.pose.position.y) for wp in poses
    ]
    nearest = min(range(n), key=lambda i: dists[i])
    start = nearest + 1 if dists[nearest] <= radius else nearest
    if start >= n:
        return 0, []
    return start + 1, poses[start:]