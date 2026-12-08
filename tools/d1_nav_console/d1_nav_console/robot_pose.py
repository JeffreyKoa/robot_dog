"""解析狗上 tf2_echo map base_link 输出为 map 坐标位姿。"""
from __future__ import annotations

import math
import re


def parse_trajectory_csv(text: str, max_points: int = 3000) -> dict:
    """解析 /tmp/d1_traj.csv (t,x,y,yaw) 并计算累计里程、历时与速度。"""
    raw_pts: list[tuple[float, float, float, float]] = []
    for line in (text or "").splitlines():
        s = line.strip()
        if not s or s.startswith("t,"):
            continue
        parts = s.split(",")
        if len(parts) < 4:
            continue
        try:
            t = float(parts[0])
            x = float(parts[1])
            y = float(parts[2])
            yaw = float(parts[3])
        except ValueError:
            continue
        if not (
            math.isfinite(t)
            and math.isfinite(x)
            and math.isfinite(y)
            and math.isfinite(yaw)
        ):
            continue
        raw_pts.append((t, x, y, yaw))

    raw_count = len(raw_pts)
    if raw_count == 0:
        return {
            "ok": False,
            "reason": "empty",
            "detail": "轨迹文件为空",
            "raw_count": 0,
            "count": 0,
            "total_dist_m": 0.0,
            "duration_s": 0.0,
            "speed_mps": 0.0,
            "start": None,
            "latest": None,
            "points": [],
        }

    total_dist = 0.0
    speeds: list[float] = [0.0] * raw_count
    for i in range(1, raw_count):
        t0, x0, y0, _ = raw_pts[i - 1]
        t1, x1, y1, _ = raw_pts[i]
        seg = math.hypot(x1 - x0, y1 - y0)
        total_dist += seg
        # 用约 ~1s 窗口计算瞬时速率，减轻 2Hz 采样抖动
        j = max(0, i - 2)
        dt = t1 - raw_pts[j][0]
        if dt > 0.05:
            win_d = sum(
                math.hypot(raw_pts[k][1] - raw_pts[k - 1][1], raw_pts[k][2] - raw_pts[k - 1][2])
                for k in range(j + 1, i + 1)
            )
            speeds[i] = min(win_d / dt, 4.0)
        elif t1 - t0 > 0.05:
            speeds[i] = min(seg / (t1 - t0), 4.0)

    duration_s = max(0.0, raw_pts[-1][0] - raw_pts[0][0]) if raw_count >= 2 else 0.0
    last_speed = speeds[-1]

    cap = max(2, int(max_points))
    if raw_count > cap:
        step = (raw_count - 1) / (cap - 1)
        indices = sorted({round(i * step) for i in range(cap - 1)} | {raw_count - 1})
    else:
        indices = list(range(raw_count))

    compact = [
        [
            round(raw_pts[idx][0], 2),
            round(raw_pts[idx][1], 4),
            round(raw_pts[idx][2], 4),
            round(raw_pts[idx][3], 4),
            round(speeds[idx], 3),
        ]
        for idx in indices
    ]

    s0 = raw_pts[0]
    s1 = raw_pts[-1]
    return {
        "ok": True,
        "raw_count": raw_count,
        "count": len(compact),
        "total_dist_m": round(total_dist, 2),
        "duration_s": round(duration_s, 1),
        "speed_mps": round(last_speed, 2),
        "start": {"t": round(s0[0], 2), "x": round(s0[1], 3), "y": round(s0[2], 3), "yaw": round(s0[3], 4)},
        "latest": {"t": round(s1[0], 2), "x": round(s1[1], 3), "y": round(s1[2], 3), "yaw": round(s1[3], 4)},
        "points": compact,
    }


def parse_tf2_echo(output: str) -> dict:
    text = output or ""
    if "frame does not exist" in text and "Translation:" not in text:
        return {"ok": False, "reason": "no_map_tf", "detail": "尚无 map→base_link（需重定位/巡检栈）"}
    trans = re.search(
        r"Translation:\s*\[([-\d.eE+]+),\s*([-\d.eE+]+)",
        text,
    )
    if not trans:
        return {"ok": False, "reason": "no_tf", "detail": "未收到位姿"}
    x = float(trans.group(1))
    y = float(trans.group(2))
    yaw = 0.0
    rpy_deg = re.search(
        r"Rotation:\s*in RPY \(degree\)\s*\[([^\]]+)\]",
        text,
    )
    if rpy_deg:
        parts = [float(v.strip()) for v in rpy_deg.group(1).split(",")]
        if len(parts) >= 3:
            yaw = math.radians(parts[2])
    return {"ok": True, "frame_id": "map", "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 4)}