#!/usr/bin/env python3
"""离线分析 pull_patrol_bundle 目录：轨迹 + patrol 日志统计。"""
from __future__ import annotations

import argparse
import csv
import math
import re
from pathlib import Path


def load_waypoints(yaml_path: Path) -> list[tuple[float, float]]:
    if not yaml_path.is_file():
        return []
    pts: list[tuple[float, float]] = []
    x = y = None
    for line in yaml_path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.strip()
        if s.startswith("- x:") or s.startswith("x:"):
            x = float(s.split(":", 1)[1].strip())
        elif s.startswith("y:"):
            y = float(s.split(":", 1)[1].strip())
            if x is not None:
                pts.append((x, y))
                x = None
    return pts


def analyze_traj(csv_path: Path, home: tuple[float, float] | None) -> dict:
    if not csv_path.is_file():
        return {"error": "no traj"}
    rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
    if not rows:
        return {"error": "empty traj"}
    dist = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1])
    path = 0.0
    prev = (float(rows[0]["x"]), float(rows[0]["y"]))
    near_home = 0
    home_r = 0.8
    h = home or prev
    xs, ys = [], []
    for r in rows:
        x, y = float(r["x"]), float(r["y"])
        xs.append(x)
        ys.append(y)
        path += dist(prev, (x, y))
        prev = (x, y)
        if dist((x, y), h) < home_r:
            near_home += 1
    n = len(rows)
    t0, t1 = float(rows[0]["t"]), float(rows[-1]["t"])
    return {
        "samples": n,
        "duration_s": round(t1 - t0, 1),
        "x_min": round(min(xs), 3),
        "x_max": round(max(xs), 3),
        "y_min": round(min(ys), 3),
        "y_max": round(max(ys), 3),
        "path_m": round(path, 2),
        "start_xy": (round(float(rows[0]["x"]), 3), round(float(rows[0]["y"]), 3)),
        "end_xy": (round(float(rows[-1]["x"]), 3), round(float(rows[-1]["y"]), 3)),
        "near_home_pct": round(100 * near_home / n),
        "band_x_lt_5_5": sum(1 for x in xs if x < 5.5),
        "band_x_5_5_9_5": sum(1 for x in xs if 5.5 <= x < 9.5),
        "band_x_ge_9_5": sum(1 for x in xs if x >= 9.5),
    }


def analyze_log(log_path: Path) -> dict:
    if not log_path.is_file():
        return {"error": "no log"}
    text = log_path.read_text(encoding="utf-8", errors="replace")
    lines = text.splitlines()
    cmd = [l for l in lines if "cmd_vel in=" in l]
    latch1 = sum(1 for l in cmd if "latch=1" in l)
    latch1_zero = 0
    for l in cmd:
        if "latch=1" not in l:
            continue
        m = re.search(r"out=\(([0-9.]+),", l)
        if m and float(m.group(1)) < 0.001:
            latch1_zero += 1
    events = {
        "relocalization_success": len(re.findall(r"relocalization success", text)),
        "failed_progress": len(re.findall(r"Failed to make progress", text)),
        "backup_ok": len(re.findall(r"backup completed successfully", text)),
        "goal_succeeded": len(re.findall(r"Goal succeeded", text)),
        "goal_failed": len(re.findall(r"Goal failed", text)),
        "wp_done": len(re.findall(r"航点 [0-9]+(?:/[0-9]+)? 完成", text)),
        "wp_abort": len(re.findall(r"航点 [0-9]+/[0-9]+ 未完成", text)),
        "return_home": len(re.findall(r"下发返回出发点", text)),
        "round_done": len(re.findall(r"本轮巡检及归位完成", text)),
        "latch_engaged": len(re.findall(r"latch ENGAGED", text)),
        "latch_released": len(re.findall(r"latch RELEASED", text)),
    }
    nav_goals = re.findall(
        r"Begin navigating from current location through \d+ poses to \(([0-9.]+), ([0-9.-]+)\)",
        text,
    )
    return {
        "log_lines": len(lines),
        "log_bytes": log_path.stat().st_size,
        "cmd_vel_samples": len(cmd),
        "latch1_pct": round(100 * latch1 / max(1, len(cmd))),
        "latch1_zero_linear": latch1_zero,
        "events": events,
        "nav_goals": nav_goals[-5:],
    }


def markdown_report(bundle: Path, traj: dict, log: dict, wps: list) -> str:
    wp_lines = "\n".join(f"| {i+1} | {p[0]} | {p[1]} |" for i, p in enumerate(wps))
    ev = log.get("events", {})
    goals = log.get("nav_goals", [])
    goal_txt = "\n".join(f"- ({a}, {b})" for a, b in goals) if goals else "- (日志中无 Begin navigating)"

    return f"""# 巡航数据包离线分析

**目录**: `{bundle.as_posix()}`

## 航点（patrol yaml）

| # | x | y |
|---:|---:|---:|
{wp_lines if wp_lines else "| — | — | — |"}

## 轨迹 `d1_traj.csv`

| 指标 | 值 |
|---|---|
| 采样 / 时长 | {traj.get('samples')} / {traj.get('duration_s')} s |
| x 范围 | {traj.get('x_min')} ~ {traj.get('x_max')} |
| y 范围 | {traj.get('y_min')} ~ {traj.get('y_max')} |
| 路程积分 | {traj.get('path_m')} m |
| 起 / 末 | {traj.get('start_xy')} → {traj.get('end_xy')} |
| 距 home&lt;0.8m 占比 | {traj.get('near_home_pct')}% |
| x 分段 &lt;5.5 / 5.5~9.5 / ≥9.5 | {traj.get('band_x_lt_5_5')} / {traj.get('band_x_5_5_9_5')} / {traj.get('band_x_ge_9_5')} |

## 日志 `d1_console_patrol.log`

| 指标 | 值 |
|---|---|
| 体积 | {log.get('log_bytes')} B / {log.get('log_lines')} 行 |
| cmd_vel 采样 | {log.get('cmd_vel_samples')} |
| latch=1 占比 | {log.get('latch1_pct')}%（其中线速度置 0: {log.get('latch1_zero_linear')} 次） |

### 事件计数

| 事件 | 次数 |
|---|---|
| relocalization success | {ev.get('relocalization_success', 0)} |
| Failed to make progress | {ev.get('failed_progress', 0)} |
| backup completed | {ev.get('backup_ok', 0)} |
| Goal succeeded | {ev.get('goal_succeeded', 0)} |
| Goal failed | {ev.get('goal_failed', 0)} |
| 航点完成 | {ev.get('wp_done', 0)} |
| 航点未完成中断 | {ev.get('wp_abort', 0)} |
| 下发归位 | {ev.get('return_home', 0)} |
| 本轮巡检及归位完成 | {ev.get('round_done', 0)} |
| latch ENGAGED / RELEASED | {ev.get('latch_engaged', 0)} / {ev.get('latch_released', 0)} |

### 最近 Navigate 目标（日志）

{goal_txt}
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("bundle_dir", type=Path, help="pull_patrol_bundle 输出目录")
    ap.add_argument("--write-md", type=Path, help="写入 Markdown 报告路径")
    args = ap.parse_args()
    d = args.bundle_dir
    yaml_files = list(d.glob("patrol_*.yaml"))
    wps = load_waypoints(yaml_files[0]) if yaml_files else []
    home = None
    home_files = list(d.glob("home_*.yaml"))
    if home_files:
        for line in home_files[0].read_text(encoding="utf-8", errors="replace").splitlines():
            if line.strip().startswith("x:"):
                hx = float(line.split(":", 1)[1].strip())
            if line.strip().startswith("y:"):
                hy = float(line.split(":", 1)[1].strip())
                home = (hx, hy)
                break

    traj = analyze_traj(d / "d1_traj.csv", home)
    log = analyze_log(d / "d1_console_patrol.log")
    md = markdown_report(d, traj, log, wps)
    print(md)
    out_json = d / "analysis_summary.json"
    import json

    out_json.write_text(
        json.dumps({"traj": traj, "log": log, "waypoints": wps}, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    if args.write_md:
        args.write_md.parent.mkdir(parents=True, exist_ok=True)
        args.write_md.write_text(md, encoding="utf-8")
        print(f"wrote {args.write_md}")
    print(f"wrote {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())