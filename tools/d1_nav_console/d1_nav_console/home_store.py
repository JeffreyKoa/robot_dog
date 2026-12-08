"""每个机器人/站点的本次出发点持久化。"""
from __future__ import annotations

import json
import time
from pathlib import Path

_DATA_DIR = Path(__file__).resolve().parents[1] / "data" / "homes"


def _path(robot_id: str, site: str) -> Path:
    return _DATA_DIR / f"{robot_id}_{site}.json"


def save_home(robot_id: str, site: str, pose: dict) -> dict:
    home = {
        "robot_id": robot_id,
        "site": site,
        "x": float(pose["x"]),
        "y": float(pose["y"]),
        "yaw": float(pose.get("yaw", 0.0)),
        "recorded_at": time.time(),
    }
    path = _path(robot_id, site)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(home, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)
    return home


def load_home(robot_id: str, site: str) -> dict | None:
    path = _path(robot_id, site)
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def clear_home(robot_id: str, site: str) -> None:
    try:
        _path(robot_id, site).unlink()
    except FileNotFoundError:
        pass
