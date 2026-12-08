"""加载 config/cameras.yaml（按站点绑定球机）。"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

from d1_nav_console.config import CONFIG_DIR

_EXAMPLE = "cameras.example.yaml"
_USER = "cameras.yaml"


def _load_cameras_file() -> dict[str, Any]:
    user_path = CONFIG_DIR / _USER
    if user_path.is_file():
        with open(user_path, encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    ex_path = CONFIG_DIR / _EXAMPLE
    if ex_path.is_file():
        with open(ex_path, encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    return {}


def load_cameras_config() -> dict[str, Any]:
    return _load_cameras_file()


def ffmpeg_bin() -> str:
    cfg = load_cameras_config()
    return str(cfg.get("ffmpeg_bin") or "ffmpeg")


def camera_for_site(site: str) -> dict[str, Any] | None:
    site = site.strip()
    for item in load_cameras_config().get("cameras") or []:
        if str(item.get("site", "")).strip() == site:
            return dict(item)
    return None


def list_camera_sites() -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for item in load_cameras_config().get("cameras") or []:
        site = str(item.get("site", "")).strip()
        if not site:
            continue
        out.append(
            {
                "site": site,
                "name": item.get("name") or site,
                "host": item.get("host"),
                "ptz_enabled": bool(item.get("ptz_enabled")),
            }
        )
    return out