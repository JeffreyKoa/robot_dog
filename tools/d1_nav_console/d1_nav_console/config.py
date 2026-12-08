"""加载 server.yaml / robots.yaml。"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def _load_yaml(name: str) -> dict[str, Any]:
    path = CONFIG_DIR / name
    if not path.is_file():
        return {}
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def load_server_config() -> dict[str, Any]:
    cfg = _load_yaml("server.example.yaml")
    user = _load_yaml("server.yaml")
    cfg.update(user)
    cfg.setdefault("listen_host", "0.0.0.0")
    cfg.setdefault("listen_port", 8090)
    return cfg


def load_robot_tokens() -> dict[str, dict[str, Any]]:
    data = _load_yaml("robots.yaml") or _load_yaml("robots.example.yaml")
    out: dict[str, dict[str, Any]] = {}
    for item in data.get("robots", []):
        rid = item.get("id")
        if rid:
            out[rid] = item
    return out