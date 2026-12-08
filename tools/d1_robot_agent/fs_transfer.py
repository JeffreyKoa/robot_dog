"""Agent 侧文件拉取/推送。"""
from __future__ import annotations

import base64
import os
from pathlib import Path


def read_file_b64(path: str, max_bytes: int = 5_000_000) -> tuple[str, int]:
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(path)
    size = p.stat().st_size
    if size > max_bytes:
        raise OSError(f"file too large: {size} > {max_bytes}")
    return base64.b64encode(p.read_bytes()).decode("ascii"), size


def write_file_b64(path: str, data_b64: str, mode: int = 0o664) -> None:
    parent = Path(path).parent
    parent.mkdir(parents=True, exist_ok=True)
    raw = base64.b64decode(data_b64)
    Path(path).write_bytes(raw)
    try:
        os.chmod(path, mode)
    except OSError:
        pass