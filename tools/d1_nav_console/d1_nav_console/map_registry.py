"""控制台地图目录 JSON（data/maps/{robot_id}/registry.json）。

JSON 只负责“展示/选择/记录”，狗上文件才是事实来源；
真正的文件状态通过 map_library.LIST_MAPS 同步进来（merge_sync）。
"""
from __future__ import annotations

import asyncio
import json
import time
from pathlib import Path
from typing import Any

from d1_nav_console import map_store

SCHEMA = 1
_ROOT = map_store.CACHE_ROOT
_LOCKS: dict[str, asyncio.Lock] = {}

_FILE_KEYS = ("yaml", "pgm", "bin", "ply", "waypoints", "home")


def lock_for(robot_id: str) -> asyncio.Lock:
    """每个机器人一把锁，串行化 sync / delete / active 的 JSON 写入。"""
    lock = _LOCKS.get(robot_id)
    if lock is None:
        lock = asyncio.Lock()
        _LOCKS[robot_id] = lock
    return lock


def _path(robot_id: str) -> Path:
    return _ROOT / robot_id / "registry.json"


def _empty_files() -> dict[str, dict[str, Any]]:
    files: dict[str, dict[str, Any]] = {
        key: {"exists": False, "bytes": 0, "mtime": 0.0} for key in _FILE_KEYS
    }
    files["waypoints"]["count"] = 0
    files["home"]["matches_bin"] = None
    return files


def _empty(robot_id: str) -> dict[str, Any]:
    now = time.time()
    return {
        "schema": SCHEMA,
        "robot_id": robot_id,
        "active_map": "",
        "created_at": now,
        "updated_at": now,
        "last_sync_at": 0.0,
        "last_sync_ok": False,
        "last_sync_error": "",
        "last_running_map": "",
        "last_running": [],
        "disk": {"free_bytes": 0, "total_bytes": 0},
        "maps": [],
    }


def _cache_flags(robot_id: str, site: str) -> dict[str, bool]:
    d = map_store.robot_map_dir(robot_id, site)
    return {
        "meta": (d / "map.yaml").is_file(),
        "pgm": (d / "map.pgm").is_file(),
        "waypoints": (d / "waypoints.yaml").is_file(),
    }


def _seed_from_cache(robot_id: str) -> dict[str, Any]:
    data = _empty(robot_id)
    for cached in map_store.list_cached_maps(robot_id):
        site = str(cached.get("site") or "")
        if not site:
            continue
        entry = {
            "site": site,
            "available": None,  # 尚未同步狗端，未知
            "missing_since": None,
            "first_seen_at": float(cached.get("updated_at") or time.time()),
            "last_seen_at": 0.0,
            "last_synced_at": 0.0,
            "in_use": False,
            "cache": cached.get("cache") or _cache_flags(robot_id, site),
            "files": _empty_files(),
            "resolution": cached.get("resolution"),
            "origin": cached.get("origin"),
            "image": cached.get("image"),
            "waypoint_count": int(cached.get("waypoint_count") or 0),
            "backup_count": 0,
            "backup_bytes": 0,
            "waypoints_stale": False,
            "complete": False,
            "ready": False,
            "updated_at": float(cached.get("updated_at") or 0.0),
        }
        data["maps"].append(entry)
    return data


def load(robot_id: str) -> dict[str, Any]:
    """读 registry；不存在则从控制台缓存播种，损坏则重建。"""
    path = _path(robot_id)
    if path.is_file():
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("registry 不是 JSON 对象")
            data.setdefault("schema", SCHEMA)
            data.setdefault("robot_id", robot_id)
            data.setdefault("active_map", "")
            data.setdefault("last_sync_at", 0.0)
            data.setdefault("last_sync_ok", False)
            data.setdefault("last_sync_error", "")
            data.setdefault("last_running_map", "")
            data.setdefault("last_running", [])
            data.setdefault("disk", {"free_bytes": 0, "total_bytes": 0})
            data.setdefault("maps", [])
            if not isinstance(data["maps"], list):
                data["maps"] = []
            return data
        except (OSError, ValueError) as exc:
            data = _seed_from_cache(robot_id)
            data["last_sync_error"] = f"registry.json 损坏，已按缓存重建: {exc}"
            save(robot_id, data)
            return data
    data = _seed_from_cache(robot_id)
    save(robot_id, data)
    return data


def save(robot_id: str, data: dict[str, Any]) -> None:
    path = _path(robot_id)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def _sort_maps(maps: list[dict[str, Any]]) -> list[dict[str, Any]]:
    return sorted(
        maps,
        key=lambda m: (
            0 if m.get("in_use") else 1,
            0 if m.get("available") is not False else 1,
            -float(m.get("updated_at") or 0.0),
            str(m.get("site") or ""),
        ),
    )


def merge_sync(
    robot_id: str,
    listing: dict[str, Any],
    cache_maps: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """把狗上探针结果合并进 registry；狗上消失的条目不删，标记 available=false。"""
    data = load(robot_id)
    now = time.time()
    cache_by_site = {
        str(c.get("site") or ""): c for c in (cache_maps or []) if c.get("site")
    }
    old = {
        str(m.get("site")): m
        for m in data.get("maps", [])
        if isinstance(m, dict) and m.get("site")
    }
    seen: set[str] = set()

    for raw in listing.get("maps") or []:
        if not isinstance(raw, dict):
            continue
        site = str(raw.get("site") or "")
        if not site:
            continue
        seen.add(site)
        entry = old.get(site)
        if entry is None:
            entry = {
                "site": site,
                "first_seen_at": now,
                "missing_since": None,
                "last_seen_at": 0.0,
                "last_synced_at": 0.0,
            }
        entry.update({
            "available": True,
            "missing_since": None,
            "last_seen_at": now,
            "last_synced_at": now,
            "in_use": bool(raw.get("in_use")),
            "files": raw.get("files") or _empty_files(),
            "resolution": raw.get("resolution"),
            "origin": raw.get("origin"),
            "image": raw.get("image"),
            "waypoint_count": int(raw.get("waypoint_count") or 0),
            "backup_count": int(raw.get("backup_count") or 0),
            "backup_bytes": int(raw.get("backup_bytes") or 0),
            "waypoints_stale": bool(raw.get("waypoints_stale")),
            "complete": bool(raw.get("complete")),
            "ready": bool(raw.get("ready")),
            "updated_at": float(raw.get("updated_at") or 0.0),
        })
        cached = cache_by_site.get(site)
        entry["cache"] = cached.get("cache") if cached else _cache_flags(robot_id, site)
        old[site] = entry

    for site, entry in old.items():
        if site in seen:
            continue
        entry["available"] = False
        entry["in_use"] = False
        entry["missing_since"] = entry.get("missing_since") or now
        cached = cache_by_site.get(site)
        entry["cache"] = cached.get("cache") if cached else _cache_flags(robot_id, site)

    data["maps"] = _sort_maps(list(old.values()))
    data["last_sync_at"] = now
    data["last_sync_ok"] = True
    data["last_sync_error"] = ""
    data["last_running_map"] = str(listing.get("running_map") or "")
    data["last_running"] = listing.get("running") or []
    data["disk"] = listing.get("disk") or {"free_bytes": 0, "total_bytes": 0}
    data["updated_at"] = now
    save(robot_id, data)
    return data


def set_active(robot_id: str, site: str) -> dict[str, Any]:
    data = load(robot_id)
    data["active_map"] = site
    data["updated_at"] = time.time()
    save(robot_id, data)
    return data


def remove(robot_id: str, site: str) -> bool:
    """删除 registry 条目；若删的是当前地图，同时清空 active_map。"""
    data = load(robot_id)
    before = len(data.get("maps", []))
    data["maps"] = [m for m in data.get("maps", []) if m.get("site") != site]
    removed = len(data["maps"]) != before
    active_cleared = data.get("active_map") == site
    if active_cleared:
        data["active_map"] = ""
    if removed or active_cleared:
        data["updated_at"] = time.time()
        save(robot_id, data)
    return removed


def update_cache(robot_id: str, site: str) -> dict[str, Any] | None:
    """回传/修图/重转后刷新该图的控制台缓存标记。"""
    data = load(robot_id)
    for entry in data.get("maps", []):
        if entry.get("site") == site:
            entry["cache"] = _cache_flags(robot_id, site)
            data["updated_at"] = time.time()
            save(robot_id, data)
            return entry
    return None
