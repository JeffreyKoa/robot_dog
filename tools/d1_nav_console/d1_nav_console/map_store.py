"""地图缓存与 PGM 预览。"""
from __future__ import annotations

import io
import re
import shutil
from pathlib import Path
from typing import Any

import yaml

try:
    from PIL import Image
except ImportError:
    Image = None  # type: ignore

CACHE_ROOT = Path(__file__).resolve().parents[1] / "data" / "maps"
_SITE_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


def robot_map_dir(robot_id: str, site: str) -> Path:
    d = CACHE_ROOT / robot_id / site
    d.mkdir(parents=True, exist_ok=True)
    return d


def clear_site_cache(robot_id: str, site: str) -> None:
    """回传前清空该站点本地缓存（map.yaml/map.pgm/map.pgm.orig/waypoints.yaml）。

    2026-11-30 现场：断网期间拉取失败/未转栅格就拉取，页面静默展示旧图，
    用户误以为"新图没回传"。清空后若拉取失败，缓存为空 → 预览 404 显式无图，
    而不是新旧混杂或静默旧图；同时清理遗留 map.pgm.orig 防止新图误还原旧图。
    """
    d = robot_map_dir(robot_id, site)
    for name in ("map.yaml", "map.pgm", "map.pgm.orig", "map.pgm.tmp", "waypoints.yaml"):
        try:
            (d / name).unlink()
        except FileNotFoundError:
            pass


def remove_site_cache(robot_id: str, site: str) -> bool:
    """删除该站点整个缓存目录（地图/航点/修图备份）。"""
    if not _SITE_RE.match(site):
        return False
    d = CACHE_ROOT / robot_id / site
    if not d.is_dir():
        return False
    shutil.rmtree(d, ignore_errors=True)
    return not d.exists()


def list_cached_maps(robot_id: str) -> list[dict[str, Any]]:
    """扫描控制台缓存目录，供 registry 播种/离线兜底展示。"""
    root = CACHE_ROOT / robot_id
    if not root.is_dir():
        return []
    out: list[dict[str, Any]] = []
    for d in sorted(root.iterdir()):
        if not d.is_dir() or not _SITE_RE.match(d.name):
            continue
        yaml_p = d / "map.yaml"
        pgm_p = d / "map.pgm"
        wp_p = d / "waypoints.yaml"
        if not (yaml_p.is_file() or pgm_p.is_file() or wp_p.is_file()):
            continue  # 空目录（例如历史站点已清缓存）不进入地图目录
        meta: dict[str, Any] = {}
        if yaml_p.is_file():
            try:
                meta = yaml.safe_load(yaml_p.read_text(encoding="utf-8")) or {}
            except (OSError, yaml.YAMLError):
                meta = {}
        waypoint_count = 0
        if wp_p.is_file():
            try:
                wp = yaml.safe_load(wp_p.read_text(encoding="utf-8")) or {}
                poses = wp.get("poses") if isinstance(wp, dict) else None
                waypoint_count = len(poses) if isinstance(poses, list) else 0
            except (OSError, yaml.YAMLError):
                waypoint_count = 0
        mtimes: list[float] = []
        for p in (yaml_p, pgm_p, wp_p):
            try:
                mtimes.append(p.stat().st_mtime)
            except OSError:
                pass
        out.append({
            "site": d.name,
            "cache": {
                "meta": yaml_p.is_file(),
                "pgm": pgm_p.is_file(),
                "waypoints": wp_p.is_file(),
            },
            "resolution": meta.get("resolution"),
            "origin": meta.get("origin"),
            "image": meta.get("image"),
            "waypoint_count": waypoint_count,
            "updated_at": max(mtimes) if mtimes else 0.0,
        })
    return out


def save_meta(robot_id: str, site: str, yaml_text: str) -> dict[str, Any]:
    d = robot_map_dir(robot_id, site)
    (d / "map.yaml").write_text(yaml_text, encoding="utf-8")
    meta = yaml.safe_load(yaml_text) or {}
    return meta


def save_pgm_bytes(robot_id: str, site: str, data: bytes) -> None:
    d = robot_map_dir(robot_id, site)
    (d / "map.pgm").write_bytes(data)


def load_meta(robot_id: str, site: str) -> dict[str, Any]:
    p = robot_map_dir(robot_id, site) / "map.yaml"
    if not p.is_file():
        return {}
    with open(p, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def pgm_to_png_bytes(robot_id: str, site: str) -> bytes | None:
    pgm_path = robot_map_dir(robot_id, site) / "map.pgm"
    if not pgm_path.is_file() or Image is None:
        return None
    meta = load_meta(robot_id, site)
    negate = int(meta.get("negate", 0))
    occupied = float(meta.get("occupied_thresh", 0.65))
    free = float(meta.get("free_thresh", 0.25))
    with open(pgm_path, "rb") as f:
        line = f.readline()
        if not line.startswith(b"P5") and not line.startswith(b"P2"):
            return None
        # skip comments
        while True:
            line = f.readline()
            if not line.startswith(b"#"):
                break
        w, h = map(int, line.split())
        maxval = int(f.readline().strip())
        raw = f.read()
    if len(raw) < w * h:
        return None
    img = Image.new("L", (w, h))
    px = img.load()
    for y in range(h):
        for x in range(w):
            v = raw[y * w + x]
            # ROS map_server 约定（negate=0）：暗像素=占据，p=(maxval-v)/maxval；
            # negate=1 时取反。修复前误用 v/maxval，导致 2D/3D 地图反相
            # （可行区域 96% 被当成墙，3D 拉成整块平板）。
            occ = v / maxval if negate else (maxval - v) / maxval
            if occ > occupied:
                c = 0
            elif occ < free:
                c = 255
            else:
                c = 127
            px[x, y] = c
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def pgm_to_png_bytes_raw(robot_id: str, site: str) -> bytes | None:
    """原始灰度直出(不阈值化):按 PGM 像素值原样输出灰阶,
    供 2D「原图」显示模式查看建图扫描原貌与噪点分布。"""
    pgm_path = robot_map_dir(robot_id, site) / "map.pgm"
    if not pgm_path.is_file() or Image is None:
        return None
    with open(pgm_path, "rb") as f:
        line = f.readline()
        if not line.startswith(b"P5") and not line.startswith(b"P2"):
            return None
        while True:
            line = f.readline()
            if not line.startswith(b"#"):
                break
        w, h = map(int, line.split())
        maxval = int(f.readline().strip())
        raw = f.read()
    if len(raw) < w * h:
        return None
    img = Image.new("L", (w, h))
    px = img.load()
    for y in range(h):
        for x in range(w):
            px[x, y] = raw[y * w + x]
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def pgm_bytes_to_png(data: bytes) -> bytes | None:
    """任意 P5 PGM 转 PNG（建图 live 预览等）。"""
    if Image is None or len(data) < 10:
        return None
    i = 0
    if not data.startswith(b"P5"):
        return None
    i = data.index(b"\n", 2) + 1
    while data[i : i + 1] == b"#":
        i = data.index(b"\n", i) + 1
    dims_end = data.index(b"\n", i)
    w, h = map(int, data[i:dims_end].split())
    i = dims_end + 1
    maxval_end = data.index(b"\n", i)
    maxval = int(data[i:maxval_end].strip())
    i = maxval_end + 1
    raw = data[i : i + w * h]
    if len(raw) < w * h:
        return None
    img = Image.new("L", (w, h))
    px = img.load()
    for y in range(h):
        for x in range(w):
            px[x, y] = raw[y * w + x]
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def waypoints_path_on_robot(site: str) -> str:
    stem = site.replace(".yaml", "").replace(".bin", "")
    return f"/home/robot/maps/patrol_{stem}.yaml"


def robot_map_yaml_path(site: str) -> str:
    stem = site.replace(".yaml", "").replace(".bin", "")
    return f"/home/robot/maps/{stem}.yaml"


def robot_map_pgm_path(site: str) -> str:
    stem = site.replace(".yaml", "").replace(".bin", "")
    return f"/home/robot/maps/{stem}.pgm"


def waypoints_local_path(robot_id: str, site: str) -> Path:
    return robot_map_dir(robot_id, site) / "waypoints.yaml"


def default_waypoints() -> dict[str, Any]:
    return {
        "loop": True,
        "frame_id": "map",
        "waypoint_pause_duration_sec": 3.0,
        "poses": [],
    }


def load_waypoints(robot_id: str, site: str) -> dict[str, Any]:
    p = waypoints_local_path(robot_id, site)
    if not p.is_file():
        return default_waypoints()
    with open(p, encoding="utf-8") as f:
        data = yaml.safe_load(f) or default_waypoints()
    if "poses" not in data:
        data["poses"] = []
    return data


def save_waypoints(robot_id: str, site: str, data: dict[str, Any]) -> str:
    d = robot_map_dir(robot_id, site)
    text = yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
    (d / "waypoints.yaml").write_text(text, encoding="utf-8")
    return text


def _parse_pgm_p5(raw_bytes: bytes) -> tuple[int, int, int, int]:
    """解析二进制 P5 PGM 头，返回 (width, height, maxval, payload_offset)。"""
    if not raw_bytes.startswith(b"P5"):
        raise ValueError("仅支持二进制 P5 格式 PGM")
    pos = raw_bytes.index(b"\n") + 1
    while raw_bytes[pos : pos + 1] == b"#":
        pos = raw_bytes.index(b"\n", pos) + 1
    dims_end = raw_bytes.index(b"\n", pos)
    parts = raw_bytes[pos:dims_end].split()
    if len(parts) < 2:
        raise ValueError("PGM 尺寸头无效")
    w, h = int(parts[0]), int(parts[1])
    pos = dims_end + 1
    while raw_bytes[pos : pos + 1] == b"#":
        pos = raw_bytes.index(b"\n", pos) + 1
    max_end = raw_bytes.index(b"\n", pos)
    maxval = int(raw_bytes[pos:max_end].strip())
    offset = max_end + 1
    if len(raw_bytes) < offset + w * h:
        raise ValueError(f"PGM 像素长度不足: {len(raw_bytes) - offset} < {w * h}")
    return w, h, maxval, offset


def render_pgm_strokes(
    robot_id: str, site: str, strokes: list[dict[str, Any]]
) -> tuple[bytes, bytes, dict[str, Any]]:
    """在内存渲染 2D 修图笔触，返回 (orig_bytes, new_bytes, info)，不落盘。"""
    d = robot_map_dir(robot_id, site)
    pgm_path = d / "map.pgm"
    if not pgm_path.is_file():
        raise FileNotFoundError("本地暂无地图缓存，请先回传地图")
    raw = pgm_path.read_bytes()
    w, h, maxval, offset = _parse_pgm_p5(raw)

    buf = bytearray(raw[offset : offset + w * h])
    val_map = {"free": 254, "occ": 0, "unk": 205}
    changed = 0

    def paint_disk(cx: int, cy: int, rad: int, val: int) -> None:
        nonlocal changed
        r2 = rad * rad
        y0 = max(0, cy - rad)
        y1 = min(h - 1, cy + rad)
        x0 = max(0, cx - rad)
        x1 = min(w - 1, cx + rad)
        for py in range(y0, y1 + 1):
            dy = py - cy
            row = py * w
            for px in range(x0, x1 + 1):
                dx = px - cx
                if dx * dx + dy * dy <= r2:
                    idx = row + px
                    if buf[idx] != val:
                        buf[idx] = val
                        changed += 1

    for st in strokes:
        mode = str(st.get("mode", "free"))
        if mode not in val_map:
            continue
        val = val_map[mode]
        rad = max(0, min(40, int(st.get("radius_px", 3))))
        pts = st.get("points") or []
        if not pts:
            continue
        prev = None
        for pt in pts:
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                continue
            cx = float(pt[0])
            cy = float(pt[1])
            if prev is None:
                paint_disk(round(cx), round(cy), rad, val)
            else:
                x0, y0 = prev
                dist = max(abs(cx - x0), abs(cy - y0))
                steps = max(1, int(dist * 1.5))
                for s in range(1, steps + 1):
                    t = s / steps
                    paint_disk(round(x0 + (cx - x0) * t), round(y0 + (cy - y0) * t), rad, val)
            prev = (cx, cy)

    header = f"P5\n{w} {h}\n{maxval}\n".encode("ascii")
    out_bytes = header + bytes(buf)
    info = {
        "width": w,
        "height": h,
        "pixels_changed": changed,
        "pgm_bytes": len(out_bytes),
    }
    return raw, out_bytes, info


def commit_pgm_edit(
    robot_id: str, site: str, orig_bytes: bytes, out_bytes: bytes
) -> bool:
    """原子持久化修图前备份 map.pgm.orig（首次）与最新 map.pgm。"""
    d = robot_map_dir(robot_id, site)
    bak = d / "map.pgm.orig"
    if not bak.is_file():
        bak.write_bytes(orig_bytes)
    tmp = d / "map.pgm.tmp"
    tmp.write_bytes(out_bytes)
    tmp.replace(d / "map.pgm")
    return bak.is_file()


def apply_pgm_strokes(
    robot_id: str, site: str, strokes: list[dict[str, Any]]
) -> dict[str, Any]:
    """将 2D 画笔/橡皮擦笔触直接写入缓存 map.pgm（自动备份原图 map.pgm.orig）。"""
    orig_bytes, out_bytes, info = render_pgm_strokes(robot_id, site, strokes)
    info["has_backup"] = commit_pgm_edit(robot_id, site, orig_bytes, out_bytes)
    return info


def clear_pgm_backup(robot_id: str, site: str) -> None:
    bak = robot_map_dir(robot_id, site) / "map.pgm.orig"
    try:
        bak.unlink()
    except FileNotFoundError:
        pass


def read_pgm_backup(robot_id: str, site: str) -> bytes | None:
    bak = robot_map_dir(robot_id, site) / "map.pgm.orig"
    if not bak.is_file():
        return None
    return bak.read_bytes()


def restore_pgm_backup(robot_id: str, site: str) -> bool:
    raw = read_pgm_backup(robot_id, site)
    if raw is None:
        return False
    save_pgm_bytes(robot_id, site, raw)
    return True
