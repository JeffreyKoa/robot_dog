"""狗上地图资产探针与删除命令（经 Agent 在狗上执行）。

地图以 stem（名字）成套存在：
  /home/robot/maps/<stem>.yaml/.pgm      Nav2 栅格
  /home/robot/maps/odin1/<stem>.bin/.ply Odin 重定位 / 点云
  /home/robot/maps/patrol_<stem>.yaml    巡检航点
  /home/robot/maps/home_<stem>.yaml      出发点 + bin 指纹
"""
from __future__ import annotations

import json
import re
import shlex
from typing import Any

_SITE_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")

# 只读探针：输出 MAPLIST_JSON_BEGIN/END 包裹的 JSON。
# 不要在这里做任何写入；删除走 build_delete_command。
LIST_MAPS = r"""
python3 - <<'PY'
import glob, json, os, re, subprocess

MAPS = "/home/robot/maps"
ODIN = os.path.join(MAPS, "odin1")
SKIP_PREFIX = ("patrol_", "home_")


def stat(path):
    try:
        st = os.stat(path)
        return {"exists": True, "bytes": int(st.st_size), "mtime": float(st.st_mtime)}
    except OSError:
        return {"exists": False, "bytes": 0, "mtime": 0.0}


def load_yaml(path):
    try:
        import yaml
        with open(path, encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    except Exception:
        return {}


stems = set()
for p in glob.glob(os.path.join(MAPS, "*.yaml")):
    name = os.path.basename(p)[:-5]
    if name.startswith(SKIP_PREFIX) or name == "map" or name.endswith("_manifest"):
        continue
    stems.add(name)
for p in glob.glob(os.path.join(ODIN, "*.bin")):
    stems.add(os.path.basename(p)[:-4])

maps = []
for stem in sorted(stems):
    y = stat(os.path.join(MAPS, stem + ".yaml"))
    g = stat(os.path.join(MAPS, stem + ".pgm"))
    b = stat(os.path.join(ODIN, stem + ".bin"))
    pl = stat(os.path.join(ODIN, stem + ".ply"))
    wp = stat(os.path.join(MAPS, "patrol_" + stem + ".yaml"))
    hm = stat(os.path.join(MAPS, "home_" + stem + ".yaml"))
    meta = load_yaml(os.path.join(MAPS, stem + ".yaml")) if y["exists"] else {}
    wdata = load_yaml(os.path.join(MAPS, "patrol_" + stem + ".yaml")) if wp["exists"] else {}
    poses = wdata.get("poses") if isinstance(wdata, dict) else None
    wp_count = len(poses) if isinstance(poses, list) else 0

    home_matches = None
    if hm["exists"] and b["exists"]:
        home = load_yaml(os.path.join(MAPS, "home_" + stem + ".yaml"))
        try:
            size_ok = int(home.get("bin_size", -1)) == b["bytes"]
            mtime_ok = abs(float(home.get("bin_mtime", 0.0)) - b["mtime"]) <= 2.0
            home_matches = bool(size_ok and mtime_ok)
        except Exception:
            home_matches = False

    waypoints_stale = bool(wp["exists"] and b["exists"] and wp["mtime"] + 1.0 < b["mtime"])

    backups = 0
    backup_bytes = 0
    for pat in (
        os.path.join(ODIN, stem + ".bin.bak-*"),
        os.path.join(MAPS, stem + ".pgm.bak*"),
        os.path.join(MAPS, stem + ".yaml.bak*"),
    ):
        for p in glob.glob(pat):
            s = stat(p)
            if s["exists"]:
                backups += 1
                backup_bytes += s["bytes"]

    maps.append({
        "site": stem,
        "yaml": y,
        "pgm": g,
        "bin": b,
        "ply": pl,
        "waypoints": dict(wp, count=wp_count),
        "home": dict(hm, matches_bin=home_matches),
        "resolution": meta.get("resolution"),
        "origin": meta.get("origin"),
        "image": meta.get("image"),
        "backup_count": backups,
        "backup_bytes": backup_bytes,
        "waypoints_stale": waypoints_stale,
    })

running = []
seen = set()
for pat, phase in (
    ("d1_mapping.launch.py", "mapping"),
    ("d1_nav.launch.py", "nav"),
    ("d1_patrol.launch.py", "patrol"),
):
    try:
        out = subprocess.run(
            ["pgrep", "-af", pat], capture_output=True, text=True, timeout=5
        ).stdout
    except Exception:
        out = ""
    for line in out.splitlines():
        if "pgrep" in line:
            continue
        mb = re.search(r"map_bin:=([^\s'\"]+)", line)
        my = re.search(r"map_yaml:=([^\s'\"]+)", line)
        if not mb and not my:
            continue
        map_bin = mb.group(1) if mb else ""
        map_yaml = my.group(1) if my else ""
        stem = ""
        if map_yaml.endswith(".yaml"):
            stem = os.path.basename(map_yaml)[:-5]
        elif map_bin.endswith(".bin"):
            stem = os.path.basename(map_bin)[:-4]
        key = (phase, stem, map_bin, map_yaml)
        if key in seen:
            continue
        seen.add(key)
        running.append({
            "phase": phase,
            "stem": stem,
            "map_bin": map_bin,
            "map_yaml": map_yaml,
        })

disk = {}
try:
    st = os.statvfs(MAPS)
    disk = {
        "free_bytes": int(st.f_bavail * st.f_frsize),
        "total_bytes": int(st.f_blocks * st.f_frsize),
    }
except Exception:
    pass

print("MAPLIST_JSON_BEGIN")
print(json.dumps(
    {"ok": True, "maps": maps, "running": running, "disk": disk},
    ensure_ascii=False,
))
print("MAPLIST_JSON_END")
PY
"""

_JSON_RE = re.compile(r"MAPLIST_JSON_BEGIN\s*(\{.*?\})\s*MAPLIST_JSON_END", re.S)
_DEL_RE = re.compile(r"^DEL path=(\S+) bytes=(\d+)$")
_AGENT_PREFIX_RE = re.compile(r"^\[(?:stdout|stderr)\]\s?")


def _strip_agent_prefixes(text: str) -> str:
    """真实 Agent 逐行回传，每行都带 "[stdout] " 前缀；先整体剥离再找 JSON 标记。"""
    return "\n".join(
        _AGENT_PREFIX_RE.sub("", line) for line in (text or "").splitlines()
    )


def _file_field(value: Any) -> dict[str, Any]:
    value = value if isinstance(value, dict) else {}
    try:
        return {
            "exists": bool(value.get("exists")),
            "bytes": int(value.get("bytes") or 0),
            "mtime": float(value.get("mtime") or 0.0),
        }
    except (TypeError, ValueError):
        return {"exists": False, "bytes": 0, "mtime": 0.0}


def parse_listing(text: str) -> dict[str, Any]:
    """解析 LIST_MAPS 输出；返回归一化的 maps/running/disk。"""
    match = _JSON_RE.search(_strip_agent_prefixes(text))
    if not match:
        raise ValueError("地图探针输出缺少 MAPLIST_JSON 标记")
    try:
        data = json.loads(match.group(1))
    except json.JSONDecodeError as exc:
        raise ValueError(f"地图探针 JSON 解析失败: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("地图探针 JSON 不是对象")

    running: list[dict[str, Any]] = []
    for raw in data.get("running") or []:
        if not isinstance(raw, dict):
            continue
        running.append({
            "phase": str(raw.get("phase") or ""),
            "stem": str(raw.get("stem") or ""),
            "map_bin": str(raw.get("map_bin") or ""),
            "map_yaml": str(raw.get("map_yaml") or ""),
        })

    # 优先巡检/导航，其次建图，用于“当前运行地图”展示。
    running_map = ""
    for phase in ("patrol", "nav", "mapping"):
        for row in running:
            if row["phase"] == phase and row["stem"]:
                running_map = row["stem"]
                break
        if running_map:
            break
    running_stems = {row["stem"] for row in running if row["stem"]}

    maps: list[dict[str, Any]] = []
    for raw in data.get("maps") or []:
        if not isinstance(raw, dict):
            continue
        site = str(raw.get("site") or "")
        if not _SITE_RE.match(site):
            continue
        waypoints_raw = raw.get("waypoints") if isinstance(raw.get("waypoints"), dict) else {}
        home_raw = raw.get("home") if isinstance(raw.get("home"), dict) else {}
        files = {
            "yaml": _file_field(raw.get("yaml")),
            "pgm": _file_field(raw.get("pgm")),
            "bin": _file_field(raw.get("bin")),
            "ply": _file_field(raw.get("ply")),
            "waypoints": _file_field(waypoints_raw),
            "home": _file_field(home_raw),
        }
        try:
            waypoint_count = int(waypoints_raw.get("count") or 0)
        except (TypeError, ValueError):
            waypoint_count = 0
        files["waypoints"]["count"] = waypoint_count
        matches = home_raw.get("matches_bin")
        files["home"]["matches_bin"] = matches if isinstance(matches, bool) else None

        mtimes = [files[k]["mtime"] for k in ("yaml", "pgm", "bin", "waypoints") if files[k]["exists"]]
        maps.append({
            "site": site,
            "files": files,
            "waypoint_count": waypoint_count,
            "resolution": raw.get("resolution"),
            "origin": raw.get("origin"),
            "image": raw.get("image"),
            "backup_count": int(raw.get("backup_count") or 0),
            "backup_bytes": int(raw.get("backup_bytes") or 0),
            "waypoints_stale": bool(raw.get("waypoints_stale")),
            "complete": bool(files["bin"]["exists"] and files["yaml"]["exists"] and files["pgm"]["exists"]),
            "ready": bool(
                files["bin"]["exists"]
                and files["yaml"]["exists"]
                and files["pgm"]["exists"]
                and waypoint_count > 0
            ),
            "in_use": site in running_stems,
            "updated_at": max(mtimes) if mtimes else 0.0,
        })

    maps.sort(key=lambda m: (0 if m["in_use"] else 1, -m["updated_at"], m["site"]))
    disk = data.get("disk") if isinstance(data.get("disk"), dict) else {}
    return {
        "ok": bool(data.get("ok", True)),
        "maps": maps,
        "running": running,
        "running_map": running_map,
        "disk": {
            "free_bytes": int(disk.get("free_bytes") or 0),
            "total_bytes": int(disk.get("total_bytes") or 0),
        },
    }


def build_delete_command(site: str, dry_run: bool = False) -> str:
    """生成狗上硬删除脚本；先检查建图/后处理/同图导航占用。"""
    if not _SITE_RE.match(site):
        raise ValueError("invalid site name")
    stem = shlex.quote(site)
    dry = "1" if dry_run else "0"
    return f"""
STEM={stem}
DRY={dry}
MAPS=/home/robot/maps
ODIN="$MAPS/odin1"
TOTAL=0
FILES=0
FAIL=0
run() {{
  local f="$1"
  test -e "$f" || return 0
  local sz
  sz=$(stat -c%s "$f" 2>/dev/null || echo 0)
  if [ "$DRY" = "1" ]; then
    echo "DEL path=$f bytes=$sz"
  else
    rm -f "$f" || {{ echo "DELETE_FAILED: $f"; FAIL=1; return 0; }}
    echo "DEL path=$f bytes=$sz"
  fi
  TOTAL=$((TOTAL + sz))
  FILES=$((FILES + 1))
}}
if pgrep -f '[d]1_mapping.launch.py' >/dev/null || pgrep -f '[m]ap_postprocess' >/dev/null; then
  echo "DELETE_BLOCKED: 建图或地图后处理进行中，请先结束建图"
  exit 3
fi
if pgrep -af '[d]1_patrol.launch.py|[d]1_nav.launch.py' 2>/dev/null | grep -qE "map_(bin|yaml):=${{STEM}}([.]bin|[.]yaml)"; then
  echo "DELETE_BLOCKED: ${{STEM}} 正被导航/巡航栈使用，请先「停栈」"
  exit 3
fi
run "$MAPS/${{STEM}}.yaml"
run "$MAPS/${{STEM}}.pgm"
run "$MAPS/${{STEM}}_manifest.yaml"
run "$MAPS/patrol_${{STEM}}.yaml"
run "$MAPS/home_${{STEM}}.yaml"
run "$ODIN/${{STEM}}.bin"
run "$ODIN/${{STEM}}.ply"
for f in "$MAPS/${{STEM}}.yaml.bak"* "$MAPS/${{STEM}}.pgm.bak"* "$ODIN/${{STEM}}.bin.bak-"* "$ODIN/${{STEM}}.ply.bak"*; do
  run "$f"
done
for f in "$MAPS/.postprocess/${{STEM}}.bin.done" "$MAPS/.postprocess/${{STEM}}.bin.failed" "$MAPS/.postprocess/${{STEM}}.bin.log"; do
  run "$f"
done
echo "DEL_TOTAL bytes=$TOTAL files=$FILES dry_run=$DRY"
if [ "$FAIL" = "1" ]; then
  exit 4
fi
"""


def parse_delete_output(text: str) -> dict[str, Any]:
    """解析删除脚本输出。"""
    out: dict[str, Any] = {
        "blocked": False,
        "blocked_reason": "",
        "failed": False,
        "failures": [],
        "files": [],
        "total_bytes": 0,
        "file_count": 0,
    }
    for raw_line in (text or "").splitlines():
        # Agent 的 run_output 每行都带 "[stdout] "/"[stderr] " 前缀；
        # fake/批量回传时只有首行有前缀，逐行剥离即可兼容两种。
        line = _AGENT_PREFIX_RE.sub("", raw_line.strip())
        if line.startswith("DELETE_BLOCKED"):
            out["blocked"] = True
            out["blocked_reason"] = line.split(":", 1)[-1].strip() or line
        elif line.startswith("DELETE_FAILED"):
            out["failed"] = True
            out["failures"].append(line.split(":", 1)[-1].strip())
        elif line.startswith("DEL_TOTAL"):
            match = re.search(r"bytes=(\d+)\s+files=(\d+)", line)
            if match:
                out["total_bytes"] = int(match.group(1))
                out["file_count"] = int(match.group(2))
        else:
            match = _DEL_RE.match(line)
            if match:
                out["files"].append({
                    "path": match.group(1),
                    "bytes": int(match.group(2)),
                })
    return out
