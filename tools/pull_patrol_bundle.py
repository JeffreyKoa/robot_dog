#!/usr/bin/env python3
"""从 D1 拉取巡航分析用数据包到本地 docs/logs/YYYYMMDD/<session>/。"""
from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path

import paramiko

TOOLS = Path(__file__).resolve().parent
REPO = TOOLS.parent

# 远程路径 → 本地相对名（不存在则跳过）
REMOTE_FILES = [
    ("/tmp/d1_console_patrol.log", "d1_console_patrol.log"),
    ("/tmp/d1_traj.csv", "d1_traj.csv"),
    ("/tmp/d1_pose.txt", "d1_pose.txt"),
    ("/tmp/d1_pose_stale.txt", "d1_pose_stale.txt"),
    ("/tmp/d1_patrol_progress.yaml", "d1_patrol_progress.yaml"),
]


def _password() -> str:
    for line in (TOOLS / ".d1_local.env").read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if line.startswith("D1_PASSWORD="):
            return line.split("=", 1)[1].strip().strip("'\"")
    raise SystemExit("D1_PASSWORD missing in tools/.d1_local.env")


def _ssh() -> paramiko.SSHClient:
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect("192.168.1.65", username="robot", password=_password(), timeout=25)
    return c


def main() -> int:
    ap = argparse.ArgumentParser(description="Pull D1 patrol log bundle for offline analysis")
    ap.add_argument(
        "--out",
        type=Path,
        help="输出目录；默认 docs/logs/YYYYMMDD/patrol_<HHMMSS>",
    )
    ap.add_argument("--map-stem", default="d1_site01_20261204_01", help="用于拉 patrol/home yaml")
    args = ap.parse_args()

    stem = args.map_stem
    extra = [
        (f"/home/robot/maps/patrol_{stem}.yaml", f"patrol_{stem}.yaml"),
        (f"/home/robot/maps/home_{stem}.yaml", f"home_{stem}.yaml"),
    ]

    now = datetime.now()
    out = args.out
    if out is None:
        out = REPO / "docs" / "logs" / now.strftime("%Y%m%d") / f"patrol_{now.strftime('%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)

    c = _ssh()
    sftp = c.open_sftp()
    manifest: dict = {"pulled": [], "skipped": [], "map_stem": stem, "utc_pull": now.isoformat()}
    for remote, name in REMOTE_FILES + extra:
        dest = out / name
        try:
            sftp.get(remote, str(dest))
            manifest["pulled"].append({"remote": remote, "local": name, "bytes": dest.stat().st_size})
            print(f"OK {name} {dest.stat().st_size}B")
        except OSError as e:
            manifest["skipped"].append({"remote": remote, "reason": str(e)})
            print(f"skip {name}: {e}")
    sftp.close()

    _, stdout, _ = c.exec_command(
        "pgrep -af 'd1_patrol|patrol_navigate|pointcloud_filter|sliding_map' | grep -v bash || true",
        timeout=20,
    )
    manifest["procs"] = stdout.read().decode("utf-8", "replace").strip()
    c.close()

    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"bundle -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())