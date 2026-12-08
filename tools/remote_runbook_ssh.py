#!/usr/bin/env python3
"""在 D1 上通过 SSH 执行 runbooks 片段（与控制台 Agent 同源脚本）。"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import paramiko

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS / "d1_nav_console"))

from d1_nav_console import runbooks  # noqa: E402


def _password() -> str:
    for line in (TOOLS / ".d1_local.env").read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if line.startswith("D1_PASSWORD="):
            return line.split("=", 1)[1].strip().strip("'\"")
    raise SystemExit("D1_PASSWORD missing")


def run_bash(script: str, timeout: float = 120.0) -> int:
    pw = _password()
    host = "192.168.1.65"
    user = "robot"
    remote_sh = "/tmp/d1_console_runbook.sh"
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(host, username=user, password=pw, timeout=30)
    sftp = c.open_sftp()
    with sftp.file(remote_sh, "w") as fh:
        fh.write(script)
    sftp.chmod(remote_sh, 0o755)
    sftp.close()
    _, stdout, stderr = c.exec_command(f"bash {remote_sh}", timeout=int(timeout))
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    code = stdout.channel.recv_exit_status()
    if out:
        print(out, end="" if out.endswith("\n") else "\n")
    if err:
        print(err, file=sys.stderr, end="" if err.endswith("\n") else "\n")
    c.close()
    return code


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("runbook", choices=("stop_stack", "start_patrol", "verify"))
    ap.add_argument("--map-stem", default="d1_site01_20261204_01")
    args = ap.parse_args()

    if args.runbook == "stop_stack":
        return run_bash(runbooks.STOP_STACK, timeout=90.0)

    if args.runbook == "verify":
        return run_bash(
            "pgrep -af 'sliding_map|d1_patrol|host_sdk|patrol_navigate' || echo ALL_CLEAR",
            timeout=30.0,
        )

    stem = args.map_stem
    prefix = (
        f"export MAP_STEM={stem}\n"
        f"export MAP_BIN={stem}.bin\n"
        f"export WAYPOINTS_FILE=/home/robot/maps/patrol_{stem}.yaml\n"
    )
    return run_bash(prefix + runbooks.START_PATROL, timeout=180.0)


if __name__ == "__main__":
    raise SystemExit(main())