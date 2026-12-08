#!/usr/bin/env python3
"""One-off: tail patrol log key lines on D1."""
import paramiko
from pathlib import Path

def pw():
    for line in Path(__file__).resolve().parent.joinpath(".d1_local.env").read_text(encoding="utf-8-sig").splitlines():
        if line.strip().startswith("D1_PASSWORD="):
            return line.split("=", 1)[1].strip().strip("'\"")
    raise SystemExit("no password")


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect("192.168.1.65", username="robot", password=pw(), timeout=25)
    for label, cmd in [
        ("TAIL", "tail -35 /tmp/d1_console_patrol.log"),
        ("KEY", "grep -E 'relocalization success|Failed to get device|lidar_get_version|定位已就绪|Invalid frame|cloud_raw frame rate|Relocalization map' /tmp/d1_console_patrol.log | tail -30"),
        ("POSE", "stat /tmp/d1_pose.txt; head -2 /tmp/d1_pose.txt"),
    ]:
        _, o, _ = c.exec_command(cmd, timeout=60)
        print(f"=== {label} ===")
        print(o.read().decode("utf-8", "replace"))
    c.close()


if __name__ == "__main__":
    main()