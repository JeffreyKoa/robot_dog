#!/usr/bin/env python3
"""Read-only patrol snapshot on D1."""
from pathlib import Path
import paramiko
import sys

TOOLS = Path(__file__).resolve().parent
REPO = TOOLS.parent


def pw() -> str:
    for line in (TOOLS / ".d1_local.env").read_text(encoding="utf-8-sig").splitlines():
        if line.strip().startswith("D1_PASSWORD="):
            return line.split("=", 1)[1].strip().strip("'\"")
    raise SystemExit("no password")


def main() -> None:
    pull = "--pull" in sys.argv
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect("192.168.1.65", username="robot", password=pw(), timeout=20)
    if pull:
        out = REPO / "docs" / "logs" / "20261207" / "routeA_post_p0_deploy"
        out.mkdir(parents=True, exist_ok=True)
        sftp = c.open_sftp()
        for r, n in (("/tmp/d1_traj.csv", "d1_traj.csv"), ("/tmp/d1_console_patrol.log", "d1_console_patrol.log")):
            try:
                sftp.get(r, str(out / n))
                print(f"pulled {n} {(out/n).stat().st_size}B")
            except OSError as e:
                print(f"skip {n}: {e}")
        sftp.close()
        c.close()
        return
    cmd = r"""
P=/tmp/d1_console_patrol.log
wc -c "$P" /tmp/d1_traj.csv 2>/dev/null
echo '--- procs ---'
pgrep -af 'pointcloud_filter|patrol_navigate|sliding_map|d1_nav.launch' | grep -v bash || true
echo '--- events ---'
grep -E 'relocalization success|出发点|Goal succeeded|航点 [0-9]+ 完成|pointcloud_filter.*died|terminate called|latch ENGAGED|latch RELEASED|CREEP PROBE|backup failed|Running backup|spin failed|Failed to make progress|cmd_vel in=\(0\.2' "$P" | tail -40
echo '--- sdk tail ---'
grep sdk_command_node "$P" | tail -12
"""
    _, o, _ = c.exec_command(cmd, timeout=90)
    print(o.read().decode("utf-8", "replace"))
    c.close()


if __name__ == "__main__":
    main()