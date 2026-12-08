#!/usr/bin/env python3
"""SSH to D1 and verify deploy scripts."""
import os
import sys

import paramiko

HOST = os.environ.get("D1_HOST", "192.168.1.65")
USER = os.environ.get("D1_USER", "robot")
PASSWORD = os.environ.get("D1_PASSWORD")
if not PASSWORD:
    raise SystemExit("Set D1_PASSWORD")

REMOTE_SH = r"""
set +e
echo "========== workspace =========="
ls -la "$HOME/d1_nav_ws" 2>/dev/null | head -5
ls -la "$HOME/d1_nav_ws/src" 2>/dev/null
ls -la "$HOME/d1_nav_ws/install/d1_nav_bringup/share/d1_nav_bringup" 2>/dev/null | head -8
echo
echo "========== find deploy_*.sh =========="
find "$HOME/d1_nav_ws" -name 'deploy_*.sh' 2>/dev/null | head -20
echo
echo "========== git =========="
for d in "$HOME/d1_nav_ws/src/d1_nav" "$HOME/d1_nav_ws/src/*/d1_nav"; do
  [ -d "$d/.git" ] || continue
  echo "repo: $d"
  git -C "$d" log -1 --oneline
  git -C "$d" status -sb | head -3
done
echo
echo "========== ros2 pkg =========="
source /opt/ros/humble/setup.bash 2>/dev/null
source /opt/d1_ros2/setup.bash 2>/dev/null
source "$HOME/d1_nav_ws/install/setup.bash" 2>/dev/null
ros2 pkg prefix d1_nav_bringup 2>/dev/null || echo "d1_nav_bringup not in install"
"""


def main() -> int:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(HOST, username=USER, password=PASSWORD, timeout=20)
    stdin, stdout, stderr = client.exec_command("bash -s", timeout=120)
    stdin.write(REMOTE_SH)
    stdin.channel.shutdown_write()
    sys.stdout.write(stdout.read().decode())
    err = stderr.read().decode()
    if err:
        sys.stderr.write(err)
    return stdout.channel.recv_exit_status()


if __name__ == "__main__":
    raise SystemExit(main())