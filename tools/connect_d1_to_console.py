#!/usr/bin/env python3
"""
真机 D1 上线：SSH 反代 8090 + 部署/启动 d1_robot_agent。
笔记本与狗不在同一网段时，狗连 ws://127.0.0.1:8090/ws/agent，经 SSH -R 打到本机控制台。

用法（PowerShell）:
  $env:D1_PASSWORD = "robot 登录密码"
  python tools/connect_d1_to_console.py
"""
from __future__ import annotations

import os
import select
import socket
import sys
import threading
import time
from pathlib import Path

import paramiko

_HOST_TOOLS = Path(__file__).resolve().parent


def _load_password() -> str | None:
    env = os.environ.get("D1_PASSWORD", "").strip()
    if env:
        return env
    for path in (_HOST_TOOLS / ".d1_local.env", _HOST_TOOLS.parent / ".d1_local.env"):
        if not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("D1_PASSWORD="):
                return line.split("=", 1)[1].strip().strip("'\"")
    return None


HOST = os.environ.get("D1_HOST", "192.168.1.65")
USER = os.environ.get("D1_USER", "robot")
PASSWORD = _load_password()
ROBOT_ID = os.environ.get("D1_ROBOT_ID", "d1_site01")
AGENT_TOKEN = os.environ.get("D1_AGENT_TOKEN", "change-me-site01")
LOCAL_CONSOLE_PORT = int(os.environ.get("D1_CONSOLE_PORT", "8090"))
REMOTE_WS = "ws://127.0.0.1:8090/ws/agent"

# 从狗侧探测管理端 HTTP（同一网段时可直接连笔记本 IP）
PROBE_IPS = os.environ.get(
    "D1_CONSOLE_PROBE_IPS",
    "192.168.1.71,192.168.1.1,192.168.1.65,192.168.42.105",
).split(",")

_TOOLS = Path(__file__).resolve().parent


def _probe_console_from_robot(client: paramiko.SSHClient) -> str | None:
    ips = " ".join(ip.strip() for ip in PROBE_IPS if ip.strip())
    if not ips:
        return None
    script = f"""for ip in {ips}; do
  if curl -sf -m 1 http://$ip:{LOCAL_CONSOLE_PORT}/ >/dev/null 2>&1; then
    echo "$ip"
    break
  fi
done"""
    stdin, stdout, _stderr = client.exec_command("bash -s")
    stdin.write(script)
    stdin.channel.shutdown_write()
    hit = stdout.read().decode().strip().splitlines()
    if hit:
        ip = hit[-1].strip()
        return f"ws://{ip}:{LOCAL_CONSOLE_PORT}/ws/agent"
    return None


def _relay(channel: paramiko.Channel, sock: socket.socket) -> None:
  try:
    while True:
      r, _, _ = select.select([channel, sock], [], [])
      if channel in r:
        data = channel.recv(1024)
        if not data:
          break
        sock.sendall(data)
      if sock in r:
        data = sock.recv(1024)
        if not data:
          break
        channel.sendall(data)
  finally:
    channel.close()
    sock.close()


def _forward_handler(local_host: str, local_port: int):
  def handler(channel, origin, server) -> None:  # noqa: ARG001
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((local_host, local_port))
    threading.Thread(target=_relay, args=(channel, sock), daemon=True).start()

  return handler


REMOTE_DIR = os.environ.get(
    "D1_AGENT_DIR", "/home/robot/d1_nav_ws/d1_robot_agent"
)
LOCAL_AGENT = _TOOLS / "d1_robot_agent"


def _deploy_agent(client: paramiko.SSHClient, console_wss: str) -> None:
    sys.path.insert(0, str(_TOOLS))
    from remote_start_agent import sftp_put_tree  # noqa: WPS433

    sftp = client.open_sftp()
    print(f"上传 agent -> {REMOTE_DIR}")
    sftp_put_tree(sftp, LOCAL_AGENT, REMOTE_DIR)
    sftp.close()

    setup = f"""
set -e
cd {REMOTE_DIR}
PY=python3
if python3 -m venv .venv 2>/dev/null && [ -x .venv/bin/python ]; then
  . .venv/bin/activate
  pip install -q -r requirements.txt
  PY=.venv/bin/python
else
  echo "venv unavailable, using python3 --user"
  python3 -m pip install --user -q -r requirements.txt
fi
pkill -f 'python main.py' 2>/dev/null || true
export D1_CONSOLE_WSS='{console_wss}'
export D1_ROBOT_ID='{ROBOT_ID}'
export D1_AGENT_TOKEN='{AGENT_TOKEN}'
nohup $PY main.py > /tmp/d1_robot_agent.log 2>&1 &
sleep 2
pgrep -af 'main.py' || (echo '--- log ---'; tail -20 /tmp/d1_robot_agent.log)
tail -5 /tmp/d1_robot_agent.log 2>/dev/null || true
"""
    stdin, stdout, stderr = client.exec_command("bash -s")
    stdin.write(setup)
    stdin.channel.shutdown_write()
    print(stdout.read().decode())
    err = stderr.read().decode()
    if err:
        print(err, file=sys.stderr)


def main() -> int:
  if not PASSWORD:
    print(
        "请设置 D1_PASSWORD：环境变量，或 tools/.d1_local.env 一行 D1_PASSWORD=...",
        file=sys.stderr,
    )
    return 1

  client = paramiko.SSHClient()
  client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
  print(f"SSH {USER}@{HOST} ...")
  client.connect(HOST, username=USER, password=PASSWORD, timeout=30)

  direct = _probe_console_from_robot(client)
  use_tunnel = direct is None
  console_wss = direct or REMOTE_WS

  if use_tunnel:
    print(
      f"狗侧不可直达笔记本 :{LOCAL_CONSOLE_PORT}，启用 SSH 反向隧道 "
      f"（狗 127.0.0.1:{LOCAL_CONSOLE_PORT} -> 本机 127.0.0.1:{LOCAL_CONSOLE_PORT}）"
    )
    transport = client.get_transport()
    if transport is None:
      print("SSH transport 不可用", file=sys.stderr)
      return 1
    handler = _forward_handler("127.0.0.1", LOCAL_CONSOLE_PORT)
    transport.request_port_forward("127.0.0.1", LOCAL_CONSOLE_PORT, handler)
    console_wss = REMOTE_WS
  else:
    print(f"狗可直接访问管理端: {console_wss}")

  _deploy_agent(client, console_wss)
  print(f"Agent WSS={console_wss} robot_id={ROBOT_ID}")

  if use_tunnel:
    print("隧道已建立；保持本进程运行（Ctrl+C 断开隧道）。刷新控制台应见在线。")
    try:
      while True:
        time.sleep(60)
        if not client.get_transport() or not client.get_transport().is_active():
          print("SSH 断开", file=sys.stderr)
          return 2
    except KeyboardInterrupt:
      print("退出。")
  client.close()
  return 0


if __name__ == "__main__":
  raise SystemExit(main())