#!/usr/bin/env python3
"""在 D1 上安装 d1_robot_agent 并配置开机自启（出站连管理端）。

- console_wss：默认自动探测本机（管理端）局域网 IP；可用环境变量 D1_CONSOLE_WSS 覆盖
- robot_id / token：优先读本地控制台 robots.yaml，保证与服务端一致
- 部署时在狗上重写 agent.yaml（agent 侧 yaml 优先于环境变量，旧值必须落盘覆盖）
- 自启：优先安装 systemd 单元（模板与 tools/d1_robot_agent/README.md 一致）；
  sudo -n 不可用时回退 nohup（狗重启后需手动拉起）

用法（PowerShell）:
  $env:D1_PASSWORD = "robot 登录密码"
  python tools/remote_start_agent.py [--no-systemd]
"""
from __future__ import annotations

import argparse
import os
import shlex
import socket
import sys
import textwrap
from pathlib import Path

import paramiko

HOST = os.environ.get("D1_HOST", "192.168.1.65")
USER = os.environ.get("D1_USER", "robot")
REMOTE_DIR = os.environ.get("D1_AGENT_DIR", "/home/robot/d1_nav_ws/d1_robot_agent")
LOCAL_AGENT = Path(__file__).resolve().parent / "d1_robot_agent"
CONSOLE_ROBOTS_YAML = (
    Path(__file__).resolve().parent / "d1_nav_console" / "config" / "robots.yaml"
)
PLACEHOLDER_TOKEN = "change-me-site01"


def _load_password() -> str | None:
    env = os.environ.get("D1_PASSWORD", "").strip()
    if env:
        return env
    here = Path(__file__).resolve().parent
    for path in (here / ".d1_local.env", here.parent / ".d1_local.env"):
        if not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            line = line.strip()
            if line.startswith("D1_PASSWORD="):
                return line.split("=", 1)[1].strip().strip("'\"")
    return None


PASSWORD = _load_password()


def _lan_ip() -> str | None:
    """探测本机局域网 IP（UDP 路由探测，不实际发包）。

    只接受 RFC1918 私有地址(10/8、172.16/12、192.168/16):198.18.0.0/15(代理/测试 TUN)、
    169.254 链路本地、127.0.0.1 狗都不可达,必须跳过(2026-11-25 现场:Clash TUN 让探测
    拿到 198.18.0.1 写进 agent.yaml,狗连不上控制台)。
    注意 ipaddress.is_private 会把 198.18/15、169.254/16 也算私有,必须用白名单。"""
    import ipaddress

    _RFC1918 = (
        ipaddress.ip_network("10.0.0.0/8"),
        ipaddress.ip_network("172.16.0.0/12"),
        ipaddress.ip_network("192.168.0.0/16"),
    )

    candidates: list[str] = []
    for target in ("8.8.8.8", "114.114.114.114", "192.168.1.1"):
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.connect((target, 80))
            candidates.append(probe.getsockname()[0])
        except OSError:
            pass
        finally:
            probe.close()
    # 本机接口枚举兜底(多网卡/代理 TUN 场景)
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            candidates.append(info[4][0])
    except OSError:
        pass
    seen: set[str] = set()
    for ip in candidates:
        if not ip or ip in seen:
            continue
        seen.add(ip)
        try:
            if any(ipaddress.ip_address(ip) in net for net in _RFC1918):
                return ip
        except ValueError:
            continue
    return None


def _default_console_wss() -> str:
    ip = _lan_ip()
    port = int(os.environ.get("D1_CONSOLE_PORT", "8090"))
    return f"ws://{ip}:{port}/ws/agent" if ip else f"ws://127.0.0.1:{port}/ws/agent"


def _probe_console_from_robot(client: paramiko.SSHClient) -> str | None:
    """从狗侧探测管理端 HTTP；同一网段时比笔记本推测 IP 更可靠。"""
    port = int(os.environ.get("D1_CONSOLE_PORT", "8090"))
    raw = os.environ.get("D1_CONSOLE_PROBE_IPS", "")
    if raw.strip():
        ips = [x.strip() for x in raw.split(",") if x.strip()]
    else:
        guess = _lan_ip()
        ips = [guess] if guess else []
        ips.extend(
            x.strip()
            for x in "192.168.1.65,192.168.1.1,192.168.42.105".split(",")
            if x.strip()
        )
    seen: set[str] = set()
    uniq = []
    for ip in ips:
        if ip and ip not in seen:
            seen.add(ip)
            uniq.append(ip)
    if not uniq:
        return None
    ip_list = " ".join(uniq)
    script = f"""for ip in {ip_list}; do
  if curl -sf -m 2 http://$ip:{port}/ >/dev/null 2>&1; then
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
        return f"ws://{ip}:{port}/ws/agent"
    return None


def _token_from_console(robot_id: str) -> str | None:
    """从本地控制台 robots.yaml 取该狗 token（保证两端一致）。"""
    if not CONSOLE_ROBOTS_YAML.is_file():
        return None
    try:
        import yaml

        data = yaml.safe_load(CONSOLE_ROBOTS_YAML.read_text(encoding="utf-8"))
    except Exception:
        return None
    for item in data.get("robots", []) or []:
        if item.get("id") == robot_id and str(item.get("token", "")).strip():
            return str(item["token"]).strip()
    return None


def _resolve_token(robot_id: str) -> str:
    token = _token_from_console(robot_id) or os.environ.get(
        "D1_AGENT_TOKEN", PLACEHOLDER_TOKEN
    )
    if token == PLACEHOLDER_TOKEN:
        print(
            f"[warn] {robot_id} 仍用占位 token，请先更新 {CONSOLE_ROBOTS_YAML}",
            file=sys.stderr,
        )
    return token


def sftp_put_tree(sftp: paramiko.SFTPClient, local: Path, remote: str) -> None:
    """上传 agent 目录（跳过 .venv/__pycache__/zip 等本地产物）。"""
    for item in local.rglob("*"):
        if (
            item.is_dir()
            or item.name in {".venv", "__pycache__"}
            or ".venv" in item.parts
            or item.name.endswith(".zip")
        ):
            continue
        rel = item.relative_to(local).as_posix()
        remote_path = f"{remote}/{rel}"
        remote_parent = os.path.dirname(remote_path)
        parts = remote_parent.strip("/").split("/")
        acc = ""
        for p in parts:
            acc = f"{acc}/{p}" if acc else f"/{p}"
            try:
                sftp.stat(acc)
            except OSError:
                sftp.mkdir(acc)
        sftp.put(str(item), remote_path)


def _systemd_unit(user: str, remote_dir: str) -> str:
    """systemd 单元，与 tools/d1_robot_agent/README.md 模板保持一致。"""
    return textwrap.dedent(
        f"""\
        [Unit]
        Description=D1 outbound robot agent (WebSocket to console)
        After=network-online.target wpa_supplicant.service
        Wants=network-online.target

        [Service]
        Type=simple
        User={user}
        Group={user}
        WorkingDirectory={remote_dir}
        ExecStart={remote_dir}/.venv/bin/python main.py
        Restart=always
        RestartSec=10

        [Install]
        WantedBy=multi-user.target
        """
    )


def _remote_setup(
    console_wss: str, robot_id: str, token: str, use_systemd: bool
) -> str:
    # 逐行拼接（不用嵌套 dedent），保证 heredoc 结束符在行首
    lines = [
        "set -e",
        f"cd {REMOTE_DIR}",
        "PY=python3",
        "if python3 -m venv .venv 2>/dev/null && [ -x .venv/bin/python ]; then",
        "  . .venv/bin/activate",
        "  pip install -q -r requirements.txt || echo '[warn] pip 安装失败（狗可能无外网）；已有依赖可继续'",
        "  PY=.venv/bin/python",
        "else",
        "  python3 -m pip install --user -q -r requirements.txt || echo '[warn] pip 安装失败（狗可能无外网）；已有依赖可继续'",
        "fi",
        # agent 侧 yaml 优先于环境变量，旧值必须落盘覆盖
        "cat > agent.yaml <<'YAML'",
        "# 由 remote_start_agent.py 生成；改配置请改本地后重跑本脚本",
        f"console_wss: {console_wss}",
        f"robot_id: {robot_id}",
        f"token: {token}",
        "YAML",
    ]
    if use_systemd:
        unit = _systemd_unit(USER, REMOTE_DIR).rstrip("\n")
        lines += [
            # sudo -n 免密优先；否则用 SUDO_PW 经 stdin 喂给 sudo -S（密码不进 argv）
            "SUDO_OK=0",
            "if sudo -n true 2>/dev/null; then",
            "  SUDO_OK=1",
            "  SUDO=\"sudo -n\"",
            "elif [ -n \"$SUDO_PW\" ] && printf '%s\\n' \"$SUDO_PW\" | sudo -S -p '' -v 2>/dev/null; then",
            "  SUDO_OK=1",
            "  SUDO=\"sudo\"",
            "fi",
            # 先停掉 systemd 服务，再杀任何残留进程，防止 systemd 在清理空档自动拉起造成双开
            "if [ \"$SUDO_OK\" = \"1\" ]; then",
            "  $SUDO systemctl stop d1_robot_agent.service 2>/dev/null || true",
            "fi",
            "pkill -9 -f 'python main\\.py' 2>/dev/null || true",
            "sleep 1",
            "if [ \"$SUDO_OK\" = \"1\" ]; then",
            "  $SUDO tee /etc/systemd/system/d1_robot_agent.service >/dev/null <<'UNIT'",
            unit,
            "UNIT",
            "  $SUDO systemctl daemon-reload",
            "  $SUDO systemctl enable --now d1_robot_agent.service",
            "  sleep 2",
            "  systemctl is-active d1_robot_agent.service || true",
            "  journalctl -u d1_robot_agent.service -n 5 --no-pager | tail -5",
            "else",
            "  echo \"[warn] sudo 不可用（无免密且未提供 D1_SUDO_PASSWORD），回退 nohup（狗重启后需手动拉起）\"",
            "  nohup $PY main.py > /tmp/d1_robot_agent.log 2>&1 &",
            "  sleep 2",
            "  pgrep -af 'python main.py' || tail -10 /tmp/d1_robot_agent.log",
            "fi",
        ]
    else:
        lines += [
            "pkill -9 -f 'python main\\.py' 2>/dev/null || true",
            "sleep 1",
            "nohup $PY main.py > /tmp/d1_robot_agent.log 2>&1 &",
            "sleep 2",
            "pgrep -af 'python main.py' || tail -10 /tmp/d1_robot_agent.log",
        ]
    return "\n".join(lines) + "\n"


def _restart_agent_only(client: paramiko.SSHClient) -> tuple[int, str]:
    """仅重启狗上 Agent（不重传代码）；适合控制台重启后快速拉重连。"""
    sudo_pw = os.environ.get("D1_SUDO_PASSWORD") or PASSWORD or ""
    script = textwrap.dedent(
        f"""\
        set -e
        export SUDO_PW={shlex.quote(sudo_pw)}
        cd {REMOTE_DIR}
        SUDO_OK=0
        if sudo -n true 2>/dev/null; then
          SUDO_OK=1; SUDO="sudo -n"
        elif [ -n "$SUDO_PW" ] && printf '%s\\n' "$SUDO_PW" | sudo -S -p '' -v 2>/dev/null; then
          SUDO_OK=1; SUDO="sudo"
        fi
        if [ -f /etc/systemd/system/d1_robot_agent.service ] && [ "$SUDO_OK" = "1" ]; then
          $SUDO systemctl stop d1_robot_agent.service 2>/dev/null || true
          pkill -9 -f 'python main\\.py' 2>/dev/null || true
          sleep 1
          $SUDO systemctl start d1_robot_agent.service
          sleep 2
          systemctl is-active d1_robot_agent.service
          journalctl -u d1_robot_agent.service -n 8 --no-pager || true
        elif systemctl is-active d1_robot_agent.service >/dev/null 2>&1; then
          # 无 sudo 时切勿再用 nohup 启动第二个实例，也不要杀带 Restart=always 的 systemd 服务
          echo "d1_robot_agent.service 已在运行（无 sudo 权限执行 systemctl restart，保留唯一实例）"
          pgrep -af 'python.*main\\.py' || true
        elif [ -f agent.yaml ]; then
          PY=.venv/bin/python
          [ -x "$PY" ] || PY=python3
          pkill -9 -f 'python main\\.py' 2>/dev/null || true
          sleep 1
          nohup $PY main.py > /tmp/d1_robot_agent.log 2>&1 &
          sleep 2
          pgrep -af 'main.py' || tail -15 /tmp/d1_robot_agent.log
        else
          echo "agent.yaml 不存在，请用完整部署而非 --restart-only"
          exit 2
        fi
        """
    )
    stdin, stdout, stderr = client.exec_command("bash -s")
    stdin.write(script)
    stdin.channel.shutdown_write()
    out = stdout.read().decode()
    err = stderr.read().decode()
    text = (out + err).strip()
    rc = stdout.channel.recv_exit_status()
    return rc, text


def main() -> int:
    parser = argparse.ArgumentParser(
        description="在 D1 上安装并启动 d1_robot_agent（出站连管理端）"
    )
    parser.add_argument(
        "--no-systemd",
        action="store_true",
        help="不安装 systemd 自启，仅 nohup 启动（临时调试）",
    )
    parser.add_argument(
        "--robot-id",
        default="",
        help="与 robots.yaml 中 id 一致（默认读 D1_ROBOT_ID 环境变量）",
    )
    parser.add_argument(
        "--restart-only",
        action="store_true",
        help="仅 SSH 重启狗上 Agent，不重传代码、不改 agent.yaml",
    )
    args = parser.parse_args()

    if not PASSWORD:
        print(
            "请设置 D1_PASSWORD：环境变量，或 tools/.d1_local.env 一行 D1_PASSWORD=...",
            file=sys.stderr,
        )
        return 1
    if not LOCAL_AGENT.is_dir():
        print(f"缺少 {LOCAL_AGENT}", file=sys.stderr)
        return 1

    robot_id = (
        args.robot_id.strip()
        or os.environ.get("D1_ROBOT_ID", "d1_site01").strip()
        or "d1_site01"
    )

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print(f"SSH {USER}@{HOST} ...")
    client.connect(HOST, username=USER, password=PASSWORD, timeout=30)

    if args.restart_only:
        print(f"restart-only robot_id={robot_id}")
        rc, text = _restart_agent_only(client)
        client.close()
        if text:
            print(text)
        print(
            f"完成：{robot_id} Agent 已重启（出站 WSS 见狗上 agent.yaml，心跳约 20s）"
        )
        return 0 if rc == 0 else rc

    console_wss = (
        os.environ.get("D1_CONSOLE_WSS")
        or os.environ.get("D1_CONSOLE_WS")
        or _probe_console_from_robot(client)
        or _default_console_wss()
    )
    token = _resolve_token(robot_id)
    print(
        f"console_wss={console_wss} robot_id={robot_id} "
        f"systemd={'off' if args.no_systemd else 'on'}"
    )

    sftp = client.open_sftp()
    print(f"上传 agent -> {REMOTE_DIR}")
    sftp_put_tree(sftp, LOCAL_AGENT, REMOTE_DIR)
    sftp.close()

    setup = _remote_setup(console_wss, robot_id, token, not args.no_systemd)
    # 狗上 sudo 需密码时：把密码经 stdin 传给远程 sudo -S（D1_SUDO_PASSWORD 优先，否则用登录密码）
    sudo_pw = os.environ.get("D1_SUDO_PASSWORD") or PASSWORD
    if not args.no_systemd and sudo_pw:
        setup = f"export SUDO_PW={shlex.quote(sudo_pw)}\n" + setup

    stdin, stdout, stderr = client.exec_command("bash -s")
    stdin.write(setup)
    stdin.channel.shutdown_write()
    out = stdout.read().decode()
    err = stderr.read().decode()
    if out:
        print(out)
    if err:
        print(err, file=sys.stderr)
    client.close()
    print(
        f"完成：{robot_id} 应已上线（心跳约 20s 一次，控制台 50s 内可见在线）"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
