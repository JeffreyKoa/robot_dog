"""管理端 Agent 入网地址（狗上 console_wss 应与之一致）。"""
from __future__ import annotations

import socket
from urllib.parse import urlparse

from d1_nav_console.config import load_server_config


def _lan_ip() -> str | None:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 80))
        return probe.getsockname()[0]
    except OSError:
        return None
    finally:
        probe.close()


def resolve_agent_wss_url() -> str:
    """优先 server.yaml 的 agent_wss；否则由 public_url 或局域网 IP 推导。"""
    cfg = load_server_config()
    explicit = str(cfg.get("agent_wss", "") or "").strip()
    if explicit:
        return explicit

    port = int(cfg.get("listen_port", 8090))
    pub = str(cfg.get("public_url", "") or "").strip()
    if pub:
        u = urlparse(pub)
        host = (u.hostname or "").strip()
        loopback = host in ("127.0.0.1", "localhost", "::1", "")
        if not loopback:
            scheme = "wss" if u.scheme == "https" else "ws"
            p = u.port or port
            return f"{scheme}://{host}:{p}/ws/agent"

    ip = _lan_ip()
    host = ip or "127.0.0.1"
    return f"ws://{host}:{port}/ws/agent"