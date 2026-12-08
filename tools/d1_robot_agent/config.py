"""机端 Agent 配置：默认读取包内 agent.yaml（与 systemd 启动解耦）。"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from pathlib import Path

_PKG_DIR = Path(__file__).resolve().parent
_DEFAULT_FILE = _PKG_DIR / "agent.yaml"


@dataclass(frozen=True)
class AgentConfig:
    console_wss: str
    robot_id: str
    token: str
    ws_minimal: bool = False


def _config_path() -> Path:
    override = os.environ.get("D1_AGENT_CONFIG", "").strip()
    return Path(override) if override else _DEFAULT_FILE


def load_agent_config() -> AgentConfig:
    path = _config_path()
    if not path.is_file():
        print(
            f"缺少配置文件: {path}\n"
            f"请复制 {_PKG_DIR / 'agent.yaml.example'} 为 agent.yaml 并填写。",
            file=sys.stderr,
        )
        sys.exit(1)

    try:
        import yaml
    except ImportError:
        print("请安装 PyYAML: pip install -r requirements.txt", file=sys.stderr)
        sys.exit(1)

    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        print(f"配置格式无效（须为 YAML 映射）: {path}", file=sys.stderr)
        sys.exit(1)

    def _get(key: str, alt_env: str, default: str = "") -> str:
        raw = data.get(key, "")
        if raw is None or (isinstance(raw, str) and not raw.strip()):
            return os.environ.get(alt_env, default).strip()
        return str(raw).strip()

    console_wss = _get("console_wss", "D1_CONSOLE_WSS", "ws://127.0.0.1:8090/ws/agent")
    robot_id = _get("robot_id", "D1_ROBOT_ID")
    token = _get("token", "D1_AGENT_TOKEN")
    if not robot_id or not token:
        print(
            f"{path}: 必填 robot_id、token（可与服务器 robots.yaml 一致）",
            file=sys.stderr,
        )
        sys.exit(1)

    ws_minimal = data.get("ws_minimal", False)
    if os.environ.get("D1_AGENT_WS_MINIMAL") == "1":
        ws_minimal = True
    if isinstance(ws_minimal, str):
        ws_minimal = ws_minimal.lower() in ("1", "true", "yes")

    return AgentConfig(
        console_wss=console_wss,
        robot_id=robot_id,
        token=token,
        ws_minimal=bool(ws_minimal),
    )