"""D1 管理服务器入口。"""
from __future__ import annotations

import asyncio
import base64
import json
import math
import os
import re
import shlex
import sys
import time
import zlib
from pathlib import Path

import yaml

from fastapi import Depends, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from d1_nav_console.agent_hub import AgentHub
from d1_nav_console.console_url import resolve_agent_wss_url
from d1_nav_console.auth import login as auth_login
from d1_nav_console.auth import require_admin
from d1_nav_console.config import load_robot_tokens, load_server_config
from d1_nav_console import map_store
from d1_nav_console import map_library
from d1_nav_console import map_registry
from d1_nav_console import home_store
from d1_nav_console import runbooks
from d1_nav_console import map_status
from d1_nav_console import robot_pose
from d1_nav_console import camera_config
from d1_nav_console import camera_service
from d1_nav_console import gas_msm

app = FastAPI(title="d1_nav_console", version="0.2.0")
hub = AgentHub()


def _robot_registry() -> dict:
    """每次读取 robots.yaml（改 token 无需重启控制台）。"""
    return load_robot_tokens()


@app.on_event("startup")
async def _agent_watchdog() -> None:
    """周期剔除心跳超时的 Agent，使在线/离线状态与前端轮询一致。"""

    async def loop() -> None:
        while True:
            await hub.evict_stale_sessions()
            await asyncio.sleep(5)

    asyncio.create_task(loop())

WEB_DIR = Path(__file__).resolve().parents[1] / "web"
if WEB_DIR.is_dir():
    app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


class LoginRequest(BaseModel):
    username: str = ""
    password: str = ""


class RunRequest(BaseModel):
    command: str


class RunbookRequest(BaseModel):
    name: str
    env: dict[str, str] | None = None


class WaypointPose(BaseModel):
    x: float
    y: float
    yaw: float = 0.0


class WaypointsBody(BaseModel):
    loop: bool = True
    frame_id: str = "map"
    waypoint_pause_duration_sec: float = 3.0
    poses: list[WaypointPose] = Field(default_factory=list)
    push_to_robot: bool = True


class CameraPtzBody(BaseModel):
    site: str = "site01"
    action: str
    speed: int = Field(default=40, ge=1, le=100)


class MapReprocessBody(BaseModel):
    z_min: float = Field(default=0.15, ge=-2.0, le=5.0)
    z_max: float = Field(default=1.5, ge=-1.0, le=10.0)
    leaf_size: float = Field(default=0.05, ge=0.0, le=0.5)
    radius: float = Field(default=0.5, ge=0.1, le=3.0)
    min_neighbors: int = Field(default=30, ge=1, le=200)


class MapStroke(BaseModel):
    mode: str = "free"  # free | occ | unk
    radius_px: int = Field(default=3, ge=1, le=40)
    points: list[list[float]] = Field(default_factory=list)


class MapEditBody(BaseModel):
    strokes: list[MapStroke] = Field(default_factory=list)
    push_to_robot: bool = True


class MapRestoreBody(BaseModel):
    push_to_robot: bool = True


class ActiveMapBody(BaseModel):
    site: str = ""


def _check_robot(robot_id: str) -> None:
    if robot_id not in _robot_registry():
        raise HTTPException(404, "unknown robot_id")


def _robot_online(robot_id: str) -> bool:
    """内存心跳判定，不触发 Agent 任务。"""
    for row in hub.list_robots(_robot_registry()):
        if row["id"] == robot_id:
            return bool(row["online"])
    return False


def _registry_touch(robot_id: str, site: str) -> None:
    """刷新该图缓存标记；失败不影响主流程（下次同步会补）。"""
    try:
        map_registry.update_cache(robot_id, site)
    except Exception as exc:  # noqa: BLE001
        print(f"[registry] {robot_id}/{site} 缓存标记更新失败: {exc}", flush=True)


_SITE_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
_ENV_KEY_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def _validate_site(site: str) -> str:
    """站点名只允许字母/数字/_/-，防止注入 runbook 的 shell 命令。"""
    if not _SITE_RE.match(site):
        raise HTTPException(400, "invalid site name (allowed: A-Za-z0-9_-)")
    return site


def _norm_site(site: str) -> str:
    return site.replace(".yaml", "").replace(".pgm", "").replace(".bin", "")


def _parse_mapping_status(text: str) -> dict:
    out: dict = {"mapping_running": False, "bin_bytes": 0, "bin_missing": False}
    if "MAPPING_RUNNING=1" in text:
        out["mapping_running"] = True
    m = re.search(r"BIN_BYTES=(\d+)", text)
    if m:
        out["bin_bytes"] = int(m.group(1))
    if "BIN_MISSING=1" in text:
        out["bin_missing"] = True
    return out


@app.get("/")
async def index():
    index_path = WEB_DIR / "index.html"
    if index_path.is_file():
        # 前端为单文件，禁缓存避免浏览器吃到旧版 JS
        return FileResponse(
            index_path,
            headers={"Cache-Control": "no-cache, no-store, must-revalidate"},
        )
    return {"message": "d1_nav_console ok; add web/index.html"}


@app.post("/api/auth/login")
async def api_login(body: LoginRequest):
    token = auth_login(body.username, body.password)
    if not token:
        raise HTTPException(401, "invalid credentials")
    return {"token": token, "token_type": "bearer"}


@app.get("/api/console/info")
async def api_console_info(_: None = Depends(require_admin)):
    """供前端展示狗应收听的 WSS；重连部署时写入 agent.yaml。"""
    cfg = load_server_config()
    return {
        "agent_wss": resolve_agent_wss_url(),
        "listen_port": int(cfg.get("listen_port", 8090)),
        "agent_offline_sec": float(cfg.get("agent_offline_sec", 50)),
    }


@app.get("/api/robots")
async def api_robots(_: None = Depends(require_admin)):
    return {"robots": hub.list_robots(_robot_registry())}


@app.get("/api/robots/{robot_id}")
async def api_robot(robot_id: str, _: None = Depends(require_admin)):
    _check_robot(robot_id)
    for row in hub.list_robots(_robot_registry()):
        if row["id"] == robot_id:
            return row
    raise HTTPException(404, "not in registry")


EMERGENCY_RUNBOOKS = frozenset({"stop_stack", "restore_remote"})


def _load_robot_ssh_env(robot_id: str) -> tuple[Path, dict[str, str]]:
    """读取本机 .d1_local.env 与机器人 SSH 目标配置（与 remote_start_agent 同源）。"""
    repo_root = Path(__file__).resolve().parents[3]
    env_file = repo_root / "tools" / ".d1_local.env"
    extra_env = dict(os.environ)
    extra_env["D1_ROBOT_ID"] = robot_id
    extra_env["D1_CONSOLE_WSS"] = resolve_agent_wss_url()
    port = int(load_server_config().get("listen_port", 8090))
    extra_env.setdefault("D1_CONSOLE_PORT", str(port))
    if env_file.is_file():
        for line in env_file.read_text(encoding="utf-8-sig").splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                key, value = line.split("=", 1)
                extra_env[key.strip()] = value.strip().strip("'\"")
    meta = _robot_registry().get(robot_id, {}) or {}
    if meta.get("ssh_host"):
        extra_env["D1_HOST"] = str(meta["ssh_host"]).strip()
    if meta.get("ssh_user"):
        extra_env["D1_USER"] = str(meta["ssh_user"]).strip()
    return repo_root, extra_env


def _ssh_exec_bash_sync(host: str, user: str, password: str, command: str, timeout_sec: float = 45.0) -> tuple[int, str, str]:
    import paramiko

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=host,
        username=user,
        password=password or None,
        timeout=10.0,
        auth_timeout=10.0,
        banner_timeout=10.0,
    )
    try:
        stdin, stdout, stderr = client.exec_command("bash -s", timeout=timeout_sec)
        stdin.write(command)
        stdin.channel.shutdown_write()
        out = stdout.read().decode("utf-8", errors="replace")
        err = stderr.read().decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        return code, out, err
    finally:
        client.close()


async def _run_emergency_ssh_job(robot_id: str, command: str, ws_reason: str) -> dict:
    """Agent 离线/阻塞/半开断链时，急停类 runbook 自动走 SSH 直连兜底。"""
    _, env = _load_robot_ssh_env(robot_id)
    host = env.get("D1_HOST", "192.168.1.65")
    user = env.get("D1_USER", "robot")
    password = env.get("D1_PASSWORD", "")
    job = hub.create_external_job(robot_id, command)
    job.output.append(f"[stdout] (Agent 通道不可用: {ws_reason}；切换 SSH 直连 {user}@{host} 执行急停)")

    async def _worker() -> None:
        try:
            code, out, err = await asyncio.to_thread(
                _ssh_exec_bash_sync, host, user, password, command, 45.0
            )
            if out:
                job.output.append(f"[stdout] {out.rstrip()}")
            if err:
                job.output.append(f"[stderr] {err.rstrip()}")
            job.exit_code = int(code)
            job.status = "ok" if code == 0 else "failed"
        except Exception as exc:  # noqa: BLE001
            job.output.append(f"[stderr] (SSH fallback failed: {exc})")
            job.exit_code = 1
            job.status = "failed"

    asyncio.create_task(_worker())
    return {"job_id": job.job_id, "status": job.status, "transport": "ssh"}


@app.post("/api/robots/{robot_id}/jobs/run")
async def api_run(robot_id: str, body: RunRequest, _: None = Depends(require_admin)):
    """下发命令并等待 WS 发送确认后返回 job_id；输出经 GET /api/jobs/{job_id} 轮询。"""
    _check_robot(robot_id)
    try:
        job = await hub.start_command(robot_id, body.command)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    return {"job_id": job.job_id, "status": job.status}


_HOME_TASKS: dict[tuple[str, str], asyncio.Task] = {}
_AUTOSAVE_TASKS: dict[tuple[str, str], asyncio.Task] = {}


async def _mapping_alive(robot_id: str) -> bool:
    try:
        job = await hub.run_command(
            robot_id, "pgrep -f '[d]1_mapping.launch.py' >/dev/null && echo ALIVE || echo STOPPED",
            timeout_sec=15.0,
        )
        return "ALIVE" in "\n".join(job.output)
    except Exception:
        return False


async def _mapping_autosave_loop(robot_id: str, site: str) -> None:
    """建图期间每 120s 自动 save_map；建图停止即退出，不排队不重叠。"""
    interval = 120.0
    cmd = f'export MAP_BIN="{site}.bin"\n{runbooks.SAVE_MAP}'
    await asyncio.sleep(interval)  # 首次保存也等一个间隔
    while True:
        await asyncio.sleep(interval)
        if not await _mapping_alive(robot_id):
            print(f"[autosave] {robot_id}/{site} 建图已停止，自动保存退出", flush=True)
            return
        try:
            job = await hub.run_command(robot_id, cmd, timeout_sec=200.0)
            ok = job.exit_code == 0 and any("SAVE_OK" in line for line in job.output)
            print(
                f"[autosave] {robot_id}/{site} save exit={job.exit_code} "
                f"result={'OK' if ok else 'CHECK'}", flush=True,
            )
        except Exception as exc:  # noqa: BLE001
            print(f"[autosave] {robot_id}/{site} save error: {exc}", flush=True)


def _schedule_mapping_autosave(robot_id: str, site: str) -> None:
    key = (robot_id, site)
    old = _AUTOSAVE_TASKS.get(key)
    if old and not old.done():
        old.cancel()
    _AUTOSAVE_TASKS[key] = asyncio.create_task(_mapping_autosave_loop(robot_id, site))


async def _refresh_home_from_robot(robot_id: str, site: str) -> None:
    """停栈后从狗上回读 home_{site}.yaml，更新控制台 H 标记。"""
    await asyncio.sleep(8.0)  # 等停栈任务完成、home 文件落盘
    try:
        fetched = await hub.fetch_file(
            robot_id, f"/home/robot/maps/home_{site}.yaml", timeout_sec=30.0, max_bytes=4096
        )
        home = yaml.safe_load(fetched.data.decode("utf-8"))
        if home and "x" in home:
            home_store.save_home(robot_id, site, home)
            print(
                f"[home] {robot_id}/{site} 已回读停靠点 "
                f"x={home['x']} y={home['y']}", flush=True,
            )
    except Exception as exc:  # noqa: BLE001
        print(f"[home] {robot_id}/{site} 回读失败: {exc}", flush=True)


def _cancel_mapping_autosave(robot_id: str, site: str) -> None:
    old = _AUTOSAVE_TASKS.get((robot_id, site))
    if old and not old.done():
        old.cancel()
        print(f"[autosave] {robot_id}/{site} 任务已取消", flush=True)


async def _query_pose(robot_id: str) -> dict:
    job = await hub.run_command(robot_id, runbooks.ROBOT_POSE, timeout_sec=25.0)
    return robot_pose.parse_tf2_echo("\n".join(job.output))


async def _capture_home_when_ready(robot_id: str, site: str) -> None:
    """单点导航栈启动后，等重定位稳定再记录出发点，不能记录成终点。"""
    await asyncio.sleep(12.0)  # 给 Odin/Nav2 启动时间，避免与启动 runbook 抢 agent
    deadline = time.monotonic() + 150.0
    candidate = None
    while time.monotonic() < deadline:
        try:
            pose = await _query_pose(robot_id)
        except Exception:
            pose = {"ok": False}
        if pose.get("ok"):
            if candidate is not None and math.hypot(
                pose["x"] - candidate["x"], pose["y"] - candidate["y"]
            ) < 0.25:
                home = home_store.save_home(robot_id, site, pose)
                print(
                    f"[home] {robot_id}/{site} recorded "
                    f"x={home['x']:.3f} y={home['y']:.3f} yaw={home['yaw']:.3f}",
                    flush=True,
                )
                return
            candidate = pose
        await asyncio.sleep(2.0)
    print(f"[home] {robot_id}/{site} 定位未稳定，未记录出发点", flush=True)


def _schedule_home_capture(robot_id: str, site: str) -> None:
    key = (robot_id, site)
    old = _HOME_TASKS.get(key)
    if old and not old.done():
        old.cancel()
    home_store.clear_home(robot_id, site)  # 防止新一轮误用旧出发点
    _HOME_TASKS[key] = asyncio.create_task(_capture_home_when_ready(robot_id, site))


@app.post("/api/robots/{robot_id}/runbook")
async def api_runbook(robot_id: str, body: RunbookRequest, _: None = Depends(require_admin)):
    run_env = dict(body.env or {})
    if body.name == "start_patrol":
        assembly_mode = str(run_env.get("ASSEMBLY_MODE", "")).strip().lower()
        if assembly_mode not in ("split", "combined"):
            raise HTTPException(
                400,
                "start_patrol requires ASSEMBLY_MODE=split or combined; "
                "the selected body profile did not reach the console backend",
            )
        run_env["ASSEMBLY_MODE"] = assembly_mode

    templates = {
        "env_probe": runbooks.ENV_PROBE,
        "stop_stack": runbooks.STOP_STACK,
        "restore_remote": runbooks.REMOTE_CONTROL,
        "start_mapping": runbooks.START_MAPPING,
        "save_map": runbooks.SAVE_MAP,
        "stop_mapping": runbooks.STOP_MAPPING,
        "end_mapping_save": runbooks.END_MAPPING_SAVE,
        "map_pipeline": runbooks.MAP_PIPELINE,
        "start_patrol": runbooks.START_PATROL,
        "continue_patrol": runbooks.CONTINUE_PATROL,
        "map_pipeline_status": runbooks.MAP_PIPELINE_STATUS,
        "patrol_log": runbooks.PATROL_LOG,
        "gas_read": runbooks.GAS_READ,
    }
    cmd = templates.get(body.name)
    if not cmd:
        raise HTTPException(400, f"unknown runbook: {body.name}")
    if run_env:
        for k in run_env:
            if not _ENV_KEY_RE.match(k):
                raise HTTPException(400, f"invalid env key: {k}")
        exports = " ".join(f"{k}={shlex.quote(str(v))}" for k, v in run_env.items())
        cmd = f"export {exports}\n{cmd}"
    is_emergency = body.name in EMERGENCY_RUNBOOKS
    try:
        job = await hub.start_command(robot_id, cmd, priority=is_emergency)
        result = {"job_id": job.job_id, "status": job.status, "transport": "agent"}
    except RuntimeError as exc:
        if not is_emergency:
            raise HTTPException(409, str(exc)) from exc
        result = await _run_emergency_ssh_job(robot_id, cmd, str(exc))
    site = _norm_site(_validate_site(str(run_env.get("MAP_STEM", "site01"))))
    if body.name == "start_patrol":
        # 启动后自动记录出发点，控制台 Home 标记与“归位”按钮共用。
        _schedule_home_capture(robot_id, site)
    if body.name == "start_mapping":
        # 建图期间每 120s 自动 save_map(上次未完成则自然跳过，建图停止即退)。
        _schedule_mapping_autosave(robot_id, site)
    elif body.name in ("stop_mapping", "stop_stack", "restore_remote", "start_patrol"):
        _cancel_mapping_autosave(robot_id, site)
    if body.name in ("stop_stack", "restore_remote"):
        # 狗停在哪就记哪：停栈后回读当前停靠点作为下次出发点。
        asyncio.create_task(_refresh_home_from_robot(robot_id, site))
    return result


@app.get("/api/jobs/{job_id}")
async def api_job(job_id: str, _: None = Depends(require_admin)):
    job = hub.get_job(job_id)
    if not job:
        raise HTTPException(404, "job not found")
    return {
        "job_id": job.job_id,
        "robot_id": job.robot_id,
        "status": job.status,
        "exit_code": job.exit_code,
        "output": "\n".join(job.output),
    }


class ReconnectRequest(BaseModel):
    """连接狗上 Agent：deploy 更新代码与 agent.yaml；restart 仅重启进程。"""

    mode: str = "deploy"


async def _wait_robot_online(robot_id: str, timeout_sec: float = 65.0) -> bool:
    """部署后轮询内存 Hub，直到 Agent 再次连上控制台。"""
    deadline = time.time() + timeout_sec
    registry = _robot_registry()
    while time.time() < deadline:
        for row in hub.list_robots(registry):
            if row["id"] == robot_id and row["online"]:
                return True
        await asyncio.sleep(2.0)
    return False


@app.post("/api/robots/{robot_id}/reconnect")
async def api_reconnect_agent(
    robot_id: str,
    body: ReconnectRequest | None = None,
    _: None = Depends(require_admin),
):
    """SSH 到狗部署或重启 d1_robot_agent，并刷新 console_wss（与当前控制台地址一致）。

    前提：本机与狗的网络可达（Agent 是出站连接，狗断网时此按钮无效）。
    """
    _check_robot(robot_id)
    mode = (body.mode if body else "deploy").strip().lower()
    if mode not in ("deploy", "restart"):
        raise HTTPException(400, "mode 须为 deploy 或 restart")

    repo_root, extra_env = _load_robot_ssh_env(robot_id)

    cmd: list[str] = [
        sys.executable,
        "tools/remote_start_agent.py",
        "--robot-id",
        robot_id,
    ]
    if mode == "restart":
        cmd.append("--restart-only")
    else:
        cmd.append("--no-systemd")

    try:
        proc = await asyncio.create_subprocess_exec(
            *cmd,
            cwd=str(repo_root),
            env=extra_env,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        out, _ = await asyncio.wait_for(proc.communicate(), timeout=120.0)
    except asyncio.TimeoutError:
        proc.kill()
        raise HTTPException(504, "连接狗 Agent 超时(120s)，请检查本机与狗的网络与 SSH")
    text = out.decode("utf-8", "replace")
    ok = proc.returncode == 0
    online = False
    if ok:
        online = await _wait_robot_online(robot_id, timeout_sec=70.0)
    return {
        "ok": ok,
        "online": online,
        "agent_wss": extra_env["D1_CONSOLE_WSS"],
        "mode": mode,
        "output": text[-4000:],
    }


@app.get("/api/robots/{robot_id}/pose")
async def api_robot_pose(robot_id: str, _: None = Depends(require_admin)):
    """狗在 map 下位姿（需 Agent 在线且重定位已发布 map→base_link）。"""
    _check_robot(robot_id)
    try:
        job = await hub.run_command(robot_id, runbooks.ROBOT_POSE, timeout_sec=25.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    raw = "\n".join(job.output)
    parsed = robot_pose.parse_tf2_echo(raw)
    parsed["agent_exit_code"] = job.exit_code
    return parsed


@app.get("/api/robots/{robot_id}/trajectory")
async def api_robot_trajectory(
    robot_id: str,
    max_points: int = 3000,
    _: None = Depends(require_admin),
):
    """获取狗上真实走过的轨迹（读取 pose_cache 写入的 /tmp/d1_traj.csv）。"""
    _check_robot(robot_id)
    try:
        fetched = await hub.fetch_file(
            robot_id,
            "/tmp/d1_traj.csv",
            timeout_sec=10.0,
            max_bytes=3_000_000,
        )
    except RuntimeError as exc:
        msg = str(exc)
        if "离线" in msg:
            raise HTTPException(409, msg) from exc
        return {
            "ok": False,
            "reason": "no_trajectory",
            "detail": f"暂无巡航轨迹（启动导航/巡航后自动记录 /tmp/d1_traj.csv：{msg}）",
            "raw_count": 0,
            "count": 0,
            "total_dist_m": 0.0,
            "duration_s": 0.0,
            "speed_mps": 0.0,
            "start": None,
            "latest": None,
            "points": [],
        }
    text = fetched.data.decode("utf-8", "replace")
    parsed = robot_pose.parse_trajectory_csv(text, max_points=max_points)
    parsed["bytes"] = fetched.size
    return parsed


@app.get("/api/robots/{robot_id}/home")
async def api_get_home(
    robot_id: str, site: str = "site01", _: None = Depends(require_admin)
):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    home = home_store.load_home(robot_id, site)
    return {"ok": home is not None, "home": home}


def _navigation_goal_command(target: dict, label: str) -> str:
    yaw = float(target.get("yaw", 0.0))
    goal = {
        "pose": {
            "header": {"frame_id": "map"},
            "pose": {
                "position": {
                    "x": float(target["x"]),
                    "y": float(target["y"]),
                    "z": 0.0,
                },
                "orientation": {
                    "x": 0.0,
                    "y": 0.0,
                    "z": math.sin(yaw / 2.0),
                    "w": math.cos(yaw / 2.0),
                },
            },
        }
    }
    goal_arg = shlex.quote(json.dumps(goal, separators=(",", ":")))
    return f"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
# 单点目标优先，停止循环巡检；Nav2 保持运行用于本次导航。
pkill -f '[p]atrol_navigate' 2>/dev/null || true
# 导航栈未启动时立即失败，避免 action send_goal 无限等待
timeout 10 ros2 action list 2>/dev/null | grep -q navigate_to_pose || {{
  echo "NO_ACTION_SERVER: 请先点「开始导航/巡航」并等待 Nav2 激活"
  exit 3
}}
ACTION=navigate_to_pose
if [ -n "$ROBOT_NS" ]; then ACTION="/${{ROBOT_NS}}/navigate_to_pose"; fi
echo "{label} x={target['x']} y={target['y']} yaw={yaw}"
timeout 180 ros2 action send_goal "$ACTION" nav2_msgs/action/NavigateToPose {goal_arg}
"""


@app.post("/api/robots/{robot_id}/home/return")
async def api_return_home(
    robot_id: str, site: str = "site01", _: None = Depends(require_admin)
):
    """返回本次记录的出发点；到达后不再继续巡航。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    home = home_store.load_home(robot_id, site)
    if not home:
        raise HTTPException(
            409,
            "尚未记录本次出发点；请先点“开始导航/巡航”，等定位稳定后再使用归位",
        )
    cmd = _navigation_goal_command(home, "RETURN_HOME")
    try:
        job = hub.start_command(robot_id, cmd)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    return {"job_id": job.job_id, "status": job.status, "home": home}


@app.get("/api/robots/{robot_id}/gas/latest")
async def api_gas_latest(robot_id: str, _: None = Depends(require_admin)):
    """经 Agent 读 D1 Type-C 上 MSM-TPCVF 一行 JSON（需狗在线、串口可用）。"""
    _check_robot(robot_id)
    try:
        job = await hub.run_command(robot_id, runbooks.GAS_READ, timeout_sec=35.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    text = "\n".join(job.output)
    data = gas_msm.parse_gas_output(text)
    data["robot_id"] = robot_id
    data["agent_exit_code"] = job.exit_code
    data["job_status"] = job.status
    return data


@app.get("/api/camera/sites")
async def api_camera_sites(_: None = Depends(require_admin)):
    """已配置的监控站点列表（不含口令）。"""
    return {"sites": camera_config.list_camera_sites()}


@app.get("/api/camera/status")
async def api_camera_status(site: str = "site01", _: None = Depends(require_admin)):
    site = _norm_site(_validate_site(site))
    return camera_service.public_camera_status(site)


@app.get("/api/camera/snapshot.jpg")
async def api_camera_snapshot(site: str = "site01", _: None = Depends(require_admin)):
    """RTSP 单帧 JPEG（控制台轮询播放，需本机可访问摄像机 LAN）。"""
    site = _norm_site(_validate_site(site))
    cam = camera_config.camera_for_site(site)
    if not cam:
        raise HTTPException(404, "no camera for site; copy config/cameras.example.yaml → cameras.yaml")
    try:
        jpeg = await camera_service.grab_jpeg_frame(cam)
    except FileNotFoundError:
        raise HTTPException(
            503,
            "未找到 ffmpeg，请安装并加入 PATH，或在 cameras.yaml 设置 ffmpeg_bin",
        ) from None
    except RuntimeError as exc:
        raise HTTPException(503, str(exc)) from exc
    return Response(jpeg, media_type="image/jpeg")


@app.post("/api/camera/ptz")
async def api_camera_ptz(body: CameraPtzBody, _: None = Depends(require_admin)):
    site = _norm_site(_validate_site(body.site))
    cam = camera_config.camera_for_site(site)
    if not cam:
        raise HTTPException(404, "no camera for site")
    action = (body.action or "").strip().lower()
    allowed = {"left", "right", "up", "down", "zoom_in", "zoom_out", "stop"}
    if action not in allowed:
        raise HTTPException(400, f"action must be one of {sorted(allowed)}")
    try:
        camera_service.ptz_isapi(cam, action, body.speed)
    except RuntimeError as exc:
        raise HTTPException(503, str(exc)) from exc
    return {"ok": True, "site": site, "action": action}


@app.get("/api/robots/{robot_id}/mapping/status")
async def api_mapping_status(
    robot_id: str, site: str = "site01", _: None = Depends(require_admin)
):
    """建图是否在跑、.bin 大小（需 Agent 在线）。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    map_bin = f"{site}.bin"
    cmd = f'export MAP_BIN="{map_bin}"\n{runbooks.MAPPING_STATUS}'
    try:
        job = await hub.run_command(robot_id, cmd, timeout_sec=35.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    parsed = _parse_mapping_status("\n".join(job.output))
    parsed["site"] = site
    parsed["map_bin"] = map_bin
    return parsed


@app.get("/api/robots/{robot_id}/mapping/live.png")
async def api_mapping_live_png(
    robot_id: str, site: str = "site01", _: None = Depends(require_admin)
):
    """抓取一帧 SLAM 点云俯视预览（需建图 launch 在跑且有点云）。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    try:
        job = await hub.run_command(robot_id, runbooks.MAPPING_PREVIEW, timeout_sec=50.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    if job.exit_code != 0:
        tail = "\n".join(job.output)[-800:]
        raise HTTPException(503, f"建图快照失败 exit={job.exit_code}\n{tail}")
    try:
        fetched = await hub.fetch_file(
            robot_id, "/tmp/d1_mapping_preview.pgm", max_bytes=4_000_000
        )
    except RuntimeError as exc:
        raise HTTPException(503, str(exc)) from exc
    png = map_store.pgm_bytes_to_png(fetched.data)
    if png is None:
        raise HTTPException(503, "服务器无法转 PNG（需 pillow）")
    return Response(png, media_type="image/png")


@app.get("/api/robots/{robot_id}/maps/{site}/pipeline")
async def api_map_pipeline(robot_id: str, site: str, _: None = Depends(require_admin)):
    """狗上建图→Save→转栅格各步是否存在（需 Agent 在线）。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    map_bin = f"{site}.bin"
    cmd = runbooks.MAP_PIPELINE_STATUS
    exports = f'MAP_STEM="{site}" MAP_BIN="{map_bin}"'
    try:
        job = await hub.run_command(robot_id, f"export {exports}\n{cmd}", timeout_sec=90.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    out = "\n".join(job.output)
    steps = map_status.parse_pipeline_output(out)
    cache_dir = map_store.robot_map_dir(robot_id, site)
    cache = {
        "yaml_cached": (cache_dir / "map.yaml").is_file(),
        "pgm_cached": (cache_dir / "map.pgm").is_file(),
        "waypoints_cached": (cache_dir / "waypoints.yaml").is_file(),
    }
    return {
        "site": site,
        "robot_online": True,
        "steps": steps,
        "report": map_status.format_pipeline_report(steps, cache),
        "job_status": job.status,
        "exit_code": job.exit_code,
        "raw_tail": out[-2000:] if out else "",
    }


@app.post("/api/robots/{robot_id}/maps/{site}/pull")
async def api_map_pull(robot_id: str, site: str, _: None = Depends(require_admin)):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    # 2026-11-30：回传前先清空本机缓存。拉取失败时宁可"无图"(预览 404)
    # 也不静默展示旧图，避免用户误判"新图没回传"。
    map_store.clear_site_cache(robot_id, site)
    try:
        yaml_res = await hub.fetch_file(robot_id, map_store.robot_map_yaml_path(site))
        map_store.save_meta(robot_id, site, yaml_res.data.decode("utf-8"))
        pgm_res = await hub.fetch_file(
            robot_id, map_store.robot_map_pgm_path(site), max_bytes=15_000_000
        )
        map_store.save_pgm_bytes(robot_id, site, pgm_res.data)
        pulled_wp = False
        try:
            wp_res = await hub.fetch_file(robot_id, map_store.waypoints_path_on_robot(site))
            map_store.save_waypoints(robot_id, site, yaml.safe_load(wp_res.data) or {})
            pulled_wp = True
        except Exception:
            pass
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    meta = map_store.load_meta(robot_id, site)
    _registry_touch(robot_id, site)
    return {
        "site": site,
        "pgm_bytes": pgm_res.size,
        "waypoints_pulled": pulled_wp,
        "resolution": meta.get("resolution"),
        "origin": meta.get("origin"),
    }


@app.get("/api/robots/{robot_id}/maps/{site}/meta")
async def api_map_meta(robot_id: str, site: str, _: None = Depends(require_admin)):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    meta = map_store.load_meta(robot_id, site)
    if not meta:
        raise HTTPException(404, "no cached map; call pull first")
    return meta


@app.get("/api/robots/{robot_id}/maps/{site}/preview.png")
async def api_map_preview(
    robot_id: str,
    site: str,
    mode: str = "trinary",
    _: None = Depends(require_admin),
):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    # mode=raw:原始灰度直出(建图原貌/噪点);否则三值(黑墙/白空/灰未知)
    if mode == "raw":
        png = map_store.pgm_to_png_bytes_raw(robot_id, site)
    else:
        png = map_store.pgm_to_png_bytes(robot_id, site)
    if png is None:
        raise HTTPException(404, "preview unavailable (missing pgm or pillow)")
    return Response(png, media_type="image/png")


@app.get("/api/robots/{robot_id}/maps/{site}/waypoints")
async def api_waypoints_get(robot_id: str, site: str, _: None = Depends(require_admin)):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    return map_store.load_waypoints(robot_id, site)


@app.put("/api/robots/{robot_id}/maps/{site}/waypoints")
async def api_waypoints_put(robot_id: str, site: str, body: WaypointsBody, _: None = Depends(require_admin)):
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    data = body.model_dump()
    push = data.pop("push_to_robot", True)
    text = map_store.save_waypoints(robot_id, site, data)
    pushed = False
    if push:
        try:
            remote = map_store.waypoints_path_on_robot(site)
            await hub.push_file(robot_id, remote, text.encode("utf-8"))
            pushed = True
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc
    _registry_touch(robot_id, site)
    return {"saved": True, "pushed_to_robot": pushed, "remote_path": map_store.waypoints_path_on_robot(site)}


async def _push_pgm_to_robot(robot_id: str, site: str, pgm_bytes: bytes) -> dict:
    """将修图后的 PGM 经 zlib 压缩 (~1% 体积) 原子写入狗端 /home/robot/maps/{site}.pgm。"""
    remote = map_store.robot_map_pgm_path(site)
    z_b64 = base64.b64encode(zlib.compress(pgm_bytes, level=6)).decode("ascii")
    cmd = (
        "python3 - <<'PY'\n"
        "import base64, os, shutil, subprocess, zlib\n"
        f"dst = {remote!r}\n"
        "bak = dst + '.bak_before_edit'\n"
        "if os.path.isfile(dst) and not os.path.isfile(bak):\n"
        "    shutil.copy2(dst, bak)\n"
        f"raw = zlib.decompress(base64.b64decode({z_b64!r}))\n"
        "tmp = dst + '.tmp'\n"
        "with open(tmp, 'wb') as f:\n"
        "    f.write(raw)\n"
        "os.replace(tmp, dst)\n"
        "nav_running = subprocess.call(['pgrep', '-f', '[d]1_patrol.launch.py'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0\n"
        "print(f'NAV_STACK_RUNNING={1 if nav_running else 0}')\n"
        "print(f'PUSH_PGM_OK bytes={len(raw)} dst={dst}')\n"
        "PY\n"
    )
    job = await hub.run_command(robot_id, cmd, timeout_sec=45.0)
    out = "\n".join(job.output)
    if job.exit_code != 0 or "PUSH_PGM_OK" not in out:
        raise RuntimeError(f"写入狗端地图失败 (exit={job.exit_code}): {out[-400:]}")
    return {
        "remote_path": remote,
        "compressed_b64_bytes": len(z_b64),
        "nav_stack_running": "NAV_STACK_RUNNING=1" in out,
    }


@app.post("/api/robots/{robot_id}/maps/{site}/edit")
async def api_map_edit(
    robot_id: str,
    site: str,
    body: MapEditBody,
    _: None = Depends(require_admin),
):
    """控制台 2D 手工修图（橡皮擦噪点 / 画笔补墙 / 未知区），原子推送狗端后再落盘缓存。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    if not body.strokes:
        raise HTTPException(400, "strokes 不能为空")
    strokes_dump = [s.model_dump() for s in body.strokes]
    try:
        orig_bytes, out_bytes, res = map_store.render_pgm_strokes(
            robot_id, site, strokes_dump
        )
    except FileNotFoundError as exc:
        raise HTTPException(404, str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc

    pushed = False
    push_info: dict = {}
    if body.push_to_robot:
        try:
            push_info = await _push_pgm_to_robot(robot_id, site, out_bytes)
            pushed = True
        except RuntimeError as exc:
            # 推狗失败时不改写本地缓存，避免重试时二次叠画或本地/狗端分裂
            raise HTTPException(409, str(exc)) from exc
    has_backup = map_store.commit_pgm_edit(robot_id, site, orig_bytes, out_bytes)
    res["has_backup"] = has_backup
    _registry_touch(robot_id, site)
    return {**res, "ok": True, "pushed_to_robot": pushed, **push_info}


@app.post("/api/robots/{robot_id}/maps/{site}/restore")
async def api_map_restore(
    robot_id: str,
    site: str,
    body: MapRestoreBody | None = None,
    _: None = Depends(require_admin),
):
    """还原当前站点的修图前原图备份 map.pgm.orig，原子同步回狗后再覆盖本地。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    bak_bytes = map_store.read_pgm_backup(robot_id, site)
    if bak_bytes is None:
        raise HTTPException(404, "暂无修图备份（尚未修图或已重回传）")
    push = True if body is None else body.push_to_robot
    pushed = False
    push_info: dict = {}
    if push:
        try:
            push_info = await _push_pgm_to_robot(robot_id, site, bak_bytes)
            pushed = True
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc
    map_store.save_pgm_bytes(robot_id, site, bak_bytes)
    _registry_touch(robot_id, site)
    return {"ok": True, "restored": True, "pushed_to_robot": pushed, **push_info}


@app.post("/api/robots/{robot_id}/maps/{site}/reprocess")
async def api_map_reprocess(
    robot_id: str,
    site: str,
    body: MapReprocessBody,
    _: None = Depends(require_admin),
):
    """使用狗上已有 {site}.ply 按自定义 Z_MIN / Z_MAX 重转 2D 栅格，并回传更新控制台缓存。"""
    _check_robot(robot_id)
    site = _norm_site(_validate_site(site))
    if body.z_max <= body.z_min + 0.05:
        raise HTTPException(400, "z_max 必须比 z_min 至少高 0.05m")

    ply_path = f"/home/robot/maps/odin1/{site}.ply"
    out_stem = f"/home/robot/maps/{site}"
    cmd = f"""
set -e
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source ~/d1_nav_ws/install/setup.bash
if [ ! -f {shlex.quote(ply_path)} ]; then
  echo "MISSING_PLY:{ply_path}"
  exit 2
fi
[ -f {shlex.quote(out_stem + '.pgm')} ] && [ ! -f {shlex.quote(out_stem + '.pgm.bak_orig')} ] && cp {shlex.quote(out_stem + '.pgm')} {shlex.quote(out_stem + '.pgm.bak_orig')} || true
[ -f {shlex.quote(out_stem + '.yaml')} ] && [ ! -f {shlex.quote(out_stem + '.yaml.bak_orig')} ] && cp {shlex.quote(out_stem + '.yaml')} {shlex.quote(out_stem + '.yaml.bak_orig')} || true
ros2 run pcd2pgm pcd2pgm_node --ros-args \\
  --params-file ~/d1_nav_ws/install/pcd2pgm/share/pcd2pgm/config/pcd.yaml \\
  -p use_sim_time:=false \\
  -p file_path:={shlex.quote(ply_path)} \\
  -p thre_z_min:={body.z_min:.3f} \\
  -p thre_z_max:={body.z_max:.3f} \\
  -p leaf_size:={body.leaf_size:.3f} \\
  -p thre_radius:={body.radius:.3f} \\
  -p thres_point_count:={int(body.min_neighbors)} \\
  -p map_file_name:={shlex.quote(out_stem)} \\
  -p flag_map_file:=true
sed -i 's|^image:.*|image: {site}.pgm|' {shlex.quote(out_stem + '.yaml')}
pgrep -f '[d]1_patrol.launch.py' >/dev/null && echo "NAV_STACK_RUNNING=1" || echo "NAV_STACK_RUNNING=0"
echo "REPROCESS_OK"
"""
    try:
        job = await hub.run_command(robot_id, cmd, timeout_sec=120.0)
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc
    out = "\n".join(job.output)
    if job.exit_code != 0 or "REPROCESS_OK" not in out:
        raise HTTPException(409, f"重转栅格失败 (exit={job.exit_code}):\n{out[-1500:]}")
    nav_stack_running = "NAV_STACK_RUNNING=1" in out

    map_store.clear_pgm_backup(robot_id, site)
    try:
        yaml_res = await hub.fetch_file(robot_id, map_store.robot_map_yaml_path(site))
        map_store.save_meta(robot_id, site, yaml_res.data.decode("utf-8"))
        pgm_res = await hub.fetch_file(
            robot_id, map_store.robot_map_pgm_path(site), max_bytes=15_000_000
        )
        map_store.save_pgm_bytes(robot_id, site, pgm_res.data)
    except RuntimeError as exc:
        raise HTTPException(409, f"狗上重转成功但回传失败: {exc}") from exc

    meta = map_store.load_meta(robot_id, site)
    _registry_touch(robot_id, site)
    return {
        "ok": True,
        "site": site,
        "z_min": body.z_min,
        "z_max": body.z_max,
        "leaf_size": body.leaf_size,
        "pgm_bytes": pgm_res.size,
        "resolution": meta.get("resolution"),
        "origin": meta.get("origin"),
        "nav_stack_running": nav_stack_running,
        "log_tail": out[-1200:],
    }


@app.get("/api/robots/{robot_id}/maps")
async def api_maps_registry(robot_id: str, _: None = Depends(require_admin)):
    """控制台地图目录（registry.json）；不触发 Agent 任务，离线也能展示。"""
    _check_robot(robot_id)
    data = map_registry.load(robot_id)
    last_sync = float(data.get("last_sync_at") or 0.0)
    return {
        **data,
        "robot_online": _robot_online(robot_id),
        "needs_sync": last_sync <= 0,
        "sync_age_sec": round(time.time() - last_sync, 1) if last_sync > 0 else None,
    }


@app.post("/api/robots/{robot_id}/maps/sync")
async def api_maps_sync(robot_id: str, _: None = Depends(require_admin)):
    """扫描狗上地图资产，合并进控制台 registry.json。"""
    _check_robot(robot_id)
    if not _robot_online(robot_id):
        raise HTTPException(409, f"robot {robot_id} 离线，无法同步狗上地图")
    async with map_registry.lock_for(robot_id):
        try:
            job = await hub.run_command(robot_id, map_library.LIST_MAPS, timeout_sec=45.0)
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc
        raw = "\n".join(job.output)
        if job.exit_code != 0:
            raise HTTPException(
                502, f"地图探针失败 exit={job.exit_code}: {raw[-800:]}"
            )
        try:
            listing = map_library.parse_listing(raw)
        except ValueError as exc:
            raise HTTPException(502, str(exc)) from exc
        if not listing.get("ok"):
            raise HTTPException(502, "地图探针未返回 ok")
        cache = map_store.list_cached_maps(robot_id)
        data = map_registry.merge_sync(robot_id, listing, cache)
    return {**data, "robot_online": True, "needs_sync": False, "sync_age_sec": 0.0}


@app.put("/api/robots/{robot_id}/maps/active")
async def api_maps_active(
    robot_id: str, body: ActiveMapBody, _: None = Depends(require_admin)
):
    """记录该机器人当前选用的地图（仅控制台目录，不启动导航）。"""
    _check_robot(robot_id)
    site = _validate_site(body.site.strip())
    async with map_registry.lock_for(robot_id):
        data = map_registry.set_active(robot_id, site)
    return {"ok": True, "active_map": data.get("active_map", site)}


@app.delete("/api/robots/{robot_id}/maps/{site}")
async def api_maps_delete(
    robot_id: str,
    site: str,
    confirm: str = "",
    dry_run: bool = False,
    _: None = Depends(require_admin),
):
    """彻底删除一张地图：狗上整套文件 + 控制台 registry/缓存/出发点。

    confirm=1 为服务端二次确认；dry_run=1 只返回将删清单，不落任何改动。
    """
    _check_robot(robot_id)
    site = _validate_site(site)
    if confirm.strip().lower() not in ("1", "true", "yes", "on"):
        raise HTTPException(400, "删除需二次确认：confirm=1")
    if not _robot_online(robot_id):
        raise HTTPException(409, f"robot {robot_id} 离线，无法核实并删除狗上地图")
    async with map_registry.lock_for(robot_id):
        try:
            job = await hub.run_command(
                robot_id,
                map_library.build_delete_command(site, dry_run=dry_run),
                timeout_sec=60.0,
            )
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc
        raw = "\n".join(job.output)
        result = map_library.parse_delete_output(raw)
        if result["blocked"]:
            raise HTTPException(409, result["blocked_reason"] or "删除被阻断")
        if job.exit_code != 0 or result["failed"]:
            raise HTTPException(
                409, f"删除失败 exit={job.exit_code}: {raw[-800:]}"
            )
        registry_entry_removed = False
        cache_removed = False
        active_cleared = False
        if not dry_run:
            before_active = map_registry.load(robot_id).get("active_map", "")
            registry_entry_removed = map_registry.remove(robot_id, site)
            cache_removed = map_store.remove_site_cache(robot_id, site)
            home_store.clear_home(robot_id, site)
            active_cleared = before_active == site
    return {
        "ok": True,
        "site": site,
        "dry_run": dry_run,
        "removed_files": result["files"],
        "removed_bytes": result["total_bytes"],
        "file_count": result["file_count"],
        "registry_entry_removed": registry_entry_removed,
        "cache_removed": cache_removed,
        "active_cleared": active_cleared,
    }


@app.websocket("/ws/agent")
async def ws_agent(websocket: WebSocket):
    await websocket.accept()
    robot_id: str | None = None
    try:
        raw = await asyncio.wait_for(websocket.receive_json(), timeout=30.0)
        if raw.get("type") != "hello":
            await websocket.send_json({"type": "hello_reject", "reason": "expected hello"})
            await websocket.close()
            return

        robot_id = str(raw.get("robot_id", ""))
        token = str(raw.get("token", ""))
        meta = _robot_registry().get(robot_id)
        if not meta or meta.get("token") != token:
            await websocket.send_json({"type": "hello_reject", "reason": "auth"})
            await websocket.close()
            return

        await hub.register(robot_id, websocket, raw)
        await websocket.send_json({"type": "hello_ack", "robot_id": robot_id})

        while True:
            msg = await websocket.receive_json()
            hub.touch_heartbeat(robot_id)
            mtype = msg.get("type")
            if mtype == "heartbeat":
                continue
            if mtype == "run_output":
                hub.on_run_output(
                    str(msg.get("job_id", "")),
                    str(msg.get("stream", "out")),
                    str(msg.get("chunk", "")),
                )
                continue
            if mtype == "run_finished":
                hub.on_run_finished(str(msg.get("job_id", "")), int(msg.get("exit_code", 1)))
                continue
            if mtype == "file_response":
                tid = str(msg.get("transfer_id", ""))
                ok = bool(msg.get("ok"))
                path = str(msg.get("path", ""))
                data = base64.b64decode(msg.get("data_b64", "") or "")
                error = str(msg.get("error", ""))
                hub.on_file_response(tid, ok, path, data, error)
    except WebSocketDisconnect:
        pass
    except asyncio.TimeoutError:
        pass
    finally:
        hub.fail_session_jobs(id(websocket), "agent disconnected")
        if robot_id and hub.unregister_if(robot_id, websocket):
            # 会话已注销：立即失败该机器所有悬空任务，HTTP 请求不再卡到超时
            hub.fail_robot_jobs(robot_id, "agent disconnected")


def main() -> None:
    import uvicorn

    cfg = load_server_config()
    uvicorn.run(
        "d1_nav_console.main:app",
        host=cfg.get("listen_host", "0.0.0.0"),
        port=int(cfg.get("listen_port", 8090)),
        reload=False,
        # 狗上 agent（ws_minimal）执行长任务期间不回协议层 pong，会被默认 20s ping 超时掐断；
        # 关闭协议层 ping，离线判定交给应用层心跳（agent_offline_sec + evict watchdog）
        ws_ping_interval=None,
        ws_ping_timeout=None,
    )


if __name__ == "__main__":
    main()
