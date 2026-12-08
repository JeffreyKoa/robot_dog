"""Agent 主循环：出站 WSS。"""
from __future__ import annotations

import asyncio
import json
import os
import sys

try:
    import fcntl
except ImportError:  # Windows 开发机仅导入检查用
    fcntl = None  # type: ignore

from config import load_agent_config
from fs_transfer import read_file_b64, write_file_b64
from runner import hostname, stream_bash

AGENT_VERSION = "0.2.0"


def _pick_websockets(use_minimal: bool):
    if sys.version_info < (3, 11) or use_minimal:
        import ws_minimal as websockets  # type: ignore

        return websockets
    import websockets

    return websockets


def _is_emergency_stop(command: str) -> bool:
    return "=== stop stack begin ===" in command or "teleop_command use_sdk false" in command


async def handle_messages(ws) -> None:
    send_lock = asyncio.Lock()
    run_sem = asyncio.Semaphore(4)
    active_tasks: set[asyncio.Task] = set()

    async def send_json(payload: dict) -> None:
        raw_out = json.dumps(payload)
        async with send_lock:
            await ws.send(raw_out)

    async def exec_run_job(job_id: str | None, command: str) -> None:
        async def on_chunk(stream: str, text: str):
            try:
                await send_json(
                    {
                        "type": "run_output",
                        "job_id": job_id,
                        "stream": stream,
                        "chunk": text,
                    }
                )
            except Exception:
                pass

        try:
            if _is_emergency_stop(command):
                # 急停/恢复遥控走快车道：绕开并发槽限制，防止被慢查询(save_map/tf2_echo)阻塞
                code = await stream_bash(command, on_chunk)
            else:
                async with run_sem:
                    code = await stream_bash(command, on_chunk)
            await send_json({"type": "run_finished", "job_id": job_id, "exit_code": int(code)})
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001
            try:
                await send_json(
                    {"type": "run_output", "job_id": job_id, "stream": "stderr", "chunk": f"(agent exec error: {exc})\n"}
                )
                await send_json({"type": "run_finished", "job_id": job_id, "exit_code": 1})
            except Exception:
                pass

    try:
        async for raw in ws:
            if isinstance(raw, bytes):
                raw = raw.decode()
            try:
                msg = json.loads(raw)
                mtype = msg.get("type")
                if mtype == "hello_ack":
                    print("[agent] connected", msg.get("robot_id"), flush=True)
                elif mtype == "hello_reject":
                    print("[agent] rejected:", msg.get("reason"), file=sys.stderr, flush=True)
                    await ws.close()
                    return
                elif mtype == "run":
                    # 异步派生任务而非原地 await：避免慢命令(save_map/8s tf2_echo/start_patrol)
                    # 卡死 WebSocket 读循环，导致后续急停/日志/位姿命令全部堵死。
                    job_id = msg.get("job_id")
                    command = msg.get("command", "")
                    task = asyncio.create_task(exec_run_job(job_id, command))
                    active_tasks.add(task)
                    task.add_done_callback(active_tasks.discard)
                elif mtype == "fetch_file":
                    tid = msg.get("transfer_id", "")
                    path = str(msg.get("path", ""))
                    max_bytes = int(msg.get("max_bytes", 5_000_000))
                    try:
                        b64, size = read_file_b64(path, max_bytes)
                        await send_json(
                            {
                                "type": "file_response",
                                "transfer_id": tid,
                                "ok": True,
                                "path": path,
                                "data_b64": b64,
                                "size": size,
                            }
                        )
                    except Exception as exc:
                        await send_json(
                            {
                                "type": "file_response",
                                "transfer_id": tid,
                                "ok": False,
                                "path": path,
                                "error": str(exc),
                            }
                        )
                elif mtype == "push_file":
                    tid = msg.get("transfer_id", "")
                    path = str(msg.get("path", ""))
                    try:
                        write_file_b64(path, str(msg.get("data_b64", "")))
                        await send_json(
                            {
                                "type": "file_response",
                                "transfer_id": tid,
                                "ok": True,
                                "path": path,
                                "data_b64": "",
                                "size": 0,
                            }
                        )
                    except Exception as exc:
                        await send_json(
                            {
                                "type": "file_response",
                                "transfer_id": tid,
                                "ok": False,
                                "path": path,
                                "error": str(exc),
                            }
                        )
            except Exception as exc:  # noqa: BLE001
                # 单条消息处理失败不允许拖垮整个接收循环（否则心跳虽在、任务全丢）
                print(f"[agent] message error: {exc}", file=sys.stderr, flush=True)
    finally:
        for task in list(active_tasks):
            task.cancel()


async def heartbeat(ws) -> None:
    while True:
        await asyncio.sleep(20)
        try:
            await ws.send(json.dumps({"type": "heartbeat"}))
        except Exception as exc:  # noqa: BLE001
            # 连接已死：静默退出会让控制台在 50s 后才判离线；退出任务由 run_once 重连兜底
            print(f"[agent] heartbeat stop: {exc}", file=sys.stderr, flush=True)
            return


async def run_once(
    url: str, robot_id: str, token: str, *, use_minimal_ws: bool, websockets_mod
) -> None:
    # ws_minimal 用应用层 heartbeat；协议层 ping 易与未掩码实现冲突
    ping_iv = 0 if use_minimal_ws else 20
    async with websockets_mod.connect(url, ping_interval=ping_iv, ping_timeout=60) as ws:
        await ws.send(
            json.dumps(
                {
                    "type": "hello",
                    "robot_id": robot_id,
                    "token": token,
                    "hostname": hostname(),
                    "agent_version": AGENT_VERSION,
                }
            )
        )
        hb = asyncio.create_task(heartbeat(ws))
        try:
            await handle_messages(ws)
        finally:
            hb.cancel()


async def main_loop() -> None:
    cfg = load_agent_config()
    websockets_mod = _pick_websockets(cfg.ws_minimal)

    backoff = 5
    while True:
        try:
            await run_once(
                cfg.console_wss,
                cfg.robot_id,
                cfg.token,
                use_minimal_ws=cfg.ws_minimal,
                websockets_mod=websockets_mod,
            )
            backoff = 5
        except Exception as exc:
            print(f"[agent] disconnected: {exc}; retry in {backoff}s", file=sys.stderr)
            await asyncio.sleep(backoff)
            backoff = min(backoff * 2, 30)


_LOCK_FD = None


def _acquire_singleton_lock() -> bool:
    """进程级独占文件锁，防止 systemd 与 nohup 双开同一 robot_id 互相踢下线。"""
    global _LOCK_FD
    if fcntl is None:
        return True
    lock_path = "/tmp/d1_robot_agent.lock"
    fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        try:
            holder = os.read(fd, 32).decode(errors="ignore").strip()
        except OSError:
            holder = "?"
        os.close(fd)
        print(
            f"[agent] another d1_robot_agent is already running (pid={holder}), exiting",
            file=sys.stderr,
            flush=True,
        )
        return False
    os.ftruncate(fd, 0)
    os.write(fd, str(os.getpid()).encode("ascii"))
    _LOCK_FD = fd
    return True


def main() -> None:
    if not _acquire_singleton_lock():
        raise SystemExit(0)
    asyncio.run(main_loop())


if __name__ == "__main__":
    main()