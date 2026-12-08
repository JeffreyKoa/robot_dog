"""Agent WebSocket 连接池与任务下发。"""
from __future__ import annotations

import asyncio
import time
import uuid
from dataclasses import dataclass, field
from typing import Any

from fastapi import WebSocket

from d1_nav_console.config import load_server_config


def _offline_sec() -> float:
    return float(load_server_config().get("agent_offline_sec", 50))


@dataclass
class AgentSession:
    robot_id: str
    websocket: WebSocket
    hostname: str = ""
    connected_at: float = field(default_factory=time.time)
    last_heartbeat: float = field(default_factory=time.time)
    agent_version: str = ""


@dataclass
class JobRecord:
    job_id: str
    robot_id: str
    command: str
    status: str = "pending"
    exit_code: int | None = None
    output: list[str] = field(default_factory=list)
    session_id: int | None = None


@dataclass
class FileTransferResult:
    path: str
    data: bytes
    size: int


class AgentHub:
    def __init__(self) -> None:
        self._agents: dict[str, AgentSession] = {}
        self._jobs: dict[str, JobRecord] = {}
        self._waiters: dict[str, asyncio.Future[int]] = {}
        self._file_waiters: dict[str, asyncio.Future[FileTransferResult]] = {}

    @staticmethod
    def session_online(sess: AgentSession | None, now: float | None = None) -> bool:
        if sess is None:
            return False
        now = now or time.time()
        return (now - sess.last_heartbeat) < _offline_sec()

    def list_robots(self, registry: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
        rows = []
        now = time.time()
        limit = _offline_sec()
        for rid, meta in registry.items():
            sess = self._agents.get(rid)
            online = self.session_online(sess, now)
            last_hb = sess.last_heartbeat if sess else None
            if online:
                offline_reason = ""
            elif sess is None:
                offline_reason = "未连接"
            elif (now - (last_hb or 0)) >= limit:
                offline_reason = "心跳超时"
            else:
                offline_reason = "未知"
            rows.append(
                {
                    "id": rid,
                    "name": meta.get("name", rid),
                    "online": online,
                    "hostname": sess.hostname if sess else "",
                    "last_heartbeat": last_hb,
                    "seconds_since_heartbeat": (
                        round(now - last_hb, 1) if last_hb is not None else None
                    ),
                    "offline_reason": offline_reason,
                    "agent_offline_sec": limit,
                }
            )
        return rows

    async def evict_stale_sessions(self) -> int:
        """关闭超过心跳阈值的僵死 WebSocket，避免列表长期误判在线。"""
        now = time.time()
        limit = _offline_sec()
        evicted = 0
        for rid, sess in list(self._agents.items()):
            if now - sess.last_heartbeat < limit:
                continue
            try:
                await sess.websocket.close()
            except Exception:
                pass
            self.unregister(rid)
            self.fail_robot_jobs(rid, "heartbeat timeout")
            evicted += 1
        return evicted

    async def register(
        self, robot_id: str, websocket: WebSocket, hello: dict[str, Any]
    ) -> None:
        old = self._agents.get(robot_id)
        if old is not None and old.websocket is not websocket:
            self.fail_session_jobs(id(old.websocket), "replaced by newer agent connection")
            try:
                await old.websocket.close()
            except Exception:
                pass
        self._agents[robot_id] = AgentSession(
            robot_id=robot_id,
            websocket=websocket,
            hostname=str(hello.get("hostname", "")),
            agent_version=str(hello.get("agent_version", "")),
        )

    def unregister(self, robot_id: str) -> None:
        self._agents.pop(robot_id, None)

    def unregister_if(self, robot_id: str, websocket) -> bool:
        """仅当当前会话属于该 websocket 时才注销（防止旧连接退出误删新会话）。返回是否执行了注销。"""
        sess = self._agents.get(robot_id)
        if sess is not None and sess.websocket is websocket:
            self._agents.pop(robot_id, None)
            return True
        return False

    def _fail_matching_jobs(self, pred, reason: str) -> int:
        n = 0
        for job in list(self._jobs.values()):
            if not pred(job):
                continue
            if job.status in ("pending", "running"):
                job.status = "failed"
                job.output.append(f"(agent disconnected: {reason})")
                n += 1
            fut = self._waiters.pop(job.job_id, None)
            if fut and not fut.done():
                fut.set_exception(RuntimeError(f"agent disconnected: {reason}"))
        return n

    def fail_session_jobs(self, session_id: int, reason: str) -> int:
        """关闭指定 WebSocket 会话上的所有未完成任务（避免新连接踢掉旧连接后任务永久停留在 running）。"""
        return self._fail_matching_jobs(lambda j: j.session_id == session_id, reason)

    def fail_robot_jobs(self, robot_id: str, reason: str) -> int:
        """agent 断开时把该机器所有未完成任务标记失败，唤醒等待中的 HTTP 请求（避免 UI 悬空）。"""
        return self._fail_matching_jobs(lambda j: j.robot_id == robot_id, reason)

    def touch_heartbeat(self, robot_id: str) -> None:
        sess = self._agents.get(robot_id)
        if sess:
            sess.last_heartbeat = time.time()

    def _pending_count(self, robot_id: str) -> int:
        return sum(
            1
            for j in self._jobs.values()
            if j.robot_id == robot_id and j.status in ("pending", "running")
        )

    def create_external_job(self, robot_id: str, command: str) -> JobRecord:
        """创建由非 Agent 通道（如 SSH 应急直连）执行的任务记录。"""
        job = JobRecord(
            job_id=str(uuid.uuid4()),
            robot_id=robot_id,
            command=command,
            status="running",
            session_id=id(sess.websocket),
        )
        self._jobs[job.job_id] = job
        return job

    async def start_command(
        self, robot_id: str, command: str, *, priority: bool = False
    ) -> JobRecord:
        """同步确认 WebSocket 发送完成后返回 job_id（避免半开连接假成功）。"""
        sess = self._agents.get(robot_id)
        if not self.session_online(sess):
            raise RuntimeError(f"robot {robot_id} 离线")
        if not priority and self._pending_count(robot_id) >= 6:
            raise RuntimeError(f"robot {robot_id} 任务队列繁忙，请稍后再试")

        job = JobRecord(
            job_id=str(uuid.uuid4()),
            robot_id=robot_id,
            command=command,
            status="running",
            session_id=id(sess.websocket),
        )
        self._jobs[job.job_id] = job

        try:
            await asyncio.wait_for(
                sess.websocket.send_json(
                    {"type": "run", "job_id": job.job_id, "command": command}
                ),
                timeout=5.0,
            )
        except Exception as exc:  # noqa: BLE001
            job.status = "failed"
            job.output.append(f"(send failed: {exc})")
            raise RuntimeError(f"send failed: {exc}") from exc
        return job

    async def run_command(
        self, robot_id: str, command: str, timeout_sec: float = 3600.0
    ) -> JobRecord:
        sess = self._agents.get(robot_id)
        if not self.session_online(sess):
            raise RuntimeError(f"robot {robot_id} 离线")
        # 队列保护：同机器人未完成任务过多时直接拒绝，避免无限堆积拖垮后续命令
        pending = self._pending_count(robot_id)
        if pending >= 6:
            raise RuntimeError(f"robot {robot_id} 任务队列繁忙（{pending} 个未完成），请稍后再试")

        job_id = str(uuid.uuid4())
        job = JobRecord(
            job_id=job_id,
            robot_id=robot_id,
            command=command,
            status="running",
            session_id=id(sess.websocket),
        )
        self._jobs[job_id] = job

        loop = asyncio.get_event_loop()
        fut: asyncio.Future[int] = loop.create_future()
        self._waiters[job_id] = fut

        try:
            await asyncio.wait_for(
                sess.websocket.send_json(
                    {"type": "run", "job_id": job_id, "command": command}
                ),
                timeout=5.0,
            )
        except Exception as exc:  # noqa: BLE001
            self._waiters.pop(job_id, None)
            job.status = "failed"
            job.output.append(f"(send failed: {exc})")
            raise RuntimeError(f"send failed: {exc}") from exc

        try:
            exit_code = await asyncio.wait_for(fut, timeout=timeout_sec)
            job.exit_code = exit_code
            job.status = "ok" if exit_code == 0 else "failed"
        except asyncio.TimeoutError:
            job.status = "timeout"
            job.output.append("(server timeout)")
        finally:
            self._waiters.pop(job_id, None)
        return job

    def on_run_output(self, job_id: str, stream: str, chunk: str) -> None:
        job = self._jobs.get(job_id)
        if job:
            job.output.append(f"[{stream}] {chunk}")

    def on_run_finished(self, job_id: str, exit_code: int) -> None:
        job = self._jobs.get(job_id)
        if job:
            job.exit_code = exit_code
            job.status = "ok" if exit_code == 0 else "failed"
        fut = self._waiters.get(job_id)
        if fut and not fut.done():
            fut.set_result(exit_code)

    def get_job(self, job_id: str) -> JobRecord | None:
        return self._jobs.get(job_id)

    async def fetch_file(
        self, robot_id: str, remote_path: str, timeout_sec: float = 120.0, max_bytes: int = 5_000_000
    ) -> FileTransferResult:
        sess = self._agents.get(robot_id)
        if not self.session_online(sess):
            raise RuntimeError(f"robot {robot_id} 离线")
        tid = str(uuid.uuid4())
        loop = asyncio.get_event_loop()
        fut: asyncio.Future[FileTransferResult] = loop.create_future()
        self._file_waiters[tid] = fut
        await sess.websocket.send_json(
            {
                "type": "fetch_file",
                "transfer_id": tid,
                "path": remote_path,
                "max_bytes": max_bytes,
            }
        )
        try:
            return await asyncio.wait_for(fut, timeout=timeout_sec)
        except asyncio.TimeoutError as exc:
            raise RuntimeError(f"agent 响应超时（{timeout_sec:.0f}s）") from exc
        finally:
            self._file_waiters.pop(tid, None)

    async def push_file(
        self, robot_id: str, remote_path: str, data: bytes, timeout_sec: float = 120.0
    ) -> None:
        sess = self._agents.get(robot_id)
        if not self.session_online(sess):
            raise RuntimeError(f"robot {robot_id} 离线")
        import base64

        tid = str(uuid.uuid4())
        loop = asyncio.get_event_loop()
        fut: asyncio.Future[FileTransferResult] = loop.create_future()
        self._file_waiters[tid] = fut
        await sess.websocket.send_json(
            {
                "type": "push_file",
                "transfer_id": tid,
                "path": remote_path,
                "data_b64": base64.b64encode(data).decode("ascii"),
            }
        )
        try:
            await asyncio.wait_for(fut, timeout=timeout_sec)
        except asyncio.TimeoutError as exc:
            raise RuntimeError(f"agent 响应超时（{timeout_sec:.0f}s）") from exc
        finally:
            self._file_waiters.pop(tid, None)

    def on_file_response(
        self, transfer_id: str, ok: bool, path: str, data: bytes, error: str = ""
    ) -> None:
        fut = self._file_waiters.get(transfer_id)
        if not fut or fut.done():
            return
        if ok:
            fut.set_result(FileTransferResult(path=path, data=data, size=len(data)))
        else:
            fut.set_exception(RuntimeError(error or "file transfer failed"))