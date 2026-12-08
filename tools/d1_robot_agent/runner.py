"""在狗上执行 bash 命令并流式输出。"""
from __future__ import annotations

import asyncio
import os
import signal
import socket


def _job_timeout_sec() -> float:
    """单任务硬超时；agent 串行执行，任何一个任务挂死都会堵死后续所有命令。"""
    try:
        return float(os.environ.get("D1_AGENT_JOB_TIMEOUT_SEC", "900"))
    except ValueError:
        return 900.0


async def stream_bash(command: str, on_chunk, timeout_sec: float | None = None) -> int:
    """command 经 bash -s 执行（脚本走 stdin，避免 pkill 误杀含同款参数的 bash -lc）。

    带进程组硬超时：ros2 CLI 有时会挂住不退出（如 2026-11-21 现场 `ros2 topic pub
    --times` 不退出），必须有 killpg 兜底，否则 agent 永久堵死。
    """
    timeout_sec = timeout_sec if timeout_sec is not None else _job_timeout_sec()
    proc = await asyncio.create_subprocess_exec(
        "bash",
        "-s",
        stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
        env=os.environ.copy(),
        # 独立进程组：超时可 killpg 连孙子进程（ros2 CLI、timeout 包装的子进程）一起杀
        start_new_session=True,
    )
    proc.stdin.write(command.encode("utf-8"))
    await proc.stdin.drain()
    proc.stdin.close()

    async def drain(stream, name: str):
        if stream is None:
            return
        while True:
            line = await stream.readline()
            if not line:
                break
            await on_chunk(name, line.decode(errors="replace"))

    async def run() -> int:
        await asyncio.gather(drain(proc.stdout, "stdout"), drain(proc.stderr, "stderr"))
        return await proc.wait()

    try:
        return await asyncio.wait_for(run(), timeout=timeout_sec)
    except asyncio.TimeoutError:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        await proc.wait()
        return 124  # 约定俗成的 timeout 退出码


def hostname() -> str:
    return socket.gethostname()
