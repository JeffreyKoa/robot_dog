"""极简 WebSocket 客户端（仅 asyncio，供 Python 3.10 真机无 pip 场景）。"""
from __future__ import annotations

import asyncio
import base64
import hashlib
import os
import ssl
import struct
from typing import AsyncIterator
from urllib.parse import urlparse

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _gen_key() -> str:
    return base64.b64encode(os.urandom(16)).decode("ascii")


class WSConnection:
    """仅文本帧 + ping/pong；接口贴近 websockets.connect。"""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self._reader = reader
        self._writer = writer
        self._closed = False
        self._send_lock = asyncio.Lock()

    async def _send_masked(self, opcode: int, payload: bytes = b"") -> None:
        """客户端发往服务端帧必须 MASK（RFC6455），否则 uvicorn 会关连接。"""
        header = bytearray([0x80 | opcode])
        ln = len(payload)
        mask_key = os.urandom(4)
        if ln < 126:
            header.append(0x80 | ln)
        elif ln < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack(">H", ln))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack(">Q", ln))
        header.extend(mask_key)
        masked = bytes(b ^ mask_key[i % 4] for i, b in enumerate(payload))
        async with self._send_lock:
            self._writer.write(bytes(header) + masked)
            await self._writer.drain()

    async def send(self, data: str) -> None:
        await self._send_masked(0x1, data.encode("utf-8"))

    async def _read_frame(self) -> str:
        b1 = (await self._reader.readexactly(1))[0]
        b2 = (await self._reader.readexactly(1))[0]
        opcode = b1 & 0x0F
        masked = (b2 & 0x80) != 0
        ln = b2 & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", await self._reader.readexactly(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", await self._reader.readexactly(8))[0]
        mask_key = await self._reader.readexactly(4) if masked else b""
        payload = await self._reader.readexactly(ln)
        if masked:
            payload = bytes(b ^ mask_key[i % 4] for i, b in enumerate(payload))
        if opcode == 0x8:
            self._closed = True
            raise ConnectionError("websocket closed")
        if opcode == 0x9:
            await self._pong(payload)
            return await self._read_frame()
        if opcode == 0xA:
            return await self._read_frame()
        if opcode == 0x1:
            return payload.decode("utf-8")
        return await self._read_frame()

    async def _pong(self, data: bytes) -> None:
        await self._send_masked(0xA, data)

    async def _ping(self) -> None:
        await self._send_masked(0x9, b"")

    def __aiter__(self) -> WSConnection:
        return self

    async def __anext__(self) -> str:
        if self._closed:
            raise StopAsyncIteration
        return await self._read_frame()

    async def close(self) -> None:
        if self._closed:
            return
        try:
            await self._send_masked(0x8, b"")
        except Exception:
            pass
        self._writer.close()
        self._closed = True


class WSConnect:
    def __init__(self, url: str, ping_interval: float = 0, ping_timeout: float = 0):
        self.url = url
        self.ping_interval = ping_interval
        self.ping_timeout = ping_timeout
        self._conn: WSConnection | None = None
        self._pinger: asyncio.Task | None = None

    async def __aenter__(self) -> WSConnection:
        u = urlparse(self.url)
        host = u.hostname or "localhost"
        port = u.port or (443 if u.scheme == "wss" else 80)
        path = u.path or "/"
        if u.query:
            path += "?" + u.query
        ssl_ctx = ssl.create_default_context() if u.scheme == "wss" else None
        reader, writer = await asyncio.open_connection(host, port, ssl=ssl_ctx)
        key = _gen_key()
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n"
            "\r\n"
        )
        writer.write(req.encode())
        await writer.drain()
        status = await reader.readline()
        if b"101" not in status:
            raise ConnectionError(f"handshake failed: {status!r}")
        while True:
            line = await reader.readline()
            if line in (b"\r\n", b"\n", b""):
                break
        accept = base64.b64encode(
            hashlib.sha1((key + _WS_GUID).encode()).digest()
        ).decode()
        self._conn = WSConnection(reader, writer)
        if self.ping_interval > 0:

            async def _loop():
                while self._conn and not self._conn._closed:
                    await asyncio.sleep(self.ping_interval)
                    try:
                        await self._conn._ping()
                    except Exception:
                        break

            self._pinger = asyncio.create_task(_loop())
        return self._conn

    async def __aexit__(self, *exc) -> None:
        if self._pinger:
            self._pinger.cancel()
        if self._conn:
            await self._conn.close()


def connect(url: str, ping_interval: float = 20, ping_timeout: float = 60) -> WSConnect:
    return WSConnect(url, ping_interval=ping_interval, ping_timeout=ping_timeout)