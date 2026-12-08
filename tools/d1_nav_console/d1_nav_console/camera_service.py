"""RTSP 快照（ffmpeg）与海康系 ISAPI 云台。"""
from __future__ import annotations

import asyncio
from urllib.parse import quote
from urllib.request import HTTPDigestAuthHandler, HTTPPasswordMgrWithDefaultRealm, Request, build_opener

from d1_nav_console.camera_config import camera_for_site, ffmpeg_bin


def resolve_rtsp_url(cam: dict) -> str:
    explicit = (cam.get("rtsp_url") or "").strip()
    if explicit:
        return explicit
    user = str(cam.get("user") or "admin")
    password = str(cam.get("password") or "")
    host = str(cam["host"])
    port = int(cam.get("rtsp_port") or 554)
    channel = int(cam.get("rtsp_channel_sub") or 102)
    auth = f"{quote(user, safe='')}:{quote(password, safe='')}"
    return f"rtsp://{auth}@{host}:{port}/Streaming/Channels/{channel}"


async def grab_jpeg_frame(
    cam: dict,
    *,
    timeout_sec: float = 22.0,
) -> bytes:
    rtsp = resolve_rtsp_url(cam)
    transport = str(cam.get("rtsp_transport") or "tcp")
    ff = ffmpeg_bin()
    cmd = [
        ff,
        "-nostdin",
        "-loglevel",
        "error",
        "-rtsp_transport",
        transport,
        "-i",
        rtsp,
        "-an",
        "-frames:v",
        "1",
        "-f",
        "image2pipe",
        "-vcodec",
        "mjpeg",
        "-",
    ]
    proc = await asyncio.create_subprocess_exec(
        *cmd,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
    )
    try:
        stdout, stderr = await asyncio.wait_for(proc.communicate(), timeout=timeout_sec)
    except asyncio.TimeoutError:
        proc.kill()
        await proc.wait()
        raise RuntimeError("ffmpeg 取流超时（检查摄像机 IP、RTSP 与网段）") from None
    if proc.returncode != 0 or not stdout:
        err = (stderr or b"").decode("utf-8", errors="replace").strip()[-600:]
        raise RuntimeError(err or f"ffmpeg exit {proc.returncode}")
    return stdout


def _ptz_deltas(action: str, speed: int) -> tuple[int, int, int]:
    s = max(1, min(100, speed))
    pan = tilt = zoom = 0
    if action == "left":
        pan = -s
    elif action == "right":
        pan = s
    elif action == "up":
        tilt = s
    elif action == "down":
        tilt = -s
    elif action == "zoom_in":
        zoom = s
    elif action == "zoom_out":
        zoom = -s
    elif action == "stop":
        pass
    else:
        raise ValueError(f"unknown ptz action: {action}")
    return pan, tilt, zoom


def ptz_isapi(cam: dict, action: str, speed: int = 40) -> None:
    """Continuous PTZ（海康 ISAPI，守望者/HC 系球机常用）。"""
    if not cam.get("ptz_enabled"):
        raise RuntimeError("ptz_disabled in cameras.yaml")
    host = str(cam["host"])
    user = str(cam.get("user") or "admin")
    password = str(cam.get("password") or "")
    ch = int(cam.get("isapi_channel") or 1)
    pan, tilt, zoom = _ptz_deltas(action, speed)
    body = (
        f'<?xml version="1.0" encoding="UTF-8"?>'
        f"<PTZData><pan>{pan}</pan><tilt>{tilt}</tilt><zoom>{zoom}</zoom></PTZData>"
    ).encode("utf-8")
    url = f"http://{host}/ISAPI/PTZCtrl/channels/{ch}/continuous"
    pm = HTTPPasswordMgrWithDefaultRealm()
    pm.add_password(None, f"http://{host}", user, password)
    opener = build_opener(HTTPDigestAuthHandler(pm))
    req = Request(url, data=body, method="PUT")
    req.add_header("Content-Type", "application/xml")
    try:
        with opener.open(req, timeout=8) as resp:
            if resp.status >= 400:
                raise RuntimeError(f"ISAPI HTTP {resp.status}")
    except Exception as exc:
        raise RuntimeError(f"PTZ 请求失败: {exc}") from exc


def public_camera_status(site: str) -> dict:
    cam = camera_for_site(site)
    if not cam:
        return {"site": site, "configured": False}
    return {
        "site": site,
        "configured": True,
        "name": cam.get("name") or site,
        "host": cam.get("host"),
        "model_hint": "SW-MIP7425MD",
        "ptz_enabled": bool(cam.get("ptz_enabled")),
        "rtsp_transport": cam.get("rtsp_transport") or "tcp",
        "has_rtsp_url": bool((cam.get("rtsp_url") or "").strip())
        or bool(cam.get("host")),
    }