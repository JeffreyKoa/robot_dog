"""管理端 P1：简易 Bearer 登录。"""
from __future__ import annotations

import secrets
import time
from typing import Optional

from fastapi import Depends, HTTPException, status
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer

from d1_nav_console.config import load_server_config

_bearer = HTTPBearer(auto_error=False)
_sessions: dict[str, float] = {}
_SESSION_TTL_SEC = 12 * 3600


def _admin_creds() -> tuple[str, str]:
    cfg = load_server_config()
    user = str(cfg.get("admin_user", "admin"))
    pwd = str(cfg.get("admin_password", ""))
    return user, pwd


def login(username: str, password: str) -> Optional[str]:
    user, pwd = _admin_creds()
    if not pwd:
        token = secrets.token_urlsafe(32)
        _sessions[token] = time.time() + _SESSION_TTL_SEC
        return token
    if username == user and password == pwd:
        token = secrets.token_urlsafe(32)
        _sessions[token] = time.time() + _SESSION_TTL_SEC
        return token
    return None


def _valid_token(token: str) -> bool:
    exp = _sessions.get(token)
    if not exp:
        return False
    if time.time() > exp:
        _sessions.pop(token, None)
        return False
    return True


async def require_admin(
    creds: Optional[HTTPAuthorizationCredentials] = Depends(_bearer),
) -> None:
    _, pwd = _admin_creds()
    if not pwd:
        return
    if creds is None or not _valid_token(creds.credentials):
        raise HTTPException(status.HTTP_401_UNAUTHORIZED, "login required")