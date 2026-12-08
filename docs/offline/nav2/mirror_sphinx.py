#!/usr/bin/env python3
"""Mirror fishros Nav2 Chinese Sphinx docs for offline browsing.

Source: http://dev.nav2.fishros.com/doc/
"""
from __future__ import annotations

import os
import re
import sys
import time
from collections import deque
from pathlib import Path
from urllib.parse import urljoin, urlparse, unquote

import requests

BASE = "http://dev.nav2.fishros.com/doc/"
HOST = "dev.nav2.fishros.com"
PREFIX = "/doc/"
OUTPUT = Path(__file__).resolve().parent / "website"

SESSION = requests.Session()
SESSION.headers.update({"User-Agent": "d1-nav-offline-mirror/1.0 (local backup)"})

SKIP_SUFFIXES = (".zip", ".tar.gz", ".tgz", ".mp4", ".webm")


def allowed_path(path: str) -> bool:
    return path.startswith(PREFIX)


def url_to_local(url: str) -> Path:
    parsed = urlparse(url)
    path = unquote(parsed.path)
    if not path.startswith(PREFIX):
        raise ValueError(path)
    rel = path[len(PREFIX) :].lstrip("/")
    if not rel or rel.endswith("/"):
        rel = rel + "index.html"
    name = Path(rel).name
    if "." not in name:
        rel = rel.rstrip("/") + "/index.html"
    return OUTPUT / rel


def normalize_link(base: str, href: str) -> str | None:
    if not href or href.startswith(("#", "mailto:", "javascript:", "data:")):
        return None
    full = urljoin(base, href)
    parsed = urlparse(full)
    if parsed.scheme and parsed.scheme not in ("http", "https"):
        return None
    if parsed.netloc and parsed.netloc != HOST:
        return None
    path = unquote(parsed.path)
    if not allowed_path(path):
        return None
    if path.lower().endswith(SKIP_SUFFIXES):
        return None
    return parsed._replace(fragment="", query="").geturl()


def fetch(url: str) -> tuple[bytes, str]:
    for attempt in range(4):
        try:
            r = SESSION.get(url, timeout=90)
            r.raise_for_status()
            return r.content, r.headers.get("content-type", "")
        except requests.RequestException:
            if attempt == 3:
                raise
            time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(url)


def extract_links(data: bytes, base: str, ctype: str) -> list[str]:
    found: list[str] = []
    text = data.decode("utf-8", errors="surrogateescape")
    if "css" in ctype or base.endswith(".css"):
        for m in re.finditer(r"url\(\s*['\"]?([^'\")\s]+)['\"]?\s*\)", text):
            href = m.group(1)
            if href.startswith("data:"):
                continue
            nxt = normalize_link(base, href)
            if nxt:
                found.append(nxt)
        return found
    for m in re.finditer(r"""(?:href|src|data)\s*=\s*["']([^"']+)["']""", text, re.I):
        nxt = normalize_link(base, m.group(1))
        if nxt:
            found.append(nxt)
    return found


def rewrite_html_for_offline(data: bytes, page_url: str) -> bytes:
    page_local = url_to_local(page_url)
    from_dir = page_local.parent

    def repl(m: re.Match[str]) -> str:
        attr, quote, href = m.group(1), m.group(2), m.group(3)
        nxt = normalize_link(page_url, href)
        if not nxt:
            return m.group(0)
        target = url_to_local(nxt)
        rel = os.path.relpath(str(target), str(from_dir)).replace("\\", "/")
        return f"{attr}={quote}{rel}{quote}"

    text = data.decode("utf-8", errors="surrogateescape")
    text = re.sub(
        r"""(href|src)\s*=\s*(["'])([^"']+)\2""",
        repl,
        text,
        flags=re.I,
    )
    return text.encode("utf-8")


def main() -> int:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    seeds = [
        BASE,
        urljoin(BASE, "index.html"),
        urljoin(BASE, "genindex.html"),
        urljoin(BASE, "search.html"),
        urljoin(BASE, "searchindex.js"),
        urljoin(BASE, "objects.inv"),
        urljoin(BASE, "_static/documentation_options.js"),
    ]
    queue: deque[str] = deque(seeds)
    seen: set[str] = set()
    html_count = 0
    errors: list[str] = []

    while queue:
        url = queue.popleft()
        if url in seen:
            continue
        seen.add(url)

        local = url_to_local(url)
        reuse = (
            local.exists()
            and local.is_file()
            and local.stat().st_size > 0
            and local.suffix.lower()
            not in {".html", ".htm", ".css", ".js", ".map"}
        )

        try:
            if reuse:
                data = local.read_bytes()
                ctype = ""
                print(f"KEEP {local.relative_to(OUTPUT)} ({len(data)} bytes)", flush=True)
            else:
                data, ctype = fetch(url)
        except (requests.RequestException, ValueError) as e:
            msg = f"SKIP {url}: {e}"
            print(msg, file=sys.stderr, flush=True)
            errors.append(msg)
            continue

        is_html = (
            "html" in ctype
            or url.rstrip("/").endswith(".html")
            or data[:200].lower().lstrip().startswith((b"<!doctype", b"<html"))
        )

        if is_html and (
            b"<html" in data[:2000].lower() or b"<!doctype" in data[:400].lower()
        ):
            for nxt in extract_links(data, url, ctype or "text/html"):
                if nxt not in seen:
                    queue.append(nxt)
            data = rewrite_html_for_offline(data, url)
            html_count += 1
        elif "css" in ctype or local.suffix == ".css":
            for nxt in extract_links(data, url, ctype or "text/css"):
                if nxt not in seen:
                    queue.append(nxt)
        elif local.suffix == ".js" or "javascript" in ctype:
            # Sphinx searchindex / theme may reference other assets rarely
            text = data.decode("utf-8", errors="ignore")
            for m in re.finditer(r"""["'](_static/[^"']+)["']""", text):
                nxt = normalize_link(url, m.group(1))
                if nxt and nxt not in seen:
                    queue.append(nxt)

        local.parent.mkdir(parents=True, exist_ok=True)
        if local.exists() and local.is_dir():
            print(f"SKIP dir collision {local}", file=sys.stderr, flush=True)
            continue
        if reuse:
            continue
        local.write_bytes(data)
        print(f"OK {local.relative_to(OUTPUT)} ({len(data)} bytes)", flush=True)

    readme = OUTPUT.parent / "README.md"
    readme.write_text(
        "# Nav2 开发文档（离线镜像 · 鱼香ROS 中文）\n\n"
        f"- 来源：[Nav2 中文文档]({BASE})\n"
        "- 本地打开：[`website/index.html`](website/index.html)\n"
        f"- 抓取 URL：{len(seen)}（HTML 约 {html_count}），跳过 {len(errors)}\n"
        "- 重新镜像：`python mirror_sphinx.py`\n"
        "- 说明：Sphinx 整站镜像（入门/概念/配置/调参/插件/迁移等）；"
        "站点侧栏外链与校准页未收录。\n",
        encoding="utf-8",
    )
    print(f"Done. {len(seen)} URLs -> {OUTPUT}", flush=True)
    if errors:
        print(f"{len(errors)} skipped", file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
