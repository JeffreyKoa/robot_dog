#!/usr/bin/env python3
"""Mirror Manifold Odin1 wiki under website/ for offline browsing.

Source: https://manifoldtechltd.github.io/wiki/odin_series/odin1/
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

BASE = "https://manifoldtechltd.github.io/wiki/odin_series/odin1/"
HOST = "manifoldtechltd.github.io"
ALLOWED_PREFIXES = (
    "/wiki/odin_series/odin1/",
    "/wiki/assets/",
)
OUTPUT = Path(__file__).resolve().parent / "website"

SESSION = requests.Session()
SESSION.headers.update({"User-Agent": "d1-nav-offline-mirror/1.0 (local backup)"})

# Skip bulky Windows installer; docs/PDF/img/code/STP still mirrored.
SKIP_SUFFIXES = (".zip",)

CHAPTERS = [
    "Cover",
    "Reading Tips",
    "Footer",
    "1. Product Overview_",
    "2. HW Description_",
    "3. Installation Guide_",
    "4. Power connection",
    "5. Data output_",
    "6. map and relocalizaiton api",
    "7. Odin1 Quick start for ubuntu",
    "8. OdinViewer Quick start for windows",
    "9. Firmware Upgrade",
    "10. Relocalization Usr Guide",
    "11. Relocalization Map Acquisition Guide",
    "12. Time Synchronization",
    "13. Maintenance",
    "14. Technical Specifications_",
    "15. FAQ",
]


def allowed_path(path: str) -> bool:
    return any(path.startswith(p) for p in ALLOWED_PREFIXES)


_KNOWN_EXTS = {
    ".html",
    ".htm",
    ".css",
    ".js",
    ".png",
    ".jpg",
    ".jpeg",
    ".gif",
    ".webp",
    ".svg",
    ".pdf",
    ".zip",
    ".stp",
    ".py",
    ".yaml",
    ".yml",
    ".json",
    ".txt",
    ".md",
    ".woff",
    ".woff2",
    ".ttf",
    ".map",
}


def _has_real_suffix(rel: str) -> bool:
    name = Path(rel).name
    # pathlib treats "1. Product Overview_" as suffix=". Product Overview_"
    # — only treat known short extensions as real.
    if "." not in name:
        return False
    ext = "." + name.rsplit(".", 1)[-1].lower()
    return ext in _KNOWN_EXTS


def url_to_local(url: str) -> Path:
    parsed = urlparse(url)
    path = unquote(parsed.path)  # UTF-8 Chinese filenames
    if path.startswith("/wiki/"):
        rel = path[len("/wiki/") :].lstrip("/")
    else:
        rel = path.lstrip("/")
    if not rel or rel.endswith("/"):
        rel = rel + "index.html"
    if not _has_real_suffix(rel):
        # pretty URL page → .html; keep extensionless binaries under assets/code/
        if "/assets/code/" in "/" + rel and not rel.endswith("/"):
            pass
        else:
            rel = rel + ".html"
    return OUTPUT / rel


def normalize_link(base: str, href: str) -> str | None:
    if not href or href.startswith(("#", "mailto:", "javascript:", "data:")):
        return None
    full = urljoin(base, href)
    parsed = urlparse(full)
    if parsed.netloc and parsed.netloc != HOST:
        return None
    if parsed.scheme and parsed.scheme not in ("http", "https", ""):
        return None
    path = unquote(parsed.path)
    # Keep original path encoding for request URL
    req_path = parsed.path
    if not allowed_path(unquote(req_path)):
        return None
    return parsed._replace(fragment="").geturl()


def fetch(url: str) -> tuple[bytes, str]:
    path = urlparse(url).path.lower()
    if path.endswith(SKIP_SUFFIXES):
        raise requests.RequestException(f"skipped bulky asset: {path}")
    for attempt in range(4):
        try:
            r = SESSION.get(url, timeout=120)
            r.raise_for_status()
            return r.content, r.headers.get("content-type", "")
        except requests.RequestException:
            if attempt == 3:
                raise
            time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(url)


def extract_links(data: bytes, base: str, ctype: str) -> list[str]:
    found: list[str] = []
    if "css" in ctype or base.endswith(".css"):
        text = data.decode("utf-8", errors="ignore")
        for m in re.finditer(r"url\(\s*['\"]?([^'\")\s]+)['\"]?\s*\)", text):
            href = m.group(1)
            if href.startswith("data:"):
                continue
            nxt = normalize_link(base, href)
            if nxt:
                found.append(nxt)
        return found

    # HTML: parse attribute values from raw UTF-8 (preserve percent-encoding)
    text = data.decode("utf-8", errors="surrogateescape")
    for m in re.finditer(r"""(?:href|src)\s*=\s*["']([^"']+)["']""", text, re.I):
        nxt = normalize_link(base, m.group(1))
        if nxt:
            found.append(nxt)
    return found


def rewrite_html_for_offline(data: bytes, page_url: str) -> bytes:
    """Rewrite /wiki/... absolute links to relative paths; keep UTF-8 intact."""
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
    # Fresh mirror of pages (keep large assets if already present & same size optional)
    OUTPUT.mkdir(parents=True, exist_ok=True)

    queue: deque[str] = deque([BASE, urljoin(BASE, "index.html")])
    for ch in CHAPTERS:
        queue.append(urljoin(BASE, ch.replace(" ", "%20") + ".html"))
    queue.append(urljoin(BASE, "assets/code/"))

    seen: set[str] = set()
    html_count = 0
    errors: list[str] = []

    while queue:
        url = queue.popleft()
        if url in seen:
            continue
        seen.add(url)

        local = url_to_local(url)
        # Resume: keep existing non-HTML binaries; always refresh HTML for link rewrite
        reuse = (
            local.exists()
            and local.is_file()
            and local.stat().st_size > 0
            and local.suffix.lower() not in {".html", ".htm", ".css", ""}
            and not str(local).endswith("index.html")
        )

        try:
            if reuse:
                data = local.read_bytes()
                ctype = ""
                print(f"KEEP {local.relative_to(OUTPUT)} ({len(data)} bytes)", flush=True)
            else:
                data, ctype = fetch(url)
        except requests.RequestException as e:
            msg = f"SKIP {url}: {e}"
            print(msg, file=sys.stderr, flush=True)
            errors.append(msg)
            continue

        is_html = ("html" in ctype) or url.rstrip("/").endswith(".html") or (
            data[:200].lower().lstrip().startswith(b"<!doctype")
            or data[:200].lower().lstrip().startswith(b"<html")
        )

        if is_html and (b"<html" in data[:2000].lower() or b"<!doctype" in data[:400].lower()):
            for nxt in extract_links(data, url, ctype or "text/html"):
                if nxt not in seen:
                    queue.append(nxt)
            data = rewrite_html_for_offline(data, url)
            html_count += 1
        elif "css" in ctype or local.suffix == ".css":
            for nxt in extract_links(data, url, ctype):
                if nxt not in seen:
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
        "# Odin1 开发文档（离线镜像）\n\n"
        f"- 来源：[Manifold Tech Wiki · Odin1]({BASE})\n"
        "- 官方入口：<https://manifoldtechltd.github.io/wiki/odin_series/odin1/>\n"
        "- 本地打开：`website/odin_series/odin1/index.html`\n"
        f"- 抓取 URL：{len(seen)}（HTML 约 {html_count}），跳过 {len(errors)}\n"
        "- 重新镜像：`python mirror_wiki.py`\n"
        "- 说明：已跳过体积较大的 `.zip`（如 OdinViewer Windows 安装包）；"
        "可在线下载：官方章节「OdinViewer 快速启动」。\n\n"
        "## 章节\n\n"
        + "\n".join(f"- {c}" for c in CHAPTERS)
        + "\n",
        encoding="utf-8",
    )
    print(f"Done. {len(seen)} URLs -> {OUTPUT}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
