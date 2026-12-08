# 开发机: python tools/sftp_sync_to_d1.py
# 狗上机:   bash ~/d1_nav_ws/d1_nav_deploy/deploy_release.sh
#!/usr/bin/env python3
"""Sync 真机生产用 d1_nav 包到 D1 ~/d1_nav_ws/src/d1_nav（仅 5 个 ROS 包）。

上传前清空远端 src/d1_nav（不备份源码；发布回滚见 deploy_rollback.sh 仅 install）。

凭据：D1_PASSWORD、D1_HOST；或 tools/.d1_local.env（见 .d1_local.env.example）。
"""
from __future__ import annotations

import os
import stat
import sys
from pathlib import Path

import paramiko

_TOOLS = Path(__file__).resolve().parent
REPO = _TOOLS.parent


def _load_from_env_file() -> dict[str, str]:
    out: dict[str, str] = {}
    for path in (_TOOLS / ".d1_local.env", _TOOLS.parent / ".d1_local.env"):
        if not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, val = line.split("=", 1)
            key = key.strip()
            val = val.strip().strip("'\"")
            if key in ("D1_PASSWORD", "D1_HOST", "D1_USER"):
                out[key] = val
        if out:
            break
    return out


def _cfg() -> tuple[str, str, str | None]:
    file_vals = _load_from_env_file()
    host = os.environ.get("D1_HOST", "").strip() or file_vals.get("D1_HOST", "192.168.1.65")
    user = os.environ.get("D1_USER", "").strip() or file_vals.get("D1_USER", "robot")
    password = os.environ.get("D1_PASSWORD", "").strip() or file_vals.get("D1_PASSWORD", "")
    return host, user, password or None


# 真机 colcon 生产包（与 deploy_common.sh D1_NAV_PROD_PACKAGES 一致）
PROD_PACKAGES = (
    "d1_nav_bringup",
    "d1_sdk_bridge",
    "pcd2pgm",
    "nav2_rotation_shim_controller2",
    "pointcloud_filter",
    "sliding_map",
)

REMOTE_BASE = os.environ.get(
    "D1_SYNC_DST", "/home/robot/d1_nav_ws/src/d1_nav"
)

SKIP_DIRS = {
    ".git",
    "build",
    "install",
    "log",
    "__pycache__",
    ".cursor",
    ".venv",
}
SKIP_FILES = {".pcd"}


def should_skip_rel(rel: Path) -> bool:
    for part in rel.parts:
        if part in SKIP_DIRS:
            return True
    return rel.suffix in SKIP_FILES


def verify_local_prod_packages() -> None:
    missing: list[str] = []
    for pkg in PROD_PACKAGES:
        pkg_root = REPO / pkg
        if not (pkg_root.is_dir() and (pkg_root / "package.xml").is_file()):
            missing.append(pkg)
    if missing:
        print(
            "本地缺少生产包（需 5 个齐全）: " + ", ".join(missing),
            file=sys.stderr,
        )
        print(f"仓库根: {REPO}", file=sys.stderr)
        sys.exit(1)


def sftp_mkdir_p(sftp, remote_dir: str) -> None:
    parts = remote_dir.strip("/").split("/")
    path = ""
    for p in parts:
        path = f"{path}/{p}" if path else f"/{p}"
        try:
            sftp.stat(path)
        except OSError:
            sftp.mkdir(path)


def remote_prepare_src_dir(client: paramiko.SSHClient) -> int:
    """清空远端 src/d1_nav 后上传，仅保留即将同步的 5 包内容。"""
    script = f"""
set -e
REMOTE_BASE='{REMOTE_BASE}'
rm -rf "$REMOTE_BASE"
mkdir -p "$REMOTE_BASE"
echo "PREPARE_OK:$REMOTE_BASE"
"""
    stdin, stdout, stderr = client.exec_command("bash -s")
    stdin.write(script)
    stdin.channel.shutdown_write()
    out = stdout.read().decode()
    err = stderr.read().decode()
    code = stdout.channel.recv_exit_status()
    if out:
        print(out.strip())
    if err:
        print(err, file=sys.stderr)
    if code != 0:
        print("远端清空源码目录失败，已中止上传", file=sys.stderr)
    return code


def collect_prod_files() -> list[tuple[Path, str]]:
    files: list[tuple[Path, str]] = []
    for pkg in PROD_PACKAGES:
        pkg_root = REPO / pkg
        for root, dirs, filenames in os.walk(pkg_root):
            root_path = Path(root)
            dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
            rel_root = root_path.relative_to(REPO)
            if should_skip_rel(rel_root):
                continue
            for name in filenames:
                rel = rel_root / name
                if should_skip_rel(rel):
                    continue
                local = root_path / name
                remote = f"{REMOTE_BASE}/{rel.as_posix()}"
                files.append((local, remote))
    return files


def main() -> int:
    host, user, password = _cfg()
    if not password:
        print(
            "请设置 D1_PASSWORD，或在 tools/.d1_local.env 中配置（见 .d1_local.env.example）",
            file=sys.stderr,
        )
        return 1

    verify_local_prod_packages()
    files = collect_prod_files()
    if not files:
        print("未找到可同步文件", file=sys.stderr)
        return 1

    print(f"生产包: {', '.join(PROD_PACKAGES)}")
    print(f"Upload {len(files)} files -> {user}@{host}:{REMOTE_BASE}")

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(host, username=user, password=password, timeout=30)

    print("远端：清空现有源码目录 ...")
    if remote_prepare_src_dir(client) != 0:
        client.close()
        return 1

    sftp = client.open_sftp()
    sftp_mkdir_p(sftp, REMOTE_BASE)
    for i, (local, remote) in enumerate(files, 1):
        remote_dir = os.path.dirname(remote)
        sftp_mkdir_p(sftp, remote_dir)
        sftp.put(str(local), remote)
        mode = local.stat().st_mode
        if mode & stat.S_IXUSR:
            try:
                sftp.chmod(remote, mode & 0o777)
            except OSError:
                pass
        if i % 50 == 0 or i == len(files):
            print(f"  {i}/{len(files)}")

    sftp.close()
    find_roots = " ".join(f"{REMOTE_BASE}/{p}" for p in PROD_PACKAGES)
    stdin, stdout, stderr = client.exec_command(
        f"find {find_roots} -type f \\( -name '*.sh' -o -name '*.py' \\) "
        f"-exec sed -i 's/\\r$//' {{}} + 2>/dev/null; "
        f"chmod +x {REMOTE_BASE}/d1_nav_bringup/scripts/*.sh 2>/dev/null; "
        f"chmod +x {REMOTE_BASE}/pcd2pgm/script/*.sh 2>/dev/null; "
        f"ls -la {REMOTE_BASE}/d1_nav_bringup/scripts/*.sh | head -20"
    )
    print(stdout.read().decode())
    err = stderr.read().decode()
    if err:
        print(err, file=sys.stderr)
    client.close()
    print("Sync done (prod packages only).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())