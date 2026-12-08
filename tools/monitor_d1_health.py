#!/usr/bin/env python3
"""D1 运行健康只读监测(依据 docs/20261128/D1导航业务逻辑审计-Odin1Nav2.md)。

维度:指令链(user_command/桥进程/use_sdk)、FSM 与构型、dock 拼接状态、
定位新鲜度(pose_cache)、Odin/系统负载与温度、电池、agent 与底盘栈服务。
全部只读(ros2 echo/param get/service call/systemctl is-active/proc 读取),
不发送任何运动或机构指令。

用法:
  python tools/monitor_d1_health.py            # 单次巡检
  python tools/monitor_d1_health.py --watch 15 # 每 15s 循环,追加 logs/d1_health.log
环境变量:D1_HOST / D1_USER / D1_PASSWORD(默认读 tools/.d1_local.env)
"""
from __future__ import annotations

import argparse
import math
import os
import re
import sys
import time
from pathlib import Path

import paramiko

_last_xy: str | None = None
_last_xy_t = 0.0
_last_nav = "0"
_plog_state: dict[str, object] = {}

TOOLS = Path(__file__).resolve().parent
HOST = os.environ.get("D1_HOST", "192.168.1.65")
USER = os.environ.get("D1_USER", "robot")


def _password() -> str:
    env = os.environ.get("D1_PASSWORD", "").strip()
    if env:
        return env
    for path in (TOOLS / ".d1_local.env", TOOLS.parent / ".d1_local.env"):
        if path.is_file():
            for line in path.read_text(encoding="utf-8-sig").splitlines():
                line = line.strip()
                if line.startswith("D1_PASSWORD="):
                    return line.split("=", 1)[1].strip().strip("'\"")
    raise SystemExit("未找到 D1_PASSWORD(环境变量或 tools/.d1_local.env)")


# 单次巡检脚本:全部只读;ros2 调用带 timeout 防挂死;失败输出空值不中断。
SWEEP = r"""
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source /opt/d1_ros2/setup.bash >/dev/null 2>&1
source /opt/d1_ros2/namespace.sh >/dev/null 2>&1
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
NS=$ROBOT_NS
echo "LOAD=$(cut -d' ' -f1-3 /proc/loadavg | tr ' ' '/')"
echo "MEM=$(free -m | awk '/Mem:/{printf "%d/%dMB", $3, $2}')"
echo "UPTIME_S=$(cut -d. -f1 /proc/uptime)"
echo "AGENT=$(systemctl is-active d1_robot_agent 2>/dev/null)"
echo "VENDOR=$(systemctl is-active d1_bringup 2>/dev/null)"
echo "NAV_PROC=$(pgrep -c -f '[d]1_patrol.launch|[d]1_nav.launch|[d]1_mapping.launch' 2>/dev/null)"
echo "PATROL_ACTIVE=$(pgrep -c -f '[p]atrol_navigate' 2>/dev/null)"
echo "BRIDGE=$(pgrep -c -f '[s]dk_command_node' 2>/dev/null)"
echo "ODIN=$(pgrep -c -f '[h]ost_sdk_sample' 2>/dev/null)"
echo "FSM=$(timeout 6 ros2 topic echo /$NS/rl_controller/fsm --once 2>/dev/null | awk '/^data:/{print $2}' | head -1)"
echo "CFG=$(timeout 6 ros2 service call /$NS/command/get_controller_status std_srvs/srv/Trigger 2>/dev/null | sed -n "s/.*message='\([^']*\)'.*/\1/p")"
echo "SDK=$(timeout 6 ros2 param get /$NS/teleop_command use_sdk 2>/dev/null | awk '{print $NF}')"
echo "DOCK=$(timeout 6 ros2 topic echo /$NS/system_status_broadcaster/dock/status --once 2>/dev/null | grep -E '^(present|slave|connect):' | awk '{printf "%s=%s ", $1, $2}' | tr -d '\n')"
echo "CMD_PUB=$(timeout 6 ros2 topic info /$NS/command/user_command 2>/dev/null | sed -n 's/Publisher count: //p' | tr -d '\r\n ')"
echo "BAT1=$(timeout 6 ros2 topic echo /$NS/system_status_broadcaster/battery1 --once 2>/dev/null | grep -E '^(voltage|percentage):' | awk '{printf "%s=%s ", $1, $2}' | tr -d '\n')"
echo "POSE_AGE=$(( $(date +%s) - $(stat -c%Y /tmp/d1_pose.txt 2>/dev/null || echo 0) ))"
echo "POSE_XY=$(head -1 /tmp/d1_pose.txt 2>/dev/null | sed -n 's/.*\[\(-*[0-9.]*\), \(-*[0-9.]*\).*/\1,\2/p' | tr -d ' ')"
echo "POSE_YAW=$(head -2 /tmp/d1_pose.txt 2>/dev/null | tail -1 | sed -n 's/.*\[\(-*[0-9.]*\), \(-*[0-9.]*\), \(-*[0-9.]*\)\].*/\3/p')"
echo "POSE_STALE=$(test -f /tmp/d1_pose_stale.txt && tail -1 /tmp/d1_pose_stale.txt | tr -d '\n' || echo none)"
echo "TEMP_MAX=$(for t in /sys/class/thermal/thermal_zone*/temp; do cat "$t" 2>/dev/null; done | sort -n | tail -1)"
echo "DISK_FREE=$(df -h /home | awk 'NR==2{print $4}')"
LAUNCH_LOG=$(for p in $(pgrep -f "[r]os2 launch d1_nav_bringup" 2>/dev/null); do readlink /proc/$p/fd/1 2>/dev/null; done | grep -v "/dev/null" | grep "^/" | head -1)
[ -z "$LAUNCH_LOG" ] && LAUNCH_LOG=$(ls -t /tmp/d1_console_*.log 2>/dev/null | head -1)
if [ -n "$LAUNCH_LOG" ]; then
  echo "PLOG=$LAUNCH_LOG"
  echo "PLOG_SIZE=$(stat -c%s "$LAUNCH_LOG" 2>/dev/null || echo 0)"
  PLOG_TAIL=$(tail -c 262144 "$LAUNCH_LOG" 2>/dev/null)
  echo "PLOG_ABORT=$(printf "%s" "$PLOG_TAIL" | grep -c "Aborting handle")"
  echo "PLOG_ZERO=$(printf "%s" "$PLOG_TAIL" | grep -c "Resulting plan has 0 poses")"
  echo "PLOG_RELOC=$(printf "%s" "$PLOG_TAIL" | grep -c "relocalization success")"
  echo "PLOG_ODOMSTOP=$(printf "%s" "$PLOG_TAIL" | grep -c "停流")"
  echo "PLOG_FAIL=$(printf "%s" "$PLOG_TAIL" | grep -cE "本轮巡检未成功|航点 [0-9]+/[0-9]+ 未完成")"
  echo "PLOG_TOTAL=$(printf "%s" "$PLOG_TAIL" | grep -o "poses=[0-9]*" | tail -1 | cut -d= -f2)"
  echo "PLOG_WP=$(printf "%s" "$PLOG_TAIL" | grep -o "航点 [0-9]* 完成" | tail -1)"
  echo "PLOG_GOAL=$(printf "%s" "$PLOG_TAIL" | grep -o "poses to ([-0-9.]*, [-0-9.]*)" | tail -1 | sed "s/poses to //")"
  echo "PLOG_FINAL=$(printf "%s" "$PLOG_TAIL" | grep -oE "本轮巡检及归位完成|本轮巡检未成功" | tail -1)"
  echo "PLOG_LAST=$(printf "%s" "$PLOG_TAIL" | tail -1 | cut -c1-200)"
fi
"""

PRE = "[OK]"
WARN = "[WARN]"

# 航点符合度:从狗上拉 patrol_<stem>.yaml,计算实时位姿到规划折线的横向偏差
WP_TOLERANCE = 0.6   # 进入航点判定半径(m)
OFF_ROUTE_LIMIT = 1.5  # 横向偏差告警阈值(m)
_off_route_count = 0
_wp_points: list[tuple[float, float]] = []
_wp_visits: list[int] = []


def _seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def check_route(vals: dict) -> tuple[str, bool]:
    """航点符合度:返回 (片段, 是否偏航)。位姿/航点缺失时返回空。"""
    global _off_route_count, _wp_visits
    xy = (vals.get("POSE_XY") or "").strip()
    if not xy or "," not in xy or len(_wp_points) < 2:
        return "", False
    try:
        px, py = (float(v) for v in xy.split(","))
    except ValueError:
        return "", False
    for i, (wx, wy) in enumerate(_wp_points):
        if i not in _wp_visits and math.hypot(px - wx, py - wy) <= WP_TOLERANCE:
            _wp_visits.append(i)
    dmin = min(
        _seg_dist(px, py, _wp_points[i][0], _wp_points[i][1], _wp_points[i + 1][0], _wp_points[i + 1][1])
        for i in range(len(_wp_points) - 1)
    )
    tag = f"route_d={dmin:.2f}m visited={_wp_visits}"
    patrol_running = vals.get("PATROL_ACTIVE", vals.get("NAV_PROC", "0"))
    if patrol_running not in ("0", "") and dmin > OFF_ROUTE_LIMIT:
        _off_route_count += 1
        if _off_route_count >= 3:  # 连续 3 轮(~45s)才告警,滤掉转弯/绕障
            _off_route_count = 0
            return f"{tag} ⚠OFF_ROUTE", True
    else:
        _off_route_count = 0
    return tag, False


def check_plog(vals: dict) -> tuple[str, list[str]]:
    """巡检日志增量:航点进度/归位结果;新出现的 abort/零规划/重定位/停流告警。

    狗上日志经 tail -c 262144 采样,计数可能随滚动变小;用"变小即视为新事件"
    的保守策略,宁可多报不瞒报(生产车间场景)。
    """
    global _plog_state
    path = (vals.get("PLOG") or "").strip()
    if not path:
        return "", []
    try:
        size = int(vals.get("PLOG_SIZE") or 0)
    except ValueError:
        size = 0
    names = ("PLOG_ABORT", "PLOG_ZERO", "PLOG_RELOC", "PLOG_ODOMSTOP", "PLOG_FAIL")
    cur: dict[str, int] = {}
    for k in names:
        try:
            cur[k] = int(vals.get(k) or 0)
        except ValueError:
            cur[k] = 0
    old = _plog_state if _plog_state.get("path") == path else {}
    if not old or size < int(old.get("size", 0)):  # 新日志/轮转:基数归零
        deltas = dict.fromkeys(names, 0)
    else:
        deltas = {
            k: (cur[k] - int(old.get(k, 0)) if cur[k] >= int(old.get(k, 0)) else cur[k])
            for k in names
        }
    _plog_state = {"path": path, "size": size, **cur}

    total = (vals.get("PLOG_TOTAL") or "").strip()
    wp = (vals.get("PLOG_WP") or "").strip()
    m = re.search(r"航点 (\d+) 完成", wp)
    progress = f"wp={m.group(1) if m else '?'}/{total or '?'}"
    goal = (vals.get("PLOG_GOAL") or "").strip()
    if goal:
        progress += f" goal={goal.replace(' ', '')}"
    final = (vals.get("PLOG_FINAL") or "").strip()
    if final:
        progress += f" final={final}"

    flags: list[str] = []
    if deltas["PLOG_ABORT"] > 0 or deltas["PLOG_ZERO"] > 0:
        flags.append(f"ctl_fail(abort+{deltas['PLOG_ABORT']},zero+{deltas['PLOG_ZERO']})")
    if deltas["PLOG_FAIL"] > 0:
        flags.append("patrol_fail")
    if deltas["PLOG_RELOC"] > 0:
        flags.append(f"reloc+{deltas['PLOG_RELOC']}")
    if deltas["PLOG_ODOMSTOP"] > 0:
        flags.append(f"odin_stop+{deltas['PLOG_ODOMSTOP']}")
    return progress, flags


def fetch_waypoints(client: paramiko.SSHClient, wp_file: str) -> list[tuple[float, float]]:
    import yaml as _yaml
    _, stdout, _ = client.exec_command(f"cat {wp_file} 2>/dev/null", timeout=20)
    data = _yaml.safe_load(stdout.read().decode("utf-8", "replace") or "") or {}
    return [(float(p["x"]), float(p["y"])) for p in (data.get("poses") or [])]


def sweep(client: paramiko.SSHClient) -> dict:
    _, stdout, _ = client.exec_command("bash -lc '" + SWEEP.replace("'", "'\\''") + "'", timeout=60)
    out = stdout.read().decode("utf-8", "replace")
    vals: dict[str, str] = {}
    for line in out.splitlines():
        if "=" in line:
            k, _, v = line.partition("=")
            vals[k.strip()] = v.strip()
    return vals


def fmt(vals: dict, route_tag: str = "", off_route: bool = False,
        progress_tag: str = "", plog_flags: list[str] | None = None) -> str:
    load = vals.get("LOAD", "?")
    fsm = vals.get("FSM", "?") or "-"
    cfg = vals.get("CFG", "?") or "-"
    sdk = vals.get("SDK", "?") or "-"
    dock = vals.get("DOCK", "").strip() or "-"
    bat = vals.get("BAT1", "").replace("percentage=", "").replace("voltage=", "V").strip()
    bridge = vals.get("BRIDGE", "0")
    pose_age = vals.get("POSE_AGE", "?")
    temp = vals.get("TEMP_MAX", "?")
    # 位移/跳变检测:与上一轮 POSE_XY 比较(巡检行走时 fsm 回读可能仍显示 idle)
    global _last_xy, _last_xy_t, _last_nav
    moving = ""
    jump = ""
    pose = ""
    xy = (vals.get("POSE_XY") or "").strip()
    yaw = (vals.get("POSE_YAW") or "").strip()
    if xy and "," in xy:
        pose = f"pose=({xy}"
        try:
            pose += f",{float(yaw):.1f}deg" if yaw else ""
        except ValueError:
            pass
        pose += ")"
    now = time.time()
    nav = vals.get("NAV_PROC", "0")
    if xy and "," in xy and _last_xy and "," in _last_xy and _last_xy_t:
        try:
            x1, y1 = (float(v) for v in xy.split(","))
            x0, y0 = (float(v) for v in _last_xy.split(","))
            d = math.hypot(x1 - x0, y1 - y0)
            dt = max(1e-3, now - _last_xy_t)
            moving = f"move={d:.2f}m{'[行走]' if d / dt > 0.05 else ''}"
            if nav not in ("0", "") and _last_nav not in ("0", "") \
                    and d > 3.0 and d > 0.8 * dt + 2.0:
                jump = f"pose_jump={d:.1f}m/{dt:.0f}s"
        except ValueError:
            pass
    if xy:
        _last_xy = xy
        _last_xy_t = now
    _last_nav = nav
    try:
        temp_c = f"{int(temp) / 1000:.0f}C"
    except ValueError:
        temp_c = "?"
    flags: list[str] = list(plog_flags or [])
    if vals.get("AGENT") != "active":
        flags.append("agent_down")
    if vals.get("VENDOR") != "active":
        flags.append("vendor_down")
    if sdk == "True" and vals.get("NAV_PROC", "0") in ("0", ""):
        flags.append("sdk_on")  # 巡检中 sdk=True 是正常控制通道;仅空闲时告警
    if bridge == "0" and vals.get("NAV_PROC", "0") not in ("0", ""):
        flags.append("bridge_missing")
    try:
        if vals.get("NAV_PROC", "0") not in ("0", "") and int(pose_age) > 10:
            flags.append(f"pose_stale_{pose_age}s")
    except ValueError:
        pass
    try:
        if int(temp) > 85000:
            flags.append("temp_high")
    except ValueError:
        pass
    if off_route:
        flags.append("off_route")
    if jump:
        flags.append(jump)
    head = WARN if flags else PRE
    meta = f"load={load} mem={vals.get('MEM', '?')} temp={temp_c} disk={vals.get('DISK_FREE', '?')}"
    core = (
        f"fsm={fsm} cfg={cfg} sdk={sdk} dock[{dock}] "
        f"cmd_pub={vals.get('CMD_PUB', '?')} bridge={bridge} "
        f"nav={vals.get('NAV_PROC', '?')} odin={vals.get('ODIN', '?')} "
        f"{route_tag} {progress_tag} {pose} {moving}"
        f"bat1[{bat}] pose_age={pose_age}s({vals.get('POSE_STALE', '-')})"
    )
    tail = f" ⚠{'/'.join(flags)}" if flags else ""
    last = (vals.get("PLOG_LAST") or "").strip()
    if last and any(f.startswith("ctl_fail") for f in flags):
        tail += f" | last={last[:160]}"
    return f"{head} {core} | {meta}{tail}"


def main() -> int:
    # Windows 控制台默认 GBK，打印 ⚠ 等字符会 UnicodeEncodeError；
    # 统一 stdout/stderr 为 utf-8 + replace（2026-11-30 现场）。
    for _s in (sys.stdout, sys.stderr):
        try:
            _s.reconfigure(encoding="utf-8", errors="replace")
        except Exception:  # noqa: BLE001
            pass
    ap = argparse.ArgumentParser(description="D1 健康只读监测")
    ap.add_argument("--watch", type=int, default=0, help="循环间隔秒数;0=单次")
    ap.add_argument("--force", action="store_true", help="忽略已有 --watch 互斥锁强制启动")
    ap.add_argument("--log", default=str(TOOLS / "d1_health.log"))
    ap.add_argument("--wp-file", default=os.environ.get(
        "D1_WP_FILE", "/home/robot/maps/patrol_site01.yaml"),
        help="狗上巡检航点文件(航点符合度检测用)")
    args = ap.parse_args()
    wp_file = args.wp_file

    lock_path = TOOLS / ".d1_health_watch.pid"
    if args.watch > 0 and not args.force and lock_path.exists():
        try:
            old_pid = int(lock_path.read_text(encoding="utf-8").strip())
            if old_pid > 0 and old_pid != os.getpid():
                # Windows: signal 0 探活可能抛 OSError(87) 或 SystemError，均视为锁失效
                try:
                    os.kill(old_pid, 0)
                except (OSError, ProcessLookupError):
                    old_pid = 0
                except SystemError:
                    old_pid = 0
                if old_pid > 0:
                    print(
                        f"[WARN] 已有 monitor --watch 进程运行中 (PID={old_pid})，"
                        "避免多路轮询推高狗端 load，退出（如确需并发请加 --force）",
                        file=sys.stderr,
                    )
                    return 1
        except (ValueError, OSError, ProcessLookupError, SystemError):
            pass
    if args.watch > 0:
        try:
            lock_path.write_text(str(os.getpid()), encoding="utf-8")
        except OSError:
            pass

    client: paramiko.SSHClient | None = None
    print(f"monitor -> {USER}@{HOST} (只读)", flush=True)

    log_fh = None
    if args.watch > 0:
        log_fh = open(args.log, "a", encoding="utf-8")

    def connect() -> paramiko.SSHClient:
        cli = paramiko.SSHClient()
        cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        cli.connect(HOST, username=USER, password=_password(), timeout=20,
                    banner_timeout=15, auth_timeout=15)
        return cli

    try:
        while True:
            try:
                if client is None:
                    client = connect()
                    _wp_points.clear()
                    _wp_visits.clear()
                    _plog_state.clear()
                    _last_nav = "0"
                    _last_xy_t = 0.0
                    try:
                        _wp_points.extend(fetch_waypoints(client, wp_file))
                        print(f"{time.strftime('%m-%d %H:%M:%S')} [OK] ssh_reconnected waypoints={len(_wp_points)}", flush=True)
                    except Exception as exc:  # noqa: BLE001
                        print(f"{time.strftime('%m-%d %H:%M:%S')} [OK] ssh_reconnected (waypoints 拉取失败: {str(exc)[:60]})", flush=True)
                    _last_xy = None
                vals = sweep(client)
                route_tag, off = check_route(vals)
                progress_tag, plog_flags = check_plog(vals)
                line = f"{time.strftime('%m-%d %H:%M:%S')} {fmt(vals, route_tag, off, progress_tag, plog_flags)}"
            except Exception as exc:  # noqa: BLE001
                line = f"{time.strftime('%m-%d %H:%M:%S')} [WARN] sweep_failed: {type(exc).__name__} {str(exc)[:80]}"
                # 连接级失败(会话断开/超时)时丢弃旧会话,下一轮重连
                try:
                    if client is not None:
                        client.close()
                except Exception:
                    pass
                client = None
            print(line, flush=True)
            if log_fh:
                log_fh.write(line + "\n")
                log_fh.flush()
            if args.watch <= 0:
                return 0
            time.sleep(args.watch)
    except KeyboardInterrupt:
        return 0
    finally:
        if args.watch > 0:
            try:
                if lock_path.exists() and lock_path.read_text(encoding="utf-8").strip() == str(os.getpid()):
                    lock_path.unlink()
            except OSError:
                pass
        if log_fh:
            log_fh.close()
        if client is not None:
            client.close()


if __name__ == "__main__":
    sys.exit(main())
