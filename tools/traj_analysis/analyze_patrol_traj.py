#!/usr/bin/env python3
"""离线分析 d1_nav_console 导出的巡航轨迹 CSV（t,x,y,yaw,speed_pose_1s / speed_mps）。

用法（CSV 视为外部数据，脚本放在仓库内，用 -I 隔离运行）：
  python -I tools/traj_analysis/analyze_patrol_traj.py \
      --csv docs/logs/20261202/cruise_1612/d1_traj.csv \
      --map-yaml docs/logs/20261202/cruise_1612/site01.yaml \
      --map-pgm  docs/logs/20261202/cruise_1612/site01.pgm \
      --out-dir  docs/logs/20261202/cruise_1612

注意：第 5 列（speed_pose_1s / 旧名 speed_mps）由控制台 robot_pose.parse_trajectory_csv
用 ~1s 位姿差分窗口计算，不是底盘 odom twist；本脚本另外计算 0.5s 逐帧位姿差分速度并做一致性检查。
"""
from __future__ import annotations

import argparse
import math
import os
import re
from datetime import datetime, timedelta, timezone

import numpy as np

CST = timezone(timedelta(hours=8))


def fmt_t(t: float) -> str:
    return datetime.fromtimestamp(t, CST).strftime("%H:%M:%S")


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def load_traj(path: str):
    rows = []
    with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
        header = f.readline().strip().split(",")
        for line in f:
            s = line.strip()
            if not s:
                continue
            p = s.split(",")
            if len(p) < 4:
                continue
            try:
                rows.append([float(v) for v in p[:5]] if len(p) >= 5 else [float(v) for v in p[:4]] + [float("nan")])
            except ValueError:
                continue
    a = np.asarray(rows, dtype=float)
    return header, a


def find_runs(mask: np.ndarray, min_len: int = 1):
    out = []
    i, n = 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if j - i >= min_len:
                out.append((i, j))
            i = j
        else:
            i += 1
    return out


def load_pgm(path: str):
    with open(path, "rb") as f:
        magic = f.readline().strip()
        if magic != b"P5":
            raise ValueError(f"not binary PGM: {magic!r}")
        vals = []
        while len(vals) < 3:
            line = f.readline()
            if not line:
                break
            if line.startswith(b"#"):
                continue
            vals += line.split()
        w, h, maxv = (int(v) for v in vals[:3])
        data = f.read(w * h)
        arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
    return arr


def load_map_yaml(path: str):
    txt = open(path, "r", encoding="utf-8", errors="replace").read()
    def grab(key, default=None):
        m = re.search(rf"^\s*{key}\s*:\s*\[([^\]]+)\]", txt, re.M)
        if m:
            return [float(v) for v in m.group(1).split(",")]
        m = re.search(rf"^\s*{key}\s*:\s*([-\d.eE+]+)", txt, re.M)
        return float(m.group(1)) if m else default
    return {
        "resolution": grab("resolution", 0.05),
        "origin": grab("origin", [0.0, 0.0, 0.0]),
        "negate": int(grab("negate", 0)),
        "occupied_thresh": grab("occupied_thresh", 0.65),
        "free_thresh": grab("free_thresh", 0.25),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--map-yaml")
    ap.add_argument("--map-pgm")
    ap.add_argument("--out-dir", default=".setting/traj_analysis")
    ap.add_argument("--make-plots", action="store_true", default=True)
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    header, a = load_traj(args.csv)
    t, x, y, yaw = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    has_speed_col = len(header) >= 5 and header[4] in ("speed_mps", "speed_pose_1s")
    v_csv = a[:, 4] if (a.shape[1] >= 5 and has_speed_col) else np.full_like(t, np.nan)
    n = len(t)
    dt = np.diff(t)
    dx, dy = np.diff(x), np.diff(y)
    d = np.hypot(dx, dy)
    v = d / np.maximum(dt, 1e-9)
    t0 = t[0]
    total_dist = float(d.sum())
    duration = float(t[-1] - t[0])

    print("=" * 78)
    print("1) 数据概况")
    print("=" * 78)
    print(f"file      : {args.csv}")
    print(f"header    : {','.join(header)}")
    print(f"samples   : {n}   duration: {duration:.1f}s  ({fmt_t(t[0])} ~ {fmt_t(t[-1])} CST)")
    print(f"dt        : median {np.median(dt):.3f}s  min {dt.min():.2f}s  max {dt.max():.2f}s  "
          f"|dt-0.5|>0.02: {(np.abs(dt-0.5)>0.02).sum()}")
    print(f"path len  : {total_dist:.2f} m (逐帧折线)")
    print(f"net disp  : {math.hypot(x[-1]-x[0], y[-1]-y[0]):.3f} m")
    print(f"start     : ({x[0]:.3f},{y[0]:.3f}) yaw={yaw[0]:.3f}  {fmt_t(t[0])}")
    print(f"end       : ({x[-1]:.3f},{y[-1]:.3f}) yaw={yaw[-1]:.3f}  {fmt_t(t[-1])}")
    print(f"closure   : dpos={math.hypot(x[-1]-x[0], y[-1]-y[0])*100:.1f} cm   "
          f"dyaw={abs(wrap(yaw[-1]-yaw[0])):.3f} rad ({math.degrees(abs(wrap(yaw[-1]-yaw[0]))):.1f} deg)")
    print(f"pose v    : max {v.max():.3f} m/s  p99 {np.percentile(v,99):.3f}  median(moving) "
          f"{np.median(v[v>0.05]):.3f}")
    for k in (2, 4):
        vk = np.hypot(x[k:] - x[:-k], y[k:] - y[:-k]) / (t[k:] - t[:-k])
        print(f"window v  : {k*0.5:.1f}s 窗口 max {vk.max():.3f}  p99 {np.percentile(vk,99):.3f}  "
              f"median(moving) {np.median(vk[vk>0.05]):.3f}")
    if np.isfinite(v_csv).any():
        print(f"csv v     : max {np.nanmax(v_csv):.3f} m/s  (控制台 1s 窗口差分，非 odom)")
    else:
        print("csv v     : N/A (原始 /tmp/d1_traj.csv 无速度列)")

    # ---------- stops ----------
    print()
    print("=" * 78)
    print("2) 停顿区间（逐帧速度 < 0.02 m/s 且位移 < 1.2cm）")
    print("=" * 78)
    stop_int = (v < 0.02) & (d < 0.012)
    for i, j in find_runs(stop_int, min_len=2):
        dur = t[j] - t[i]
        if dur < 1.0:
            continue
        xs, ys = x[i:j + 1], y[i:j + 1]
        print(f"  {fmt_t(t[i])} ~ {fmt_t(t[j])}  {dur:5.1f}s  "
              f"pos=({np.median(xs):7.3f},{np.median(ys):8.3f})  "
              f"yaw={math.degrees(np.median(yaw[i:j+1])):7.1f}deg  spread={np.hypot(xs.max()-xs.min(), ys.max()-ys.min())*100:.1f}cm")

    # ---------- pose jumps ----------
    print()
    print("=" * 78)
    print("3) 位姿跳变（单帧 0.5s 位移 > 0.16m，物理上 >0.32m/s，超过 DWB max_vel_x=0.28）")
    print("=" * 78)
    travel = np.arctan2(dy, dx)
    err = np.array([abs(wrap(yaw[i + 1] - travel[i])) for i in range(len(v))])
    jump_idx = np.where(d > 0.16)[0]
    sig_idx = [int(i) for i in jump_idx if d[i] > 0.22 or err[i] > math.radians(90)]
    print(f"count: {len(jump_idx)}  (阈值 0.16m；显著跳变 d>0.22m 或逆向跳变: {len(sig_idx)})")
    for i in jump_idx:
        tags = []
        if d[i] > 0.22:
            tags.append("BIG")
        if err[i] > math.radians(90):
            tags.append("REVERSE")
        tag_str = (" [" + ",".join(tags) + "]") if tags else ""
        print(f"  #{i:4d} {fmt_t(t[i])}->{fmt_t(t[i+1])}  dt={dt[i]:.2f}s  d={d[i]:.3f}m  "
              f"v_pose={v[i]:.3f}  v_csv={v_csv[i+1] if i+1 < n else float('nan'):.3f}  "
              f"({x[i]:.3f},{y[i]:.3f})->({x[i+1]:.3f},{y[i+1]:.3f})  yaw {yaw[i]:.3f}->{yaw[i+1]:.3f}{tag_str}")

    # ---------- heading vs travel ----------
    print()
    print("=" * 78)
    print("4) 航向 vs 实际位移方向（运动帧 v>0.08）")
    print("=" * 78)
    m = v > 0.08
    print(f"  |yaw - atan2(dy,dx)|: median {np.degrees(np.median(err[m])):.1f}deg  "
          f"p90 {np.degrees(np.percentile(err[m],90)):.1f}deg  max {np.degrees(err[m].max()):.1f}deg")
    print("  （>90deg 的帧说明位姿在横移/后退，或航向估计与位移不一致）")
    bad = np.where(m & (err > math.radians(90)))[0]
    for i in bad[:10]:
        print(f"    {fmt_t(t[i])} yaw={math.degrees(yaw[i]):.0f}deg travel={math.degrees(travel[i]):.0f}deg "
              f"v={v[i]:.2f} ({x[i]:.2f},{y[i]:.2f})")

    # ---------- legs ----------
    print()
    print("=" * 78)
    print("5) 运动分段（按位移方向 8 扇区，合并；只列长度 > 2m）")
    print("=" * 78)
    sector = np.full(len(v), -1, dtype=int)
    ok = v > 0.05
    ang = np.arctan2(dy, dx)
    sector[ok] = (np.round(ang[ok] / (math.pi / 4)).astype(int)) % 8
    # merge same-sector runs, tolerate 1-frame gaps
    runs = []
    i = 0
    while i < len(sector):
        if sector[i] < 0:
            i += 1
            continue
        j = i
        last = sector[i]
        gap = 0
        while j + 1 < len(sector):
            if sector[j + 1] == last:
                gap = 0
                j += 1
            elif sector[j + 1] < 0 and gap < 1:
                gap += 1
                j += 1
            else:
                break
        runs.append((i, j + 1, last))
        i = j + 1
    names = ["E", "NE", "N", "NW", "W", "SW", "S", "SE"]
    for i, j, s in runs:
        seg = d[i:j]
        if seg.sum() < 2.0:
            continue
        p0 = np.array([x[i], y[i]])
        p1 = np.array([x[j], y[j]])
        net = np.linalg.norm(p1 - p0)
        # 相对首尾弦的横向偏差（有符号距离：同时给真实 RMS 与去平行偏置后的 STD）
        chord = p1 - p0
        L = np.linalg.norm(chord)
        signed_lat = []
        for k in range(i + 1, j + 1):
            if L > 1e-6:
                signed_lat.append(((x[k] - p0[0]) * chord[1] - (y[k] - p0[1]) * chord[0]) / L)
        signed_lat = np.asarray(signed_lat)
        lat_rms = float(np.sqrt(np.mean(signed_lat ** 2))) if len(signed_lat) else 0.0
        lat_std = float(signed_lat.std()) if len(signed_lat) else 0.0
        lat_max = float(np.abs(signed_lat).max()) if len(signed_lat) else 0.0
        yaw_leg = np.unwrap(yaw[i + 1:j + 1])
        # 航向摆动（去均值后的 RMS）；先 unwrap 避免 ±pi 边界导致 180deg 假值
        yaw_rms = np.degrees(np.sqrt(np.mean(wrap(yaw_leg - np.mean(yaw_leg)) ** 2)))
        print(f"  {fmt_t(t[i+1])}~{fmt_t(t[j])} {names[s]:>2s} len={seg.sum():6.1f}m net={net:6.1f}m "
              f"straight={net/max(seg.sum(),1e-9):.3f} v_med={np.median(v[i:j]):.3f} "
              f"latRMS={lat_rms:.3f}m latSTD={lat_std:.3f}m latMax={lat_max:.3f}m yawRMS={yaw_rms:.1f}deg "
              f"({p0[0]:.1f},{p0[1]:.1f})->({p1[0]:.1f},{p1[1]:.1f})")

    # ---------- lane offsets ----------
    print()
    print("=" * 78)
    print("6) 往返车道偏移（同一走廊两次通过的中位线差）")
    print("=" * 78)
    def lane(mask, vals, label):
        if mask.sum() < 3:
            print(f"  {label}: insufficient ({mask.sum()})")
            return None
        med = float(np.median(vals[mask]))
        iqr = float(np.percentile(vals[mask], 75) - np.percentile(vals[mask], 25))
        print(f"  {label}: n={mask.sum():3d} median={med:7.3f} IQR={iqr:.3f}")
        return med

    # interval masks need length n-1; use midpoint coordinates
    xm, ym = (x[:-1] + x[1:]) / 2, (y[:-1] + y[1:]) / 2
    top = (xm > 7.0) & (xm < 11.5) & (ym > -1.5) & (ym < 0.2)
    east = (dx > 0.02) & (np.abs(dx) > np.abs(dy))
    west = (dx < -0.02) & (np.abs(dx) > np.abs(dy))
    north = (dy > 0.02) & (np.abs(dy) > np.abs(dx))
    south = (dy < -0.02) & (np.abs(dy) > np.abs(dx))
    a1 = lane(top & east, ym, "top corridor eastbound  y")
    a2 = lane(top & west, ym, "top corridor westbound  y")
    if a1 is not None and a2 is not None:
        print(f"    -> |offset| = {abs(a1-a2):.3f} m")

    vert = (ym > -16.0) & (ym < -5.0)
    s1 = lane(vert & south & (xm > 10.2) & (xm < 11.3), xm, "vertical corridor southbound x")
    s2 = lane(vert & north & (xm > 11.2) & (xm < 12.1), xm, "vertical corridor northbound x")
    if s1 is not None and s2 is not None:
        print(f"    -> |offset| = {abs(s1-s2):.3f} m")

    stub = (xm > 6.8) & (xm < 10.0) & (ym > -12.0) & (ym < -10.2)
    t1 = lane(stub & west, ym, "stub westbound (to WP1)  y")
    t2 = lane(stub & east, ym, "stub eastbound (from WP1) y")
    if t1 is not None and t2 is not None:
        print(f"    -> |offset| = {abs(t1-t2):.3f} m")

    # ---------- waypoint / turn points ----------
    print()
    print("=" * 78)
    print("7) 关键点（由停顿/慢速段提取）与截图标注距离核对")
    print("=" * 78)
    # stop positions from strict stops, mid-run
    stops = []
    for i, j in find_runs(stop_int, min_len=2):
        if t[j] - t[i] < 1.0:
            continue
        if t[i] - t0 < 10 or t[-1] - t[j] < 10:
            continue
        stops.append((np.median(x[i:j + 1]), np.median(y[i:j + 1]), t[i], t[j]))
    print(f"  strict stops: {len(stops)}")
    for k, (sx, sy, ta, tb) in enumerate(stops, 1):
        print(f"    stop{k}: ({sx:.3f},{sy:.3f})  {fmt_t(ta)}~{fmt_t(tb)}")
    # slow turn near x>18 (WP3, last waypoint -> no pause by design)
    sel = (x > 18.0) & (y > -1.6)
    k3 = int(np.argmin((x - 19.0) ** 2 + (y + 0.85) ** 2))
    p3 = np.array([x[k3], y[k3]])
    if sel.any():
        idx = np.where(sel)[0]
        k = idx[np.argmin(v[np.clip(idx, 0, len(v) - 1)])]
        print(f"  slow turn WP3 approx: ({x[k]:.3f},{y[k]:.3f}) v_min={v[min(k,len(v)-1)]:.3f} {fmt_t(t[k])}")
    print(f"  WP3 nearest sample = ({p3[0]:.3f},{p3[1]:.3f}) {fmt_t(t[k3])}")
    if len(stops) >= 2:
        p1 = np.array(stops[0][:2]); p2 = np.array(stops[1][:2])
        print(f"  d(stop1,stop2) = {np.linalg.norm(p2-p1):.3f} m  (截图标注 9.3 m)")
        print(f"  d(stop2,WP3)   = {np.linalg.norm(p3-p2):.3f} m  (截图标注 19.7 m)")
    print(f"  H(start) = ({x[0]:.3f},{y[0]:.3f})")

    # ---------- map check ----------
    if args.map_yaml and args.map_pgm and os.path.exists(args.map_yaml) and os.path.exists(args.map_pgm):
        print()
        print("=" * 78)
        print("8) 地图一致性 / 离障碍物净空")
        print("=" * 78)
        meta = load_map_yaml(args.map_yaml)
        res = meta["resolution"]
        ox, oy, _ = meta["origin"]
        arr = load_pgm(args.map_pgm)
        h, w = arr.shape
        print(f"  map: {args.map_pgm}  {w}x{h} res={res} origin=({ox},{oy})  "
              f"extent x[{ox:.2f},{ox+w*res:.2f}] y[{oy:.2f},{oy+h*res:.2f}]")
        p = arr.astype(float) / 255.0
        occ_prob = 1.0 - p if meta["negate"] == 0 else p
        occupied = occ_prob > meta["occupied_thresh"]
        free = occ_prob < meta["free_thresh"]
        unknown = ~occupied & ~free
        # trinary 图里 205=unknown；本图 free_thresh=0.25 时 map_server 也把它当 free，
        # 但净空计算只对黑色占据格做距离变换，避免把 unknown 当墙。
        free_strict = arr > np.round((1.0 - meta["free_thresh"]) * 255)
        cols = np.round((x - ox) / res).astype(int)
        rows = np.round(h - 1 - (y - oy) / res).astype(int)
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        print(f"  trajectory samples inside map: {inside.sum()}/{n}")
        cnt_occ = int((occupied[rows[inside], cols[inside]]).sum())
        cnt_unk = int((unknown[rows[inside], cols[inside]]).sum())
        cnt_free = int((free[rows[inside], cols[inside]]).sum())
        print(f"  samples free/unknown/occupied: {cnt_free}/{cnt_unk}/{cnt_occ}")
        try:
            from scipy.ndimage import distance_transform_edt
            dist = distance_transform_edt(~occupied) * res  # distance to nearest occupied (black)
            clr = dist[rows[inside], cols[inside]]
            print(f"  clearance to non-free: min {clr.min():.3f} m  p1 {np.percentile(clr,1):.3f}  "
                  f"median {np.median(clr):.3f}  p99 {np.percentile(clr,99):.3f}  max {clr.max():.3f}")
            k = int(np.argmin(clr))
            xi = np.where(inside)[0][k]
            print(f"  min clearance at ({x[xi]:.3f},{y[xi]:.3f}) {fmt_t(t[xi])}")
        except Exception as e:
            print(f"  distance transform skipped: {e}")

        # corridor width scans
        def scan_free(fixed_axis, value, lo, hi, step=0.05):
            vals = np.arange(lo, hi, step)
            if fixed_axis == "y":
                cc = np.round((vals - ox) / res).astype(int)
                rr = np.full_like(cc, int(round(h - 1 - (value - oy) / res)))
            else:
                rr = np.round(h - 1 - (vals - oy) / res).astype(int)
                cc = np.full_like(rr, int(round((value - ox) / res)))
            good = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
            return vals[good], free_strict[rr[good], cc[good]]
        print("  free-space runs (world coords):")
        for yy in (-8.0, -12.0, -16.0):
            vv, ff = scan_free("y", yy, 9.0, 13.5)
            # runs of free
            rr = find_runs(ff, min_len=1)
            spans = [(vv[a], vv[b - 1]) for a, b in rr]
            print(f"    y={yy:6.1f}: free x spans {[(round(a,2),round(b,2)) for a,b in spans]}")
        for xx in (8.0, 15.0):
            vv, ff = scan_free("x", xx, -1.5, 1.5)
            rr = find_runs(ff, min_len=1)
            spans = [(vv[a], vv[b - 1]) for a, b in rr]
            print(f"    x={xx:6.1f}: free y spans {[(round(a,2),round(b,2)) for a,b in spans]}")

        # ---------- plots ----------
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt

            fig, ax = plt.subplots(figsize=(11, 9))
            ax.imshow(arr, cmap="gray", origin="upper",
                      extent=[ox, ox + w * res, oy, oy + h * res], vmin=0, vmax=255)
            sc = ax.scatter(x, y, c=t - t0, s=3, cmap="turbo", zorder=3)
            ax.plot(x[0], y[0], "o", ms=10, mfc="none", mec="lime", mew=2, zorder=4)
            ax.plot(x[-1], y[-1], "x", ms=10, mec="red", mew=2, zorder=4)
            for k, (sx, sy, ta, tb) in enumerate(stops, 1):
                ax.plot(sx, sy, "s", ms=9, mfc="none", mec="yellow", mew=1.5, zorder=5)
                ax.annotate(f"S{k}\n({sx:.1f},{sy:.1f})", (sx, sy), xytext=(6, 6),
                            textcoords="offset points", color="yellow", fontsize=8)
            if sel.any():
                ax.plot(x[k3], y[k3], "^", ms=9, mfc="none", mec="magenta", mew=1.5, zorder=5)
                ax.annotate(f"WP3\n({x[k3]:.1f},{y[k3]:.1f})", (x[k3], y[k3]), xytext=(6, 6),
                            textcoords="offset points", color="magenta", fontsize=8)
            ax.annotate("H", (x[0], y[0]), xytext=(6, -12), textcoords="offset points",
                        color="lime", fontsize=10)
            ax.set_aspect("equal")
            ax.set_xlim(min(x.min(), -2) - 1, max(x.max(), 19) + 1.5)
            ax.set_ylim(min(y.min(), -19) - 1, max(y.max(), 1) + 1)
            ax.set_xlabel("map x (m)")
            ax.set_ylabel("map y (m)")
            ax.set_title("patrol trajectory over site01 map (color = time)")
            fig.colorbar(sc, ax=ax, label="t - t0 (s)", shrink=0.8)
            fig.tight_layout()
            p1 = os.path.join(args.out_dir, "traj_overlay.png")
            fig.savefig(p1, dpi=130)
            plt.close(fig)

            fig, axs = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
            axs[0].plot(t[1:] - t0, v, lw=0.7, alpha=0.7, label="pose diff (0.5s)")
            axs[0].plot(t[1:-1] - t0, np.hypot(x[2:] - x[:-2], y[2:] - y[:-2]) / (t[2:] - t[:-2]),
                        lw=1.6, label="pose diff (1.0s window)")
            axs[0].set_ylabel("m/s")
            axs[0].grid(alpha=0.3)
            axs[0].legend(loc="upper right")
            axs[0].set_title("pose-derived speed vs console 1s pose speed")
            axs[1].plot(t - t0, v_csv, lw=0.8, color="tab:orange", label="console speed (1s window)")
            axs[1].set_xlabel("t - t0 (s)")
            axs[1].set_ylabel("m/s")
            axs[1].grid(alpha=0.3)
            axs[1].legend(loc="upper right")
            fig.tight_layout()
            p2 = os.path.join(args.out_dir, "traj_speed.png")
            fig.savefig(p2, dpi=130)
            plt.close(fig)

            # zoom: vertical corridor lanes
            fig, ax = plt.subplots(figsize=(7, 10))
            ax.imshow(arr, cmap="gray", origin="upper",
                      extent=[ox, ox + w * res, oy, oy + h * res], vmin=0, vmax=255)
            ax.scatter(x, y, c=t - t0, s=6, cmap="turbo", zorder=3)
            ax.set_xlim(8.5, 13.5)
            ax.set_ylim(-17.5, -9.5)
            ax.set_aspect("equal")
            ax.set_title("vertical corridor / WP1 stub (x 8.5-13.5, y -17.5..-9.5)")
            fig.tight_layout()
            p3 = os.path.join(args.out_dir, "traj_zoom_vertical.png")
            fig.savefig(p3, dpi=130)
            plt.close(fig)
            print(f"  plots: {p1}, {p2}, {p3}")
        except Exception as e:
            print(f"  plotting skipped: {e}")


if __name__ == "__main__":
    main()
