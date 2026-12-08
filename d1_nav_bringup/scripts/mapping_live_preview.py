#!/usr/bin/env python3
"""建图过程中抓取一帧 SLAM 点云，生成俯视 PGM（真机无 Pillow 也可）。"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def _cloud_topics() -> list[str]:
    nn = os.environ.get("ROBOT_NS", "").strip("/")
    names = ["odin1/cloud_slam", "odin1/cloud_render", "odin1/cloud_raw"]
    if nn:
        return [f"/{nn}/{n}" for n in names]
    return [f"/{n}" for n in names]


def _point_iter(msg: PointCloud2):
    """按 x,y,z 字段解析点（float32）。"""
    fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
    if not all(k in fields for k in ("x", "y", "z")):
        return
    ox, _ = fields["x"]
    oy, _ = fields["y"]
    oz, _ = fields["z"]
    step = msg.point_step
    data = msg.data
    for i in range(msg.width * msg.height):
        base = i * step
        if base + step > len(data):
            break
        x = struct.unpack_from("<f", data, base + ox)[0]
        y = struct.unpack_from("<f", data, base + oy)[0]
        z = struct.unpack_from("<f", data, base + oz)[0]
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        yield x, y, z


class CloudSnap(Node):
    def __init__(self, topics: list[str], z_min: float, z_max: float, res: float):
        super().__init__("mapping_live_preview")
        self._topics = topics
        self._z_min = z_min
        self._z_max = z_max
        self._res = res
        self._got = False
        self._subs = []
        for t in topics:
            self._subs.append(
                self.create_subscription(
                    PointCloud2, t, self._cb, qos_profile_sensor_data
                )
            )
            self.get_logger().info(f"订阅 {t}")

    def _cb(self, msg: PointCloud2):
        if self._got:
            return
        pts = []
        for x, y, z in _point_iter(msg):
            if z < self._z_min or z > self._z_max:
                continue
            pts.append((x, y))
        if len(pts) < 30:
            return
        self._got = True
        self._points = pts
        self._frame = msg.header.frame_id

    def points(self):
        return self._points if self._got else None


def rasterize(pts: list[tuple[float, float]], res: float, pad: float = 1.0):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    min_x, max_x = min(xs) - pad, max(xs) + pad
    min_y, max_y = min(ys) - pad, max(ys) + pad
    w = max(32, int(math.ceil((max_x - min_x) / res)))
    h = max(32, int(math.ceil((max_y - min_y) / res)))
    w = min(w, 1024)
    h = min(h, 1024)
    grid = [0] * (w * h)
    hits = [0] * (w * h)
    for x, y in pts:
        ix = int((x - min_x) / res)
        iy = int((y - min_y) / res)
        if 0 <= ix < w and 0 <= iy < h:
            idx = (h - 1 - iy) * w + ix
            hits[idx] += 1
    max_hit = max(hits) or 1
    for i, c in enumerate(hits):
        if c == 0:
            grid[i] = 255
        else:
            v = 40 + int(180 * min(c / max_hit, 1.0))
            grid[i] = max(0, min(255, v))
    return w, h, bytes(grid), min_x, min_y, res


def write_pgm(path: str, w: int, h: int, raw: bytes) -> None:
    header = f"P5\n{w} {h}\n255\n".encode("ascii")
    with open(path, "wb") as f:
        f.write(header)
        f.write(raw)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("-o", "--output", default="/tmp/d1_mapping_preview.pgm")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--z-min", type=float, default=-0.35)
    parser.add_argument("--z-max", type=float, default=1.2)
    parser.add_argument("--res", type=float, default=0.08)
    args = parser.parse_args()

    rclpy.init()
    node = CloudSnap(_cloud_topics(), args.z_min, args.z_max, args.res)
    deadline = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.points() is not None:
                break
            if node.get_clock().now().nanoseconds > deadline:
                node.get_logger().error("超时：未收到足够 SLAM 点云")
                return 2
    finally:
        pts = node.points()
        node.destroy_node()
        rclpy.shutdown()

    if not pts:
        return 2
    w, h, raw, *_ = rasterize(pts, args.res)
    write_pgm(args.output, w, h, raw)
    print(f"OK: {args.output} {w}x{h} points={len(pts)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())