#!/usr/bin/env python3
"""常驻监听 TF,把 map→base_link 位姿写 /tmp/d1_pose.txt 供控制台毫秒级读取。

替代每次 8~18s 的 tf2_echo CLI 探测:CLI 启动慢,且与巡检日志任务在
串行 agent 上互相排队,导致控制台地图上的狗点位时有时无(2026-11-21 现场)。
输出格式与 tf2_echo 一致,robot_pose.parse_tf2_echo 无需任何改动。
"""

import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

OUT_PATH = "/tmp/d1_pose.txt"
STALE_PATH = "/tmp/d1_pose_stale.txt"  # TF 中断标记(独立文件,不改坐标文件格式)
STALE_SEC = 3.0  # TF 中断超过该时长则打 stale 标记,但保留最后已知坐标


class PoseCache(Node):
    def __init__(self):
        super().__init__("pose_cache")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.last_ok = 0.0
        # 轨迹记录：每次节点启动覆盖写入，供事后画图分析行走路径。
        self.traj_path = "/tmp/d1_traj.csv"
        try:
            with open(self.traj_path, "w", encoding="utf-8") as f:
                f.write("t,x,y,yaw\n")
        except OSError:
            pass
        self.timer = self.create_timer(0.5, self.tick)  # 2Hz

    def tick(self):
        # 无 map 帧时 lookup 可能阻塞数秒,叠加执行器空转会推高整板负载(2026-11-25 现场
        # 负载 14+,重定位被饿死);先非阻塞探测,帧不存在时按陈旧逻辑处理。
        if not self.buf.can_transform("map", "base_link", Time()):
            if self.last_ok and time.time() - self.last_ok > STALE_SEC:
                try:
                    with open(STALE_PATH, "w", encoding="utf-8") as f:
                        f.write(f"stale {time.time() - self.last_ok:.0f}s\n")
                except OSError:
                    pass
                self.last_ok = 0.0  # 只标记一次,恢复后重置
            return
        try:
            t = self.buf.lookup_transform("map", "base_link", Time())
        except Exception:
            return
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        with open(OUT_PATH, "w") as f:
            f.write(f"- Translation: [{tr.x:.3f}, {tr.y:.3f}, {tr.z:.3f}]\n")
            f.write(f"- Rotation: in RPY (degree) [{math.degrees(roll):.3f}, "
                    f"{math.degrees(pitch):.3f}, {math.degrees(yaw):.3f}]\n")
        try:
            with open(self.traj_path, "a", encoding="utf-8") as f:
                f.write(f"{time.time():.3f},{tr.x:.4f},{tr.y:.4f},{yaw:.4f}\n")
        except OSError:
            pass
        # TF 已恢复:清掉 stale 标记
        if os.path.exists(STALE_PATH):
            try:
                os.remove(STALE_PATH)
            except OSError:
                pass
        self.last_ok = time.time()


def main():
    rclpy.init()
    node = PoseCache()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # 节点退出也保留最后已知坐标(狗停在哪、下次从哪出发);
        # 只清 stale 标记,避免残留状态误导。
        try:
            os.remove(STALE_PATH)
        except OSError:
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    main()
