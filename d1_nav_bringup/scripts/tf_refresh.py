#!/usr/bin/env python3
"""把 Odin 的重定位变换持续刷新给 Nav2。

现场实测(2026-11-21)：Odin map_mode=2 报 relocalization success 后，
`odom -> map` 在 /tf 上 15s 只出现一次；Nav2 随后报
`Transform data too old when converting from odom to map`、
`Controller patience exceeded`，即使全局规划成功也无法跟随路径。

本节点只在 d1_nav 内做协议适配，不改 Odin：
- 缓存驱动最新的 `odom -> map`，以 10Hz（默认）用当前 ROS 时间重新发布；
- Nav2 可通过 TF 逆变换得到新鲜的 `map -> odom`；
- `odin1/odometry` 停流超过 3s 时停止转发，避免拿陈旧定位继续行驶。
"""

import copy
import os
import time

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry


class TfRefresh(Node):
    def __init__(self):
        super().__init__("tf_refresh")
        # 2026-11-30 减负：20Hz->10Hz（单核占用 ~50% 减半，仍远低于 costmap 0.8s / bt 0.3s 容差）
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("odom_timeout_sec", 3.0)
        ns = os.environ.get("ROBOT_NS", "").strip("/")
        default_odom_topic = f"/{ns}/odin1/odometry" if ns else "/odin1/odometry"
        self.declare_parameter("odom_topic", default_odom_topic)
        self.map_tf = None
        self.last_odom_msg = None
        self.warned_empty = False
        self.pub = self.create_publisher(TFMessage, "/tf", 10)
        self.next_pub_recovery = 0.0
        self.create_subscription(TFMessage, "/tf", self.on_tf, 10)
        self.create_subscription(TFMessage, "/tf_static", self.on_tf, 10)
        self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self.on_odometry,
            10,
        )
        rate = float(self.get_parameter("rate_hz").value)
        self.create_timer(1.0 / rate, self.republish)
        self.get_logger().info(
            f"TF 刷新桥启动: odom->map {rate:g}Hz, odometry={default_odom_topic}"
        )

    def on_tf(self, msg: TFMessage):
        # 现场 Odin 重定位方向为 odom->map；只转发这一对，避免引入其它 TF 环。
        for t in msg.transforms:
            if t.header.frame_id == "odom" and t.child_frame_id == "map":
                self.map_tf = copy.deepcopy(t)
                if not self.warned_empty:
                    self.get_logger().info("已捕获 Odin odom->map，开始持续刷新")
                    self.warned_empty = True

    def on_odometry(self, _msg: Odometry):
        self.last_odom_msg = self.get_clock().now()

    def republish(self):
        if self.map_tf is None:
            return
        now = self.get_clock().now()
        # Odometry 停流：停止刷新，让 Nav2 按原生超时机制安全失败，而不是假定位行驶。
        if self.last_odom_msg is not None:
            timeout = float(self.get_parameter("odom_timeout_sec").value)
            if (now - self.last_odom_msg).nanoseconds > timeout * 1e9:
                self.get_logger().warn(
                    "Odin odometry 停流,停止 TF 刷新(防止陈旧定位导航)",
                    throttle_duration_sec=5.0,
                )
                return
        # DDS/FastDDS 偶发 rmw_publish 错误时不能让节点永久退出；
        # 退避 1s 后重建 publisher，launch 还配置了 respawn 作为最后兜底。
        if self.pub is None:
            if time.monotonic() < self.next_pub_recovery:
                return
            try:
                self.pub = self.create_publisher(TFMessage, "/tf", 10)
                self.get_logger().info("TF publisher 已恢复")
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"TF publisher 重建失败: {exc}")
                self.next_pub_recovery = time.monotonic() + 1.0
                return
        try:
            msg = copy.deepcopy(self.map_tf)
            msg.header.stamp = now.to_msg()
            self.pub.publish(TFMessage(transforms=[msg]))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"TF 发布异常，重建 publisher: {exc}")
            try:
                self.destroy_publisher(self.pub)
            except Exception:
                pass
            self.pub = None
            self.next_pub_recovery = time.monotonic() + 1.0


def main():
    rclpy.init()
    node = TfRefresh()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
