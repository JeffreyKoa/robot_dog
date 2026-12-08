#!/usr/bin/env python3
"""发送 NavigateThroughPoses 目标，供现场巡检；支持定位门禁与自动归位。"""

import copy
import math
import os
import sys
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
_util_dir = Path(__file__).resolve().parent
if str(_util_dir) not in sys.path:
    sys.path.insert(0, str(_util_dir))
from patrol_resume_util import trim_poses_by_position  # noqa: E402
from tf2_ros import Buffer, TransformListener

# GoalStatus 码与运维可读说明（与 action_msgs/msg/GoalStatus 一致）
_GOAL_STATUS_LABEL = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


def yaw_to_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def planar_distance(a: PoseStamped, b: PoseStamped) -> float:
    return math.hypot(
        a.pose.position.x - b.pose.position.x,
        a.pose.position.y - b.pose.position.y,
    )


class PatrolNavigate(Node):
    def __init__(self):
        super().__init__("patrol_navigate")
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("action_name", "")
        self.declare_parameter("skip_localization_gate", False)
        self.declare_parameter("resume_from_pose", False)
        waypoints_file = self.get_parameter("waypoints_file").get_parameter_value().string_value
        if not waypoints_file:
            raise RuntimeError("waypoints_file 参数必填")
        with open(waypoints_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)
        if not self.cfg.get("poses"):
            raise RuntimeError("航点为空，请先在控制台编辑并下发航点")
        action_name = self.get_parameter("action_name").get_parameter_value().string_value
        if not action_name:
            nn = os.environ.get("ROBOT_NS", "").strip("/")
            action_name = f"/{nn}/navigate_through_poses" if nn else "navigate_through_poses"
        self._action_name = action_name
        self._client = ActionClient(self, NavigateThroughPoses, action_name)
        self._frame_id = self.cfg.get("frame_id", "map")
        self._loop = bool(self.cfg.get("loop", False))
        self._return_home = bool(self.cfg.get("return_home", True))
        self._skip_localization_gate = bool(
            self.get_parameter("skip_localization_gate").value
        )
        self._resume_from_pose = bool(self.get_parameter("resume_from_pose").value)
        self._home_pose = None
        self._route_start_index = 0
        self._progress_path = self.cfg.get(
            "patrol_progress_file", "/tmp/d1_patrol_progress.yaml"
        )
        # 优先订阅 C++ pose_cache 发布的 2Hz /d1_nav/localized_pose，避免 Python
        # 端直接 TransformListener 反序列化 73Hz+ 底盘腿关节 /tf（实测吃 38~88% 核）。
        # 若单跑本节点未起 pose_cache，10s 后按需懒加载直连 TF 并在定位就绪后立即释放。
        self._cached_pose = None
        self._cached_pose_mono = 0.0
        self._start_mono = time.monotonic()
        self._pose_sub = self.create_subscription(
            PoseStamped, "/d1_nav/localized_pose", self._on_localized_pose, 5
        )
        self._tf_buffer = None
        self._tf_listener = None
        self.get_logger().info(
            f"巡检启动: waypoints_file={waypoints_file} action={action_name} "
            f"frame_id={self._frame_id} poses={len(self.cfg['poses'])} "
            f"loop={self._loop} return_home={self._return_home} "
            f"skip_loc_gate={self._skip_localization_gate} resume={self._resume_from_pose}"
        )

    def _on_localized_pose(self, msg: PoseStamped) -> None:
        self._cached_pose = msg
        self._cached_pose_mono = time.monotonic()

    def _drop_tf_watchers(self) -> None:
        """巡检结束退出前释放位姿/TF 订阅。"""
        if self._pose_sub is not None:
            try:
                self.destroy_subscription(self._pose_sub)
            except Exception:  # noqa: BLE001
                pass
            self._pose_sub = None
        if self._tf_listener is not None:
            try:
                self._tf_listener.unregister()
            except Exception:  # noqa: BLE001
                pass
            self._tf_listener = None
        self._tf_buffer = None

    def _lookup_localized_pose(self):
        """返回新鲜 map->base_link 位姿；缺失或超过 1s 时返回 None。"""
        max_age = float(self.cfg.get("localization_max_tf_age_sec", 1.0))
        if self._cached_pose is not None:
            msg = self._cached_pose
            if msg.header.frame_id == self._frame_id:
                wall_age = time.monotonic() - self._cached_pose_mono
                stamp_age = (
                    self.get_clock().now() - Time.from_msg(msg.header.stamp)
                ).nanoseconds / 1e9
                if wall_age <= max_age and stamp_age <= max_age:
                    return copy.deepcopy(msg)
            return None

        fallback_after = float(self.cfg.get("tf_fallback_after_sec", 10.0))
        if self._tf_buffer is None:
            if time.monotonic() - self._start_mono < fallback_after:
                return None
            self.get_logger().info("未收到 /d1_nav/localized_pose，回退直连 TF 监听")
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            return None

        try:
            transform = self._tf_buffer.lookup_transform(self._frame_id, "base_link", Time())
        except Exception:
            return None
        age = (
            self.get_clock().now() - Time.from_msg(transform.header.stamp)
        ).nanoseconds / 1e9
        if age > max_age:
            return None
        pose = PoseStamped()
        pose.header.frame_id = self._frame_id
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def _wait_for_localization(self) -> bool:
        """等 TF 新鲜且位置连续稳定 3s，避免重定位跳变时立即发航线。

        辅助重定位(2026-11-25):静置 reloc_assist_wait_sec 未定位时,原地慢速旋转,
        给 Odin 扫描匹配提供多视角几何约束;定位一出现立即停转。"""
        # 高压负载下 Odin 重定位要 4~6 分钟(2026-11-25 现场两次因 120s 门禁取消),
        # 放宽到 300s,给重定位留足时间。
        timeout = float(self.cfg.get("localization_timeout_sec", 300.0))
        assist = bool(self.cfg.get("reloc_assist_enable", True))
        assist_wait = float(self.cfg.get("reloc_assist_wait_sec", 60.0))
        spin_rate = float(self.cfg.get("reloc_assist_spin_rad_s", 0.25))
        spin_max = float(self.cfg.get("reloc_assist_max_sec", 90.0))
        start = time.monotonic()
        deadline = start + timeout
        stable_since = None
        last_pose = None
        next_log = 0.0
        assist_triggered = False
        spinning = False
        spin_start = 0.0
        spin_last_pub = 0.0
        spin_pub = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            pose = self._lookup_localized_pose()
            if pose is None:
                stable_since = None
                last_pose = None
            elif last_pose is None or planar_distance(pose, last_pose) > 0.30:
                last_pose = pose
                stable_since = now
            elif now - stable_since >= 3.0:
                if spinning:
                    self._stop_spin(spin_pub)
                self._home_pose = pose
                self.get_logger().info(
                    "定位已就绪，记录本次出发点: "
                    f"x={pose.pose.position.x:.3f} y={pose.pose.position.y:.3f} "
                    f"yaw={quaternion_to_yaw(pose.pose.orientation):.3f}"
                )
                self._save_home_file()
                return True
            # ---- 辅助旋转:静置超时且仍未定位时触发一次 ----
            if assist and not assist_triggered and pose is None and now - start >= assist_wait:
                assist_triggered = True
                spinning = True
                spin_start = now
                self.get_logger().info(
                    f"重定位 {assist_wait:.0f}s 未就绪，启动辅助旋转"
                    f"(原地慢速 {spin_rate}rad/s，最多 {spin_max:.0f}s)"
                )
            if spinning:
                if spin_pub is None:
                    spin_pub = self.create_publisher(Twist, self._cmd_vel_topic(), 10)
                if pose is not None or now - spin_start >= spin_max:
                    self._stop_spin(spin_pub)
                    spinning = False
                    self.get_logger().info("辅助旋转结束")
                elif now - spin_last_pub >= 0.1:
                    msg = Twist()
                    msg.angular.z = spin_rate
                    spin_pub.publish(msg)
                    spin_last_pub = now
            if now >= next_log:
                self.get_logger().info("等待重定位稳定（TF 新鲜且位置连续稳定 3s）…")
                next_log = now + 5.0
        if spinning:
            self._stop_spin(spin_pub)
        self.get_logger().error(
            f"定位未在 {timeout:.0f}s 内就绪，取消巡检；请检查 Odin map_mode=2、"
            "map->base_link TF 与重定位质量"
        )
        return False

    def _ensure_localization_ready(self) -> bool:
        """首发等满定位门禁；续巡仅校验位姿新鲜并恢复 home 文件。"""
        if not self._skip_localization_gate:
            return self._wait_for_localization()
        max_wait = float(self.cfg.get("resume_pose_max_wait_sec", 3.0))
        deadline = time.monotonic() + max_wait
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            pose = self._lookup_localized_pose()
            if pose is not None:
                if not self._load_home_from_disk():
                    self._home_pose = pose
                    self.get_logger().warn(
                        "续巡：未找到 home 文件，归位将使用当前位姿"
                    )
                self.get_logger().info(
                    "续巡：跳过定位门禁，当前 "
                    f"x={pose.pose.position.x:.3f} "
                    f"y={pose.pose.position.y:.3f}"
                )
                return True
        self.get_logger().error(
            "续巡：位姿不新鲜（/d1_nav/localized_pose 或 TF）；"
            "请先停栈重定位或遥控摆正"
        )
        return False

    def _load_home_from_disk(self) -> bool:
        """读 home_{stem}.yaml 供归位，不改写文件。"""
        stem = os.environ.get("MAP_STEM", "site01").strip()
        stem = "".join(ch for ch in stem if ch.isalnum() or ch in "-_") or "site01"
        path = os.path.join("/home/robot/maps", f"home_{stem}.yaml")
        try:
            with open(path, encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
        except OSError:
            return False
        if "x" not in data or "y" not in data:
            return False
        yaw = float(data.get("yaw", 0.0))
        self._home_pose = PoseStamped()
        self._home_pose.header.frame_id = self._frame_id
        self._home_pose.pose.position.x = float(data["x"])
        self._home_pose.pose.position.y = float(data["y"])
        self._home_pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        self._home_pose.pose.orientation.x = qx
        self._home_pose.pose.orientation.y = qy
        self._home_pose.pose.orientation.z = qz
        self._home_pose.pose.orientation.w = qw
        self.get_logger().info(f"续巡：已加载出发点 {path}")
        return True

    def _clear_progress(self) -> None:
        try:
            os.remove(self._progress_path)
        except OSError:
            pass

    def _save_progress(self, last_completed_index: int) -> None:
        """记录最后成功航点（0-based），供 continue_patrol 读取。"""
        data = {
            "last_completed_index": int(last_completed_index),
            "updated_at": time.time(),
        }
        tmp = self._progress_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
            os.replace(tmp, self._progress_path)
        except OSError as exc:
            self.get_logger().warn(f"进度写入失败: {exc}")

    def _progress_resume_start_index(self) -> int | None:
        try:
            with open(self._progress_path, encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            last = int(data["last_completed_index"])
        except (OSError, KeyError, TypeError, ValueError):
            return None
        return last + 1

    def _trim_poses_for_resume(self, poses: list) -> list:
        total = len(poses)
        start = self._progress_resume_start_index()
        if start is not None:
            if start >= total:
                self.get_logger().error(
                    f"续巡：进度显示 {total}/{total} 已完成，请用归位或重新开始"
                )
                return []
            self._route_start_index = start
            trimmed = poses[start:]
            self.get_logger().info(
                f"续巡：从进度航点 {start + 1}/{total} 开始，剩余 {len(trimmed)} 个"
            )
            return trimmed
        radius = float(self.cfg.get("resume_waypoint_radius_m", 0.6))
        pose = self._lookup_localized_pose()
        if pose is None:
            self.get_logger().error("续巡：无法读取当前位姿")
            return []
        px, py = pose.pose.position.x, pose.pose.position.y
        start_1, trimmed = trim_poses_by_position(poses, px, py, radius)
        if not trimmed:
            self.get_logger().error(
                f"续巡：无进度且几何判断无需续点，请用归位或重新开始"
            )
            return []
        self._route_start_index = start_1 - 1
        self.get_logger().info(
            f"续巡：几何兜底从航点 {start_1}/{total} 开始，剩余 {len(trimmed)} 个"
        )
        return trimmed

    @staticmethod
    def _cmd_vel_topic() -> str:
        """旋转指令走 Nav2 速度链(velocity_smoother->sdk 桥),与导航目标不冲突。"""
        nn = os.environ.get("ROBOT_NS", "").strip("/")
        return f"/{nn}/cmd_vel_nav" if nn else "/cmd_vel_nav"

    @staticmethod
    def _stop_spin(pub) -> None:
        """发零速让狗停稳;连续 3 帧覆盖 sdk 桥 0.5s 看门狗。"""
        if pub is None:
            return
        for _ in range(3):
            pub.publish(Twist())

    def _save_home_file(self):
        """把本次出发点写入狗上文件，供下次启动 d1_reloc 作为 custom_init_pos。"""
        if self._home_pose is None:
            return
        stem = os.environ.get("MAP_STEM", "site01").strip()
        stem = "".join(ch for ch in stem if ch.isalnum() or ch in "-_") or "site01"
        bin_name = os.environ.get("MAP_BIN", f"{stem}.bin")
        bin_path = os.path.join("/home/robot/maps/odin1", bin_name)
        try:
            st = os.stat(bin_path)
            bin_size, bin_mtime = st.st_size, st.st_mtime
        except OSError:
            bin_size, bin_mtime = -1, 0.0
        data = {
            "x": round(self._home_pose.pose.position.x, 4),
            "y": round(self._home_pose.pose.position.y, 4),
            "yaw": round(quaternion_to_yaw(self._home_pose.pose.orientation), 4),
            "bin_path": bin_path,
            "bin_size": bin_size,
            "bin_mtime": bin_mtime,
            "recorded_at": time.time(),
        }
        path = os.path.join("/home/robot/maps", f"home_{stem}.yaml")
        tmp = path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
            os.replace(tmp, path)
            self.get_logger().info(f"出发点已持久化: {path}")
        except OSError as exc:
            self.get_logger().warn(f"出发点持久化失败: {exc}")

    def _build_poses(self):
        poses = []
        for item in self.cfg.get("poses", []):
            pose = PoseStamped()
            pose.header.frame_id = self._frame_id
            pose.pose.position.x = float(item["x"])
            pose.pose.position.y = float(item["y"])
            pose.pose.position.z = 0.0
            qx, qy, qz, qw = yaw_to_quaternion(float(item.get("yaw", 0.0)))
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            # 跳过连续重合/间距 <0.10m 的重复航点（如 site01 #15/#16 完全重合），避免无效停顿与二次起停
            if poses and planar_distance(poses[-1], pose) < 0.10:
                continue
            poses.append(pose)

        # Home 不并入同一个 NavigateThroughPoses：若最终 Home 就是当前位置，
        # Nav2 会立即判定终点已到而跳过前面的航点。尾部的既有 Home 先移除，
        # 等航线成功后在 run() 中单独下发归位目标。
        if self._return_home and self._home_pose is not None and poses:
            if planar_distance(poses[-1], self._home_pose) <= 0.20:
                poses.pop()
        if not poses:
            raise RuntimeError("除归位点外没有有效航点")
        return poses

    def _make_goal(self, poses):
        goal = NavigateThroughPoses.Goal()
        goal.poses = poses
        for pose in goal.poses:
            pose.header.stamp = self.get_clock().now().to_msg()
        return goal

    def _execute_goal(self, goal):
        """执行一个独立目标，返回 (是否被接受, 最终 GoalStatus)。"""
        retries = int(self.cfg.get("goal_retries", 20))
        retry_delay = float(self.cfg.get("goal_retry_delay_sec", 5.0))
        response_timeout = float(self.cfg.get("goal_response_timeout_sec", 10.0))
        goal_handle = None
        for attempt in range(1, retries + 1):
            send = self._client.send_goal_async(goal)
            # bt_navigator 应答可能因 DDS 异常丢失，必须带超时，否则永久挂死
            rclpy.spin_until_future_complete(self, send, timeout_sec=response_timeout)
            if send.done():
                goal_handle = send.result()
                if goal_handle.accepted:
                    break
                reason = "被拒绝"
            else:
                reason = "应答超时（服务端未回包，DDS 异常）"
            self.get_logger().warn(
                f"目标{reason}（第 {attempt}/{retries} 次），{retry_delay}s 后重试"
            )
            time.sleep(retry_delay)
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"目标未能被接受（已重试 {retries} 次）")
            return False, GoalStatus.STATUS_UNKNOWN

        # 执行期间持续监视定位：TF 连续缺失超过阈值即取消目标，防止用陈旧定位行驶。
        loss_limit = int(self.cfg.get("localization_loss_cancel_sec", 5))
        lost = 0
        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=1.0)
            if result_future.done():
                break
            if self._lookup_localized_pose() is None:
                lost += 1
                if lost >= loss_limit:
                    self.get_logger().error(
                        f"定位连续丢失 {lost}s，取消当前目标避免失控"
                    )
                    goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, result_future, timeout_sec=5.0)
                    return True, GoalStatus.STATUS_CANCELED
            else:
                lost = 0
        result = result_future.result()
        if result is None:
            # 目标被服务端取消/抢占时(如 Nav2 内部恢复、生命周期切换),
            # rclpy 的结果未来为 None;按中断处理,不能 .status 崩溃
            # (2026-11-25 现场 wp4 途中 exit 1,归位未执行)。
            self.get_logger().warn("目标被服务端取消(结果为空)，按中断处理")
            return True, GoalStatus.STATUS_CANCELED
        return True, result.status

    def _execute_route(self, poses, pause):
        """逐点或整组执行航线；pause>0 时逐点执行并在点间停顿。"""
        if pause <= 0.0:
            accepted, status = self._execute_goal(self._make_goal(poses))
            if accepted and status == GoalStatus.STATUS_SUCCEEDED and poses:
                self._save_progress(len(poses) - 1 + self._route_start_index)
            return accepted, status
        status = GoalStatus.STATUS_SUCCEEDED
        for index, pose in enumerate(poses):
            accepted, status = self._execute_goal(self._make_goal([pose]))
            if not accepted:
                return False, GoalStatus.STATUS_UNKNOWN
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().warn(f"航点 {index + 1}/{len(poses)} 未完成，中断后续航点")
                break
            self._save_progress(index + self._route_start_index)
            if index < len(poses) - 1:
                self.get_logger().info(f"航点 {index + 1} 完成，停 {pause:.1f}s")
                time.sleep(pause)
        return True, status

    def _return_home_goal(self):
        """返回出发点；最多 home_retries 次，失败也返回最终状态。"""
        home_retries = int(self.cfg.get("home_retries", 3))
        for home_attempt in range(1, home_retries + 1):
            self.get_logger().info(
                f"下发返回出发点目标（第 {home_attempt}/{home_retries} 次）"
            )
            accepted, status = self._execute_goal(
                self._make_goal([copy.deepcopy(self._home_pose)])
            )
            if not accepted:
                return False, GoalStatus.STATUS_UNKNOWN
            if status == GoalStatus.STATUS_SUCCEEDED:
                break
            if home_attempt < home_retries:
                self.get_logger().warn("归位中断，3s 后自动继续归位")
                time.sleep(3.0)
        return True, status

    def run(self):
        if not self._client.wait_for_server(timeout_sec=120.0):
            self.get_logger().error(
                f"NavigateThroughPoses 不可用（超时 120s）: action={self._action_name}；"
                "检查 Nav2 是否激活、ROBOT_NS 与 action 前缀"
            )
            return 1
        if not self._ensure_localization_ready():
            return 3
        if not self._resume_from_pose:
            self._clear_progress()
            self._route_start_index = 0

        pause = float(self.cfg.get("waypoint_pause_duration_sec", 0.0))
        resume_applied = False
        while rclpy.ok():
            # 第一段只执行真实航线，不能包含当前 Home，避免 Nav2 到终点短路。
            poses = self._build_poses()
            if self._resume_from_pose and not resume_applied:
                poses = self._trim_poses_for_resume(poses)
                resume_applied = True
                if not poses:
                    return 5
            accepted, status = self._execute_route(poses, pause)
            if not accepted:
                return 2

            # 第二段独立归位：成功或失败都要尝试回到出发点，避免设备滞留半路。
            if self._return_home:
                accepted, status = self._return_home_goal()
                if not accepted:
                    return 2

            label = _GOAL_STATUS_LABEL.get(status, f"code={status}")
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().warn(f"本轮巡检未成功: status={label}({status})")
            else:
                self.get_logger().info("本轮巡检及归位完成")

            if not self._loop:
                return 0 if status == GoalStatus.STATUS_SUCCEEDED else 4

            if status != GoalStatus.STATUS_SUCCEEDED:
                time.sleep(5.0)  # 失败轮次不得无间隔重发，避免恢复行为连续打转
            self.get_logger().info("loop=True，开始下一轮巡检")
        return 4


def main():
    rclpy.init()
    node = PatrolNavigate()
    try:
        code = node.run()
    except Exception as exc:  # noqa: BLE001
        node.get_logger().error(str(exc))
        code = 1
    node._drop_tf_watchers()
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:  # noqa: BLE001
        # 异常路径下上下文可能已被销毁,重复 shutdown 会抛 RCLError(2026-11-25 现场)。
        pass
    sys.exit(code)


if __name__ == "__main__":
    main()
