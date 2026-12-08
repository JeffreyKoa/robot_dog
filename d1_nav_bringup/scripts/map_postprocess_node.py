#!/usr/bin/env python3
"""建图 save 后：bin -> ply -> yaml/pgm，提供 service 与 status 供自动/手动触发。"""

import json
import os
import platform
import subprocess
import threading
import time
from datetime import datetime, timezone
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from d1_nav_bringup.srv import RunMapPostprocess


class MapPostprocessNode(Node):
    def __init__(self):
        super().__init__("map_postprocess")
        self.declare_parameter("default_map_dir", "/home/robot/maps/odin1")
        self.declare_parameter("default_map_bin", "")
        self.declare_parameter("default_nav_map_dir", "/home/robot/maps")
        self.declare_parameter("default_z_min", -0.20)
        self.declare_parameter("postprocess_state_dir", "/home/robot/maps/.postprocess")
        # 300s 与 d1_nav_console save_map runbook 的轮询上限对齐（2026-11-30 统一阈值）
        self.declare_parameter("bin_stable_wait_sec", 300.0)
        self.declare_parameter("bin_stable_poll_sec", 2.0)
        self.declare_parameter("bin_stable_checks", 3)
        self.declare_parameter("write_manifest_path", "")

        self._lock = threading.Lock()
        self._running = False
        self._status_pub = self.create_publisher(String, "map_postprocess/status", 10)
        self._srv = self.create_service(
            RunMapPostprocess, "map_postprocess/run", self._handle_run
        )
        self._publish_status("idle", message="ready")

    def _get_param_str(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def _get_param_float(self, name: str) -> float:
        return self.get_parameter(name).get_parameter_value().double_value

    def _publish_status(self, state: str, **fields):
        payload = {"state": state, "updated_at": datetime.now(timezone.utc).isoformat()}
        payload.update({k: v for k, v in fields.items() if v is not None})
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _artifact_paths(self, map_bin: str):
        state_dir = self._get_param_str("postprocess_state_dir")
        os.makedirs(state_dir, exist_ok=True)
        return {
            "state_dir": state_dir,
            "log": os.path.join(state_dir, f"{map_bin}.log"),
            "failed": os.path.join(state_dir, f"{map_bin}.failed"),
            "done": os.path.join(state_dir, f"{map_bin}.done"),
        }

    def _resolve_map_bin_for_log(self, request: RunMapPostprocess.Request) -> str:
        raw = (request.map_bin or self._get_param_str("default_map_bin")).strip()
        return raw if raw else "_unknown_map.bin"

    def _append_log(self, map_bin: str, message: str):
        paths = self._artifact_paths(map_bin)
        with open(paths["log"], "a", encoding="utf-8") as f:
            f.write(f"[{datetime.now(timezone.utc).isoformat()}] {message}\n")

    def _mark_failed(self, map_bin: str, message: str):
        paths = self._artifact_paths(map_bin)
        with open(paths["failed"], "w", encoding="utf-8") as f:
            f.write(f"failed_at: {datetime.now(timezone.utc).isoformat()}\n")
            f.write(f"message: {message}\n")
            f.write(f"log_file: {paths['log']}\n")

    def _clear_failed(self, map_bin: str):
        paths = self._artifact_paths(map_bin)
        if os.path.isfile(paths["failed"]):
            os.remove(paths["failed"])

    def _record_failure(
        self,
        map_bin: str,
        message: str,
        *,
        bin_path: Optional[str] = None,
        yaml_path: Optional[str] = None,
    ):
        self._append_log(map_bin, f"FAILED: {message}")
        self._mark_failed(map_bin, message)
        self.get_logger().error(f"[{map_bin}] {message}")
        self._publish_status(
            "failed",
            map_bin=map_bin,
            bin_path=bin_path,
            yaml_path=yaml_path,
            message=message,
            log_file=self._artifact_paths(map_bin)["log"],
        )

    def _resolve_paths(self, req: RunMapPostprocess.Request):
        map_dir = (req.map_dir or self._get_param_str("default_map_dir")).strip()
        map_bin = (req.map_bin or self._get_param_str("default_map_bin")).strip()
        nav_map_dir = (req.nav_map_dir or self._get_param_str("default_nav_map_dir")).strip()
        if not map_bin:
            raise ValueError("map_bin 必填（service 或节点 default_map_bin）")
        if not map_bin.endswith(".bin"):
            raise ValueError(f"map_bin 须以 .bin 结尾: {map_bin}")

        bin_path = os.path.join(map_dir, map_bin)
        basename = (req.nav_map_basename or "").strip()
        if not basename:
            stem = map_bin[: -len(".bin")]
            basename = os.path.join(nav_map_dir, stem)

        z_min = float(req.z_min)
        if abs(z_min) < 1e-6:
            z_min = self._get_param_float("default_z_min")

        yaml_path = f"{basename}.yaml"
        pgm_path = f"{basename}.pgm"
        ply_path = f"{bin_path[:-4]}.ply"
        return bin_path, ply_path, basename, yaml_path, pgm_path, z_min, map_bin

    def _wait_bin_stable(self, bin_path: str, wait_sec: float, poll_sec: float, checks: int) -> bool:
        if not os.path.isfile(bin_path):
            deadline = time.monotonic() + wait_sec
            while time.monotonic() < deadline:
                if os.path.isfile(bin_path):
                    break
                time.sleep(poll_sec)
        if not os.path.isfile(bin_path):
            return False

        deadline = time.monotonic() + wait_sec
        stable = 0
        last_size = -1
        while time.monotonic() < deadline:
            try:
                size = os.path.getsize(bin_path)
            except OSError:
                size = -1
            if size > 0 and size == last_size:
                stable += 1
                if stable >= checks:
                    return True
            else:
                stable = 0
                last_size = size
            time.sleep(poll_sec)
        return os.path.isfile(bin_path) and os.path.getsize(bin_path) > 0

    def _converter_path(self) -> str:
        from ament_index_python.packages import get_package_share_directory

        script_dir = os.path.join(get_package_share_directory("pcd2pgm"), "script")
        arch = platform.machine()
        try:
            proc = subprocess.run(
                ["dpkg", "--print-architecture"],
                capture_output=True,
                text=True,
                check=True,
                timeout=5,
            )
            arch = proc.stdout.strip() or arch
        except (FileNotFoundError, subprocess.SubprocessError):
            pass
        return os.path.join(script_dir, f"map_to_ply_{arch}")

    def _run_pipeline(self, bin_path, ply_path, basename, yaml_path, pgm_path, z_min, map_bin):
        paths = self._artifact_paths(map_bin)
        log_path = paths["log"]
        self._append_log(map_bin, f"pipeline start bin={bin_path} z_min={z_min}")

        converter = self._converter_path()
        if not (os.path.isfile(converter) and os.access(converter, os.X_OK)):
            raise FileNotFoundError(f"未找到或可执行 Odin 转换工具: {converter}")

        wait_sec = self._get_param_float("bin_stable_wait_sec")
        poll_sec = self._get_param_float("bin_stable_poll_sec")
        checks = int(self.get_parameter("bin_stable_checks").value)
        if not self._wait_bin_stable(bin_path, wait_sec, poll_sec, checks):
            raise TimeoutError(f"等待 .bin 稳定超时: {bin_path}")

        self.get_logger().info(f"bin -> ply: {bin_path}")
        with open(log_path, "a", encoding="utf-8") as logf:
            logf.write(f"\n=== {datetime.now(timezone.utc).isoformat()} map_to_ply ===\n")
            r1 = subprocess.run(
                [converter, bin_path, ply_path],
                capture_output=True,
                text=True,
            )
            logf.write(r1.stdout)
            logf.write(r1.stderr)
            if r1.returncode != 0:
                raise RuntimeError(f"map_to_ply 失败 code={r1.returncode}")

            self.get_logger().info(f"ply -> pgm/yaml: {basename}")
            logf.write(f"\n=== {datetime.now(timezone.utc).isoformat()} pcd2pgm ===\n")
            cmd = [
                "ros2",
                "launch",
                "pcd2pgm",
                "pcd2pgm.launch.py",
                f"file_path:={ply_path}",
                "flag_map_file:=true",
                f"map_file_name:={basename}",
                f"z_min:={z_min}",
                "use_sim_time:=false",
            ]
            logf.write("cmd: " + " ".join(cmd) + "\n")
            r2 = subprocess.run(cmd, capture_output=True, text=True)
            logf.write(r2.stdout)
            logf.write(r2.stderr)
            if r2.returncode != 0:
                raise RuntimeError(f"pcd2pgm 失败 code={r2.returncode}")

        if not (os.path.isfile(yaml_path) and os.path.isfile(pgm_path)):
            raise RuntimeError(f"未生成地图文件: {yaml_path} / {pgm_path}")

        self._clear_failed(map_bin)
        with open(paths["done"], "w", encoding="utf-8") as f:
            f.write(
                f"yaml: {yaml_path}\npgm: {pgm_path}\n"
                f"finished_at: {datetime.now(timezone.utc).isoformat()}\n"
                f"log_file: {log_path}\n"
            )
        self._append_log(map_bin, f"pipeline OK yaml={yaml_path}")

        manifest_path = self._get_param_str("write_manifest_path").strip()
        if manifest_path:
            stem = os.path.splitext(os.path.basename(yaml_path))[0]
            map_dir = os.path.dirname(bin_path)
            content = (
                f"site_id: {stem}\n"
                f"map_dir: {map_dir}\n"
                f"map_bin: {map_bin}\n"
                f"nav_map_dir: {os.path.dirname(yaml_path)}\n"
                f"map_yaml: {os.path.basename(yaml_path)}\n"
            )
            with open(manifest_path, "w", encoding="utf-8") as f:
                f.write(content)

    def _handle_run(self, request: RunMapPostprocess.Request, response: RunMapPostprocess.Response):
        log_map_bin = self._resolve_map_bin_for_log(request)

        with self._lock:
            if self._running:
                msg = "后处理进行中，请稍后或查看 map_postprocess/status"
                self._append_log(log_map_bin, f"REJECT: {msg}")
                response.success = False
                response.message = msg
                return response
            self._running = True

        try:
            bin_path, ply_path, basename, yaml_path, pgm_path, z_min, map_bin = (
                self._resolve_paths(request)
            )
        except ValueError as exc:
            with self._lock:
                self._running = False
            response.success = False
            response.message = str(exc)
            self._record_failure(log_map_bin, str(exc))
            return response

        if (
            not request.force
            and os.path.isfile(yaml_path)
            and os.path.isfile(pgm_path)
        ):
            with self._lock:
                self._running = False
            self._clear_failed(map_bin)
            self._append_log(map_bin, f"SKIP: 栅格已存在 {yaml_path}")
            response.success = True
            response.message = "栅格地图已存在，跳过（force:=true 可重跑）"
            response.yaml_path = yaml_path
            response.pgm_path = pgm_path
            self._publish_status(
                "succeeded",
                bin_path=bin_path,
                yaml_path=yaml_path,
                message=response.message,
                log_file=self._artifact_paths(map_bin)["log"],
            )
            return response

        self._append_log(map_bin, "service accepted, running pipeline")
        self._publish_status(
            "running",
            bin_path=bin_path,
            yaml_path=yaml_path,
            message="pipeline started",
            log_file=self._artifact_paths(map_bin)["log"],
        )
        try:
            self._run_pipeline(
                bin_path, ply_path, basename, yaml_path, pgm_path, z_min, map_bin
            )
            response.success = True
            response.message = "地图后处理完成"
            response.yaml_path = yaml_path
            response.pgm_path = pgm_path
            self._publish_status(
                "succeeded",
                bin_path=bin_path,
                yaml_path=yaml_path,
                pgm_path=pgm_path,
                message=response.message,
                log_file=self._artifact_paths(map_bin)["log"],
            )
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = str(exc)
            response.yaml_path = yaml_path
            response.pgm_path = pgm_path
            self._record_failure(map_bin, str(exc), bin_path=bin_path, yaml_path=yaml_path)
        finally:
            with self._lock:
                self._running = False

        return response


def main():
    rclpy.init()
    node = MapPostprocessNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()