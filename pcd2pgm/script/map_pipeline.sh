#!/bin/bash
# Odin .bin -> .ply -> Nav2 栅格地图（yaml+pgm）
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "${script_dir}/../.." && pwd)"

usage() {
  echo "Usage: $0 <path/to/map.bin> [output_basename_without_ext]"
  echo "Example: $0 /home/robot/maps/odin1/site01.bin /home/robot/maps/site01"
  echo ""
  echo "需要同目录下存在 map_to_ply_\$(dpkg --print-architecture)（Odin 交付工具）。"
}

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

bin_path="$1"
if [[ "${bin_path}" != *.bin ]]; then
  echo "error: 输入须为 .bin 文件: ${bin_path}" >&2
  exit 2
fi
if [[ ! -f "${bin_path}" ]]; then
  echo "error: 文件不存在: ${bin_path}" >&2
  exit 3
fi

if [[ $# -ge 2 ]]; then
  map_out_base="$2"
else
  map_out_base="${bin_path%.bin}"
fi

ply_path="${bin_path%.bin}.ply"
arch="$(dpkg --print-architecture)"
converter="${script_dir}/map_to_ply_${arch}"

# Odin 交付工具常只在 colcon install 目录，不在 git 源码树
install_script_dir="${HOME}/d1_nav_ws/install/pcd2pgm/share/pcd2pgm/script"
if [[ ! -f "${converter}" && -f "${install_script_dir}/map_to_ply_${arch}" ]]; then
  converter="${install_script_dir}/map_to_ply_${arch}"
fi
if [[ -f "${converter}" && ! -x "${converter}" ]]; then
  chmod +x "${converter}" 2>/dev/null || true
fi

if [[ ! -x "${converter}" ]]; then
  echo "error: 未找到可执行文件 map_to_ply_${arch}" >&2
  echo "  tried: ${script_dir} 与 ${install_script_dir}" >&2
  echo "请将 Odin map_to_ply 工具放到 pcd2pgm/script/ 或先单独运行 convert_map.sh" >&2
  exit 4
fi

echo "[map_pipeline] bin -> ply"
# 2026-11-30 事故防护：先删旧 ply，转换失败时不允许 pcd2pgm 复用上一次的
# 陈旧 ply 产出"旧图"；converter 对截断 bin 可能只打 stderr 且返回 0，
# 必须显式验证 ply 已重新生成。
rm -f "${ply_path}"
"${converter}" "${bin_path}" "${ply_path}"
if [[ ! -f "${ply_path}" ]]; then
  echo "error: 转换失败，未生成 ${ply_path}（bin 可能截断，见上方 stderr）" >&2
  exit 5
fi

set +eu
if [[ -f "${repo_root}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${repo_root}/install/setup.bash"
elif [[ -f "${HOME}/d1_nav_ws/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${HOME}/d1_nav_ws/install/setup.bash"
fi
set -eu

echo "[map_pipeline] ply -> pgm/yaml"
ros2 launch pcd2pgm pcd2pgm.launch.py \
  file_path:="${ply_path}" \
  flag_map_file:=true \
  map_file_name:="${map_out_base}"

echo "[map_pipeline] done: ${map_out_base}.yaml / .pgm"
echo "导航示例:"
echo "  manifest 字段 map_yaml: $(basename "${map_out_base}.yaml")"