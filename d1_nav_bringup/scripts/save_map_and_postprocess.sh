#!/bin/bash
# 原厂 save_map 后自动调用 map_postprocess/run；也可单独补跑后处理（见 USAGE）
set -euo pipefail

MAP_DIR="${MAP_DIR:-/home/robot/maps/odin1}"
MAP_BIN="${MAP_BIN:-}"
NAV_MAP_DIR="${NAV_MAP_DIR:-/home/robot/maps}"
Z_MIN="${Z_MIN:--0.20}"
FORCE="${FORCE:-false}"
ODIN_DRIVER_DIR="${ODIN_DRIVER_DIR:-$HOME/d1_nav_ws/src/odin_ros_driver}"
SKIP_SAVE="${SKIP_SAVE:-0}"

STATE_DIR="${NAV_MAP_DIR}/.postprocess"
SESSION_STAMP="$(date +%Y%m%d_%H%M%S)"
SESSION_LOG="${STATE_DIR}/save_${SESSION_STAMP}.log"

usage() {
  echo "Usage: $0 [save_map 参数...]"
  echo ""
  echo "环境变量:"
  echo "  MAP_DIR, MAP_BIN (必填之一: 命令行建图 launch 已传入 map_bin)"
  echo "  NAV_MAP_DIR  输出 yaml/pgm 目录，默认 /home/robot/maps"
  echo "  Z_MIN        pcd2pgm 高度阈值，默认 -0.20"
  echo "  FORCE        true 时强制重跑"
  echo "  SKIP_SAVE=1  仅调后处理 service（不执行 set_param save_map）"
  echo "  ODIN_DRIVER_DIR  odin_ros_driver 路径"
  echo ""
  echo "示例:"
  echo "  MAP_BIN=site01.bin $0"
  echo "  SKIP_SAVE=1 MAP_BIN=site01.bin FORCE=true $0"
}

log() {
  echo "$@" | tee -a "${SESSION_LOG}"
}

if [[ -z "${MAP_BIN}" ]]; then
  echo "error: 请设置 MAP_BIN（与建图 launch 的 map_bin 一致）" >&2
  usage
  exit 1
fi

mkdir -p "${STATE_DIR}"
log "=== save_map_and_postprocess MAP_BIN=${MAP_BIN} SKIP_SAVE=${SKIP_SAVE} ==="

# setup.bash 在 set -u 下可能因 AMENT_TRACE_SETUP_FILES 等未定义变量报错
source_ros_stack() {
  set +eu
  # shellcheck source=/dev/null
  [[ -f /opt/ros/humble/setup.bash ]] && source /opt/ros/humble/setup.bash
  # shellcheck source=/dev/null
  [[ -f /opt/d1_ros2/setup.bash ]] && source /opt/d1_ros2/setup.bash
  # shellcheck source=/dev/null
  [[ -f /opt/d1_ros2/namespace.sh ]] && source /opt/d1_ros2/namespace.sh
  # shellcheck source=/dev/null
  [[ -f "${HOME}/d1_nav_ws/install/setup.bash" ]] && source "${HOME}/d1_nav_ws/install/setup.bash"
  set -eu
}
source_ros_stack

if [[ "${SKIP_SAVE}" != "1" ]]; then
  if [[ ! -x "${ODIN_DRIVER_DIR}/set_param.sh" ]]; then
    log "error: 未找到 ${ODIN_DRIVER_DIR}/set_param.sh"
    exit 2
  fi
  log "[save_map_and_postprocess] Odin save_map..."
  if ! (cd "${ODIN_DRIVER_DIR}" && ./set_param.sh save_map 1 "$@" 2>&1 | tee -a "${SESSION_LOG}"); then
    log "error: set_param save_map 失败"
    exit 3
  fi
fi

SVC="/map_postprocess/run"
if [[ -n "${ROBOT_NS:-}" ]]; then
  SVC="/${ROBOT_NS}/map_postprocess/run"
fi

force_val="false"
if [[ "${FORCE}" == "true" || "${FORCE}" == "1" ]]; then
  force_val="true"
fi

log "[save_map_and_postprocess] 调用 ${SVC} ..."
SVC_OUT="$(
  ros2 service call "${SVC}" d1_nav_bringup/srv/RunMapPostprocess "{
  map_dir: '${MAP_DIR}',
  map_bin: '${MAP_BIN}',
  nav_map_dir: '${NAV_MAP_DIR}',
  nav_map_basename: '',
  z_min: ${Z_MIN},
  force: ${force_val}
}" 2>&1
)"
printf '%s\n' "${SVC_OUT}" | tee -a "${SESSION_LOG}"

if grep -qE 'success=(True|true)|success: (True|true)' <<< "${SVC_OUT}"; then
  log "[save_map_and_postprocess] service 成功"
else
  log "[save_map_and_postprocess] service 失败，见 ${MAP_BIN}.failed 与 ${MAP_BIN}.log"
  exit 4
fi

log "[save_map_and_postprocess] 验收:"
log "  cat ${STATE_DIR}/${MAP_BIN}.done"
log "  cat ${STATE_DIR}/${MAP_BIN}.failed   # 仅失败时存在"
log "  less ${STATE_DIR}/${MAP_BIN}.log"
stem="${MAP_BIN%.bin}"
log "  ls -la ${NAV_MAP_DIR}/${stem}.yaml ${NAV_MAP_DIR}/${stem}.pgm"
log "  本次会话日志: ${SESSION_LOG}"