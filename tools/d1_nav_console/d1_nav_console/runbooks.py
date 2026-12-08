"""预置远程命令（与现场手册 §0 一致）。"""

from d1_nav_console.map_status import MAP_PIPELINE_STATUS

# 切换建图/单点/多点前，清掉 d1_nav 启动的全部子进程。
# 只杀 ros2 launch 会留下 C++/Python 孤儿，造成 planner get_state 冲突、
# tf_refresh/pose_cache 双实例和 Odin LIBUSB_ERROR_BUSY（2026-11-24 现场）。
# 不匹配 /opt/d1_ros2 的 ros2_control、底盘 robot_state_publisher，不动本体。
KILL_NAV_PROCESSES = r"""
pkill -9 -f '[d]1_mapping.launch.py' 2>/dev/null || true
pkill -9 -f '[d]1_patrol.launch.py' 2>/dev/null || true
pkill -9 -f '[d]1_nav.launch.py' 2>/dev/null || true
pkill -9 -f '[p]atrol_navigate' 2>/dev/null || true
pkill -9 -f '[s]dk_command_node' 2>/dev/null || true
pkill -9 -f '[o]din1_state_publisher' 2>/dev/null || true
pkill -9 -f '[p]ointcloud_filter' 2>/dev/null || true
# 路线 A scan360:sliding_map 不由 ros2 launch 可靠回收,多次起停会残留多实例(2026-12-07 现场)
pkill -9 -f '[s]liding_map' 2>/dev/null || true
pkill -9 -f '[t]f_refresh' 2>/dev/null || true
pkill -9 -f '[p]ose_cache' 2>/dev/null || true
pkill -9 -f '[s]tatic_base_to_base_link' 2>/dev/null || true
# Odin 文档建议先停算法再停流(6.4.5/6.4.8)；先 TERM，兜底再 KILL，减少 USB BUSY。
pkill -f '[h]ost_sdk_sample' 2>/dev/null || true
sleep 1
pkill -9 -f '[h]ost_sdk_sample' 2>/dev/null || true
pkill -9 -f '[b]t_navigator' 2>/dev/null || true
pkill -9 -f '[c]ontroller_server' 2>/dev/null || true
pkill -9 -f '[p]lanner_server' 2>/dev/null || true
pkill -9 -f '[b]ehavior_server' 2>/dev/null || true
pkill -9 -f '[s]moother_server' 2>/dev/null || true
pkill -9 -f '[v]elocity_smoother' 2>/dev/null || true
pkill -9 -f '[c]ollision_monitor' 2>/dev/null || true
pkill -9 -f '[m]ap_server' 2>/dev/null || true
pkill -9 -f '[w]aypoint_follower' 2>/dev/null || true
pkill -9 -f '[l]ifecycle_manager' 2>/dev/null || true
pkill -9 -f '[m]ap_postprocess' 2>/dev/null || true
pkill -9 -f '[r]viz2' 2>/dev/null || true
sleep 3
"""

# 在狗上 bash -lc 执行
ENV_PROBE = r"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env: ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1)。
# 2026-11-21 现场踩坑:导航栈若用默认 domain 0,底盘收不到 command/user_command,狗不会动。
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
echo "=== pkg ==="
ros2 pkg prefix d1_nav_bringup
echo "=== usb ==="
lsusb | grep -i 2207 || true
echo "=== host_sdk ==="
pgrep -af host_sdk_sample || echo none
"""

# 停栈前记录当前位姿为下次出发点：狗停在哪，下次从哪出发。
# 只要求"曾经有定位"：TF 短暂抖动时 pose_cache 保留最后已知坐标(2026-11-25 现场 NO_POSE 修复)，
# 超过 30s 未更新仅告警仍记录——狗停在原地，旧坐标依然有效。
RECORD_HOME_NOW = r"""
if test -f /tmp/d1_pose.txt; then
  /usr/bin/python3 - "${MAP_STEM:-site01}" <<'PYEOF'
import os, sys, time, math
import yaml
stem = sys.argv[1]
pose_path = '/tmp/d1_pose.txt'
lines = open(pose_path).read().splitlines()
x = y = None
yaw = 0.0
for ln in lines:
    if ln.startswith('- Translation:'):
        vals = [float(v) for v in ln.split('[')[1].rstrip(']').split(',')]
        x, y = vals[0], vals[1]
    if 'RPY (degree)' in ln:
        deg = float(ln.split('[')[1].rstrip(']').split(',')[2])
        yaw = math.radians(deg)
if x is None:
    print('NO_POSE_PARSE: 坐标文件无法解析，未更新出发点')
    raise SystemExit(0)
age = time.time() - os.stat(pose_path).st_mtime
if age > 30:
    print(f'WARNING_STALE_POSE: 坐标已 {age:.0f}s 未更新，按"狗停在原地"使用最后已知位置')
bin_path = '/home/robot/maps/odin1/' + os.environ.get('MAP_BIN', stem + '.bin')
try:
    st = os.stat(bin_path)
    size, mtime = st.st_size, st.st_mtime
except OSError:
    size, mtime = -1, 0.0
data = {
    'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4),
    'pose_age': round(age, 1),
    'bin_path': bin_path, 'bin_size': size, 'bin_mtime': mtime,
    'recorded_at': time.time(),
}
p = f'/home/robot/maps/home_{stem}.yaml'
yaml.safe_dump(data, open(p + '.tmp', 'w', encoding='utf-8'), allow_unicode=True, sort_keys=False)
os.replace(p + '.tmp', p)
print(f'RECORDED_HOME x={x:.3f} y={y:.3f} yaw={yaw:.3f} pose_age={age:.0f}s')
PYEOF
else
  echo "NO_POSE: 从未有定位记录，未更新出发点"
fi
"""

STOP_STACK = RECORD_HOME_NOW + KILL_NAV_PROCESSES + r"""
echo "=== stop stack begin ==="
pkill -f 'd1_mapping.launch.py' 2>/dev/null || true
# host_sdk_sample 对 SIGTERM 不敏感会变孤儿进程;不杀会与新阶段实例抢同一 Odin 设备
# (2026-11-21 现场踩坑:结束建图后直接开始巡航出现双实例风险)
pkill -f 'host_sdk_sample' 2>/dev/null || true
pkill -f 'd1_patrol.launch.py' 2>/dev/null || true
pkill -f 'd1_nav.launch.py' 2>/dev/null || true
pkill -f 'host_sdk_sample' 2>/dev/null || true
sleep 2
echo "=== remaining (empty is good) ==="
pgrep -af 'd1_mapping.launch|d1_patrol.launch|d1_nav.launch|host_sdk_sample|sliding_map' || echo stopped
"""

START_MAPPING = KILL_NAV_PROCESSES + r"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env),否则底盘收不到指令、狗不会动
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
nohup taskset -c 0,1,2,4,5 ros2 launch d1_nav_bringup d1_mapping.launch.py \
  map_bin:=${MAP_BIN:-site01.bin} \
  map_dir:=/home/robot/maps/odin1 \
  show_rviz:=false \
  > /tmp/d1_console_mapping.log 2>&1 &
echo mapping_pid=$!
"""

# Odin 6.4.4：save_map=1（set_param 内轮询 1→0）+ 拉取 .bin；不停止建图
SAVE_MAP = r"""
echo "=== save_map Odin 6.4.4（保存后可继续建图）==="
BIN=/home/robot/maps/odin1/${MAP_BIN:-site01.bin}
# 2026-11-30 事故防护：重复保存会先截断已有 bin 再重传，传输中被结束建图
# 打断时新旧图同归于尽（现场 467MB 完整新图被 120s 自动保存二次保存截断至 75MiB）。
# ① 距上次保存 <180s 直接跳过（>自动保存周期 120s，防手动保存后自动保存重入，
#    也防误双击）；② 保存前把旧 bin 备份为 .bak-时间戳，覆盖失败可回滚旧图。
if test -f "$BIN"; then
  AGE=$(( $(date +%s) - $(stat -c%Y "$BIN") ))
  if [ "$AGE" -lt 180 ]; then
    echo "SAVE_SKIPPED: $BIN 刚保存过（${AGE}s 前），跳过本次重复保存"
    exit 0
  fi
  BAK="${BIN}.bak-$(date +%Y%m%d-%H%M%S)"
  cp "$BIN" "$BAK" && echo "BACKUP_OK: $BAK ($(stat -c%s "$BIN") bytes)"
fi
source /opt/ros/humble/setup.bash
cd ~/d1_nav_ws/src/odin_ros_driver
if ! ./set_param.sh save_map 1; then
  echo "SAVE_FAILED: set_param save_map 失败"
  exit 3
fi
# set_param 轮询到 1→0 只代表设备端序列化完成，bin 经 SDK 传回 host 还有几十秒延迟；
# 立即 test -f 会误报 SAVE_FAILED（2026-11-21 现场踩坑：从零首次保存时文件尚未落盘）。
# 改为轮询等待文件出现且大小稳定。上限 300s，与 map_postprocess 节点
# bin_stable_wait_sec=300 对齐（2026-11-30 统一阈值）。
SAVED=0
for i in $(seq 1 75); do
  if test -f "$BIN"; then
    S1=$(stat -c%s "$BIN" 2>/dev/null || echo 0)
    sleep 2
    S2=$(stat -c%s "$BIN" 2>/dev/null || echo 0)
    if [ "$S2" -gt 0 ] && [ "$S1" = "$S2" ]; then
      echo "SAVE_OK: $BIN (${S2} bytes)"
      ls -lah "$BIN"
      SAVED=1
      break
    fi
  fi
  sleep 2
done
if [ "$SAVED" != "1" ]; then
  echo "SAVE_FAILED: 300s 内未见到稳定落盘的 $BIN（检查建图会话与 SDK 传输日志）"
  exit 4
fi
echo "建图 launch 仍在运行，可继续走场；结束阶段请单独点「结束建图」。"
"""

# Odin 6.4.5：结束 SLAM 阶段（现场用停 launch；完整停 Odin 用 stop_stack）
STOP_MAPPING = r"""
echo "=== stop_mapping（结束建图 SLAM，未执行 save）==="
# Odin 文档 6.4.4：保存完成前停止会丢失本次建图数据，必须先有 bin 产物。
BIN=/home/robot/maps/odin1/${MAP_BIN:-site01.bin}
if ! test -f "$BIN"; then
  echo "STOP_BLOCKED: 尚未保存地图（$BIN 不存在），请先点「保存地图」"
  exit 2
fi
# 2026-11-30 事故防护：仅 test -f 防不住"传输中"——驱动打开文件即创建路径，
# 此时结束建图杀掉 host_sdk_sample 会截断传输(现场 467MB 截断至 75MiB)。
# 杀进程前要求文件大小连续稳定 ~9s，仍在增长则阻断。
S1=$(stat -c%s "$BIN"); sleep 3; S2=$(stat -c%s "$BIN"); sleep 3; S3=$(stat -c%s "$BIN")
if [ "$S1" != "$S2" ] || [ "$S2" != "$S3" ]; then
  echo "STOP_BLOCKED: $BIN 仍在传输中（size $S1 → $S2 → $S3），请等待保存完成后再结束建图"
  exit 2
fi
if [ $(( $(date +%s) - $(stat -c%Y "$BIN") )) -gt 300 ]; then
  echo "WARNING: 地图文件已超过 5 分钟未更新，确认要继续结束建图？"
fi
pkill -f 'd1_mapping.launch.py' 2>/dev/null || true
# host_sdk_sample 对 SIGTERM 不敏感会变孤儿进程;不杀会与新阶段实例抢同一 Odin 设备
# (2026-11-21 现场踩坑:结束建图后直接开始巡航出现双实例风险)
pkill -f 'host_sdk_sample' 2>/dev/null || true
sleep 2
echo "=== remaining mapping (empty is good) ==="
pgrep -af 'd1_mapping.launch' || echo mapping_stopped
# 末条 pgrep 找不到进程会返回 1，被控制台误报成 runbook 失败（2026-11-30 现场）；
# 统一以显式 echo 收尾，保证 exit 0。
pgrep -af host_sdk_sample && echo "提示: 若仍有 host_sdk，请点「停栈」对标 RAW/单实例 Odin" || true
echo "=== stop_mapping done ==="
"""

# 兼容旧控制台；请改用 save_map + stop_mapping
END_MAPPING_SAVE = r"""
echo "DEPRECATED: 请使用 save_map 与 stop_mapping 分步操作"
source /opt/ros/humble/setup.bash
cd ~/d1_nav_ws/src/odin_ros_driver
./set_param.sh save_map 1
BIN=/home/robot/maps/odin1/${MAP_BIN:-site01.bin}
test -f "$BIN" || { echo "SAVE_FAILED: missing $BIN"; exit 3; }
echo "SAVE_OK: $BIN"
ls -lah "$BIN"
pkill -f 'd1_mapping.launch.py' 2>/dev/null || true
# host_sdk_sample 对 SIGTERM 不敏感会变孤儿进程;不杀会与新阶段实例抢同一 Odin 设备
# (2026-11-21 现场踩坑:结束建图后直接开始巡航出现双实例风险)
pkill -f 'host_sdk_sample' 2>/dev/null || true
sleep 2
pgrep -af 'd1_mapping.launch' || echo mapping_stopped
"""

MAP_PIPELINE = r"""
source /opt/ros/humble/setup.bash
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env),否则底盘收不到指令、狗不会动
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
sed -i 's/\r$//' ~/d1_nav_ws/src/d1_nav/pcd2pgm/script/map_pipeline.sh 2>/dev/null || true
chmod +x ~/d1_nav_ws/install/pcd2pgm/share/pcd2pgm/script/map_to_ply_arm64 2>/dev/null || true
MAP_STEM=${MAP_STEM:-site01}
# 2026-11-30 事故防护：map_to_ply 对截断 bin 只打 stderr 不保证非零退出，
# 原 runbook 末尾 ls 恒成功导致控制台把失败报成 ok。失败必须显式传播。
bash ~/d1_nav_ws/src/d1_nav/pcd2pgm/script/map_pipeline.sh \
  /home/robot/maps/odin1/${MAP_BIN:-site01.bin} \
  /home/robot/maps/${MAP_STEM} \
  || { echo "MAP_PIPELINE_FAILED: 转栅格失败（上方 stderr 有细节，常见 bin 截断）"; exit 9; }
ls -lah /home/robot/maps/${MAP_STEM}.yaml /home/robot/maps/${MAP_STEM}.pgm
"""

START_PATROL = r"""
ASSEMBLY_MODE=${ASSEMBLY_MODE:-}
case "$ASSEMBLY_MODE" in
  split|combined) ;;
  *) echo "PREFLIGHT_FAILED: ASSEMBLY_MODE is required; select split or combined to match the physical D1 body (got: $ASSEMBLY_MODE)"; exit 2 ;;
esac
echo "机体构型: $ASSEMBLY_MODE"
""" + KILL_NAV_PROCESSES + r"""
# 导航/巡航（巡检）：重定位 map_mode=2 + Nav2 + 航点；与建图互斥，先停旧栈
pkill -f 'd1_mapping.launch.py' 2>/dev/null || true
# host_sdk_sample 对 SIGTERM 不敏感会变孤儿进程;不杀会与新阶段实例抢同一 Odin 设备
# (2026-11-21 现场踩坑:结束建图后直接开始巡航出现双实例风险)
pkill -f 'host_sdk_sample' 2>/dev/null || true
pkill -f 'd1_patrol.launch.py' 2>/dev/null || true
pkill -f 'd1_nav.launch.py' 2>/dev/null || true
sleep 3
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env: ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1)。
# 2026-11-21 现场踩坑:导航栈默认 domain 0,底盘收不到 command/user_command,狗不会动。
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
# D1 官方手册：SDK Mode 开启后遥控器停止发送 command，由 ROS 程序控制 FSM/速度。
SDK_MODE=$(timeout 10 ros2 param get /${ROBOT_NS}/teleop_command use_sdk 2>/dev/null || true)
echo "$SDK_MODE" | grep -q 'Boolean value is: True' || {
  echo "开启 SDK Mode：自主巡航接管状态机/速度，普通遥控 command 退出"
  timeout 10 ros2 param set /${ROBOT_NS}/teleop_command use_sdk true || {
    echo "PREFLIGHT_FAILED: 无法开启 SDK Mode"
    exit 2
  }
}
MAP_STEM=${MAP_STEM:-site01}
WP=${WAYPOINTS_FILE:-/home/robot/maps/patrol_${MAP_STEM}.yaml}
test -f "$WP" || { echo "MISSING waypoints: $WP"; exit 2; }
test -f "/home/robot/maps/${MAP_STEM}.yaml" || { echo "MISSING nav map yaml"; exit 2; }
# 全新起巡前清理上次遗留进度，防止在定位稳定窗口内误点“继续巡航”读到旧索引
rm -f /tmp/d1_patrol_progress.yaml /tmp/d1_patrol_progress.yaml.tmp 2>/dev/null || true
nohup taskset -c 0,1,2,4,5 ros2 launch d1_nav_bringup d1_patrol.launch.py \
  map_bin:=${MAP_BIN:-site01.bin} \
  map_yaml:=${MAP_STEM}.yaml \
  map_dir:=/home/robot/maps/odin1 \
  nav_map_dir:=/home/robot/maps \
  waypoints_file:=${WP} \
  assembly_mode:=${ASSEMBLY_MODE} \
  patrol_start_delay:=${PATROL_DELAY:-45.0} \
  show_rviz:=false \
  use_scan360:=true \
  > /tmp/d1_console_patrol.log 2>&1 &
echo patrol_pid=$! waypoints=${WP}
echo "提示: Nav2+重定位约 60~120s 就绪后 patrol 节点才发航点；请看下方 log"
sleep 8
echo "=== /tmp/d1_console_patrol.log (tail) ==="
tail -30 /tmp/d1_console_patrol.log 2>/dev/null || echo no_log_yet
"""

CONTINUE_PATROL = r"""
# 继续巡航：保持 d1_patrol 栈，取消卡住目标后仅重启 patrol_navigate 节点
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
MAP_STEM=${MAP_STEM:-site01}
WP=${WAYPOINTS_FILE:-/home/robot/maps/patrol_${MAP_STEM}.yaml}

pgrep -af '[d]1_patrol.launch.py' >/dev/null || {
  echo "CONTINUE_FAILED: 请先点「开始导航/巡航」，并等 Nav2 激活"
  exit 3
}
test -f "$WP" || { echo "CONTINUE_FAILED: 缺少航点 $WP"; exit 3; }

POSE_AGE=$(( $(date +%s) - $(stat -c%Y /tmp/d1_pose.txt 2>/dev/null || echo 0) ))
if [ "$POSE_AGE" -gt 10 ]; then
  echo "CONTINUE_FAILED: 位姿过期 ${POSE_AGE}s（>10s），请先停栈重定位"
  exit 3
fi

ACT=navigate_through_poses
if [ -n "$ROBOT_NS" ]; then ACT="/${ROBOT_NS}/navigate_through_poses"; fi
timeout 12 ros2 action list 2>/dev/null | grep -q navigate_through_poses || {
  echo "CONTINUE_FAILED: Nav2 action 不可用，请稍候或重新起栈"
  exit 3
}

cancel_action() {
  local base="$1"
  timeout 6 ros2 service call "${base}/_action/cancel_goal" action_msgs/srv/CancelGoal "{}" 2>/dev/null || true
}
if [ -n "$ROBOT_NS" ]; then
  cancel_action "/${ROBOT_NS}/navigate_through_poses"
  cancel_action "/${ROBOT_NS}/navigate_to_pose"
  cancel_action "/${ROBOT_NS}/follow_path"
fi
pkill -INT -f '[p]atrol_navigate' 2>/dev/null || true
for _ in 1 2 3 4 5; do
  pgrep -f '[p]atrol_navigate' >/dev/null 2>&1 || break
  sleep 0.5
done
pkill -9 -f '[p]atrol_navigate' 2>/dev/null || true
sleep 0.5

SDK_MODE=$(timeout 10 ros2 param get /${ROBOT_NS}/teleop_command use_sdk 2>/dev/null || true)
echo "$SDK_MODE" | grep -q 'Boolean value is: True' || {
  echo "开启 SDK Mode：继续巡航接管状态机/速度"
  timeout 10 ros2 param set /${ROBOT_NS}/teleop_command use_sdk true || {
    echo "CONTINUE_FAILED: 无法开启 SDK Mode"
    exit 3
  }
}

echo "=== 继续巡航：重启 patrol_navigate（续点 + 跳过定位门禁）==="
nohup ros2 run d1_nav_bringup patrol_navigate --ros-args \
  -p waypoints_file:="${WP}" \
  -p skip_localization_gate:=true \
  -p resume_from_pose:=true \
  >>/tmp/d1_console_patrol.log 2>&1 &
CPID=$!
echo "continue_patrol_pid=$CPID waypoints=${WP}"
sleep 2
tail -25 /tmp/d1_console_patrol.log 2>/dev/null || echo no_log_yet
if ! kill -0 "$CPID" 2>/dev/null; then
  wait "$CPID"
  RC=$?
  if [ "$RC" -ne 0 ]; then
    echo "CONTINUE_FAILED: patrol_navigate 启动后立即退出 (exit=$RC，若为 exit=5 说明所有航点已完成)"
    exit "$RC"
  fi
fi
"""

PATROL_LOG = r"""
echo "=== patrol log ==="
tail -60 /tmp/d1_console_patrol.log 2>/dev/null || echo no_patrol_log
echo "=== nav log ==="
tail -40 /tmp/d1_console_nav.log 2>/dev/null || echo no_nav_log
pgrep -af 'patrol_navigate|d1_patrol|d1_nav.launch|d1_mapping' || echo no_proc
"""

# 恢复遥控：先停自主导航栈，再关闭 SDK Mode，避免两套指令源同时存在。
REMOTE_CONTROL = STOP_STACK + r"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 param set /${ROBOT_NS}/teleop_command use_sdk false
ros2 param get /${ROBOT_NS}/teleop_command use_sdk
echo "已恢复遥控器控制，自主导航栈已停止"
"""

# 建图过程：一帧 SLAM 点云俯视 PGM
MAPPING_PREVIEW = r"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env),否则底盘收不到指令、狗不会动
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
SCRIPT="${HOME}/d1_nav_ws/install/d1_nav_bringup/lib/d1_nav_bringup/mapping_live_preview"
if ! test -x "${SCRIPT}"; then
  SCRIPT="${HOME}/d1_nav_ws/src/d1_nav/d1_nav_bringup/scripts/mapping_live_preview.py"
fi
if ! test -f "${SCRIPT}"; then
  echo "MISSING mapping_live_preview"
  exit 2
fi
timeout 20 python3 "${SCRIPT}" -o /tmp/d1_mapping_preview.pgm
ls -lah /tmp/d1_mapping_preview.pgm
"""

MAPPING_STATUS = r"""
MAP_BIN=${MAP_BIN:-site01.bin}
BIN="/home/robot/maps/odin1/${MAP_BIN}"
echo "=== mapping_status ==="
if test -f "$BIN"; then
  ls -lah "$BIN"
  stat -c 'BIN_BYTES=%s BIN_MTIME=%Y' "$BIN" 2>/dev/null || stat -f 'BIN_BYTES=%z BIN_MTIME=%m' "$BIN"
else
  echo "BIN_BYTES=0 BIN_MISSING=1"
fi
if pgrep -af 'd1_mapping.launch.py' >/dev/null; then
  echo "MAPPING_RUNNING=1"
  pgrep -af 'd1_mapping.launch.py'
else
  echo "MAPPING_RUNNING=0"
fi
"""

# 供控制台地图叠加狗位置（解析 stdout 里 tf2_echo 文本）
ROBOT_POSE = r"""
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source ~/d1_nav_ws/install/setup.bash
# 与底盘栈 DDS 世界一致(/opt/d1_ros2/ros2.env),否则查不到底盘域内的 TF
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
# 优先读常驻 pose_cache 的缓存文件，避免每次 tf2_echo 启动数秒导致地图狗位丢失。
F=/tmp/d1_pose.txt
if test -f "$F" && [ $(( $(date +%s) - $(stat -c%Y "$F") )) -lt 5 ]; then
  cat "$F"
else
  timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>&1 || true
fi
"""

# 盛世物联 MSM-TPCVF（Type-C/CP210x → ttyUSB）；脚本随 d1_robot_agent 部署
GAS_READ = r"""
set -e
SCRIPT="${GAS_SCRIPT:-$HOME/d1_nav_ws/d1_robot_agent/scripts/read_msm_tpcvf.py}"
ALT="${HOME}/d1_nav_ws/tools/d1_robot_agent/scripts/read_msm_tpcvf.py"
if test -f "$SCRIPT"; then
  PY="$SCRIPT"
elif test -f "$ALT"; then
  PY="$ALT"
else
  echo "GAS_JSON={\"ok\":false,\"error\":\"script_missing\",\"hint\":\"scp tools/d1_robot_agent to ~/d1_nav_ws/\"}"
  exit 0
fi
if test -x "$HOME/d1_nav_ws/d1_robot_agent/.venv/bin/python3"; then
  exec "$HOME/d1_nav_ws/d1_robot_agent/.venv/bin/python3" "$PY"
fi
exec python3 "$PY"
"""
