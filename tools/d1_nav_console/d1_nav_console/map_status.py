"""真机地图流水线探针（建图 bin → 后处理 → Nav2 栅格）。"""
from __future__ import annotations

import re
from typing import Any

# 在狗上 bash -lc；输出 STEP 行供解析
MAP_PIPELINE_STATUS = r"""
MAP_STEM=${MAP_STEM:-site01}
MAP_BIN=${MAP_BIN:-site01.bin}
emit() {
  local id="$1" state="$2" path="$3" extra="$4"
  echo "STEP ${id} ${state} path=${path} ${extra}"
}
if [ -f "/home/robot/maps/odin1/$MAP_BIN" ]; then
  sz=$(stat -c%s "/home/robot/maps/odin1/$MAP_BIN" 2>/dev/null || echo 0)
  emit odin_bin OK "/home/robot/maps/odin1/$MAP_BIN" "size=${sz}"
else
  emit odin_bin MISSING "/home/robot/maps/odin1/$MAP_BIN" ""
fi
if [ -f "/home/robot/maps/.postprocess/${MAP_BIN}.done" ]; then
  emit save_postprocess OK "/home/robot/maps/.postprocess/${MAP_BIN}.done" ""
elif [ -f "/home/robot/maps/.postprocess/${MAP_BIN}.failed" ]; then
  err=$(head -1 "/home/robot/maps/.postprocess/${MAP_BIN}.failed" 2>/dev/null | tr -d '\r')
  emit save_postprocess FAIL "/home/robot/maps/.postprocess/${MAP_BIN}.failed" "detail=${err}"
else
  emit save_postprocess MISSING "/home/robot/maps/.postprocess/${MAP_BIN}.done" "hint=未 Save 或未跑后处理"
fi
if [ -f "/home/robot/maps/${MAP_STEM}.yaml" ]; then
  sz=$(stat -c%s "/home/robot/maps/${MAP_STEM}.yaml" 2>/dev/null || echo 0)
  emit nav_yaml OK "/home/robot/maps/${MAP_STEM}.yaml" "size=${sz}"
else
  emit nav_yaml MISSING "/home/robot/maps/${MAP_STEM}.yaml" "hint=请点转栅格 map_pipeline"
fi
if [ -f "/home/robot/maps/${MAP_STEM}.pgm" ]; then
  sz=$(stat -c%s "/home/robot/maps/${MAP_STEM}.pgm" 2>/dev/null || echo 0)
  emit nav_pgm OK "/home/robot/maps/${MAP_STEM}.pgm" "size=${sz}"
else
  emit nav_pgm MISSING "/home/robot/maps/${MAP_STEM}.pgm" ""
fi
if [ -f "/home/robot/maps/patrol_${MAP_STEM}.yaml" ]; then
  emit patrol_wp OK "/home/robot/maps/patrol_${MAP_STEM}.yaml" ""
else
  emit patrol_wp MISSING "/home/robot/maps/patrol_${MAP_STEM}.yaml" "hint=可下发航点后生成"
fi
echo "--- processes ---"
pgrep -af 'ros2 launch d1_nav_bringup d1_mapping' && echo "STEP mapping RUN path= d1_mapping.launch" || true
pgrep -af 'map_postprocess' && echo "STEP postprocess_proc RUN path= map_postprocess" || true
pgrep -af 'ros2 launch d1_nav_bringup d1_patrol' && echo "STEP patrol RUN path= d1_patrol" || true
pgrep -af 'ros2 launch d1_nav_bringup d1_nav' && echo "STEP nav RUN path= d1_nav" || true
"""

_STEP = re.compile(
    r"^STEP\s+(\w+)\s+(OK|MISSING|FAIL|RUN)\s+path=(\S*)\s*(.*)$"
)

# 展示名
STEP_LABELS: dict[str, str] = {
    "odin_bin": "1. Odin 建图产物 (.bin)",
    "save_postprocess": "2. Save / 后处理标记",
    "nav_yaml": "3. Nav2 栅格 (.yaml)",
    "nav_pgm": "4. Nav2 栅格 (.pgm)",
    "patrol_wp": "5. 狗上巡检航点 (可选)",
    "mapping": "进程: 建图中",
    "postprocess_proc": "进程: 后处理",
    "patrol": "进程: 巡检",
    "nav": "进程: 导航",
}


def parse_pipeline_output(text: str) -> list[dict[str, Any]]:
    steps: list[dict[str, Any]] = []
    for raw_line in text.splitlines():
        # Agent 的 run_output 行带 "[stdout] "/"[stderr] " 前缀
        line = re.sub(r"^\[(?:stdout|stderr)\]\s?", "", raw_line.strip())
        m = _STEP.match(line)
        if not m:
            continue
        sid, state, path, extra = m.groups()
        hint = ""
        detail = ""
        for part in extra.split():
            if part.startswith("hint="):
                hint = part[5:]
            elif part.startswith("detail="):
                detail = part[7:]
            elif part.startswith("size="):
                detail = f"{part[5:]} bytes"
        steps.append(
            {
                "id": sid,
                "label": STEP_LABELS.get(sid, sid),
                "state": state,
                "path": path,
                "hint": hint,
                "detail": detail,
            }
        )
    return steps


def format_pipeline_report(
    robot_steps: list[dict[str, Any]],
    cache: dict[str, Any] | None = None,
) -> str:
    lines = ["【狗上地图流水线】"]
    for s in robot_steps:
        mark = {"OK": "✓", "RUN": "…", "MISSING": "✗", "FAIL": "!"}.get(s["state"], "?")
        extra = s.get("detail") or s.get("hint") or ""
        lines.append(f"  {mark} {s['label']}: {s['state']}" + (f" ({extra})" if extra else ""))
    if cache:
        lines.append("【管理端缓存】")
        for k, v in cache.items():
            lines.append(f"  · {k}: {v}")
    return "\n".join(lines)