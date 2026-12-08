# Odin 建图 · 导航/巡航 SOP（与厂商文档对齐）

厂商流程：[Odin1 建图与重定位建议调用流程](https://manifoldtechltd.github.io/wiki/odin_series/odin1/6.%20map%20and%20relocalizaiton%20api.html)

现场 SSH 逐步命令见：[docs/D1导航-03-现场建图导航巡检.md](../docs/D1导航-03-现场建图导航巡检.md)  
**逐步点什么按钮、何时停栈、如何归位** 见：[D1建图转栅格导航巡航操作指南.md](./D1建图转栅格导航巡航操作指南.md)  
Web 控制台按钮与下列 **runbook 名** 一一对应。

## 术语（产品层）

| 我们用语 | 含义 | 备注 |
|----------|------|------|
| **导航 / 巡航 / 巡检** | 同义 | 均为重定位 + Nav2 执行任务；控制台统一 **开始导航/巡航**（`start_patrol`） |
| **转栅格** | D1 扩展 | 非 Odin API；`.bin` → `.yaml`/`.pgm` 供 Nav2 |
| **停栈** | 阶段切换 | 对标「先停算法」；杀 launch + `host_sdk_sample` |

## 状态与按钮对照

| 阶段 | Odin 文档 | ROS 参数 / launch | 控制台 / runbook | 成功判据 |
|------|-----------|-------------------|------------------|----------|
| 环境 | 6.4.1 连接就绪 | `host_sdk`、USB | `env_probe` | 包/USB/SDK 分项正常 |
| 开始建图 | 6.4.3 SLAM map_mode=1 | `d1_mapping.launch.py`，`custom_map_mode: 1` | `start_mapping` | `cloud_raw` 有 Hz；`d1_mapping` 在跑 |
| 保存地图 | 6.4.4 save_map=1→0，取 bin | `set_param.sh save_map 1` | `save_map` | 输出 `SAVE_OK`；`.bin` 存在且 mtime 新；**建图可继续** |
| 结束建图 | 6.4.5 停 SLAM | 停 `d1_mapping`（现用 pkill；目标 RAW） | `stop_mapping` | 无 `d1_mapping` 进程；残留 `host_sdk` 则 `stop_stack` |
| 转栅格 | — | `map_pipeline.sh` 或后处理 | `map_pipeline` | `site.yaml` + `site.pgm` |
| 开始导航/巡航 | 6.4.7 map_mode=2 + 重定位图 | `d1_patrol.launch.py` | `start_patrol` | Nav2 lifecycle active；狗按航点动 |
| 停栈 | 6.4.8 / 6.6 切换前停算法 | 杀 mapping/patrol/nav + host_sdk | `stop_stack` | `pgrep host_sdk` 无输出 |

## 推荐顺序（与厂商一致处加粗）

1. **环境检查**
2. **开始建图** → 遥控走场
3. 可走多场、多次 **保存地图**（每次 save 不结束 SLAM）
4. 场地采集完成后：**保存地图**（若本轮尚未 save）→ **结束建图**
5. **转栅格** → 编辑/下发 **地图/航点**
6. **停栈**（若上一步仍有 Odin 进程）→ **开始导航/巡航**

## 与厂商差异（已知，文档化）

| 项 | 厂商 | 我们 |
|----|------|------|
| 连接 | 单会话内切参 | 按阶段 **重启 launch**（满足 6.6） |
| 停建图 | `LIDAR_MODE_RAW` | `stop_mapping` + 必要时 `stop_stack` |
| save 后处理 | 仅 `.bin` | 可选 `save_map_and_postprocess.sh`（控制台「转栅格」或脚本） |

## runbook API 名（控制台 POST body `name`）

`env_probe` | `stop_stack` | `start_mapping` | `save_map` | `stop_mapping` | `map_pipeline` | `start_patrol` | `patrol_log`

（`start_nav` 仅 API 保留：无航点、RViz 单点调试；**产品上不单独暴露**。`end_mapping_save` 已废弃，请用 `save_map` + `stop_mapping`。）