# d1_nav_console（管理服务器）

路径 **B**：浏览器访问本服务；机器狗 **Agent 主动连接** `WSS /ws/agent`。

## 安装（管理服务器）

```bash
cd tools/d1_nav_console
python -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt
cp config/robots.example.yaml config/robots.yaml
cp config/server.example.yaml config/server.yaml
cp config/cameras.example.yaml config/cameras.yaml
# 编辑 robots.yaml：每台狗 id + token；server.yaml：admin_password
# cameras.yaml：鲁邦通 LAN 上球机 IP/口令（需本机安装 ffmpeg）
python -m d1_nav_console.main
```

浏览器：`http://<服务器IP>:8090/`（先登录）

本地数据目录：`data/`（地图缓存、航点、出发点等，已 gitignore，勿提交）

地图库目录：`data/maps/{robot_id}/registry.json`。它是控制台端地图列表（名称、bin/栅格/航点/出发点、缓存标记、当前选用地图）；狗上文件才是事实来源，点“同步狗端”或建图/转栅格/回传/启停巡航后自动合并。删图会先删狗上整套文件，成功后才删该 JSON 条目与缓存。

新建图统一命名：`<robot_id>_<YYYYMMDD>_<NN>`（如 `d1_site01_20261204_01`）。卡片“＋ 新图名”自动填入下一序号；开始建图时若当前名字非规范或已存在，会弹窗建议规范名并允许修改，选已存在名字需二次确认覆盖。

## 公网 / HTTPS

- 用 **Caddy / nginx** 终结 TLS，反代到 `127.0.0.1:8090`。
- 狗上 Agent 在 `~/d1_nav_ws/d1_robot_agent/agent.yaml` 配置 `console_wss: wss://你的域名/ws/agent`

## API 摘要

| 方法 | 路径 |
|------|------|
| POST | `/api/auth/login` |
| GET | `/api/console/info`（Agent 应收听的 `agent_wss`） |
| GET | `/api/robots`（需 Bearer） |
| POST | `/api/robots/{id}/reconnect`（SSH 部署/重启狗上 Agent，`{"mode":"deploy"\|"restart"}`） |
| POST | `/api/robots/{id}/runbook` |
| GET | `/api/robots/{id}/maps`（控制台地图目录 registry.json，不触发 Agent） |
| POST | `/api/robots/{id}/maps/sync`（扫描狗上地图资产并合并进 registry） |
| PUT | `/api/robots/{id}/maps/active`（`{"site":"site01"}` 记录当前选用地图） |
| DELETE | `/api/robots/{id}/maps/{site}?confirm=1`（硬删狗上整套地图 + 控制台 registry/缓存；`dry_run=1` 只列清单） |
| GET | `/api/robots/{id}/maps/{site}/pipeline`（狗上 bin/yaml/pgm 流水线状态） |
| POST | `/api/robots/{id}/maps/{site}/pull` |
| GET | `/api/robots/{id}/maps/{site}/preview.png` |
| PUT | `/api/robots/{id}/maps/{site}/waypoints` |
| GET | `/api/robots/{id}/mapping/status` |
| GET | `/api/robots/{id}/mapping/live.png` |
| GET | `/api/camera/status` · `/api/camera/snapshot.jpg` · `POST /api/camera/ptz` |
| GET | `/api/robots/{id}/gas/latest`（MSM-TPCVF，经 Agent） |

Runbook 与 Odin 对齐见 `技术/Odin建图导航巡航SOP.md`。

Runbook 名：`env_probe` | `stop_stack` | `start_mapping` | `save_map` | `stop_mapping` | `map_pipeline` | `start_patrol` | `continue_patrol` | `patrol_log`（`start_nav` / `end_mapping_save` 仅兼容旧调用）

## 安全

- `config/robots.yaml`、`server.yaml` **勿提交 git**。
- 生产必须 HTTPS + 强 `admin_password` 与 Agent token。