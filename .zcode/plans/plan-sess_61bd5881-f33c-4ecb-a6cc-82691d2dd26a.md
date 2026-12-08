## 背景与定案

控制台目前只有顶栏一个自由文本“站点”，没有地图资产视图：看不到狗上有几张图、哪张完整（Odin 重定位要 `.bin`、Nav2 要 `.yaml/.pgm`、巡航要 `patrol_<名字>.yaml`），删旧图只能 SSH。地图身份就是 stem，以文件名约定成套存在狗上（`d1_reloc.py:270-303`、`d1_nav2.py:46-54,76`、`runbooks.py:279-294`），所选 site 已能直接驱动 `MAP_BIN/MAP_STEM/WAYPOINTS_FILE`，缺的就是地图资产层。

定案：

- **控制台端维护一个地图列表 JSON**，页面从 JSON 展示，动态同步维护
- **删图 = 点该图的“删除”→ 弹窗二次确认 → 狗上整套文件和控制台 JSON/缓存一起删**
- **不再要求输入地图名**，服务端只校验 `confirm=1`
- **选用只设为当前地图**，手动点“开始导航/巡航”；入口为右侧控制列“地图库”卡片

**定位原则**：JSON 是控制台的地图目录/缓存，狗上文件才是事实来源；通过“同步狗端”对齐，避免 JSON 长期漂移。

## JSON 设计

路径：`tools/d1_nav_console/data/maps/{robot_id}/registry.json`（原子 tmp+replace 写入）

```json
{
  "schema": 1,
  "robot_id": "d1_site01",
  "active_map": "site01",
  "created_at": 1760000000.0,
  "updated_at": 1760000000.0,
  "last_sync_at": 1760000000.0,
  "last_sync_ok": true,
  "last_sync_error": "",
  "last_running_map": "site01",
  "last_running": [{"phase": "patrol", "stem": "site01"}],
  "disk": {"free_bytes": 0, "total_bytes": 0},
  "maps": [
    {
      "site": "site01",
      "available": true,
      "missing_since": null,
      "first_seen_at": 1760000000.0,
      "last_seen_at": 1760000000.0,
      "last_synced_at": 1760000000.0,
      "cache": {"meta": true, "pgm": true, "waypoints": true},
      "files": {
        "yaml": {"exists": true, "bytes": 312, "mtime": 0},
        "pgm": {"exists": true, "bytes": 2200000, "mtime": 0},
        "bin": {"exists": true, "bytes": 354000000, "mtime": 0},
        "ply": {"exists": true, "bytes": 0, "mtime": 0},
        "waypoints": {"exists": true, "bytes": 0, "mtime": 0, "count": 12},
        "home": {"exists": true, "bytes": 0, "mtime": 0, "matches_bin": true}
      },
      "resolution": 0.05,
      "origin": [-17.6, -77.2, 0],
      "image": "site01.pgm",
      "backup_count": 0,
      "backup_bytes": 0
    }
  ]
}
```

- 狗上消失的图**不自动删条目**：`available=false` + `missing_since`，页面标“狗上已不存在”，用户可删除记录/缓存
- `last_running_map` 只代表上次同步时的进程状态
- 首次启动无 JSON 时用现有 `data/maps/{robot}/{site}` 缓存目录播种，标“尚未同步”

## 实施步骤

### 1. 新增 `d1_nav_console/map_library.py`（狗上探针/删除命令）

- `LIST_MAPS`：只读 `python3` 脚本，扫描 `/home/robot/maps/*.yaml`（排除 `patrol_*/home_*/map/_manifest`）与 `odin1/*.bin`，按 stem 汇总 yaml/pgm/bin/ply/waypoints/home 的存在、字节、mtime、分辨率、航点数、备份体积；`pgrep -af` 解析 `d1_mapping/d1_nav/d1_patrol.launch.py` 的 `map_bin:=`/`map_yaml:=` 得出运行中地图与阶段；`statvfs` 磁盘剩余；`home.bin_size/mtime` 与当前 bin 不符标记 `home_stale`，航点 mtime 早于 bin mtime 标记 `waypoints_stale`。输出 `MAPLIST_JSON_BEGIN/END` 包裹的 JSON
- `parse_listing(text)`：提取、按 site 正则过滤、计算 `complete/ready/in_use`、`running_map`、排序（运行中优先，其次更新时间倒序）
- `build_delete_command(site, dry_run)`：硬删除整套文件（`{stem}.yaml/.pgm`、`patrol_*`、`home_*`、`odin1/{stem}.bin/.ply`、各类 backup、`.postprocess/{stem}.bin.{done,failed,log}`），输出 `DEL path=… bytes=…` 与 `DEL_TOTAL`；`dry_run=1` 只列不删
  - 删除前阻断：建图/`map_postprocess` 进行中；同名地图正被 `d1_patrol/d1_nav` 栈使用
  - site 已过 `_SITE_RE`，脚本内仍 `shlex.quote`

### 2. 新增 `d1_nav_console/map_registry.py`（JSON 动态维护）

- `load(robot_id)`：读 JSON；不存在则从缓存目录播种；损坏则重置并记录错误
- `save(robot_id, data)`：原子写
- `merge_sync(robot_id, listing, cache_maps)`：狗上已有的更新文件信息、`available=true`；新图追加；狗上消失的保留并标 `available=false/missing_since`；刷新 `last_sync_at/disk/last_running*`、缓存标记；`active_map` 不存在时保留但页面提示
- `set_active(robot_id, site)` / `remove(robot_id, site)` / `update_cache(robot_id, site, cache)`，每次变更更新 `updated_at`
- 每机器人一把 `asyncio.Lock`，串行化 sync/delete/active 写，避免并发覆盖

### 3. 扩展 `map_store.py`

- `remove_site_cache(robot_id, site)`：`shutil.rmtree(data/maps/{robot}/{site})`
- `list_cached_maps(robot_id)`：扫描缓存目录（site、yaml/pgm/waypoints 标记、分辨率、航点数、时间），用于播种和合并

### 4. 扩展 `main.py` API

- `GET /api/robots/{robot_id}/maps`
  - **只读 JSON**，不调 Agent：返回 registry + `robot_online`（内存心跳）+ `needs_sync`（无 `last_sync_at`）+ `sync_age_sec`
- `POST /api/robots/{robot_id}/maps/sync`
  - Agent 离线 → 409；在线则跑 `LIST_MAPS`（45s），`merge_sync` 落盘，返回新 registry
  - 探针失败 → 502 + 尾部日志，保留旧 JSON
- `PUT /api/robots/{robot_id}/maps/active`，body `{site}`：校验后写 `active_map`
- `DELETE /api/robots/{robot_id}/maps/{site}?confirm=1&dry_run=0`
  - `confirm` 非真 → 400（防脚本误调）；Agent 离线 → 409（不核实狗就不动 JSON）
  - 狗上删除脚本返回 `DELETE_BLOCKED` → 409 原样回显；成功后按顺序：删狗文件 → 删 registry 条目 → 清缓存目录、`home_store.clear_home`、命中则清 `active_map`
  - `dry_run=1` 只返回将删清单，用于真机安全验证
- 回传/修图/重转成功后更新该 site 的 `cache` 标记，避免等同步才更新

### 5. 前端 `web/index.html`

- PHASE 02 建图与 PHASE 03 导航之间新增“地图库”卡片：
  - 摘要：在线/离线 · 上次同步时间 · 磁盘剩余 · 上次同步时运行中的地图
  - 滚动列表：名字、`bin 354M`、`栅格 ✓/✗`、`航点 N`、`出发点 ✓`、更新时间、`选用中/运行中/缺bin/缺栅格/缺航点/航点早于地图/狗上已不存在` 徽标
  - 卡片右上：`同步狗端` 与 `刷新`
  - 行内：`选用`、`删除`
- JS：
  - `loadMapRegistry()` 只 GET JSON 渲染，秒开；首次 `needs_sync` 且在线自动 sync；`sync_age_sec > 300` 时后台 sync；操作完成后触发 sync
  - 选用：写顶栏 `站点` → 复用抽出的 `onSiteChanged()`（重置修图、刷新地图/航点）→ PUT active；本地无缓存且在线时自动调用既有 `pullMap()`
  - 若 `last_running_map` 与所选不同：提示“当前导航栈仍在执行 X，需停栈后重新开始导航/巡航才生效”
  - **删除：点行内“删除” → 原生确认框列出将删文件与体积（bin/pgm/yaml/航点/出发点/备份）→ 确认后 DELETE；取消则不动**；成功后刷新 JSON；删的是当前地图则自动选用剩余最近一张
  - 刷新钩子：`openMap()`、pull 成功、`start_mapping/save_map/stop_mapping/map_pipeline/start_patrol/stop_stack/restore_remote`、编辑/重转完成后同步
  - 切换机器人时从该机器人 JSON 的 `active_map` 恢复站点（点“地图与航点”不覆盖手输站点）
- 离线时：正常展示 JSON，删除/同步按钮禁用并说明原因

### 6. 文档

- `tools/d1_nav_console/README.md` 补 4 个 API 与 registry.json 说明
- 按 AGENTS.md 当天产出 `docs/20261204/控制台地图库与地图选择-20261204.md`：需求、JSON 结构、API、改动文件、验证记录、待办（真机硬删需指定可丢弃地图）、既有风险（重建图不使旧航点失效、camera 仍按 site 键）

## 安全规则

- 硬删除不可恢复：前端弹窗二次确认；服务端强制 `confirm=1`；先删狗、成功才删 JSON/缓存
- 建图/后处理中禁止删除；同名地图被导航栈占用时禁止删除；删除其它未占用地图允许
- 不自动重启/中断巡航；选用只改配置，执行仍走现有“开始导航/巡航”
- 不改狗上 ROS 包/厂商文件，不 scp、不 colcon build

## 验证

1. 本地：`compileall`；用样例探针 JSON 校验 `parse_listing/merge_sync`；启动控制台，Agent 离线时卡片从 registry 正常展示、按钮禁用
2. 真机（无需部署）：`POST /maps/sync` 后 JSON 条目与 `/maps/{site}/pipeline` 文件大小交叉核对；选用不同地图 → 顶栏站点变化、刷新页面从 `active_map` 恢复；`DELETE ...?confirm=1&dry_run=1` 返回清单且重新同步后文件未变；巡航运行时同步显示运行中、对该图删除返回 409
3. 真删仅在用户指定一张可丢弃地图后执行（点删除→确认框→确认），验证狗文件、JSON 条目、缓存、home、active 全部清理
4. `git status` 确认无狗端包/厂商文件改动；仅控制台（gitignore）与 docs 报告

## 不在本次改动内

探索发现 `agent_hub.py:179` `create_external_job()` 引用未定义 `sess`，Agent 离线时 SSH 急停兜底会 500；与地图库无关，只在报告中记录，不顺手改。
