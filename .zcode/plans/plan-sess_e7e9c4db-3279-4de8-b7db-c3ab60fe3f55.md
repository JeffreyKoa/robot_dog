# D1 避障路线 A 实施计划 v2（自研 sliding_map，全部本地改造）

## Context
双轮足实测死锁复核结论：几何错位(+0.19m) + BackUp 死区 + 无净空选向脱困三层叠加。按路线 A 在 d1_nav 内落地：构型几何修复、自研 sliding_map（Humble 原生新写，不移植 ONS2 Jazzy 源码）、pointcloud_filter 时域去噪与斜角包络扩充、脱困与目标保护增强。改动仅限本仓，上狗前确认。

## 阶段 0 —— 前置修复（复核报告已定，先落地）
### 0.1 构型自适应几何（P1-0）
- `pointcloud_filter` 新增 `geometry_mode`(auto/quadruped/biped)：auto 时启动查服务 `command/get_controller_status` 选几何组；biped=`lidar_to_base_x 0.151`（`xacro/odin1_link.xacro:9` 注释"2轮"）、quadruped=`0.3385`。几何组覆盖 lidar_to_base_z、box_filter、forward_zone 窗口、sweep 环的按模式重推。`cloud_filtered` 已转 base 系发布 → 代价图障碍位置同步修正。
- 发布 `odin1/geometry_mode` 供日志核对。双轮足 z 偏移/精确自盒/footprint 仓库无数据 → 保守默认+上狗标定（附录 B）。
### 0.2 BackUp 死区
- `d1_nav_through_poses.xml` 与 `patrol_navigate.cpp:794` 的 `backup_speed` 0.05→0.12；上狗阶梯测死区(-0.08/-0.12/-0.15)回填。

## 阶段 1 —— sliding_map（自研新写，对应"点云→2D scan→sliding_map→/scan_360"）
- **新包 `sliding_map`（Humble 原生）**：输入 `/scan`（复用本仓已有 pointcloud_to_laserscan，`d1_nav2.py:361` PC_to_SCAN/use_scan 机制）+ `odin1/odometry`；输出 `/scan_360`（frame=base_link）+ 调试 `/sliding_map`（OccupancyGrid）。核心逻辑：odom 滑窗栅格(0.05m)、视野内有限射线沿程清障、+inf 射线不清障保留近身盲区、转出 FOV 的栅格按 `cell_decay_sec`(默认7s) 衰减、每周期对栅格做 360° 射线合成发布。
- **代价图接入**：复用 `d1_nav2_params_scan.yaml` 现有 ObstacleLayer（`inf_is_valid: true`、`obstacle_min_range: 0.28`），topic 由 `/scan` 改 `/scan_360`（新增 `scan360` 后缀，走 `nav_param_suff` 联动）。
- **BT 重排**：移除两处 `ClearEntireCostmap`；`ClearCostmapAroundRobot` 仅留作 lethal-start 起算兜底且 `reset_distance` 0.4→0.25，不再清盲区记忆。

## 阶段 2 —— pointcloud_filter 升级（时域去噪 + 前斜角安全包络）
- **两帧时域一致性过滤**：新写 O(N) 实现——相邻两帧按体素容差匹配，仅保留连续两帧出现的点，单帧闪烁点删除，替代重度 `radius_filter`；保留 confidence 过滤。**玻璃特例**：近场/低置信区间允许"曾出现即保留 N 秒"（衰减记忆兜底，避免一致性删除放大玻璃失明），参数可关。
- **前斜角包络扩充**：`stop_half_y` 0.27→0.45（覆盖车角扫掠 0.449m），`slow_half_y` 0.30 保持（走廊墙避误触，上狗再调）。
- **帧率**：radius_filter 移除后负载下降，`frame_stride` 2→1 争取满帧率进代价图；以板卡负载实测为准（历史教训：单核 >80% 饿死重定位），超标则回退 2。

## 阶段 3 —— 脱困与目标保护
### 3.1 sdk_command_node（`applyForwardZoneLimit` 内）
- **动态障碍探试退避**：creep probe 连续失败按 5→10→20s 指数退避（上限封顶），成功或明显净空即复位。
- **净空选向脱困**：订阅 `/scan_360`，左右扇区(±30°~±90°)取最小距离；sweep 锁定且收到 Spin 请求时——某侧净空 ≥ `rotate_clearance_m`(0.5m) 则放行向净空侧受控转向；两侧不足则输出 `linear.x=-backup_speed` 直退，不硬转。保留 sweep 断流 fail-closed 与 latch 语义。
### 3.2 patrol_navigate 目标保护
- **目标被占外推**：派发目标前用 nav2_msgs `GetCosts` 查目标位姿代价，落在膨胀/致命区则沿"来向→目标"连线向来向侧逐段回退外推（上限 ~1.0m），取首个安全点为目标；外推仍失败则跳过该点并告警（不再顶着箱子走 / 触发 Starting point in lethal space）。

## 阶段 4 —— 部署期数据项（上狗时执行）
- 玻璃虚拟墙：站点静态图沿玻璃墙补虚拟墙+膨胀（步骤写入部署记录）。
- 上狗验证清单（附录 A）：geometry_mode 自检、biped 物理距离复核（对照 +0.19m）、BackUp 死区回填、净空选向/直退、/scan_360 生效、两帧滤波下玻璃仍可被记入（衰减兜底）。

## 关键文件
- 改：`pointcloud_filter/src/pointcloud_filter.cpp`、`pointcloud_filter/config/pointcloud_filter.yaml`、`d1_sdk_bridge/src/sdk_command_node.cpp`(+header)、`d1_nav_bringup/config/d1_nav_through_poses.xml`、`d1_nav_bringup/src/patrol_navigate.cpp`、`d1_nav_bringup/config/d1_nav2_params_scan.yaml`、`d1_nav_bringup/launch/d1_nav2.py`
- 新增：`sliding_map/`（自研，package.xml/CMakeLists/src/include/config）
- 复用：pointcloud_to_laserscan（launch 内 PC_to_SCAN）、nav2_msgs `GetCosts`

## 验证
- 本地 `colcon build` 通过；静态核对几何组切换、时域滤波点计数、side 净空计算。
- 上狗验证清单随代码落地写入 `docs/20261207/`（含回填参数与判据）；改动仅限本仓，上狗前再次确认。