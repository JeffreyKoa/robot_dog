# Nav2 开发文档（离线镜像 · 鱼香ROS 中文）

- 来源：[Nav2 中文文档](http://dev.nav2.fishros.com/doc/)
- 本地打开：[`website/index.html`](website/index.html)
- 规模：约 282 URL / 137 HTML / 112 图，合计约 70 MB
- 重新镜像：`python mirror_sphinx.py`

## 主要内容

- 入门、编译安装、导航概念
- 首次机器人安装指南（TF / URDF / 里程计 / 传感器 / Footprint）
- 普通教程与插件教程
- 配置指南、调参指南、行为树
- 导航插件列表、迁移指南、Commander API

说明：侧栏外链与站点校准页未收录；搜索页依赖本地 `searchindex.js`，用浏览器直接打开即可。

## ⚠️ 版本适配警告（2026-11-29 审计结论）

本镜像为鱼香ROS 翻译的 **Galactic 时代文档**（Nav2 1.1.x 早期，约 2022 年中；侧栏迁移指南只到 Galactic，Foxy/Galactic 提及数千次、Humble 极少）。而仓库内源码 `../navigation2-humble/` 为 **humble 分支 v1.1.20**。两者**大部分吻合，但以下差异已核实，查阅时以源码/docs.ros.org 英文文档为准**：

1. **节点改名**：文档"恢复服务器"= `recoveries_server`；Humble 已改为 **`behavior_server`**（nav2_behaviors 包）。照文档配置会找不到节点。
2. **bt_navigator 参数**：文档中的 `default_bt_xml_filename` 在 Humble **不存在**（会被静默忽略）；有效参数为 `default_nav_to_pose_bt_xml` / `default_nav_through_poses_bt_xml`。注意 d1_nav_bringup/config/d1_nav2_params.yaml 里用的正是失效的旧名。
3. **BT 节点**：文档 35 页 vs 源码注册 51 个。Humble 新增且文档没讲的：DriveOnHeading、AssistedTeleop、TruncatePathLocal、SmoothPath、SmootherSelector、ProgressCheckerSelector、PathLongerOnApproach、SingleTrigger、GoalUpdatedController、IsBatteryCharging、PathExpiringTimer、各 Cancel* 节点等。命名差异：文档 `GloballyUpdatedGoal` → Humble 注册名为 `GlobalUpdatedGoal`。
4. **整包缺失文档**：velocity_smoother、smoother（服务器/平滑器）、collision_monitor、MPPI、Graceful 控制器（后两者为 humble 分支回移包）。这些参数只能查源码 `nav2_velocity_smoother/` 等。
5. **RPP 抽查**：文档 15 个参数全部在源码中存在（无幽灵参数），但源码另有 10 个参数文档未覆盖（approach_velocity_scaling_dist、use_collision_detection、use_interpolation 等）。

**使用建议**：本镜像仅作入门概念/原理教材；一切参数名、节点名、BT XML 节点名以 `navigation2-humble` 源码、狗上 `/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml`、docs.ros.org/en/humble/p/ 为准。
