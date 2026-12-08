# D1 导航 · 06 Odin 与 Nav2 数据流（概念）

## 英文缩写对照表

| 缩写 / 术语 | 英文全称或出处 | 中文含义 | 在本栈中的角色 |
|-------------|----------------|----------|----------------|
| **AMCL** | Adaptive Monte Carlo Localization | 自适应蒙特卡洛定位 | **未使用**；全局位姿由 Odin 重定位提供 |
| **BT** | Behavior Tree | 行为树 | `bt_navigator` / `waypoint_follower`：重规划、恢复、跟径逻辑 |
| **BR** | （图中简写）`d1_sdk_bridge` | SDK 桥接 | `cmd_vel` → `UserCommand`，接 D1 底盘 |
| **CM** | collision_monitor | 碰撞监控 | Nav2 可选节点；真机默认 **关闭**，改由 `forward_zone` 定向闸门 |
| **CT** | controller_server | 控制器服务 | DWB 局部跟径，输出 `cmd_vel` |
| **GC** | global_costmap | 全局代价地图 | `global_frame=map`；StaticLayer + VoxelLayer |
| **LC** | local_costmap | 局部代价地图 | `global_frame=odom`；滚动窗口 + VoxelLayer |
| **MS** | map_server | 地图服务 | 发布离线 `yaml`/`pgm` 占据栅格 |
| **Nav2** | Navigation 2 | ROS 2 导航栈 | planner / controller / BT / costmap / smoother 等 |
| **O_ODO / O_RAW 等** | （图中前缀）Odin 话题 | Odin 里程计 / 点云 | 驱动发布的 `odin1/*` 源 |
| **PCF** | pointcloud_filter | 点云滤波节点 | `cloud_raw` → `cloud_filtered`，含前向安全区判定 |
| **P2L** | pointcloud_to_laserscan | 点云转二维激光 | `use_scan:=true` 时供 VoxelLayer 或局部规划 |
| **PGM** | Portable Gray Map | 便携灰度图 | 占据栅格地图图像（`pcd2pgm` 产物） |
| **PL** | planner_server | 规划器服务 | Smac2D 等在 `map` 上算全局路径 |
| **SLAM** | Simultaneous Localization and Mapping | 同步定位与建图 | Odin `custom_map_mode=1` 建图；`cloud_slam` 为矫正慢流 |
| **StaticLayer** | nav2_costmap_2d 插件名 | 静态地图层 | 从 `map_server` 读墙/禁区 |
| **TF** | transform | 坐标变换 | `/tf`（动态）、`/tf_static`（固定外参） |
| **TFR** | tf_refresh | TF 刷新节点 | 用主机时间重发 `odom→map`，缓解时间戳问题 |
| **URDF** | Unified Robot Description Format | 机器人描述格式 | `odin1_state_publisher` 发布 `base_link` 等外参 |
| **VS** | velocity_smoother | 速度平滑器 | 限制加减速，输出 `cmd_vel_smoothed` |
| **VoxelLayer** | nav2_costmap_2d 插件名 | 体素障碍层 | 订阅点云，写入 local/global costmap |
| **cmd_vel** | command velocity | 速度指令 | `geometry_msgs/Twist`；Nav2 规划输出 |
| **cloud_raw** | — | 原始点云 | Odin 低时延流；避障与 `forward_zone` 推荐源 |
| **cloud_slam** | — | SLAM 矫正点云 | 位姿矫正慢流；建图预览，**不作**代价图主源 |
| **cloud_filtered** | — | 滤波点云 | `pointcloud_filter` 输出；costmap 默认观测话题 |
| **custom_map_mode** | Odin 驱动参数 | 地图模式 | `1` 建图 / `2` 重定位导航 |
| **footprint** | — | 机器人足迹 | 代价图中的机体轮廓（D1 矩形 footprint） |
| **host_sdk_sample** | odin_ros_driver 节点名 | Odin 主机 SDK 节点 | 发点云、里程计、TF |
| **imu** | Inertial Measurement Unit | 惯性测量单元 | TF 链 `odom→imu`；本栈导航默认不接 IMU 话题 |
| **UserCommand** | `ddt_msgs` 消息 | 用户运动指令 | 底盘运控入口（经 `d1_sdk_bridge`） |
| **yaml** | YAML | 配置文件 / 地图元数据 | Nav2 参数、`map_server` 地图描述；地图对 **PGM** 元数据 |
| **FAQ** | Frequently Asked Questions | 常见问题 | `docs/offline/odin1` 规格与时序说明 |

> 真机 **命名空间、remap、cmd_vel_nav** 等见 [`D1导航-07-Odin与Nav2数据流-真机话题.md`](./D1导航-07-Odin与Nav2数据流-真机话题.md) 顶部对照表。

---

> **轮式机器狗 D1** + Odin1 导航栈：**不用 AMCL**，全局位姿由 Odin 重定位（`custom_map_mode=2`）提供；Nav2 静态占据栅格来自离线 `map_server`（`pcd2pgm` / `map_pipeline` 产物）；局部控制按差速模型（无侧向 `vy`）。
>
> 延伸阅读：[`docs/D1导航-05-架构与技术路径.md`](./D1导航-05-架构与技术路径.md) §7、[Odin1 离线手册](offline/odin1/README.md)、[Nav2 离线文档](offline/nav2/README.md)。

---

## 1. Odin1 在导航运行时提供给 Nav2 的数据

| 类别 | Odin / 驱动（典型话题） | 经本仓谁处理 | Nav2 用途 |
|------|-------------------------|--------------|-----------|
| 全局定位 TF | `/tf`：`odom → map` | `tf_refresh`（20Hz 用当前 ROS 时间重发） | global_costmap、planner、BT、`patrol_navigate` |
| 里程计链 TF | `/tf`：`odom → imu`、`imu → lidar` 等 | 驱动 + `odin1_state_publisher` + 真机 `d1_bringup` | local_costmap、点云投影、机体 footprint |
| 里程计话题 | `odin1/odometry` | 直订 | controller、local_costmap、velocity_smoother、`tf_refresh` 停流检测 |
| SLAM 点云 | `odin1/cloud_slam` | 直订（`mapping_live_preview` 建图预览） | 建图/定位用；2026-11-30 起不再作代价图源（位姿矫正 stamp 滞后 2~3.4s，见 `docs/20261130/D1避障能力分析-20261130.md` §4） |
| 原始点云 | `odin1/cloud_raw` | `pointcloud_filter` → `cloud_filtered`（2026-11-30 避障延迟修复，原为 cloud_slam）；`pc_filter_flag:=false` 时直连 | local/global costmap VoxelLayer；可选 collision_monitor；`use_scan:=true` 时进 `pointcloud_to_laserscan` |
| 静态地图 | （非 Odin 实时流） | `map_server` + `site01.yaml` | global_costmap StaticLayer |

**Odin 会发但本栈默认不接：** `imu`、`odometry_highfreq`、图像等（录包 / FAQ / 调试）。

**重定位 `.bin`：** 驱动启动时加载；Nav2 不用 `.bin` 话题，只用配套的 `map.yaml`/`pgm`。

---

## 2. 总流程图（导航 / 巡检）

```mermaid
flowchart TB
  subgraph Odin["Odin1 硬件 + host_sdk_sample\n(custom_map_mode=2, site01.bin)"]
    O_TF["/tf 动态: odom→map, odom→imu, imu→lidar"]
    O_ODO["odin1/odometry"]
    O_SLAM["odin1/cloud_slam\n(建图预览直订)"]
    O_RAW["odin1/cloud_raw"]
  end

  subgraph D1Nav["d1_nav 适配层"]
    TFR["tf_refresh\n补发 odom→map @ /tf"]
    PCF["pointcloud_filter\ncloud_raw → cloud_filtered"]
    P2L["pointcloud_to_laserscan\n(use_scan 时)"]
    URDF["odin1_state_publisher\n/tf_static 外参"]
    MS["map_server\nsite01.yaml 静态栅格"]
  end

  subgraph Nav2["Nav2（各 server）"]
    GC["global_costmap\nStaticLayer + VoxelLayer"]
    LC["local_costmap\nVoxelLayer"]
    PL["planner_server"]
    CT["controller_server"]
    BT["bt_navigator / waypoint_follower"]
    VS["velocity_smoother"]
    CM["collision_monitor\n(可选)"]
  end

  subgraph Out["执行链（非 Odin）"]
    BR["d1_sdk_bridge\ncmd_vel → UserCommand"]
    DOG["D1 底盘"]
  end

  O_TF --> TFR
  TFR --> GC
  O_TF --> LC
  O_ODO --> CT
  O_ODO --> LC
  O_ODO --> TFR

  O_RAW --> PCF
  PCF --> GC
  PCF --> LC
  PCF --> CM
  O_RAW -.->|pc_filter 关| GC
  O_RAW --> P2L

  MS --> GC
  URDF --> LC
  URDF --> GC

  GC --> PL
  LC --> CT
  PL --> BT
  CT --> VS
  VS --> CM
  CM --> BR
  VS -.->|monitor 关| BR
  BR --> DOG

  BT --> CT
```

---

## 3. TF 坐标链（为何既要 `map` 又要 `odom`）

```mermaid
flowchart LR
  map["map\n(Odin 重定位)"]
  odom["odom"]
  base["base_link"]
  lidar["lidar"]

  map -->|"odom→map 逆推 map→odom"| odom
  odom --> base
  base --> lidar

  map -.->|"全局规划 / 航点"| NavG["planner + BT"]
  odom -.->|"局部 costmap + 控跟"| NavL["controller"]
  lidar -.->|"点云 obstacle"| Vox["VoxelLayer"]
```

- **`map` 不存在**：`global_costmap` 报 `frame does not exist`（与 `map_server` 是否在无关）。
- **TF 必须用全局 `/tf`**：`tf2_ros` 监听器订绝对话题名，勿把 TF remap 进 `ROBOT_NS`（见 `d1_reloc.py` 注释）。

---

## 4. 建图 vs 导航

| 阶段 | launch | `custom_map_mode` | 与 Nav2 |
|------|--------|-------------------|---------|
| 建图 | `d1_mapping` / `d1_slam` | 1 | 通常不起 Nav2；产出 `.bin` → 离线转 `yaml/pgm` |
| 导航/巡检 | `d1_nav` / `d1_patrol` | 2 | 上表数据流全开 |

---

## 5. 与离线手册章节对照

| 文档 | 内容 |
|------|------|
| Odin1 §5 数据输出 | 点云、里程计、TF 帧定义 |
| Odin1 §6 / §10 | `map_mode=2`、`relocalization success` |
| Odin1 FAQ §四 | 点云时间戳 vs 主机（collision_monitor / costmap） |
| Nav2 离线站 | costmap、controller、lifecycle 概念 |

真机话题命名空间与各节点 **launch remap** 见：[`D1导航-07-Odin与Nav2数据流-真机话题.md`](./D1导航-07-Odin与Nav2数据流-真机话题.md)。