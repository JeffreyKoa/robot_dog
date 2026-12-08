# D1 导航 · 07 Odin 与 Nav2 数据流（真机话题与 remap）

## 英文缩写对照表

| 缩写 / 术语 | 英文全称或出处 | 中文含义 | 在本栈中的角色 |
|-------------|----------------|----------|----------------|
| **AMCL** | Adaptive Monte Carlo Localization | 自适应蒙特卡洛定位 | **未使用**；见概念图文档 |
| **BH** | behavior_server | 行为服务 | Spin / BackUp / Wait 等恢复动作，输出经 remap 的 `cmd_vel` |
| **BT** | Behavior Tree | 行为树 | `bt_navigator`；巡航 BT 见 `d1_nav_through_poses.xml` |
| **CM** | collision_monitor | 碰撞监控 | 参数在 `d1_nav2_params.yaml`；默认 **enabled: false** |
| **CT** | controller_server | 控制器服务 | remap `cmd_vel` → `cmd_vel_nav` |
| **DDS** | Data Distribution Service | 数据分发服务 | ROS 2 通信底层；多机隔离靠 **ROS_DOMAIN_ID** |
| **GC / LC** | global / local costmap | 全局 / 局部代价地图 | 均在 `ROBOT_NS` 下；TF 仍用全局 `/tf` |
| **launch** | — | 启动描述 | `d1_patrol.launch.py` → `d1_nav` → `d1_reloc` + `d1_nav2` |
| **lifecycle** | ROS 2 Lifecycle | 生命周期 | `ros2 lifecycle get …/planner_server` 等激活状态 |
| **ns** | namespace | 命名空间 | 如 `d13008850`；Nav2 节点在 ns 内，TF 不在 |
| **remap / remappings** | topic remapping | 话题重映射 | launch 改节点订阅/发布的话题名 |
| **RewrittenYaml** | launch 工具 | 重写 YAML | `d1_nav2.py` 注入 `map` 路径、`cloud_filtered` 等 |
| **ROBOT_NS** | Robot Namespace | 机器人命名空间 | `namespace.sh` 导出；`PushRosNamespace` 套在 Nav2 上 |
| **PushRosNamespace** | launch_ros action | 推入命名空间 | 使 `planner_server` 等落在 `/d13008850/...` |
| **SDK** | （文中简写）`sdk_command_node` | SDK 命令节点 | 订 `cmd_vel_smoothed`，发 `command/user_command` |
| **TF** | transform | 坐标变换 | **`tf_remaps=[]`**：保持全局 `/tf`、`/tf_static` |
| **URDF** | Unified Robot Description Format | 机器人描述 | `odin1_state_publisher` → 全局 `/tf_static` |
| **VS** | velocity_smoother | 速度平滑器 | 入 `cmd_vel_nav`，出 `cmd_vel_smoothed` |
| **cmd_vel** | command velocity | 速度指令 | Nav2 内部默认名；真机 controller 侧 remap 走 |
| **cmd_vel_nav** | — | 导航中间速度话题 | controller / behavior **remap 目标名**（相对 ns） |
| **cmd_vel_smoothed** | — | 平滑后速度 | `velocity_smoother` 输出；`sdk_command_node` 默认订阅 |
| **cmd_vel_safe** | — | 安全速度 | `collision_monitor` 输出；启用时需与 `param.yaml` 一致 |
| **cloud_raw / cloud_filtered** | — | 原始 / 滤波点云 | filter 在 ns 内：`…/odin1/cloud_raw` → `…/cloud_filtered` |
| **cloud_slam** | — | SLAM 矫正点云 | 仅预览；costmap 以参数文件 `odin_cloud.topic` 为准 |
| **d1_bringup** | — | D1 本体 bringup | systemd；`d1_publish:=false` 时由本体发关节 TF |
| **d1_publish** | launch 参数 | 是否本栈发 robot_description | 真机常 false；笔记本无狗时 true |
| **host_sdk_sample** | odin_ros_driver | Odin 驱动节点 | 在 `ROBOT_NS` 下，**无** TF remap |
| **pc_filter_flag** | launch 参数 | 是否启用点云滤波 | true → costmap 用 `cloud_filtered` |
| **Pointcloud2d_3d** | 包/节点名 | 点云转扫描 | `use_scan:=true` 时 remap `cloud_in` ← `cloud_raw` |
| **pose_cache** | 节点名 | 位姿缓存 | **无 ns**；读全局 TF 供控制台 |
| **scan** | sensor_msgs/LaserScan | 二维激光扫描 | ns 下 `/…/scan`，供 scan 参数集或 costmap |
| **tf_refresh** | 节点名 | TF 刷新 | **无 ns**；订全局 `/tf` 与 ns 内 odometry |
| **topic_prefix** | launch 变量 | 话题绝对前缀 | `/{ROBOT_NS}`，用于 cloud/scan remap |
| **use_namespace** | launch 参数 | 是否启用 ROBOT_NS | 与现场 `namespace.sh` 一致 |
| **use_scan** | launch 参数 | 是否点云转 laser | false 为 pointcloud 默认集 |
| **UserCommand** | `ddt_msgs` | 用户运动指令 | 底盘话题 `command/user_command` |

> 架构与 **GC/LC/VoxelLayer/SLAM** 等概念说明见 [`D1导航-06-Odin与Nav2数据流-概念.md`](./D1导航-06-Odin与Nav2数据流-概念.md) 顶部对照表。

---

> 依据 `d1_nav_bringup/launch/d1_reloc.py`、`d1_nav2.py`、`d1_nav.launch.py` 与 `d1_nav2_params.yaml`（**pointcloud** 默认集）。  
> 下文以现场常见配置为例：**`source /opt/d1_ros2/namespace.sh` → `ROBOT_NS=d13008850`**，**`use_namespace:=true`**，**`pc_filter_flag:=true`**，**`use_scan:=false`**，**`d1_publish:=false`**（真机本体由 `d1_bringup` 发关节 TF）。

---

## 1. 命名与隔离规则

| 规则 | 说明 |
|------|------|
| Nav2 栈 | `PushRosNamespace(ROBOT_NS)` → 节点名如 `d13008850/planner_server` |
| 相对话题 | 参数里 `odin1/odometry` 实际为 **`/d13008850/odin1/odometry`** |
| **TF** | **`tf_remaps = []`**，Odin / `tf_refresh` 使用 **全局 `/tf`、`/tf_static`**（不重映射进 ns） |
| 多机 | 靠 **`ROS_DOMAIN_ID`**，不靠 TF 命名空间 |

---

## 2. Launch 显式 remap 汇总

### 2.1 `d1_reloc.py` — Odin 与感知

| 节点 | namespace | remappings |
|------|-----------|------------|
| `host_sdk_sample` | `ROBOT_NS` | 无（`tf_remaps=[]`） |
| `odin1_state_publisher` | `ROBOT_NS` | 无 |
| `robot_state_publisher1`（`d1_publish:=true` 时） | `ROBOT_NS` | 无 |
| `Pointcloud2d_3d`（`use_scan:=true`） | `ROBOT_NS` | `cloud_in` → `odin1/cloud_raw`；`scan` → `scan` |
| `tf_refresh` | **无** | 无；订 **`/tf`**、**`/tf_static`**、**`/…/odin1/odometry`**；发 **`/tf`** |
| `pose_cache` | **无** | 无（读全局 TF，供控制台位姿） |

Odin 在 ns 下发布的话题（无额外 remap 时）：

- `/d13008850/odin1/odometry`
- `/d13008850/odin1/cloud_slam`、`/d13008850/odin1/cloud_raw`
- TF 帧进 **全局** `/tf`（勿在 launch 里把 `/tf` remap 到 `tf`）

### 2.2 `d1_nav2.py` — Nav2 与滤波

令 `topic_prefix = "/{ROBOT_NS}"`（ns 非空时）。

| 节点 | remappings |
|------|------------|
| `controller_server` | `cmd_vel` → `cmd_vel_nav`；`scan` → `{prefix}/scan`；**`cloud_raw` → `{prefix}/odin1/cloud_filtered` 或 `cloud_raw`** |
| `planner_server` | 同上（无 `cmd_vel`） |
| `behavior_server` | `cmd_vel` → `cmd_vel_nav` |
| `velocity_smoother` | `cmd_vel` → `cmd_vel_nav` |
| `map_server` / `bt_navigator` / … | 无额外 remap |
| `collision_monitor` | 无 remap（话题全在 yaml 相对名） |

> **说明：** `controller_server` / `planner_server` 上对 **`/odin1/cloud_slam`** 的 remap 为历史遗留；costmap 实际观测话题由 **`RewrittenYaml`** 写入 **`odin1/cloud_filtered`**（或 `cloud_raw`）。以参数文件为准。

| 节点 | namespace | 话题 |
|------|-----------|------|
| `pointcloud_filter` | `ROBOT_NS` | 订 `odin1/cloud_raw` → 发 `odin1/cloud_filtered`（yaml 配置；2026-11-30 避障延迟修复，原为 cloud_slam） |
| `sdk_command_node` | `ROBOT_NS` | 参订 **`cmd_vel_smoothed`**（`param.yaml`） |

### 2.3 速度链（真机当前默认）

`collision_monitor.enabled: false` 时，链路为：

```text
controller_server / behavior_server
  → cmd_vel_nav          （launch remap）
  → velocity_smoother
  → cmd_vel_smoothed     （Nav2 默认输出名，相对 ns）
  → sdk_command_node
  → command/user_command （底盘）
```

若启用 collision_monitor：`cmd_vel_smoothed` → `cmd_vel_safe` → sdk（需与 `param.yaml` 的 `cmd_vel_topic` 一致）。

---

## 3. 参数文件中的关键话题（经 `RewrittenYaml` + ns）

| 消费者 | 参数键 | 相对话题 | 真机绝对话题示例 |
|--------|--------|----------|------------------|
| controller / velocity_smoother | `odom_topic` | `odin1/odometry` | `/d13008850/odin1/odometry` |
| local/global costmap | `odin_cloud.topic` | `odin1/cloud_filtered` | `/d13008850/odin1/cloud_filtered` |
| collision_monitor | `odin_cloud.topic` | `odin1/cloud_filtered` | 同上 |
| map_server | `yaml_filename` | 磁盘路径 | 如 `/home/robot/maps/site01.yaml` |

`pointcloud_filter` 输入为 **`odin1/cloud_raw`**（2026-11-30 起；厂商推荐避障用 raw，FAQ Q5.1/Q5.3）。`cloud_slam`（位姿矫正慢流）保留给建图预览直订，不再作代价图源——其 stamp 滞后 2~3.4s，见 `docs/20261130/D1避障能力分析-20261130.md` §4。

---

## 4. 真机 remap 流程图

```mermaid
flowchart TB
  subgraph Odin["host_sdk_sample\nns=/d13008850"]
    O_ODO["/d13008850/odin1/odometry"]
    O_SLAM["/d13008850/odin1/cloud_slam"]
    O_RAW["/d13008850/odin1/cloud_raw"]
    O_TF["/tf 全局\nodom→map 等"]
  end

  subgraph Global["全局（无 ns）"]
    TFR["tf_refresh → /tf"]
    PCACHE["pose_cache"]
  end

  subgraph Adapt["ns=/d13008850"]
    PCF["pointcloud_filter\ncloud_raw→cloud_filtered"]
    P2L["pointcloud_to_laserscan\n仅 use_scan"]
    URDF["odin1_state_publisher\n/tf_static"]
  end

  subgraph Nav2["Nav2 节点均在 ns 下"]
    MS["map_server"]
    GC["global_costmap"]
    LC["local_costmap"]
    CT["controller_server"]
    BH["behavior_server"]
    VS["velocity_smoother"]
    CM["collision_monitor"]
    SDK["sdk_command_node"]
  end

  O_TF --> TFR
  TFR --> GC
  O_TF --> LC
  O_ODO --> CT
  O_ODO --> VS
  O_ODO --> TFR

  O_RAW --> PCF
  PCF --> GC
  PCF --> LC
  PCF --> CM

  MS --> GC
  URDF --> GC
  URDF --> LC

  CT -->|remap cmd_vel→cmd_vel_nav| VS
  BH -->|remap cmd_vel→cmd_vel_nav| VS
  VS -->|cmd_vel_smoothed| SDK
  CM -.->|enabled=false 旁路| SDK

  O_RAW -.->|use_scan| P2L
  P2L -.->|/d13008850/scan| LC
```

---

## 5. TF 链（真机 remmap 不变）

```mermaid
flowchart LR
  map["map\n全局 /tf"]
  odom["odom"]
  base["base_link"]
  lidar["lidar"]

  map --> odom
  odom --> base
  base --> lidar

  map -.->|"/d13008850/global_costmap"| GC2["global_frame=map"]
  odom -.->|"/d13008850/local_costmap"| LC2["global_frame=odom"]
```

静态外参：`/d13008850/odin1_state_publisher` → **`/tf_static`**（全局）。

---

## 6. 现场 launch 示例（与控制台日志一致）

```bash
ros2 launch d1_nav_bringup d1_patrol.launch.py \
  map_bin:=site01.bin \
  map_yaml:=site01.yaml \
  map_dir:=/home/robot/maps/odin1 \
  nav_map_dir:=/home/robot/maps \
  waypoints_file:=/home/robot/maps/patrol_site01.yaml \
  patrol_start_delay:=45.0 \
  show_rviz:=false
```

入口：`d1_patrol` → `d1_nav.launch.py` → `d1_reloc.py` + `d1_nav2.py`。

---

## 7. 验收命令（带 ns）

```bash
# 全局 TF（勿加 ns）
ros2 run tf2_ros tf2_echo map base_link

# 命名空间内话题
ros2 topic hz /d13008850/odin1/odometry
ros2 topic hz /d13008850/odin1/cloud_filtered

# Nav2 生命周期
ros2 lifecycle get /d13008850/planner_server
```

更多命令见 [`docs/D1导航-02-生产发版与验收.md`](./D1导航-02-生产发版与验收.md) §6、[`技术/ros2常用命令.md`](../技术/ros2常用命令.md)。

---

## 8. 与概念图文档的关系

- **[D1导航-06-Odin与Nav2数据流-概念.md](./D1导航-06-Odin与Nav2数据流-概念.md)**：角色与数据类型，不绑 ns。
- **本文**：真机 **`ROBOT_NS`、remap、绝对话题名**。

源代码变更时请同步核对：`d1_nav_bringup/launch/d1_nav2.py`、`d1_reloc.py`、`config/d1_nav2_params*.yaml`。