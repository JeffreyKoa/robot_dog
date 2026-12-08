# d1_nav

D1+Odin1导航代码

**真机（生产单机）** 从零到建图/导航/巡检：**[docs/D1导航-01-裸机部署总入口.md](docs/D1导航-01-裸机部署总入口.md)**。  
发版与验收：[docs/D1导航-02-生产发版与验收.md](docs/D1导航-02-生产发版与验收.md)；脚本：[docs/D1导航-04-部署脚本与SFTP.md](docs/D1导航-04-部署脚本与SFTP.md)。  
狗上 `~/d1_nav_ws/d1_nav_deploy/`（不经 git；仓内 [`deploy_scripts/`](deploy_scripts/)）；源码由 `tools/sftp_sync_to_d1.py` 上传后发版：`bash ~/d1_nav_ws/d1_nav_deploy/deploy_release.sh --skip-pull`。  
现场逐步操作：[docs/D1导航-03-现场建图导航巡检.md](docs/D1导航-03-现场建图导航巡检.md)。  
多机 Web 管理（路径 B · Agent 出站）：[方案](docs/20251114/D1机器狗Web控制台方案.md) · 本地目录 `tools/`（**已 gitignore，不进远程仓**）· 狗上 `~/d1_nav_ws/d1_robot_agent/`。

### 编译

```bash
mkdir -p ~/d1_nav_ws/src
cd ~/d1_nav_ws/src
git clone https://gitee.com/shenzhen-tianxiang/d1nav.git d1_nav
cd ~/d1_nav_ws
colcon build --symlink-install --packages-up-to d1_nav_bringup d1_sdk_bridge
source install/setup.bash
```

### 运行

真机先加载 D1 交付环境（见 [docs/D1导航-01-裸机部署总入口.md](docs/D1导航-01-裸机部署总入口.md) §7）：

```bash
source /opt/ros/humble/setup.bash
source /opt/d1_ros2/setup.bash
source /opt/d1_ros2/namespace.sh
source install/setup.bash
```

- **建图（遥控采集 + 自动/手动后处理）**

```bash
# 会拉起 Odin 建图与 map_postprocess 节点
ros2 launch d1_nav_bringup d1_mapping.launch.py map_bin:=site01.bin

# 另开终端：保存并自动 bin→ply→yaml/pgm
MAP_BIN=site01.bin bash install/share/d1_nav_bringup/scripts/save_map_and_postprocess.sh
```

SSH 验收与排障（失败时查 `.failed` / `.log` / `save_*.log`）：

```bash
cat /home/robot/maps/.postprocess/site01.bin.done    # 成功
cat /home/robot/maps/.postprocess/site01.bin.failed  # 失败摘要
less /home/robot/maps/.postprocess/site01.bin.log    # 转图详细输出
ls -lt /home/robot/maps/.postprocess/save_*.log | head -3
ls -la /home/robot/maps/site01.yaml /home/robot/maps/site01.pgm
ros2 service call /map_postprocess/run d1_nav_bringup/srv/RunMapPostprocess \
  "{map_dir: '/home/robot/maps/odin1', map_bin: 'site01.bin', nav_map_dir: '/home/robot/maps', nav_map_basename: '', z_min: -0.20, force: false}"
# 兜底：
bash install/share/pcd2pgm/script/map_pipeline.sh /home/robot/maps/odin1/site01.bin /home/robot/maps/site01
```

- **导航（D1 本体）**

```bash
ros2 launch d1_nav_bringup d1_nav.launch.py \
  map_bin:=site01.bin map_yaml:=site01.yaml nav_map_dir:=/home/robot/maps
```

- **巡检**

```bash
ros2 launch d1_nav_bringup d1_patrol.launch.py \
  map_bin:=site01.bin map_yaml:=site01.yaml nav_map_dir:=/home/robot/maps \
  waypoints_file:=install/share/d1_nav_bringup/config/patrol_waypoints.example.yaml
```

- **笔记本测试（无本体 URDF）**

```bash
ros2 launch d1_nav_bringup d1_nav.launch.py d1_publish:=True \
  map_bin:=site01.bin map_yaml:=site01.yaml nav_map_dir:=/home/robot/maps
```

### 编译依赖
1. 缺少ddt_msgs/msg/user_command.hpp

解决办法：
- 源代码编译安装包，或者下载，二选一
[ddt_msgs.tar.gz](http://192.168.1.10/lib/87d9635c-e969-46d4-920f-4483cf05ccb4/file/01%20%E8%87%AA%E7%A0%94%E9%83%A8%E4%BB%B6/%E4%BE%9D%E8%B5%96%E5%8C%85/ddt_msgs.tar.gz)

```bash
mkdir -p ~/d1_ws/src
cd ~/d1_ws/src
git clone http://192.168.1.10:3000/pub/D1-ROS2-SDK-Demo.git
cd ~/d1_ws
colcon build --packages-up-to ddt_msgs --install-base ./install_output
tar -zcvf ddt_msgs.tar.gz -C ./install_output .
```

- 安装到opt
```bash
sudo mkdir -p /opt/d1_ros2
sudo tar -zxvf ddt_msgs.tar.gz -C /opt/d1_ros2

echo "source /opt/d1_ros2/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

2. 错误："package 'joint_state_publisher_gui' not found
解决办法：安装joint-state-publisher-gui
```bash
sudo apt-get install ros-humble-joint-state-publisher-gui
```