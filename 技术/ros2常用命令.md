# ros2常用命令

​

#### 查看tf树

```bash
ros2 run rqt_tf_tree rqt_tf_tree --force-discover
```
```bash
ros2 run rqt_tf_graph rqt_tf_graph
```

带命名空间
```bash
ros2 run tf2_tools view_frames --ros-args -r __ns:=/d13008850 -r /tf:=tf -r /tf_static:=tf_static
```

ros2 run rqt_tf_tree rqt_tf_tree --force-discover --ros-args -r __ns:=/d13008850 -r /tf:=tf -r /tf_static:=tf_static



#### 查看node的配置参数
```bash
ros2 run rqt_reconfigure rqt_reconfigure
```

#### 导出node所有参数
```bash
ros2 param dump /d13008850/local_costmap/local_costmap
```

#### 查看2个坐标系之间的位置与姿态关系
```bash
ros2 run tf2_ros tf2_echo map odom
```

#### 查看2个坐标系的发布频率与网络延迟
```bash
ros2 run tf2_ros tf2_monitor camera base_link
```

#### 查看topic的发布和订阅者
```bash
ros2 topic info /map -v
```

#### 查看controller_manager内控制器状态
```bash
ros2 control list_controllers -c /d13008850/controller_manager
```

#### ros2 bag用法
**录制**
```bash
ros2 bag record /odin1/cloud_raw /odin1/imu /odin1/odometry /odin1/tf /odin1/image/compressed --qos-profile-overrides-path rosbag2_qos.yaml

```
**录制：指定文件名**
```bash
ros2 bag record -o bag_1019_1 /odin1/cloud_raw /odin1/imu /odin1/odometry /odin1/tf /odin1/image/compressed --qos-profile-overrides-path rosbag2_qos.yaml
```

#### rviz2指定配置
```bash
ros2 run rviz2 rviz2 -d ./odin_ros2.rviz
```

#### voxel_grid转rviz2可视化
```bash
ros2 run nav2_costmap_2d nav2_costmap_2d_markers voxel_grid:=/d13008850/local_costmap/voxel_grid visualization_marker:=/local_costmap/voxel_markers
```

**播放**
```bash
ros2 bag play bag_1019_1
```
**播放,带clock,其他node要use_sim_tim:true**
```bash
ros2 bag play bag_1023_1 --clock
```


#### 测试udp端口
```bash
nc -uvz 192.168.1.1 11811
```

#### 查看 11811 端口是否正在监听
```bash
ss -ulnp | grep 11811
```


# Git操作常用命令

#### 提交代码
```bash
git add .
git commit -m "xxx"
git push
```
#### 拉代码
```bash
git pull --rebase
```

#### 放弃本地全部修改
```bash
git checkout .
```


---
### Jetson 系统通常可用下面的命令进行初步观测
```bash
sudo nvpmodel -q          # 查看当前功耗/性能模式
tegrastats                # 连续观察 CPU、GPU、内存、温度与频率
sudo jetson_clocks --show # 查看可锁定的时钟状态
jtop                      # 图形化查看CPU、GPU、内存、温度与频率
```

