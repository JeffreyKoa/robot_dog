1. Gazebo模拟时，所有的Node都要*use_sim_time=True*，统一使用模拟时间

2. Gazebo模拟时，Odin1的Node都要*use_sim_time=True*，统一使用模拟时间，并且control_command.yaml中的use_host_ros_time=1,否则取的不是模拟时间

```python
        rl_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "d1_rl_controller",
                "--controller-manager",
                "controller_manager",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )
```

3. Odin `use_host_ros_time` 与 TF 时间戳：`d1_slam.py` / `d1_reloc.py` 启动前会写 `control_command.yaml` 为 **2**（真机与主机 ROS 时间对齐，当前现场约定）。**Gazebo** 须在 yaml 中设为 **1**，且相关节点 `use_sim_time:=true`（见上文 1、2 条）。若出现 TF `ExtrapolationException` 或代价地图不更新，先核对 launch 是否改写该字段，以及 `ros2 topic echo /clock`（仿真）与 Odin 点云 header.stamp 是否同源。

4. D1上用systemctl start d1_bringup.service启动d1，会出现ros2 node list没有数据，需要ros2 daemon stop来清理缓存， 或者ros2 node list --no-daemon直接从dds读数据， 有时候即使这样，数据更新会有延迟。

5. 多主机ros2通信，需要保持ROS_DOMAIN_ID一致，ROS_LOCALHOST_ONLY设置为0不限制通信范围，在同一个局域网，用交换机不经过路由器（路由器会阻止多播）
```bash
  export ROS_DOMAIN_ID=42
  export ROS_LOCALHOST_ONLY=0
```
测试多播是否通
A机：ros2 multicast receive
B机：ros2 multicast send


6. Node和tf要考虑namespace。
   Node加namespace参数，
   Node中的tf可以用remappings来去掉前缀/，以自动加namespace
   urdf中的tf要在robot_state_publisher的parameters加frame_prefix
```python
    pcd2depth_node = Node(
        package="odin_ros_driver",
        executable="pcd2depth_ros2_node",
        name="pcd2depth_ros2_node",
        output="screen",
        namespace=nn,
        parameters=[pcd2depth_params],
        remappings=[
            ("/odin1/cloud_raw", "odin1/cloud_raw"),
            ("/odin1/depth_img_competetion", "odin1/depth_img_competetion"),
            ("/odin1/depth_img_competetion_cloud", "odin1/depth_img_competetion_cloud"),
        ],
    )
```
```python
    robot_state_pub_node1 = Node(
        condition=IfCondition(flag_d1_publish),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher1",
        output="screen",
        namespace=nn,
        parameters=[
            {"robot_description": d1_description},
            {"frame_prefix": nn + "/"},
        ],
    )
```

7. namespace=nn: node前面加nn   
   remappings=remappings: 重命名topic, topic不以/开头，会在前面自动加nn
   parameters=[{"frame_prefix": nn + "/"}] : tf的frame前面加nn, **通常不建议加**

```python
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    odin1_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="odin1_state_publisher",
        output="screen",
        namespace=nn,
        parameters=[
            {"robot_description": odin1_description},
            # {"frame_prefix": nn + "/"},
        ],
        remappings=remappings,
    )
```

8. cycloneDDS开启可能导致odin1出现下面的日志提示：
   Queue DTOF is full, dropping oldest data队列已满，丢弃最旧的数据
   暂时还没有确定原因
