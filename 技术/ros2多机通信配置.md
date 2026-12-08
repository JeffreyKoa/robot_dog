--方法一，使用fastdds, 不稳定
ros2多台主机通过fastdds通信，
选择一台作为发现服务器，其他作为客户端（包括服务器）

--服务器启动: 
参数说明：-i 0, 服务器标识
```bash
fastdds discovery -i 0 -l 0.0.0.0 -p 11811
```

--客户端配置，包括服务器，一般配置.bashrc
参数说明：DISCOVERY_SERVER：0,服务器标识，192.168.1.132为服务器IP，11811服务器udp端口
注意：systemctl启动，也配置在其中的上下文中
```bash
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=42
export DISCOVERY_SERVER="0;192.168.1.132:11811"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

--方法二：使用cyclonedds

1. 安装Cyclone
```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
```

2. 创建 cyclone_unicast.xml
```xml
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS>
  <Domain>
    <Discovery>
      <Peers>
        <Peer address="127.0.0.1"/>
        <Peer address="192.168.1.132"/>
        <Peer address="192.168.1.150"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
```


3. 环境变量
```bash
unset DISCOVERY_SERVER
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/robot/cyclone_unicast.xml
```

4. 服务开机启动要加上述环境变量，以及等待网络，否则会出现upd通信失败
D1开机启动的sh中后面加下面的代码，要实际验证ip是在网卡wlan0上：ip -4 addr show wlan0
服务文件：/lib/systemd/system/d1_bringup.service
启动的环境配置脚本：/opt/d1_ros2/env.sh
env.sh增加：
```bash
# 等待wlan0获取IP
echo "Waiting for wlan0 ip..."
while ! ip -4 addr show wlan0 | grep -oP '(?<=inet\s)\d+(\.\d+){3}'; do
    sleep 1
done
```





**注意天坑：**
1. 家用光猫路由器，包括主子路由器，存在多播和udp限制，ap隔离，光猫二层MAC表更新不及时等，可能导致ping不通，或者ping通但dds不通

2. 服务启动launch早于网络ip获取之前，会出现ddsi_udp_conn_write to udp/192.168.1.146:17924 failed with的日志，原因是ip没有获取到之前，就开始了udp通信，结果失败，后面获取到ip后dds的通信也不会更新，需要等待。
