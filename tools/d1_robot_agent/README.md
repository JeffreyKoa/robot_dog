# d1_robot_agent（机端出站）

在 **D1** 上运行，主动连接管理服务器（4G/NAT 无需公网 IP）。

本目录即 Agent 根目录：`main.py`、`agent.yaml`、`.venv`、`requirements.txt` 同级。

## 目录约定

| 环境 | 路径 |
|------|------|
| **生产（狗）** | `~/d1_nav_ws/d1_robot_agent/`（与 `src/`、`d1_nav_deploy/` 同级，**不经 git**） |
| **开发仓** | `d1_nav/tools/d1_robot_agent/` |

```text
/home/robot/d1_nav_ws/
  src/
  install/
  d1_nav_deploy/
  d1_robot_agent/     # WorkingDirectory
    .venv/
    main.py
    agent.yaml
    requirements.txt
```

## 气体模组（MSM-TPCVF）

Type-C 接 D1 后，在狗上：

```bash
pip install pyserial   # 或在 agent .venv 中安装
# 脚本路径：~/d1_nav_ws/d1_robot_agent/scripts/read_msm_tpcvf.py
export GAS_SERIAL=/dev/ttyUSB1   # 多路 USB 时按 ls -l /dev/serial/by-id 指定 CP210x
export GAS_MODE=424d_poll       # 出厂默认；Modbus 拨码 S2=ON 时用 modbus
python3 ~/d1_nav_ws/d1_robot_agent/scripts/read_msm_tpcvf.py
```

说明见 `docs/offline/sense` 规格书 V2.2.1。

## 安装（每台狗）

```bash
cd ~/d1_nav_ws/d1_robot_agent
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

cp agent.yaml.example agent.yaml   # 若尚无 agent.yaml
# 编辑 agent.yaml：console_wss / robot_id / token 与服务端 robots.yaml 一致
```

开发机首次上狗：

```bash
D1_HOST=robot@<D1_IP>
ssh "$D1_HOST" "mkdir -p ~/d1_nav_ws/d1_robot_agent"
scp -r tools/d1_robot_agent/* "${D1_HOST}:~/d1_nav_ws/d1_robot_agent/"
# 在狗上于该目录重建 .venv（勿拷贝 Windows 的 .venv）
```

## 配置（`agent.yaml`）

| 键 | 说明 |
|----|------|
| `console_wss` | 例 `wss://192.168.1.98/ws/agent` |
| `robot_id` | 与服务器 `robots.yaml` 中 `id` 一致 |
| `token` | 与服务器为该狗配置的 `token` 一致 |
| `ws_minimal` | 可选；真机 Python 3.10 时可设 `true` |

非默认路径时：`D1_AGENT_CONFIG=/path/to/agent.yaml`（**不要**在 systemd 里堆 token 等）。

## 运行（手动）

```bash
cd ~/d1_nav_ws/d1_robot_agent
source .venv/bin/activate
python main.py
```

或：

```bash
~/d1_nav_ws/d1_robot_agent/.venv/bin/python ~/d1_nav_ws/d1_robot_agent/main.py
```

## 开机自启（systemd）

```ini
[Unit]
Description=D1 outbound robot agent (WebSocket to console)
After=network-online.target wpa_supplicant.service
Wants=network-online.target

[Service]
Type=simple
User=robot
Group=robot
WorkingDirectory=/home/robot/d1_nav_ws/d1_robot_agent
ExecStart=/home/robot/d1_nav_ws/d1_robot_agent/.venv/bin/python main.py
Restart=always
RestartSec=10

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now d1_robot_agent.service
journalctl -u d1_robot_agent.service -f --no-pager
```

与 `d1_bringup.service` 独立。改代码或 `agent.yaml` 后 `sudo systemctl restart d1_robot_agent.service`。

## 与手册关系

远程 runbook 仍执行狗上 `ros2` / 脚本；互联网场景 **不暴露 SSH**。