# D1 导航 · 04 部署脚本与 SFTP

导航 **源码** 在**开发仓**用 Git 管理；**狗上** `~/d1_nav_ws/src/d1_nav` 由 **`tools/sftp_sync_to_d1.py` 上传 5 个生产包**（现场默认 **不** `git pull`）。**部署脚本** 与仓库解耦，生产目录 `d1_nav_deploy/` **不经 git**，改后由开发 `scp` 上传。

阅读顺序：[D1导航-01-裸机部署总入口.md](./D1导航-01-裸机部署总入口.md) **§5 阶段 C** → 本文 → [D1导航-02-生产发版与验收.md](./D1导航-02-生产发版与验收.md) §4–§7。

---

## 1. 目录约定

| 环境 | 路径 | 更新方式 |
|------|------|----------|
| 生产机 | `~/d1_nav_ws/d1_nav_deploy/` | scp/rsync，读 `VERSION` |
| 开发仓 | `d1_nav/deploy_scripts/` | Git 提交 |
| 导航源码 | `~/d1_nav_ws/src/d1_nav` | 开发机 **`python tools/sftp_sync_to_d1.py`**（清空后上传 5 包；**可无 `.git`**） |
| 编译产物 | `~/d1_nav_ws/install` | colcon |
| 备份 | `~/backups/` | `deploy_backup` |

```
~/d1_nav_ws/                # 狗上生产根（与现场 pwd 一致）
  build/  log/              # colcon
  install/                  # 生产运行包
  src/d1_nav/               # 导航源码树（SFTP；生产默认非 git 工作副本）
  image/                    # 现场资源（若有）
  d1_nav_deploy/            # 发布脚本（无 .git，手动同步）
  d1_robot_agent/           # Web 出站 Agent（无 .git，手动同步）
```

**`d1_nav_console` 仅部署在管理服务器**，不在狗的 `d1_nav_ws` 下。

`d1_nav_bringup` 的 `install/share/.../scripts/` **仅保留** 建图/地图相关（如 `save_map_and_postprocess.sh`），不含 `deploy_*`。

---

## 2. 环境变量

在 `deploy_common.sh` 中定义，可在执行前 `export` 覆盖：

| 变量 | 默认 | 说明 |
|------|------|------|
| `D1_NAV_WS` | `~/d1_nav_ws` | colcon 工作空间 |
| `D1_NAV_SRC` | `$D1_NAV_WS/src/d1_nav` | 导航源码根（SFTP 上传的 5 包） |
| `D1_NAV_DEPLOY` | `$D1_NAV_WS/d1_nav_deploy` | 生产脚本目录（文档约定名） |
| `BACKUP_BASE` | `~/backups` | 备份根目录 |
| `MAP_ROOT` | `/home/robot/maps` | 备份时复制的地图元数据 |

---

## 3. 脚本说明

### 3.1 `deploy_release.sh`（标准发版）

**流程**：`deploy_backup` → **`verify_nav_src_tree`（5 包齐全）** → `colcon build`（仅 5 包路径）→ launch/脚本抽查。

```bash
# 标准：先开发机 sftp_sync_to_d1.py，再狗上：
bash ~/d1_nav_ws/d1_nav_deploy/deploy_release.sh
# 不推荐：--skip-backup
```

| 退出码 | 含义 |
|--------|------|
| 0 | 成功 |
| 10 | 源码目录缺失或 5 个生产包不全（未 SFTP 或路径错误） |
| 20 | 安装产物抽查失败 |
| 30 | colcon 失败 |

日志：`~/backups/deploy_release_YYYYMMDD_HHMMSS.log`。

### 3.2 `deploy_backup.sh`

发布前单独备份，或供 `deploy_release` 调用。

```bash
bash ~/d1_nav_ws/d1_nav_deploy/deploy_backup.sh
```

最后一行输出为 `BACKUP_ROOT`；并写入 `~/backups/LATEST_BACKUP.txt`。

备份内容：`install.tar.gz`、源码目录清单快照、地图 manifest/`.postprocess`、可选 Odin `control_command.yaml`。

### 3.3 `deploy_rollback.sh`

用备份中的 `install.tar.gz` 覆盖当前 `install/`（**不自动回退 git 源码**）。

```bash
bash ~/d1_nav_ws/d1_nav_deploy/deploy_rollback.sh --latest
bash ~/d1_nav_ws/d1_nav_deploy/deploy_rollback.sh ~/backups/d1_nav_release_YYYYMMDD_HHMMSS
```

| 退出码 | 含义 |
|--------|------|
| 2 | 无 `LATEST_BACKUP.txt` |
| 3 | 备份目录不存在 |
| 4 | 缺少 `install.tar.gz` |

回滚后执行 [D1导航-02-生产发版与验收.md](./D1导航-02-生产发版与验收.md) **§6.1**；**源码版本**以当时 SFTP 对应开发仓 commit 为准（工单记录），回滚 **不** 自动改 `src/`。

### 3.4 仅更新源码（不编译）

在开发机执行：

```bash
python tools/sftp_sync_to_d1.py
```

凭据：`tools/.d1_local.env`（见 `.d1_local.env.example`）或环境变量 `D1_HOST` / `D1_PASSWORD`。

---

## 4. 脚本变更上生产 SOP

1. 在 `deploy_scripts/` 修改并自测；**递增 `VERSION`**。
2. 工单记录：`VERSION`、变更摘要、操作人。
3. 上传到 `~/d1_nav_ws/d1_nav_deploy/`，`chmod +x *.sh`，必要时 `sed -i 's/\r$//' *.sh`。
4. （可选）`sha256sum` 与开发机对比。
5. 若仅脚本变更、导航代码未变：无需 `deploy_release`；若脚本与 colcon 行为相关，则走完整发版。

开发侧上传示例见 [deploy_scripts/README.md](../deploy_scripts/README.md)。

---

## 5. 与「仅导航代码升级」的区别

| 操作 | 改 `src/d1_nav` | 改 `d1_nav_deploy` |
|------|-----------------|-------------------|
| 典型命令 | `sftp_sync_to_d1.py` + `deploy_release.sh` | scp 脚本 + 按需重跑 release |
| 版本追溯 | 开发仓 git commit | `VERSION` + 工单 |

---

## 6. 常见故障

| 现象 | 处理 |
|------|------|
| `$'\r': command not found` | 脚本 CRLF；在 Linux 上 `sed -i 's/\r$//' *.sh` |
| 无 `install` 时无法从 install 找脚本 | 正常：生产应使用 `~/d1_nav_ws/d1_nav_deploy/` |
| colcon 编到 `d1_nav_bak` | 脚本已用 `--paths` 限定包；勿把备份目录放进 `src` 同名包 |
| 发版失败 | `deploy_rollback.sh --latest`，再查日志 |