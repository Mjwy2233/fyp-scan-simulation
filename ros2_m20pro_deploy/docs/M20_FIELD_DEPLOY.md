# 山猫 M20 Pro 现场一键部署与网页控制指南

本文档整合了山猫 M20 Pro 管廊实车调试后的完整部署与日常操作流程。**无需安装 WSL，无需记忆命令行**，支持网线直连与实验区 Wi-Fi 跳板两种连接方式。

---

## 一、快速上手（已部署 GOS 的日常使用）

1. 在 Windows 电脑上双击一次 [`windows/install_desktop_shortcut.bat`](../windows/install_desktop_shortcut.bat)，桌面会自动生成 **「山猫M20控制台」** 图标。
2. 以后每次使用，直接双击桌面 **「山猫M20控制台」**：
   - 自动检测走网线直连（GOS `10.21.31.104`）还是 Wi-Fi 跳板（经 AOS `192.168.110.84`）；
   - 自动拉起机载总控网页 `:8090` 并建立本地端口映射（`:8090` + `:8088`），自动弹出浏览器。
3. 在浏览器中二选一操作：
   - **① 录制地图（原厂行动 + 建图）**：输入地图名（同名自动覆盖，并自动清理旧 `.stairwell_zones.json`）→ 点「切换原厂模式并开始建图」→ 等绿色提示 **Map init done** 后遥控慢走 → 停稳点「结束建图并保存校验」→ 点「前往检查地图并规划路径」。
   - **② 实机预览、规划与执行（Mode 3 实车）**：选好地图与步态（默认 **普通模式 `standard_basic 0x1001`**）→ 点「切换定位与实车导航模式」（自动停止 NOS 原厂 `planner.service` 并拉起实车导航）→ 选点 → 生成平层路径 → 确认遥控器切至 **导航模式 + RL(17)** 且专人手握**实体急停** → 点「开始执行」。

> 如需修改默认连接地址或密码，可在 Windows 环境变量中覆盖：`M20_GOS_HOST`（默认 `10.21.31.104`）、`M20_JUMP_HOST`（默认 `192.168.110.84`）、`M20_NOS_HOST`（默认 `10.21.31.106`）、`M20_SSH_USER`（默认 `user`）、`M20_SSH_PASS`（默认出厂密码 `'`）。

---

## 二、从零部署到新机 / 更新代码到 GOS

> **红线约束**：严禁修改 AOS (`10.21.31.103`) 上的任何文件；所有容器、地图、日志与代码均部署在 GOS (`10.21.31.104`) 的持久化数据盘 `/var/opt/robot/data/fyp_nav_ws/`。

### 1. 首次部署（含离线 ARM64 Docker 镜像）

在 Windows PowerShell 中进入 `ros2_m20pro_deploy\windows\` 目录执行：

```powershell
# 若已有离线导出的 ARM64 镜像包 (m20-scan-planner-arm64.tar.gz)：
.\deploy_to_gos.cmd -LoadImage "D:\path\to\m20-scan-planner-arm64.tar.gz" -FullBuild -InstallService
```

并确认 NOS (`10.21.31.106`) 上 `multicast-relay.service` 已启用（首次配置一次即可）：

```bash
ssh user@10.21.31.106 "sudo systemctl enable --now multicast-relay.service"
```

### 2. 日常更新代码到 GOS

- **仅改了 Python / YAML / Web HTML / Shell**：
  ```powershell
  .\deploy_to_gos.cmd
  ```
  因为采用 `colcon build --symlink-install`，无需重新编译，重载网页或重新点一次模式 2 即可生效。
- **改了 C++ 代码（`super_lio` 或 `scan_planner`）**：
  ```powershell
  .\deploy_to_gos.cmd -Build
  ```
- **注册 GOS 开机自启 `:8090` 总控服务**：
  ```powershell
  .\deploy_to_gos.cmd -InstallService
  ```

---

## 三、现场管廊与实车关键适配说明

| 项目 | 当前默认配置 | 涉及文件 |
| --- | --- | --- |
| 默认行进步态 | **普通模式 `standard_basic (0x1001)`**，关闭楼梯自动切步态 (`zone_adaptive_mode: false`) | `config/nav_cmd_bridge.yaml`、`config/step1_navigation.yaml`、`scripts/m20_gos.sh` |
| 机身自遮挡裁剪盒 | 适配大载荷/背负 Orin 外扩 +0.20 m：`X∈[-0.66,0.66]`、`Y∈[-0.50,0.50]`、`Z∈[-0.38,0.55]`（保留地面 `z < -0.38 m`） | `super_lio/src/ros/ROSWrapper.cpp`、`config/m20_cloud_filter.yaml`、`src/base_link_cloud_filter_node.cpp` |
| 避障点云防断流/防窜车锁 | `restamp_to_now: true` 消除原厂 `rsdriver` `120–290 ms` 时间戳滞后；`cloud_timeout_sec: 0.50`；连续 3 帧停滞才触发 `cloud_not_advancing` | `config/m20_cloud_filter.yaml`、`config/nav_cmd_bridge.yaml`、`scripts/m20_collision_guard.py` |
| 2m×2m 管廊 2D 视图与规划 | 默认开启 **机身高度切片 `0.40–0.60 m`** 避免天花板/管线遮挡；平层障碍高度上限 `0.90 m`、膨胀 `0.30 m`、起点容错 `0.40 m`、取消平层踏面拦截（楼梯间保留） | `scripts/map_route_editor.py`、`web/map_route_editor.html` |
| 楼梯间功能开关 | 默认隐藏楼梯间 UI 与自动切楼梯步态（便于平层场景聚焦） | 恢复方式：将 `web/map_route_editor.html` 中 `HIDE_STAIRWELL_UI` 改为 `false`，`config/nav_cmd_bridge.yaml` 中 `zone_adaptive_mode` 改为 `true` |

---

## 四、常用命令行运维（备用）

若排查问题需要使用命令行，可在 `ros2_m20pro_deploy\windows\` 中直接调用免密包装脚本 `m20.cmd`：

```powershell
.\m20.cmd gos status        # 查看容器、节点、地图与日志
.\m20.cmd gos check 10      # S1 传感器门禁体检
.\m20.cmd gos check-chassis 5 # 底盘状态体检
.\m20.cmd gos hub-status    # 查看 :8090 总控网页状态
.\m20.cmd gos stop          # 停止建图/导航节点
.\m20.cmd nos-start         # 恢复 NOS 原厂规划服务
.\m20.cmd ssh-gos           # 免密 SSH 登录 GOS
```
