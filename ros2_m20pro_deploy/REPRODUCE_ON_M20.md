# 山猫 M20 Pro 机载 GOS（`10.21.31.104`）复现手册 (`REPRODUCE_ON_M20.md`)

> **历史记录**　以下架构、启动参数、示例路线和操作步骤保留供追溯。当前版本以[系统架构与链路图](docs/ARCHITECTURE.md)、[操作手册](OPERATION_MANUAL.md)和[复测记录](M20_FIELD_UPDATE.md)为准。请勿使用旧发车命令。

> **核心说明**：本工程所有建图、重定位、路线规划、避障与底盘桥接脚本**全部部署并运行在机器狗 GOS 计算板（`10.21.31.104`，RK3588 ARM64 持久化 Docker 容器内）**。
> 复现时**无需特定开发电脑、无需外网、无需在本地运行任何算法**：任意电脑连上狗的 WiFi 后 SSH 登进 GOS，敲固定子命令即可完整复现；且所有建图/导航进程均由 `scripts/m20_gos.sh` 挂入持久后台容器运行，**爬混凝土楼梯途中 WiFi 断线也不会中断任务或丢图**。
>
> **完整标准化手册**（含新环境从 GitHub 下载编译、拉取录包/PCD、离线/在线 Web 控制台使用、仿真与实机全流程）：请查看 **[OPERATION_MANUAL.md](OPERATION_MANUAL.md)**。

---

## 1. 机载目录结构与跑图数据流（全部位于 GOS）

GOS 独立数据盘 `/var/opt/robot/data`（59 GB 空闲）上的工作区目录映射为容器内 `/ws`：

```text
/var/opt/robot/data/fyp_nav_ws/          (容器内 /ws)
├── SCAN-Planner-Ros2/                   # 本仓库代码与总控脚本 scripts/m20_gos.sh
└── data/
    ├── maps/building_1f_2f.pcd          # Step 0 实机先验点云地图 (72,263 点, PASSED)
    ├── routes/route_1f_2f.yaml          # S1b 录制的 Mode 3 连续 3D 上楼路线
    ├── routes/route_2f_1f.yaml          # 自动生成的 2F -> 1F 反向路线
    ├── bags/stair_1f_2f_*/              # 同步录制的原始 rosbag2
    └── logs/*.log                       # 后台任务日志 (imu_relay / step0 / reloc / step1)
```

全链路均在 GOS 容器内闭环（核心规划 C++ 代码 0 行改动）：
- **传感器接入（跨版本 DDS 方案）**：
  - 主栈（`Super-LIO`、`base_link_cloud_filter_node`、`scan_planner_node`、`closed_loop_controller`、`ros2 bag record`）运行在 `rmw_cyclonedds_cpp` + `docker/cyclonedds_m20.xml`，直收 GOS 宿主机 `/LIDAR/POINTS`（10 Hz, 26B 紧凑 `XYZIRT`）；
  - 轻量转发节点 `m20_imu_relay.py` 运行在 `rmw_fastrtps_cpp`，将 AOS 的 `/IMU`（200 Hz）零修改转发至本机 `/m20/imu`；
  - 底盘桥接节点 `twist_to_nav_cmd_bridge.py` 运行在 `rmw_fastrtps_cpp`，对接 AOS 的 `/MOTION_INFO`、`/MOTION_STATE`、`/HES_STATUS` 与 `/NAV_CMD`。

---

## 2. 连接机器狗 GOS（任意电脑）

1. 连接机器狗 WiFi 热点（网关为 AOS `10.21.41.1`）。
2. 若本机尚无 `10.21.31.0/24` 静态路由，添加一次（以管理员 PowerShell 为例）：
   ```powershell
   route add 10.21.31.0 mask 255.255.255.0 10.21.41.1 metric 5
   ```
3. SSH 登录 GOS 计算板（默认账号 `user`，默认密码单个英文单引号 `'`）：
   ```bash
   ssh user@10.21.31.104
   cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
   ```

> **一次性底座确认（已配好开机自启，仅新机首次检查）**：
> - NOS (`10.21.31.106`)：`sudo systemctl is-active multicast-relay.service` 应为 `active`；
> - GOS (`10.21.31.104`)：`sudo systemctl is-active rsdriver.service` 应为 `active`（保持原厂 `send_separately: false`）。

---

## 3. 首次同步代码与镜像更新（仅更新环境时做一次）

若 GOS 上尚未加载含 `ros-humble-cv-bridge` 的最新镜像，在有网电脑打包一次并传到 GOS：

```bash
# [有网电脑] 一键构建 ARM64 离线镜像并上传到 GOS（详见 OPERATION_MANUAL.md §1.3）
./scripts/m20_pc.sh build-arm64-image
./scripts/m20_pc.sh push-arm64-image
./scripts/m20_pc.sh sync-code
```

然后在 **GOS 终端** 导入镜像并一键编译 10 个真机包（此后完全离线，不再需要外网）：

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
sudo docker load < /var/opt/robot/data/fyp_nav_ws/m20-scan-planner-arm64.tar.gz
./scripts/m20_gos.sh down --rm-container
./scripts/m20_gos.sh up
./scripts/m20_gos.sh build
```

---

> 本次更新全量编译。优先用 `nav-dryrun --pcd 现场地图.pcd --gait flat --port 8088` 在网页验证选点和下发。以下 YAML 示例仅适用于现场重新核对过的地图、位姿与路线。

## 4. 导师机载复现全流程（全程在 GOS 敲命令）

### 阶段 0：启动底座 + S1 传感器体检（不动车）

```bash
./scripts/m20_gos.sh up
./scripts/m20_gos.sh check 5
```
- **通过标准**：`/LIDAR/POINTS` ≈ `10 Hz`（26B `XYZIRT`），`/m20/imu` ≈ `200 Hz`（静止 `|acc| ≈ 9.81 m/s²`），输出 `Gate Status : PASSED`。

### 阶段 1：Step 0 重新建图（若直接复用已存 `building_1f_2f.pcd` 可跳过）

```bash
# 1. 启动后台防断网建图与 rosbag2（可改名，默认 building_1f_2f）
./scripts/m20_gos.sh map-start building_1f_2f
```
- 机器狗原地静止至日志出现 `Map init done`，随后遥控匀速（`<= 0.4 m/s`）走完 `1F -> 折返楼梯 -> 2F`（中途 WiFi 断线无需担心）。
- 走完后重新连上 GOS 执行落盘与自动校验：
```bash
# 2. 发送 SIGINT 合并分片落盘并自动运行 validate_map.py
./scripts/m20_gos.sh map-stop building_1f_2f
```
- **通过标准**：日志打印 `Final map saved to: /ws/data/maps/building_1f_2f.pcd` 且校验 `Status : PASSED`。

### 阶段 2：S1b 重定位 + 示教录制 Mode 3 连续 3D 路线

```bash
# 1. 后台启动 Super-LIO 先验重定位（加载 building_1f_2f.pcd，不篡改地图）
./scripts/m20_gos.sh reloc-start /ws/data/maps/building_1f_2f.pcd

# 2. 确认重定位收敛后，前台示教录制 1F -> 2F 路线
#    操作按键：平地按 f 锁高，每走 1-2m 或每 2-3 级台阶按空格打点，折返平台转角前/中/后各打 1 点，结束按 q 保存退出
./scripts/m20_gos.sh route-record route_1f_2f
```
- 退出后脚本会自动：
  1. 保存 `/ws/data/routes/route_1f_2f.yaml`（已自动减一次 `body_height = 0.45 m`）；
  2. 一键反向生成 `/ws/data/routes/route_2f_1f.yaml`；
  3. 自动运行 `validate_route.py` 对照先验地图校验坐标系、间距与坡度。

### 阶段 3：S1b 空跑预演（只发 `/cmd_vel_dryrun`，绝不控车）

```bash
./scripts/m20_gos.sh nav-dryrun \
  --pcd /ws/data/maps/building_1f_2f.pcd \
  --route /ws/data/routes/route_1f_2f.yaml \
  --gait flat

# 查看规划与控制日志 / 确认 /cmd_vel_dryrun 输出正常后停止
./scripts/m20_gos.sh logs step1
./scripts/m20_gos.sh stop
```

### 阶段 4：S2–S5 实车闭环自主导航（下发 `/NAV_CMD`）

> **实车下发前必做 3 项安全核对**：
> 1. 临时停止 NOS 原厂规划避免双源冲突：`ssh user@10.21.31.106 "sudo systemctl stop planner.service"`；
> 2. 遥控器切换机器狗为 **导航模式 + RL 控制 (`state=17`) + 对应步态**（平地 `0x3002` / 楼梯 `0x3003`）；
> 3. 现场安全员全程手握遥控器与急停开关。

```bash
# 示例 A（S2 平地避障）：使用平地步态 --gait flat
./scripts/m20_gos.sh nav-live \
  --pcd /ws/data/maps/building_1f_2f.pcd \
  --route /ws/data/routes/route_1f_flat_test.yaml \
  --gait flat

# 示例 B（S4 1F -> 2F 全程上楼）：带标定楼梯区时自动切步态
./scripts/m20_gos.sh nav-live \
  --pcd /ws/data/maps/building_1f_2f.pcd \
  --route /ws/data/routes/route_1f_2f.yaml \
  --gait flat

# 示例 C（S5 2F -> 1F 反向全程下楼）：切换反向路线即可
./scripts/m20_gos.sh nav-live \
  --pcd /ws/data/maps/building_1f_2f.pcd \
  --route /ws/data/routes/route_2f_1f.yaml \
  --gait flat
```

### 阶段 5：随时安全停机与恢复原厂状态

```bash
# 优雅停止本工程节点（桥接退出前自动补发零速度）
./scripts/m20_gos.sh stop

# 恢复 NOS 原厂 planner.service
ssh user@10.21.31.106 "sudo systemctl start planner.service"
```

---

## 5. 常用排障与状态查看命令

| 场景 | 命令 |
| :--- | :--- |
| 一键查看容器、活跃节点、已存地图/路线/录包 | `./scripts/m20_gos.sh status` |
| 查看过滤掉 CycloneDDS 33 网段刷屏后的日志 | `./scripts/m20_gos.sh logs step0` / `step1` / `reloc` / `imu` |
| 进入已 source 环境的容器手动调试（如 `ros2 topic hz`） | `./scripts/m20_gos.sh shell` |
| 彻底停止所有节点和 IMU 转发 | `./scripts/m20_gos.sh down` |
