# 山猫 M20 Pro 自主导航操作手册 (`OPERATION_MANUAL.md`)

> **2026-12-18 更新**　请先读 [M20 现场复测说明](M20_FIELD_UPDATE.md)。此次修改涉及 Super-LIO、GridMap 和跟踪控制，需要全量编译。默认平地步态，已标定楼梯区切换步态。旧图存在被拦截的路线，先做空跑验证。

> **阅读导航**：本手册**只保留每一步的操作流程与可直接复制的命令**，方便新用户按顺序零卡壳执行。  
> 如需了解项目目录结构、多板卡通信链路框图、算法改动边界与工程调优记录，请查看导师交接文档 **[SUPERVISOR_HANDOVER.md](SUPERVISOR_HANDOVER.md)**。

---

## 操作前必看：看懂“在哪个终端敲命令”与统一占位符

### 1. 怎么判断当前在哪个终端？（最常见新手卡点！）

本系统涉及 4 种终端窗口。**切勿在电脑里敲 `m20_gos.sh`，也切勿在机器狗里敲 `m20_pc.sh`**——敲之前先看一眼命令行最左边的提示符：

| 终端标签 | 是什么环境 | 提示符示例 | 怎么进入并切到仓库目录 | 能跑什么 |
| :--- | :--- | :--- | :--- | :--- |
| **【Windows PowerShell】** | Windows 本机（需管理员身份） | `PS C:\Users\...>` | 开始菜单右键「终端（管理员）」 | 仅配置静态路由 `route add`、进入 `wsl` 或 `ssh` |
| **【PC / WSL 终端】** | 电脑 Ubuntu 22.04 或 WSL2 | `用户名@电脑名:...$` | 在 PowerShell 敲 `wsl`，再 `cd <你的电脑仓库路径>` | `./scripts/m20_pc.sh`、`./scripts/setup_env.sh` |
| **【机器狗 GOS 终端】** | 机器狗计算板 `10.21.31.104` | `user@host.v1.4:...$` | `ssh user@10.21.31.104`（默认密码单个单引号 `'`），再 `cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2` | `./scripts/m20_gos.sh` |
| **【机器狗 NOS 终端】** | 机器狗原厂导航板 `10.21.31.106` | `user@...$` | `ssh user@10.21.31.106`（默认密码单个单引号 `'`），无需 `cd` | 仅停启原厂 `planner.service` 与检查 `multicast-relay.service` |

### 2. 命令中 `<...>` 占位符替换规则

下文中所有尖括号 `<...>` 都需要替换成你的实际文件名或路径（**连同尖括号一起替换**）：

| 占位符 | 含义 | 如何查看现成文件名 |
| :--- | :--- | :--- |
| `<你的电脑仓库路径>` | 电脑上 `git clone` 后的仓库绝对路径（如 `/mnt/c/Users/<用户名>/Desktop/FYP/SCAN-Planner-Ros2` 或 `~/SCAN-Planner-Ros2`） | 在仓库目录敲 `pwd` |
| `<你的地图名>` | 录图时自己起的名字，**不带 `.pcd` 后缀** | 自行命名（仅用英文/数字/下划线） |
| `<你的地图.pcd>` | 先验点云地图文件名，**带 `.pcd` 后缀** | 电脑端看 `ls data/maps/`；狗上看 `./scripts/m20_pc.sh gos-list` |
| `<你的录包目录名>` | GOS 录制的 rosbag2 文件夹名 | 电脑端跑 `./scripts/m20_pc.sh gos-list` 查看 |
| `<你的路线.yaml>` | 保存的 Mode 3 路线文件名，**带 `.yaml` 后缀** | 电脑端看 `ls data/routes/`；狗上看 `./scripts/m20_pc.sh gos-list` |
| `<初始位姿>` | 非原点起跑时的 6 自由度初值 `"x,y,z,roll_deg,pitch_deg,yaw_deg"` | 例如 `"1.5,-2.8,0.3,0,0,0"` |

---

## 目录

- [1. 新环境首次部署与编译（PC + 机器狗 GOS）](#1-新环境首次部署与编译pc--机器狗-gos)
- [2. 功能 1：录图的启动与停止（建图 + Rosbag2）](#2-功能-1录图的启动与停止建图--rosbag2)
- [3. 功能 2：拉取录好的地图 / Rosbag 与推送路线](#3-功能-2拉取录好的地图--rosbag-与推送路线)
- [4. 功能 3：控制台网页的启动与操作](#4-功能-3控制台网页的启动与操作)
- [5. 功能 4：仿真运行（3 种方式）](#5-功能-4仿真运行3-种方式)
- [6. 功能 5：先验地图重定位（3 种方式）](#6-功能-5先验地图重定位3-种方式)
- [7. 功能 6：实机操作与 Mode 3 避障跟随路径](#7-功能-6实机操作与-mode-3-避障跟随路径)
- [8. 停机收尾与常见卡点速查](#8-停机收尾与常见卡点速查)

---

## 1. 新环境首次部署与编译（PC + 机器狗 GOS）

### 1.1 电脑端（Ubuntu 22.04 / WSL2 + ROS 2 Humble）克隆与编译

> **前置要求**：已安装 Ubuntu 22.04 + ROS 2 Humble。若仅用电脑打开离线网页选点（不跑 ROS 2 仿真），只要装好 `python3`、`numpy`、`pyyaml` 即可跳过步骤 2~4。

**执行位置：【PC / WSL 终端】**（Windows 用户先在 PowerShell 敲 `wsl` 进入）

```bash
# 1. 进入你准备存放代码的父目录并克隆仓库
cd ~
git clone -b ros2-m20pro-deploy https://github.com/Mjwy2233/fyp-scan-simulation.git
cd fyp-scan-simulation/ros2_m20pro_deploy
pwd   # 记下这里输出的路径，即下文的 <你的电脑仓库路径>

# 2. 一键检查并安装全部系统、ROS 2 与 Python 依赖
./scripts/m20_pc.sh setup --sim

# 3. 编译完整 16 个 ROS 2 包（隔离在 ./build 与 ./install，不污染系统）
./scripts/m20_pc.sh build sim

# 4. 运行单元测试与 C++/Launch 测试确认环境正常
./scripts/m20_pc.sh test --colcon
```

### 1.2 配置电脑连接机器狗网络（每台新电脑只需做一次）

1. 将电脑 WiFi 连接到机器狗热点（网关为 `10.21.41.1`）。
2. 添加访问机器狗内部 `10.21.31.x` 网段的静态路由：
   - **执行位置：【Windows PowerShell（管理员）】**
     ```powershell
     route add 10.21.31.0 mask 255.255.255.0 10.21.41.1 metric 5
     ```
   - **执行位置：【Linux 电脑终端】**（原生 Ubuntu 用户执行）
     ```bash
     sudo ip route replace 10.21.31.0/24 via 10.21.41.1
     ```
3. 验证能否连通 GOS 与 NOS（默认密码均为单个英文单引号 `'`）：
   - **执行位置：【PC / WSL 终端】**
     ```bash
     ssh user@10.21.31.104 "hostname && uname -m"
     ssh user@10.21.31.106 "systemctl is-active multicast-relay.service"
     ```
   - 核对：GOS 返回 `aarch64`，NOS 返回 `active`（且 GOS 上 `ssh user@10.21.31.104 "systemctl is-active rsdriver.service"` 也应为 `active`）。

### 1.3 机器狗 GOS (`10.21.31.104`) 首次离线部署与编译

> 若该台机器狗已导入过 `m20-scan-planner:humble-arm64` 镜像，可直接跳过镜像构建与 `docker load`，只跑代码同步与编译。

#### 第一步：在有网电脑打包离线镜像并同步代码到 GOS

**执行位置：【PC / WSL 终端】**

```bash
cd <你的电脑仓库路径>

# 1. 有网环境下构建 ARM64 离线 Docker 镜像包（仅首次或修改 Dockerfile 时做一次）
./scripts/m20_pc.sh build-arm64-image

# 2. 切回连接机器狗 WiFi 后，上传镜像包与同步仓库代码到 GOS
./scripts/m20_pc.sh push-arm64-image
./scripts/m20_pc.sh sync-code
```

#### 第二步：登录 GOS 导入镜像、拉起持久容器并编译

**执行位置：【Windows PowerShell】或【PC / WSL 终端】→ 先 SSH 登录 GOS**

```bash
ssh user@10.21.31.104
```

进入 `user@host.v1.4` 提示符后——**执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 1. 导入离线镜像（仅首次做一次）
sudo docker load < /var/opt/robot/data/fyp_nav_ws/m20-scan-planner-arm64.tar.gz

# 2. 拉起持久容器 (CPUs 4-7) 与 IMU 跨 RMW 转发
./scripts/m20_gos.sh up

# 3. 机载编译 10 个真机核心包（首次全量约 3-5 分钟；后续仅改规划/配置/网页可跑 ./scripts/m20_gos.sh build --fast 秒级增量编）
./scripts/m20_gos.sh build

# 4. 传感器体检（需看到 /LIDAR/POINTS ~10Hz、/m20/imu ~200Hz 且 PASSED）
./scripts/m20_gos.sh check 5

# 5. 底盘体检（用遥控器让狗站起并切到【导航模式 + RL(17)】，核对 HES=False 且 PASSED）
./scripts/m20_gos.sh check-chassis 5
```

---

## 2. 功能 1：录图的启动与停止（建图 + Rosbag2）

> 建图与录包在 GOS 后台容器运行，**爬混凝土楼梯途中 WiFi / SSH 断线不会中断录图**。

### 2.1 录图前现场准备
1. 目标楼层楼梯间防火门全部用门挡**撑到全开**；
2. 操作员全程站在机器狗**正后方 ≥ 1.5 m** 跟随，避免挡住后雷达；
3. 将狗放在 1F 宽阔起点，启动录图后**原地静止至日志出现 `Map init done`**，再以 `≤ 0.35 m/s` 缓慢匀速遥控走完全程。

### 2.2 启动录图

**执行位置：【机器狗 GOS 终端】**（若尚未登录，先在电脑终端执行 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 1. 确保容器、IMU 转发与传感器正常
./scripts/m20_gos.sh up
./scripts/m20_gos.sh check 5

# 2. 启动后台防断网建图 + 同步 rosbag2 录制（<你的地图名> 不带 .pcd 后缀）
./scripts/m20_gos.sh map-start <你的地图名>

# 3. 查看日志确认初始化完成（看到 "Map init done" 后即可起步）
./scripts/m20_gos.sh logs step0 -f
# 按 Ctrl+C 仅退出日志查看，不会停止后台建图！
```

### 2.3 停止录图与自动校验

遥控走完并回到安全位置停稳后，重新连接机器狗 WiFi：

**执行位置：【机器狗 GOS 终端】**（若 SSH 已断开，重新执行 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 优雅停止建图与录包，自动合并保存 <你的地图名>.pcd 并运行完整度校验
./scripts/m20_gos.sh map-stop

# 确认节点全部退出、地图与录包已落盘
./scripts/m20_gos.sh status
```

- **成功标志**：输出 `Final map saved to: /ws/data/maps/<你的地图名>.pcd` 且校验 `Status : PASSED`。

---

## 3. 功能 2：拉取录好的地图 / Rosbag 与推送路线

> 以下拉取/推送操作**全部在电脑端运行**，先确认提示符是电脑 WSL/Ubuntu，不要在 GOS 里敲 `m20_pc.sh`。

**执行位置：【PC / WSL 终端】**（Windows 用户先在 PowerShell 敲 `wsl` 进入）

```bash
cd <你的电脑仓库路径>

# 1. 查看 GOS 上当前保存的所有地图 (.pcd)、录包 (bags/) 和路线 (routes/)
./scripts/m20_pc.sh gos-list

# 2. 拉取录好的 PCD 地图到电脑 data/maps/（拉完自动校验）
./scripts/m20_pc.sh pull-map --latest            # 拉取最新录制的地图
./scripts/m20_pc.sh pull-map <你的地图.pcd>      # 拉取指定名称地图
./scripts/m20_pc.sh pull-map --all               # 拉取全部地图

# 3. 拉取录好的 rosbag2 数据包到电脑 data/bags/（支持断点续传）
./scripts/m20_pc.sh pull-bag --latest            # 拉取最新录包
./scripts/m20_pc.sh pull-bag <你的录包目录名>    # 拉取指定录包
./scripts/m20_pc.sh pull-bag --all               # 拉取全部录包

# 4. (可选) 检查拉回来的 rosbag2 内容
source /opt/ros/humble/setup.bash
ros2 bag info data/bags/<你的录包目录名>

# 5. (反向推送) 在电脑网页选好路线后，推回机器狗 GOS
./scripts/m20_pc.sh push-routes --all            # 推送全部路线 YAML 与楼梯间 JSON
./scripts/m20_pc.sh push-routes <你的路线.yaml>  # 仅推送单条路线
./scripts/m20_pc.sh push-map <你的地图.pcd>      # 推送电脑本地地图到 GOS
```

---

## 4. 功能 3：控制台网页的启动与操作

### 4.1 电脑端离线启动（选点、标楼梯、离线仿真，无需连狗/无需 ROS 2）

**执行位置：【PC / WSL 终端】**

```bash
cd <你的电脑仓库路径>
ls data/maps/                              # 查看电脑本地有哪些 .pcd 地图
./scripts/m20_pc.sh editor <你的地图.pcd> 8088
```

- 电脑浏览器打开：**`http://127.0.0.1:8088`**

### 4.2 机器狗 GOS 在线启动（实时重定位、实机下发路线、在线急停）

- **情况 A（推荐）**：启动第 7 节的 `nav-dryrun` 或 `nav-live` 时，网页会自动在 `8088` 端口一起拉起，无需单独开 `editor`。
- **情况 B（仅做重定位/看图，不启动规划器）**：

**执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh reloc-start <你的地图.pcd>
./scripts/m20_gos.sh editor <你的地图.pcd> 8088
```

- 电脑连上机器狗 WiFi 后，浏览器打开：**`http://10.21.31.104:8088`**
- **重要避坑**：若没有先启动 `reloc-start` / `nav-dryrun` / `nav-live` 就直接点网页里的「设起点/重定位」，会提示 `当前无节点订阅 /initialpose`。

### 4.3 控制台网页 6 步标准操作

1. **核对地图与楼层**：左上角切换 `<你的地图.pcd>`；在右侧「楼层信息」核对自动识别的各层高程（有偏差可点「✎ 编辑高程」或「↻ 自动重测」）。
2. **标定楼梯间（跨楼层每张图只需做一次，自动持久化保存）**：
   - 切到右侧「楼梯间信息」→ 点击「**✦ 自动标定**」（或「全部标定」），等待自动算出无碰撞 3D 楼梯路径；
   - 若自动标定受杂物干扰，改用顶部「框选楼梯间」拖框 +「标定楼梯口」分别在相邻两层点出下/上楼梯口再保存。
3. **选平层/跨层路径**：
   - **多点折线（推荐）**：点「**✏️ 选平层路径**」→ 在起点楼层点途经点 → 切目标楼层点终点 → 点右侧「**🔗 一键联通多层路径**」；
   - **单点目标**：点「**🎯 单点目标**」→ 直接在地图目标位置点一下（会自动从当前机器狗位置出发规划）。
4. **3D 检查与剖面核对**：切顶部「**3D 全图 (RViz View)**」确认路径居中不穿墙；查看左下角高程剖面平滑无突变。
5. **保存与同步（离线编辑时）**：填好文件名点「**💾 保存 YAML**」（或「**⇄ 双保存**」同时生成返程 `_rev.yaml`）；随后在【PC / WSL 终端】执行 `./scripts/m20_pc.sh push-routes --all` 推上 GOS。
6. **执行与清屏重置**：
   - 离线仿真：切「**仿真模式 (SIMULATION)**」→ 点绿色主按钮运行动画；
   - 实机执行：切「**实机模式 (REAL ROBOT)**」→ 点「**刷新自检**」确认绿色 `LIVE 就绪` → 点绿色「**▶ 开始执行**」；
   - **跑完一趟换新路线**：点击「**🗑 全部清空**」（自动清空旧航点、旧绿轨与旧蓝线，也可按 `F5` 刷新浏览器）；紧急情况随时点右上角红色「**急停 E-STOP**」。

---

## 5. 功能 4：仿真运行（3 种方式）

> 全部仿真均在电脑端运行，不连接机器狗底盘。

**执行位置：【PC / WSL 终端】**（Windows 用户先在 PowerShell 敲 `wsl` 进入）

```bash
cd <你的电脑仓库路径>
ls data/maps/     # 查看可用 <你的地图.pcd>
ls data/routes/   # 查看可用 <你的路线.yaml>
```

### 方式 1：网页端轻量闭环仿真（无需 ROS 2）
```bash
cd <你的电脑仓库路径>
./scripts/m20_pc.sh editor <你的地图.pcd> 8088
```
浏览器打开 `http://127.0.0.1:8088` → 载入 `<你的路线.yaml>` 或现场选点 → 切「仿真模式」→ 点击主按钮观察运动。

### 方式 2：真实 C++ Mode 3 闭环仿真 + 导出 GIF / PNG / JSON（推荐发车前验证每条新路线）
```bash
cd <你的电脑仓库路径>
./scripts/m20_pc.sh sim-route \
  --pcd <你的地图.pcd> \
  --route <你的路线.yaml> \
  --gif sim_out.gif \
  --png sim_out.png \
  --json sim_out.json
```
- 产出文件位于 `data/sim_outputs/`；若旧地图建图时门洞未全开被残影堵住，可追加 `--clear-door-radius 0.50`。
- **通过标准**：JSON 中 `"ok": true`、`"done_reason": "goal_reached"`、`rmse_3d_m < 0.15`。

### 方式 3：完整 ROS 2 + RViz2 演示
```bash
cd <你的电脑仓库路径>

# A) Mode 3 跨层 3D 坡道演示（自带演示图）
./scripts/m20_pc.sh sim-demo3d

# B) Mode 1 二维随机障碍避障演示（在 RViz2 用 "2D Goal Pose" 点目标）
./scripts/m20_pc.sh sim-2d
```
*(无桌面显示器环境可追加 `--no-rviz`。)*

---

## 6. 功能 5：先验地图重定位（3 种方式）

### 方式 1：在建图原点 `(0, 0, 0)` 启动（自动收敛）

**执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh reloc-start <你的地图.pcd>
./scripts/m20_gos.sh editor <你的地图.pcd> 8088
```
将狗放于建图起点且朝向一致，静止 2~3 秒后打开 `http://10.21.31.104:8088` 确认绿色小狗图标与走廊/墙体贴合。

### 方式 2：非原点起跑时直接传入 `--init-pose`（推荐换起点重启时使用）

**执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 仅启动重定位（误差在 ±1.5m、±30° 内均可自动 ICP 收敛）
./scripts/m20_gos.sh reloc-start <你的地图.pcd> --init-pose "<初始位姿>"

# 或在启动空跑/实车导航时直接带入（省去手动重定位，首帧无残影）
./scripts/m20_gos.sh nav-dryrun --pcd <你的地图.pcd> --init-pose "<初始位姿>" --port 8088
```

### 方式 3：网页端拖拽 3D `/initialpose` 实时重定位（推荐现场微调）

前提：GOS 上已经启动了 `reloc-start`、`nav-dryrun` 或 `nav-live`。

1. 电脑浏览器打开 `http://10.21.31.104:8088`，先切换到机器狗当前所在楼层切片；
2. 点击工具栏「**🧭 设起点/重定位**」；
3. 在地图上**点击机器狗实际物理位置并按住拖动指向车头朝向**，松手即下发 3D `/initialpose`；
4. 让机器狗保持静止约 2 秒，确认绿色小狗与红色实时墙体体素和蓝色先验墙体重合即可。

---

## 7. 功能 6：实机操作与 Mode 3 避障跟随路径

**当前版本**　首次部署必须全量编译。优先用已核对地图和网页单点目标。导航在线时切图需重启对应的定位与导航。`--gait stair` 会让区外也用楼梯步态。旧图 stage1 至 stage3 不能直接执行。

网页下发后先看“等待规划器接收”，再看跟踪、保护和终态。只有当前任务的规划器回执“已到达原目标并停稳”才代表完成。任务未到位、定位丢失、起点不符、长期无进展均需现场复核。详见[现场复测说明](M20_FIELD_UPDATE.md)。

> **实机操作 4 条安全铁律（严守「先空跑、后上车」）**：
> 1. 实车 `nav-live` 前必须先**停止 NOS 原厂 `planner.service`**，防止双源抢控 `/NAV_CMD`；
> 2. 遥控器保持机器狗处于 **导航模式 + RL 控制 (`state=17`)**；
> 3. 现场安全员全程手握实体遥控器急停，电脑操作员紧盯网页 `http://10.21.31.104:8088`；
> 4. **关节温控注意**：若遥控器弹出某关节过温预警，**立即暂停并让狗趴下（或休眠）卸力散热 5~10 分钟**，待警告消失后再起身继续跑，切勿带预警硬跑长途。

### 第 1 步：停止 NOS 原厂规划服务

**执行位置：【机器狗 NOS 终端】**（或直接在【PC / WSL 终端】用封装命令）

- **方法 A（推荐，在【PC / WSL 终端】执行）**：
  ```bash
  cd <你的电脑仓库路径>
  ./scripts/m20_pc.sh nos-planner stop
  ./scripts/m20_pc.sh nos-planner is-active   # 必须显示 inactive
  ```
- **方法 B（直接登录【机器狗 NOS 终端】执行）**：
  ```bash
  ssh user@10.21.31.106
  sudo systemctl stop planner.service
  systemctl is-active planner.service         # 必须显示 inactive
  exit
  ```

### 第 2 步：开机底座与传感器/底盘双体检（不动车）

**执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

./scripts/m20_gos.sh up               # 启动容器与 IMU 转发
./scripts/m20_gos.sh check 5          # 要求 PASSED (/LIDAR/POINTS ~10Hz, /m20/imu ~200Hz)
./scripts/m20_gos.sh check-chassis 5  # 要求 PASSED (RL=17, HES=False)
```

### 第 3 步：空跑预演 `nav-dryrun`（仅发 `/cmd_vel_dryrun`，绝不驱动底盘）

**执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 方式 A：网页交互选点发车（不预传 --route，最常用）
./scripts/m20_gos.sh nav-dryrun --pcd <你的地图.pcd> --gait flat --port 8088

# 方式 B：预加载已有路线自动校验演练（保留区域切换）
# ./scripts/m20_gos.sh nav-dryrun --pcd <你的地图.pcd> --route <你的路线.yaml> --gait flat --port 8088
```

打开 `http://10.21.31.104:8088` 核对：
1. 绿色小狗位姿准确、红色实时障碍墙体与蓝色先验地图墙体贴合（如不在原点，先按第 6 节方式 3 重定位）；
2. 手动遥控慢走 1~2 m，确认网页小狗同步平滑移动且不飘移；
3. （可选）在 GOS 终端跑一次规划活检：`./scripts/m20_gos.sh check-plan 6 --require-bspline`。

### 第 4 步：切换实车闭环运行 `nav-live`（解锁 `/NAV_CMD`）

> **重要避坑**：在网页里把开关点成「实机模式」**不会**解锁底盘！必须回到 GOS 终端改用 `nav-live` 启动，看到网页右侧自检变成绿色 **`LIVE 就绪`** 狗才会动。

**执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 情况 1：纯平层走廊导航与避障测试（--gait flat，带入当前小狗坐标可免去重新定位）
./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> --gait flat --init-pose "<初始位姿>" --port 8088

# 情况 2：跨楼层爬楼梯导航（平地用 flat，已标定楼梯区自动切换）
# ./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> --gait flat --init-pose "<初始位姿>" --port 8088

# 情况 3：直接自动执行已校验好的路线 YAML（追加 --route <你的路线.yaml>）
# ./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> --route <你的路线.yaml> --gait flat --port 8088
```

等约 5 秒后，在电脑浏览器按 **`F5` 刷新 `http://10.21.31.104:8088`**：
1. 点「**刷新自检**」，核对右侧 `PREFLIGHT`：**重定位**绿色、`LIVE 就绪 · RL(17)` 绿色、**急停链路**绿色；
2. 核对顶栏步态自动切到 `agile_flat(0x3002)` 或 `agile_stair(0x3003)`；
3. 在地图上点选「单点目标」或「选平层路径 → 一键联通多层路径」（或载入已有 `<你的路线.yaml>`）→ 确认路径无穿墙 → 安全员握稳遥控器急停 → 点击绿色「**▶ 开始执行**」；
4. **避障复测**先在隔离平地用软障碍测试。记录换轨、制动和回线。通路不足时应停住，禁止以调小膨胀或删地图点来换取通行。

### 附：现场手动遥控示教录路线（可选，替代网页选点）

**执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh reloc-start <你的地图.pcd>
./scripts/m20_gos.sh route-record <你的路线名> <你的地图.pcd>
# 按键: 空格/回车=打点(实时落盘), f=平地锁高, u=撤销, l=列表, q=保存并自动生成反向路线与校验
```

---

## 8. 停机收尾与常见卡点速查

### 8.1 每次测试结束的标准化收尾

**第 1 步 — 执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh stop     # 优雅停止导航/建图/重定位（自动发零速）
# 若当天彻底收工，可继续执行 ./scripts/m20_gos.sh down 关闭 IMU 转发
```

**第 2 步 — 如需恢复原厂 App 自主导航，执行位置：【PC / WSL 终端】**

```bash
cd <你的电脑仓库路径>
./scripts/m20_pc.sh nos-planner start
```

### 8.2 修改代码后快速同步并更新到 GOS（仅需约 30 秒）

**第 1 步 — 执行位置：【PC / WSL 终端】**

```bash
cd <你的电脑仓库路径>
./scripts/m20_pc.sh sync-code
```

**第 2 步 — 执行位置：【机器狗 GOS 终端】**

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh build --fast   # 仅改动 scan_planner/配置/网页时用秒级编译
# 若改动了 Super-LIO 或 drdds，则运行全量编译: ./scripts/m20_gos.sh build
```

### 8.3 新手高频卡点与报错速查

| 遇到的现象 / 报错 | 原因 | 直接解决办法 |
| :--- | :--- | :--- |
| `-bash: ./scripts/m20_pc.sh: No such file or directory` | 在 GOS 终端里敲了 PC 脚本，或者没 `cd` 进仓库目录 | 先看提示符：`m20_pc.sh` 只能在【PC/WSL】的 `cd <你的电脑仓库路径>` 下跑；`m20_gos.sh` 只能在【GOS】的 `cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2` 下跑 |
| 网页报错：`当前无节点订阅 /initialpose` | 只开了独立 `editor`，没有启动重定位或导航栈 | 在【GOS 终端】先跑 `./scripts/m20_gos.sh reloc-start <你的地图.pcd>`（或直接跑 `nav-dryrun` / `nav-live`） |
| 网页自检提示：`DRYRUN 空跑模式（底盘不会移动）` | GOS 后台还是用 `nav-dryrun` 启动的，网页切「实机模式」不会解锁底盘 | 在【GOS 终端】改用 `./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> ...` 启动，再 `F5` 刷新网页看到绿色 `LIVE 就绪` |
| 网页急停栏显示黄色：`防窜车锁：请重新点击开始执行` | 不是故障！触发过急停或手动高速移车后，底盘锁零速防按旧轨迹窜车 | 无需重启，直接选好新路线点「**开始执行**」，锁会自动解除并变绿 |
| 跑完一趟后页面还留着旧绿线/旧航点 | 浏览器保留了上一趟路径与轨迹缓存 | 点击网页右侧「**🗑 全部清空**」（或直接按 `F5` 刷新网页）即可彻底清屏 |
| `nav-live` 下发路线后狗原地不动 | ① 没切导航模式/RL(17)；② 正在静止自动切步态（约 1 秒）；③ 没停 NOS `planner.service` | 依次跑 GOS `./scripts/m20_gos.sh check-chassis 5`、GOS `./scripts/m20_gos.sh logs step1` 与 PC `./scripts/m20_pc.sh nos-planner is-active` |
| 遥控器弹出「某关节温度过高警告」 | 长时间站立静态抗重力或连续行走导致电机升温 | **立刻停止发车**，用遥控器让狗**趴下或休眠**卸力散热 5~10 分钟，警告消失后再起身继续 |
| 网页打不开 `http://10.21.31.104:8088` | 没连狗 WiFi、没配 `10.21.31.0/24` 静态路由、或 GOS 上没启动导航/编辑器 | 核对第 1.2 节静态路由；在【GOS 终端】跑 `./scripts/m20_gos.sh status` 与 `./scripts/m20_gos.sh logs editor` |
