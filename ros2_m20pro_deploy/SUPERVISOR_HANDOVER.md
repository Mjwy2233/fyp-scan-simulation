# 山猫 M20 Pro 多楼层自主导航系统——项目交接文档 (`SUPERVISOR_HANDOVER.md`)

> **2026-12-18 更新**　请先读 [M20 现场复测说明](M20_FIELD_UPDATE.md)。此次修改涉及 Super-LIO、GridMap 和跟踪控制，需要全量编译。默认平地步态，已标定楼梯区切换步态。旧图存在被拦截的路线，先做空跑验证。

> **文档定位**：本文档面向接手本项目的导师与后续研发同学，系统汇总**交付成果、仓库结构、系统与 DDS 全链路架构、核心算法改动边界、实机工程调优记录**以及**标准化全流程操作步骤**。  
> 日常现场实操（不含架构原理的精简步骤速查）可直接查阅 **[OPERATION_MANUAL.md](OPERATION_MANUAL.md)**。

---

## 目录

- [1. 项目交付状态与实机验证总结](#1-项目交付状态与实机验证总结)
- [2. 仓库目录结构与核心脚本分工](#2-仓库目录结构与核心脚本分工)
- [3. 系统全链路架构与多板卡 DDS 拓扑](#3-系统全链路架构与多板卡-dds-拓扑)
- [4. 核心规划原理、改动边界与实机关键调优](#4-核心规划原理改动边界与实机关键调优)
- [5. 标准化端到端操作步骤（接手复现指南）](#5-标准化端到端操作步骤接手复现指南)
- [6. 验收检查清单与后续扩展建议](#6-验收检查清单与后续扩展建议)

---

## 1. 项目交付状态与实机验证总结

本项目基于上游 ROS 2 Humble 移植版 `SCAN-Planner` 与 `Super-LIO`，面向 **云深处 山猫 M20 Pro（Lynx M20 Pro）** 轮足机器人完成室内平层与跨楼层自主导航全链路工程化部署，核心已交付能力如下：

1. **防断网机载建图与数据同步（Step 0）**：在 GOS（RK3588 ARM64）持久 Docker 容器内后台运行 `Super-LIO` 建图 + `ros2 bag record`，混凝土楼梯间 WiFi 断连不中断录图；电脑端一键拉取 `.pcd` 地图与 `rosbag2` 并自动完整性校验。
2. **先验地图 3D 重定位（`SuperLIOReLoc`）**：适配 M20 双 96 线合并点云（`LID_TYPE::ROBOSENSE = 8`），支持原点自动收敛、非原点 `--init-pose` 启动与 Web 控制台实时拖拽 `/initialpose` 重定位，且已消除 RK3588 队列积压与 ESKF 发散风险。
3. **纯离线 / 机载双模 Web 控制台 v2（端口 `:8088`）**：零外网 CDN 依赖，支持自动分层识别与高程微调、楼梯间一键 3D 体素 A\* 自动标定、跨楼层一键联通 Mode 3 路径、WebGL 3D 全图预览、高程剖面校验、离线动画预演与实机在线起跑自检/急停。
4. **全程 Mode 3 统一避障与底盘安全桥接**：平层与楼梯全程统一 `navi_mode = 3`，不切换导航模式；通过 `base_link_cloud_filter_node`（零外参自遮挡裁剪 + 5 cm 体素去重）对接原版 3D 局部规划器；通过 `twist_to_nav_cmd_bridge.py` 对接 M20 官方 `drdds` 底盘接口（`/NAV_CMD`、`/GAIT`、`/MOTION_INFO`、`/HES_STATUS`），支持楼梯间包围盒自适应步态与限速、三层急停与防窜车锁。
5. **已通过的验证记录**：
   - **自动化测试**：`scan_planner` 28 项 Python 单元测试 + C++ gtest + ROS 2 Launch 集成测试全部通过；
   - **真实 C++ Mode 3 闭环仿真**：基于实测多楼层 PCD（1F 平层 + 1F→2F 折返楼梯）闭环仿真通过并输出轨迹指标与动图；
   - **山猫 M20 Pro 实机验证**：已完成 Step 0 实机多楼层建图、先验地图重定位（机载真实 `/lio/odom` 延迟 `~70 ms`）、`nav-live` 平层走廊闭环跟随（3D 跟踪误差 `~0.02 m`）及实时动态避障验证，并针对现场发现的避障延迟完成了 4 项端到端提速优化。

---

## 2. 仓库目录结构与核心脚本分工

### 2.1 四个标准化入口脚本

所有零散历史脚本已收敛为 4 个入口（无任何个人电脑硬编码路径，兼容任意克隆目录名）：

| 脚本 | 执行终端 | 核心职责 |
| :--- | :--- | :--- |
| **`scripts/setup_env.sh`** | 【PC / WSL 终端】 | 检测并一键安装 Ubuntu 22.04 + ROS 2 Humble 全部系统/C++/Python 依赖（`--sim` / `--real` / `--gpu` / `--check`） |
| **`scripts/m20_pc.sh`** | 【PC / WSL 终端】 | 电脑端总控：编译、测试、离线 Web 控制台、C++ Mode 3 / RViz 仿真、拉取 GOS 地图与 rosbag、推送路线/代码/ARM64 镜像、停启 NOS 原厂 `planner.service` |
| **`scripts/m20_gos.sh`** | 【机器狗 GOS 终端】 | 机载防断网总控：持久 ARM64 Docker 容器（绑定 RK3588 大核 `4-7`）、`/IMU -> /m20/imu` 跨 RMW 转发、全量/秒级增量编译、传感器/底盘/规划体检、建图启停、重定位、在线控制台与空跑/实车导航 |
| **`deploy.sh`** | 电脑或 GOS 容器内 | 底层环境隔离构建与 ROS 2 Launch 启动引擎（由上述脚本调用，也可单独调用） |

### 2.2 完整仓库目录树

```text
<REPO_ROOT>/                            # 任意克隆目录名均支持 (默认 SCAN-Planner-Ros2)
├── SUPERVISOR_HANDOVER.md              # 本文档：导师接手总览（架构、调优记录、完整操作流程）
├── OPERATION_MANUAL.md                 # 新手极简纯操作流程手册（仅保留分步命令与避坑速查）
├── FIELD_TEST_3STAGE_PLAN.md           # 实地三阶段安全验收执行清单
├── DEPLOYMENT_PLAN.md                  # 网络隔离、DDS 架构与 S0-S5 工程设计基线
├── README_FYP.md                       # FYP 架构改造要点与核心算法自查说明
├── REPRODUCE_ON_M20.md                 # 机载 GOS 精简复现速查
├── README.md                           # 仓库首页导航 + 上游原版 SCAN-Planner 说明
├── deploy.sh                           # 底层隔离编译与启动引擎
├── scripts/
│   ├── setup_env.sh                    # 新环境依赖检查与一键安装
│   ├── m20_pc.sh                       # 电脑端 / WSL 工作站统一总控脚本
│   └── m20_gos.sh                      # 机器狗 GOS (10.21.31.104) 防断网总控脚本
├── docker/
│   ├── Dockerfile.m20_humble           # GOS (RK3588 ARM64) 离线部署 Docker 镜像定义
│   └── cyclonedds_m20.xml              # M20 Pro 实测验证的 CycloneDDS 配置文件
├── data/
│   ├── maps/                           # 先验 PCD 点云地图（实机录制样本与校验用图）
│   ├── routes/                         # Mode 3 3D 路线 YAML 与楼梯间包围盒 *.stairwell_zones.json
│   ├── bags/                           # (Git 忽略) 从 GOS 拉取的 rosbag2 数据包目录
│   ├── logs/                           # (Git 忽略) 本地运行日志
│   └── sim_outputs/                    # (Git 忽略) C++ Mode 3 仿真导出的 GIF / PNG / JSON 指标
└── src/
    ├── drdds/                          # 山猫 M20 Pro 官方底盘接口消息包 (12 个 .msg)
    ├── localization/                   # Super-LIO (basic + super_lio) 建图与先验重定位包
    │   ├── UPSTREAM_PIN.md             # 上游版本锁定与 GPL-3.0 说明
    │   ├── basic/                      # Super-LIO 公共数据结构与工具
    │   └── super_lio/                  # 建图/重定位核心 (含 RoboSense 解析、队列限深、ESKF 自停)
    ├── planner/                        # SCAN-Planner 核心规划栈
    │   ├── plan_env/                   # [原版 0 行改动] 3D 滑动窗口占据地图 (GridMap)
    │   ├── path_searching/             # [原版 0 行改动] 投影 A* 路径搜索
    │   ├── bspline_opt/                # [原版 0 行改动] 均匀 B-spline 轨迹优化
    │   ├── traj_utils/                 # [原版 0 行改动] 轨迹可视化与工具
    │   ├── scan_planner_msgs/          # 自定义 Bspline / DataDisp 消息
    │   └── plan_manage/                # 统一集成与部署包
    │       ├── config/                 # planner.yaml(原版未改数值), planner_m20.yaml, m20_cloud_filter.yaml,
    │       │                           # nav_cmd_bridge.yaml, step0_mapping.yaml, step1_navigation.yaml 等
    │       ├── launch/                 # step0_mapping, step1_navigation, run, simulator, rviz
    │       ├── src/                    # 原版规划节点 + 新增 base_link_cloud_filter_node / dual_lidar_fusion_node
    │       ├── scripts/                # map_route_editor.py, stairwell_planner.py, twist_to_nav_cmd_bridge.py,
    │       │                           # m20_imu_relay.py, odom_to_tf.py, m20_sensor_check.py, m20_field_diag.py,
    │       │                           # route_recorder.py, reference_path_publisher.py, save_map.py,
    │       │                           # validate_map.py, validate_route.py, sim_mode3_route.py 等
    │       ├── web/                    # map_route_editor.html (零外网依赖 WebGL 3D 控制台前端)
    │       └── test/                   # 28 项 Python 单元测试 + C++ gtest + Launch 集成测试
    └── simulator/                      # PC 仿真包 (local_sensing, map_generator, mockamap, Utils/*)
```

---

## 3. 系统全链路架构与多板卡 DDS 拓扑

### 3.1 山猫 M20 Pro 三计算板硬性分工约束

山猫 M20 Pro 内部搭载三块规格相同的 RK3588（8 核 ARM64，16 GB RAM）计算板，必须严格遵守官方资源隔离红线：

| 板卡 | 内网 IP | 出厂原生职责 | 本项目部署原则 |
| :--- | :--- | :--- | :--- |
| **AOS（运控板）** | `10.21.31.103` | 底层 RL 运动控制、`/IMU` 发布、`/NAV_CMD` & `/GAIT` 执行 | **严禁登录改动或部署任何自定义节点** |
| **NOS（导航板）** | `10.21.31.106` | `multicast-relay.service`（跨网段 DDS 中继）与原厂 `planner.service` | 保持 `multicast-relay` 开启；仅在跑 `nav-live` 前停 `planner.service`、结束后恢复 |
| **GOS（通用计算板）** | `10.21.31.104` | `rsdriver.service`（双 96 线雷达拼接 `/LIDAR/POINTS`，保持 `send_separately: false`） | **本系统全部节点运行于此**（ARM64 持久 Docker 容器，绑定大核 `--cpuset-cpus=4-7`，数据落 `/var/opt/robot/data/fyp_nav_ws/data`） |

### 3.2 跨版本 DDS 与全链路数据流框图

由于 M20 出厂宿主机基于 Foxy/FastDDS-2.x，而本系统容器为 ROS 2 Humble，经实机验证采用**“主栈 CycloneDDS + 轻节点 FastDDS”混合方案**：
- **主栈**（`Super-LIO`、`base_link_cloud_filter_node`、`scan_planner_node`、`closed_loop_controller`、`map_route_editor`、`ros2 bag`）：`rmw_cyclonedds_cpp` + `docker/cyclonedds_m20.xml`（直收 `/LIDAR/POINTS` 10 Hz）；
- **IMU 转发**（`m20_imu_relay.py`）与 **底盘桥接**（`twist_to_nav_cmd_bridge.py`）：`rmw_fastrtps_cpp`（直连 AOS `/IMU` 200 Hz 与 `/NAV_CMD`、`/GAIT`、`/MOTION_INFO`、`/HES_STATUS`）。

```mermaid
flowchart LR
  subgraph M20["山猫 M20 Pro 硬件层 (AOS 10.21.31.103 / NOS 10.21.31.106)"]
    LIDAR["/LIDAR/POINTS\n(10Hz, 双96线已拼接至 base_link)"]
    IMU["AOS /IMU\n(200Hz FastDDS)"]
    AOS["AOS 底盘控制\n/MOTION_INFO /MOTION_STATE /HES_STATUS\n/NAV_CMD /GAIT"]
  end

  subgraph GOS["GOS 计算板 (10.21.31.104 · ARM64 Docker CPUs 4-7)"]
    RELAY["m20_imu_relay.py\n(FastDDS -> /m20/imu)"]
    LIO["Super-LIO\nsuper_lio_node (建图)\nrelocation_node (先验重定位)"]
    FILT["base_link_cloud_filter_node\n(零外参自遮挡裁剪 + 5cm体素去重\n+ 5.3m远距清障射线截断)"]
    PLAN["scan_planner_node\n(全程 Mode 3 · 6×6×3.6m 滑动体素\n3D B-spline 局部避障重规划)"]
    CTRL["closed_loop_controller\n(航向冻结转向 + 滞后配速 -> /cmd_vel)"]
    BRIDGE["twist_to_nav_cmd_bridge.py\n(FastDDS · 步态状态机/死区/楼梯限速\n/三层急停/Odom看门狗)"]
    WEB["map_route_editor.py + HTML\n(Web 控制台 :8088 · 订阅原始 /grid_map/occupancy)"]
  end

  IMU --> RELAY --> LIO
  LIDAR --> LIO
  LIDAR --> FILT -->|"/m20/lidar/points_filtered"| PLAN
  LIO -->|"/lio/odom (~70ms)"| PLAN
  LIO -->|"/lio/odom"| CTRL
  LIO -->|"/lio/odom"| BRIDGE
  LIO -->|"/lio/odom"| WEB
  WEB -->|"/initialpose (3D重定位)"| LIO
  WEB -->|"/initial_path (Mode 3路线)"| PLAN
  WEB -->|"/m20/editor_estop & zones"| BRIDGE
  PLAN -->|"/planning/bspline"| CTRL
  PLAN -->|"/grid_map/occupancy"| WEB
  CTRL -->|"/cmd_vel"| BRIDGE
  BRIDGE <-->|"dryrun: /cmd_vel_dryrun\nlive: /NAV_CMD & /GAIT"| AOS
```

---

## 4. 核心规划原理、改动边界与实机关键调优

### 4.1 核心算法零改动边界说明

- **严格 0 行改动模块**（与上游 `main` 分支完全一致）：
  - `src/planner/plan_env/`（3D 滑动体素地图与射线追踪）
  - `src/planner/path_searching/`（投影 A\*）
  - `src/planner/bspline_opt/`（均匀 B-spline 轨迹优化）
  - `src/planner/traj_utils/`
  - `src/planner/plan_manage/src/{scan_planner_node.cpp, scan_replan_fsm.cpp, planner_manager.cpp, open_loop_controller.cpp, go2_kinematic_sim.cpp, go2_gait_publisher.cpp}`
  - `src/planner/plan_manage/config/planner.yaml`（全部默认数值保持原版，仅补全中文注释；真机参数通过独立叠加文件 `planner_m20.yaml` 生效）
- **可控实机扩展点**：
  - `src/planner/plan_manage/src/closed_loop_controller.cpp`：追加了 M20 实机安全扩展（轨迹走完后自动释放旧目标防复燃、机身滞后超 `max_tracking_lag` 时冻结轨迹时间轴防切角撞墙、支持可选倒车滞回 `allow_reverse`，均默认兼容原版仿真）；
  - 其余全部 M20 适配均以独立新增节点/脚本/配置实现（`base_link_cloud_filter_node.cpp`、`twist_to_nav_cmd_bridge.py`、`map_route_editor.py`、`stairwell_planner.py` 等）。
- **一键自查命令**（在【PC / WSL 终端】执行）：
  ```bash
  cd <你的电脑仓库路径>
  git diff --stat main -- \
    src/planner/plan_env src/planner/path_searching src/planner/bspline_opt src/planner/traj_utils \
    src/planner/plan_manage/src/scan_planner_node.cpp \
    src/planner/plan_manage/src/scan_replan_fsm.cpp \
    src/planner/plan_manage/src/planner_manager.cpp \
    src/planner/plan_manage/src/open_loop_controller.cpp \
    src/planner/plan_manage/src/go2_kinematic_sim.cpp \
    src/planner/plan_manage/src/go2_gait_publisher.cpp
  # 预期输出为空（0 行改动）
  ```

### 4.2 Mode 3 统一导航与关键几何约定

1. **`base_link` 零二次变换约定**：M20 出厂 `send_separately: false` 时，`/LIDAR/POINTS` 点坐标已在 `base_link`（仅 header 写 `lidar_link`）。`base_link_cloud_filter_node` 仅裁剪机身自遮挡盒 `[-0.46..0.46, -0.30..0.30, -0.38..0.25]` 并重写 `frame_id="base_link"`；`planner_m20.yaml` 强制 `cloud_is_world=false, need_extrinsic=false`；`odom_to_tf.py` 仅发 `world -> base_link`，绝不伪造 `lidar_link` TF。
2. **高度单次叠加约定**：所有 Mode 3 路线 YAML 均存**地面/踏面高度 `z_ground`**，`scan_planner_node` 统一叠加一次 `grid_map.body_height = 0.50 m` 得到质心参考轨迹。
3. **碰撞包络与楼梯自适应**：`planner_m20.yaml` 配置双圆柱半径 `0.30 m`、纵向偏置 `0.22 m`、`z_up = 0.10 m`、`z_down = 0.08 m`；`twist_to_nav_cmd_bridge.py` 监听 `.stairwell_zones.json`，平层限速 `(vx<=0.55, vy<=0.35, vyaw<=0.55)`，进入楼梯间包围盒（含 `0.25 m` 预进入裕度）自动静止切换/锁定敏捷楼梯步态 `0x3003` 并收紧至 `(vx<=0.45, vy<=0.35, vyaw<=0.55)`。

### 4.3 实机踩坑与核心工程调优记录（重要交接资产）

| 问题背景 | 实测根因 | 已落地的工程修复 |
| :--- | :--- | :--- |
| **定位延迟与实机大幅侧偏** | ① `Super-LIO` 的 `ROSWrapper.cpp` 原先无界缓冲 `lidar_buffer_`，在 RK3588 上空闲数分钟可积压 `4.2 s` 旧帧；② `stop_epsilon_yaw=0.12` 将微小纠偏 `3.3×` 抬升至死区 `0.40 rad/s`；③ 后续 `imu_buffer_` 溢出导致 ESKF 发散 | ① `ROSWrapper.cpp` 新增 `lio.ros.max_lidar_buffer: 2` 丢弃过期旧帧（实测 `/lio/odom` 延迟由 `4.2 s` 降至 **`~70 ms`**）；② `super_lio_reloc.cpp` 新增 ESKF 发散自停；③ `nav_cmd_bridge.yaml` 提高 `stop_epsilon_yaw=0.22 / y=0.24`，并收紧 `odom_max_jump_m=0.45`、`odom_max_stamp_lag_sec=0.80` 看门狗；④ `m20_relocation.yaml` 针对 RK3588 调优降采样与哈希分辨率 (`0.30 m`) |
| **避障功能正常但响应延迟偏高** | ① 双 96 线雷达 ~50,000 点/帧（30 m 内）原样涌入单线程 `scan_planner_node` 做射线追踪；② 网页端原订阅 `/grid_map/occupancy_inflate` 迫使单线程以 20 Hz 序列化 ~20 万膨胀点云（`60~100 MB/s`）；③ 原占据概率 `p_min=0.12/p_hit=0.78` 需 3 帧命中才判占据；④ 滑动窗口 `8×8×5 m`（256 万体素）与 `thresh_replan=1.0 m` 偏慢 | ① `base_link_cloud_filter_node` 新增 `0.05 m` 体素去重 + `Z∈[-1.6, 1.6] m` 裁剪 + `5.3 m` 远距射线截断（保留清障射线，单帧点数压至 `~5k`）；② `map_route_editor.py` 改订原始 `/grid_map/occupancy`（体积减 ~50 倍，膨胀发布器 0 订阅零耗时）；③ `planner_m20.yaml` 调优 `p_min=0.25/p_hit=0.88/p_miss=0.22/p_max=0.90/p_occ=0.74`（**2 帧判障、1 帧清残影**）；④ 滑动窗口收紧至 `6×6×3.6 m`、`thresh_replan=0.45 m`、`planning_horizon=2.4 m` |
| **三层安全联锁与硬件保护** | 急停解除后旧轨迹残留易窜车；长时间站立调试关节易升温 | ① 网页红按钮 `TRANSIENT_LOCAL + 5 Hz` 急停 + `estop_wait_new_path` 防窜车锁（需下发新路线才解锁）；② 同步监听硬件 `/HES_STATUS` 与软件 `/MOTION_STATE`；③ 出现关节过温预警时必须先趴下/休眠卸力散热 5~10 分钟 |

---

## 5. 标准化端到端操作步骤（接手复现指南）

> **环境与占位符约定**（详细避坑表与报错速查见 [OPERATION_MANUAL.md](OPERATION_MANUAL.md)）：
> - **【PC / WSL 终端】**：电脑 Ubuntu 22.04 或 Windows `wsl`，仓库目录记为 `<你的电脑仓库路径>`，运行 `./scripts/m20_pc.sh`；
> - **【机器狗 GOS 终端】**：`ssh user@10.21.31.104`（默认密码单个单引号 `'`），目录 `/var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2`，运行 `./scripts/m20_gos.sh`；
> - **【机器狗 NOS 终端】**：`ssh user@10.21.31.106`（默认密码 `'`），仅启停原厂 `planner.service`；
> - **文件占位符**：`<你的地图名>`（不带 `.pcd`）、`<你的地图.pcd>`、`<你的录包目录名>`、`<你的路线.yaml>`、`<初始位姿>`（`"x,y,z,r,p,yaw_deg"`）。

### 步骤 A：新电脑环境部署、编译与自动化测试

**执行位置：【PC / WSL 终端】**（Windows 用户先在 PowerShell 敲 `wsl` 进入）

```bash
cd ~
git clone -b ros2-m20pro-deploy https://github.com/Mjwy2233/fyp-scan-simulation.git
cd fyp-scan-simulation/ros2_m20pro_deploy
./scripts/m20_pc.sh setup --sim        # 检查并安装 ROS 2 Humble / C++ / Python 依赖
./scripts/m20_pc.sh build sim          # 隔离编译全部 16 个 ROS 2 包
./scripts/m20_pc.sh test --colcon      # 运行 28 项 Python 单测 + C++ gtest + Launch 集成测试
```

### 步骤 B：连接机器狗网络与 GOS 离线镜像/代码部署（首次或更新代码时）

1. 连上机器狗 WiFi 后配置静态路由（每台新电脑一次）：
   - **执行位置：【Windows PowerShell（管理员）】**
     ```powershell
     route add 10.21.31.0 mask 255.255.255.0 10.21.41.1 metric 5
     ```
   - **执行位置：【Linux 电脑终端】**
     ```bash
     sudo ip route replace 10.21.31.0/24 via 10.21.41.1
     ```
2. 打包离线 ARM64 镜像（仅首次）并同步代码到 GOS：
   - **执行位置：【PC / WSL 终端】**
     ```bash
     cd <你的电脑仓库路径>
     # ./scripts/m20_pc.sh build-arm64-image   # 仅新机首次且在有网环境构建一次
     # ./scripts/m20_pc.sh push-arm64-image    # 仅新机首次上传一次
     ./scripts/m20_pc.sh sync-code
     ```
3. 登录 GOS 拉起容器并编译：
   - **执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
     # sudo docker load < /var/opt/robot/data/fyp_nav_ws/m20-scan-planner-arm64.tar.gz  # 仅新机首次导入
     ./scripts/m20_gos.sh up
     ./scripts/m20_gos.sh build          # 首次全量 10 包；后续仅改规划/网页/配置可用 ./scripts/m20_gos.sh build --fast
     ./scripts/m20_gos.sh check 5        # S1 传感器体检 (要求 PASSED)
     ./scripts/m20_gos.sh check-chassis 5 # 底盘体检 (遥控器站立+导航模式+RL17，要求 PASSED)
     ```

### 步骤 C：录图（Step 0 建图 + Rosbag2）与拉取数据回电脑

1. **启动录图**（撑开防火门、人站狗后 ≥ 1.5 m、起步前原地静止 5 秒）：
   - **执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
     ./scripts/m20_gos.sh up
     ./scripts/m20_gos.sh map-start <你的地图名>
     ./scripts/m20_gos.sh logs step0 -f    # 确认 "Map init done" 后按 Ctrl+C 退出日志查看（后台继续录）
     ```
2. **停止录图并自动校验**：
   - **执行位置：【机器狗 GOS 终端】**
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
     ./scripts/m20_gos.sh map-stop
     ./scripts/m20_gos.sh status
     ```
3. **拉取地图 / Rosbag 到电脑**：
   - **执行位置：【PC / WSL 终端】**
     ```bash
     cd <你的电脑仓库路径>
     ./scripts/m20_pc.sh gos-list
     ./scripts/m20_pc.sh pull-map --latest         # 或 pull-map <你的地图.pcd>
     ./scripts/m20_pc.sh pull-bag --latest         # 或 pull-bag <你的录包目录名>
     ```

### 步骤 D：离线 Web 控制台规划路线 + C++ Mode 3 仿真验收 + 推送路线

**执行位置：【PC / WSL 终端】**

```bash
cd <你的电脑仓库路径>

# 1. 启动离线 Web 控制台 (浏览器打开 http://127.0.0.1:8088 标楼梯、选路线并保存为 <你的路线.yaml>)
./scripts/m20_pc.sh editor <你的地图.pcd> 8088

# 2. 用真实 C++ Mode 3 规划器 + 闭环质点仿真校验新路线（产物在 data/sim_outputs/）
./scripts/m20_pc.sh sim-route --pcd <你的地图.pcd> --route <你的路线.yaml> --gif sim_out.gif --png sim_out.png --json sim_out.json

# 3. 验收通过后推送路线 YAML 与楼梯间 JSON 到 GOS
./scripts/m20_pc.sh push-routes --all
```

### 步骤 E：机载重定位、空跑预演与实车 Mode 3 自主避障导航

1. **实车前先停 NOS 原厂规划**（防 `/NAV_CMD` 双源抢控）：
   - **执行位置：【PC / WSL 终端】**
     ```bash
     cd <你的电脑仓库路径>
     ./scripts/m20_pc.sh nos-planner stop
     ./scripts/m20_pc.sh nos-planner is-active   # 必须为 inactive
     ```
2. **空跑预演 `nav-dryrun`（绝不动底盘）与重定位核对**：
   - **执行位置：【机器狗 GOS 终端】**（先 `ssh user@10.21.31.104`）
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
     ./scripts/m20_gos.sh nav-dryrun --pcd <你的地图.pcd> --gait flat --port 8088
     # 如只需单独调试重定位与网页:
     # ./scripts/m20_gos.sh reloc-start <你的地图.pcd>
     # ./scripts/m20_gos.sh editor <你的地图.pcd> 8088
     ```
   - 浏览器打开 `http://10.21.31.104:8088`，如不在原点则点「🧭 设起点/重定位」拖拽实际位置与朝向（静止 2 秒收敛），手动遥控走 1~2 m 核对位姿同步无飘移。
3. **切换实车闭环运行 `nav-live`**（平层用 `--gait flat`，爬楼梯用 `--gait stair`；安全员手握实体遥控器急停）：
   - **执行位置：【机器狗 GOS 终端】**
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

     # 网页交互选点发车（传入当前核对好的 <初始位姿> 可免去二次重定位）
     ./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> --gait flat --init-pose "<初始位姿>" --port 8088

     # 如直接自动跑预校验路线 YAML，追加 --route <你的路线.yaml>（爬楼梯改 --gait stair）
     # ./scripts/m20_gos.sh nav-live --pcd <你的地图.pcd> --route <你的路线.yaml> --gait stair --init-pose "<初始位姿>" --port 8088
     ```
   - 浏览器按 `F5` 刷新 `http://10.21.31.104:8088` → 点「刷新自检」确认绿色 `LIVE 就绪 · RL(17)` → 选点或载入路线并「一键连通多层路径」→ 点击绿色「**▶ 开始执行**」。
4. **安全停机与恢复原厂服务**：
   - **执行位置：【机器狗 GOS 终端】**
     ```bash
     cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
     ./scripts/m20_gos.sh stop
     ```
   - **执行位置：【PC / WSL 终端】**（如需恢复原厂 App 导航）
     ```bash
     cd <你的电脑仓库路径>
     ./scripts/m20_pc.sh nos-planner start
     ```

---

## 6. 验收检查清单与后续扩展建议

### 6.1 交接前自检清单

- [x] **核心算法零改动**：`plan_env / path_searching / bspline_opt / traj_utils` 与原版核心规划器节点 0 行改动；
- [x] **零硬编码个人路径**：所有脚本自动解析 `REPO_DIR`，支持任意目录克隆与环境变量覆盖 IP/路径；
- [x] **全脚本纯 LF 换行符 + 语法零错误**：`deploy.sh`、`scripts/*.sh`、`src/planner/plan_manage/scripts/*.py` 全部通过检查；
- [x] **自动化测试全通过**：`./scripts/m20_pc.sh test` 28/28 通过；
- [x] **文档职责清晰分离**：操作手册 [OPERATION_MANUAL.md](OPERATION_MANUAL.md) 仅保留实操流程；本文档承载架构、调优与交接全貌；三阶段现场验收表保留在 [FIELD_TEST_3STAGE_PLAN.md](FIELD_TEST_3STAGE_PLAN.md)。

### 6.2 后续研究与工程可扩展方向

1. **全楼层连续爬楼实测（二/三阶段）**：在关节冷却充分、防火门全开条件下，按 [FIELD_TEST_3STAGE_PLAN.md](FIELD_TEST_3STAGE_PLAN.md) 完成 1F→2F→3F 上下楼往返与楼梯间中途障碍物测试，并持续记录 `step1_nav.log` 中的 `profile=stairwell` 切换与爬楼坡度误差。
2. **动态行人预测与速度自适应**：当前已通过 `base_link_cloud_filter_node` 体素去重与 2 帧判障大幅降低局部避障延迟；后续可在上层控制器引入动态障碍物接近减速策略（不改动 SCAN-Planner 核心 C++）。
3. **机载状态遥测扩展**：可将 M20 `basic_server` 的 2 Hz 关节温度（`Type=1002 Cmd=5`）接入 Web 控制台顶栏，在过温预警前主动提示操作员安排散热休整。
