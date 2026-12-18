> **历史方案，保留供追溯。现场操作请使用[当前复测说明](M20_FIELD_UPDATE.md)和[操作手册](OPERATION_MANUAL.md)。以下旧参数、验收结果和发车命令不适用于当前版本。**

# 山猫 M20 Pro 室内及跨楼层（1F–2F）统一导航真机部署方案 (`DEPLOYMENT_PLAN.md`)

> **目标平台**：云深处 **山猫 M20 Pro**（三主机架构：AOS `10.21.31.103` / NOS `10.21.31.106` / GOS `10.21.31.104`，前后双 96 线速腾 RSAIRY 激光雷达 + 200 Hz IMU）。  
> **统一架构**：**全程 Mode 3（连续 3D 参考路径 YAML）+ 唯一主线 SLAM（`Super-LIO` 建图 → `Super-LIO` 重定位，已纳入 `src/localization/`）+ `base_link` 零二次变换点云链 + `drdds` `/NAV_CMD` 底盘桥接**。  
> **核心边界**：
> 1. **核心算法零改动**：`SCAN-Planner` 原始规划/避障/控制器 C++ 代码与 `config/planner.yaml` 保持 0 行改动；底层运控与步态不改。
> 2. **三主机严格隔离**：严禁登录修改 AOS / NOS，严禁修改原厂 `send_separately: false`；全部部署于 **GOS (`10.21.31.104`) 离线 ARM64 Humble Docker 容器**（`--cpuset-cpus=4-7` 绑定大核）或外接 `10.21.31.x` Ubuntu 22.04 Humble 笔记本。
> 3. **技术口径透明**：Mode 3 参考路径由**人工遥控示教录制**，本方案解决的是“先验 3D 路线引导 + 实时局部 3D 避障与轨迹跟踪”，而非无先验的楼梯可通行性规划；PC 仿真仅用于验证软件链路，不代表真机实际爬楼性能。

---

## 1. 全程 Mode 3 统一方案与系统数据流

### 1.1 为什么全程统一 Mode 3（平地 + 楼梯不切模式）？

- 平地段与楼梯段统一在一条连续 3D 参考路径（`nav_msgs/Path` → `/initial_path`）中表达：**平地段 `z` 恒定，楼梯段 `z` 沿台阶踏面单调变化**，无需在导航过程中切换 `navi_mode=1` / `navi_mode=3`。
- `route_recorder.py` 沿 1F → 楼梯 → 折返平台 → 2F 遥控示教录制路线，并将机身 `z` 统一减去一次 `body_height`（默认 `0.45 m`，上机实测标定后保持三处一致）；`scan_planner_node` 收到 `/initial_path` 后统一加回同一个 `grid_map.body_height`。
- `map.pcd` **只用于 Super-LIO 先验重定位与 RViz 可视化**，不参与规划器局部避障；动态/静态局部障碍物全部来自实时雷达滑动窗口地图。

### 1.2 系统架构图（Mermaid）

```mermaid
flowchart LR
  subgraph M20["山猫 M20 Pro 原厂硬件层 (AOS/NOS 严禁改动)"]
    LIDAR["前后双 96 线速腾雷达 (send_separately=false)\n/LIDAR/POINTS (10 Hz)\n物理点坐标已在 base_link (header写 lidar_link)"]
    IMU["机载 6 轴 IMU\n/IMU (200 Hz, 轴向已对齐 base_link)"]
    AOS["AOS 底层 RL 运控 (state=17)\n/NAV_CMD (drdds/msg/NavCmd)\n步态: 敏捷平地(0x3002) / 敏捷楼梯(0x3003)\n/MOTION_INFO, /MOTION_STATE, /HES_STATUS"]
  end

  subgraph GOS["GOS (10.21.31.104) ARM64 Humble Docker (--cpuset-cpus=4-7)"]
    subgraph LOC["唯一定位链: Super-LIO (src/localization/, commit f89f48d)"]
      S0["Step 0: super_lio_node (m20_mapping.launch.py)\nROBOSENSE=8 解析 + 单位 lidar_imu\nCtrl+C 合并存盘 -> /ws/data/maps/*.pcd"]
      S1["Step 1: relocation_node (m20_relocation.launch.py)\n先验 PCD 重定位 -> /lio/odom"]
    end

    TF["odom_to_tf.py\n/lio/odom -> TF world -> base_link\n(严禁伪造 lidar_link TF)"]
    FILT["base_link_cloud_filter_node (零TF/零外参)\nM20 机身自遮挡盒裁剪 + 无损字节拷贝\nframe_id -> base_link -> /m20/lidar/points_filtered"]

    ROUTE["Mode 3 路线工具链\nroute_recorder.py (录制/一键反向)\nvalidate_route.py (离线校验)\nreference_path_publisher.py -> /initial_path"]

    PLAN["scan_planner_node (核心 0 改动 + planner_m20.yaml)\nnavi_mode=3, cloud_is_world=false, need_extrinsic=false\n双圆柱 (0.30m, 0.22m), 滑窗 8x8x5m -> /planning/bspline"]
    CTRL["closed_loop_controller (核心 0 改动)\nmax_vx=0.45, max_vy=0.35, max_vyaw=0.65 -> /cmd_vel"]
    BR["twist_to_nav_cmd_bridge.py (src/drdds/)\n20Hz, 0.40s超时归零, 官方步态死区适配\ndryrun=true -> /cmd_vel_dryrun\n--live-chassis -> /NAV_CMD"]
  end

  LIDAR --> S0
  LIDAR --> S1
  LIDAR --> FILT
  IMU --> S0
  IMU --> S1
  S0 -->|"Ctrl+C 存盘 + save_map.py 校验"| S1
  S1 -->|"/lio/odom"| TF
  S1 -->|"/lio/odom"| PLAN
  S1 -->|"/lio/odom"| CTRL
  S1 -->|"/lio/odom"| ROUTE
  FILT -->|"/m20/lidar/points_filtered (base_link)"| PLAN
  ROUTE -->|"/initial_path (地面高度)"| PLAN
  PLAN -->|"/planning/bspline"| CTRL
  CTRL -->|"/cmd_vel (Twist)"| BR
  AOS -.->|"/MOTION_INFO, /MOTION_STATE, /HES_STATUS"| BR
  BR -->|"/NAV_CMD (已停 NOS planner.service)"| AOS
```

### 1.3 核心 Topic 与坐标系汇总

| 链路 | Topic 名称 | 消息类型 | 频率 | 坐标系说明 |
| :--- | :--- | :--- | :---: | :--- |
| 原厂拼接点云 | `/LIDAR/POINTS` | `sensor_msgs/msg/PointCloud2` | 10 Hz | 物理坐标**已在 `base_link`**；`header.frame_id` 写 `lidar_link`（须忽略，不做二次外参） |
| 过滤后规划点云 | `/m20/lidar/points_filtered` | `sensor_msgs/msg/PointCloud2` | 10 Hz | `base_link`（由 `base_link_cloud_filter_node` 零变换自裁剪并规范帧名，无损保留全部字段） |
| 原厂 IMU | `/IMU` | `sensor_msgs/msg/Imu` | 200 Hz | 轴向已旋转对齐 `base_link`（物理安装偏置 `(63.2, -26.8, -43.5) mm`） |
| Super-LIO 定位 | `/lio/odom` | `nav_msgs/msg/Odometry` | 10–100 Hz | `world` → `base_link`（由 `odom_to_tf.py` 同步发布动态 TF） |
| 先验地图显示 | `/map_generator/global_cloud` | `sensor_msgs/msg/PointCloud2` | 0.2 Hz | `world`（仅给 RViz 显示，规划器不订阅） |
| 重定位初值 | `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 触发式 | `world`（RViz `2D Pose Estimate`） |
| Mode 3 3D 路线 | `/initial_path` | `nav_msgs/msg/Path` | 单次 | `world`（地面/踏面 `z`；`scan_planner_node` 统一加回 `body_height`） |
| 规划轨迹 | `/planning/bspline` | `scan_planner_msgs/msg/Bspline` | 10–20 Hz | `world` |
| 控制器输出 | `/cmd_vel` | `geometry_msgs/msg/Twist` | 100 Hz | `base_link` 平面速度 `(vx, vy, vyaw)` |
| 底盘控制指令 | `/NAV_CMD`（空跑 `/cmd_vel_dryrun`） | `drdds/msg/NavCmd` | 20 Hz | `base_link`；`0.40 s` 超时归零（`< 500 ms` 官方保护）；受 `/MOTION_INFO`、`/MOTION_STATE`、`/HES_STATUS` 监控 |

---

## 2. `base_link` 坐标系对齐与零二次变换约定

根据《山猫 M20 激光雷达/IMU 开发手册》及实测核实：出厂默认 `send_separately=false` 时，原厂 `rsdriver` 已在驱动层将前后两颗 96 线 RSAIRY 激光雷达拼接并变换到机身 **`base_link`** 坐标系（仅消息头 `header.frame_id` 仍保留 `lidar_link`），同时 `/IMU` 轴向也已对齐 `base_link`。全链路严格执行以下五项约束，**彻底杜绝二次坐标变换**：

1. **点云入口 (`base_link_cloud_filter_node`)**：订阅 `/LIDAR/POINTS`，**不做任何 TF 查询或矩阵变换**，直接在 `base_link` 下剔除 M20 机身自遮挡盒 `[-0.46, 0.46] × [-0.30, 0.30] × [-0.38, 0.25] m` 与超距/NaN 点，按 `point_step` 字节无损拷贝全部字段（兼容 `XYZIRT` 与 `XYZI`），仅将 `header.frame_id` 改写为 `base_link` 后发往 `/m20/lidar/points_filtered`。
2. **Super-LIO 外参 (`m20_mapping.yaml` / `m20_relocation.yaml`)**：点云与 IMU 均已在 `base_link`，默认配置单位旋转矩阵 `lidar_R_imu = I_3`、零平移（若实测高频旋转下需进一步补偿 IMU 安装偏置，再以 S1 录包离线微调 `t_il = [-0.0632, 0.0268, 0.0435] m` 对比验证）。
3. **Super-LIO 点云解析 (`LID_TYPE::ROBOSENSE = 8`)**：在 `src/localization/super_lio/src/ros/ROSWrapper.cpp` 中新增按 `PointField.name` 解析的 RoboSense 处理器——既支持合并双雷达后非单调逐点 `timestamp`（按真实 `min_ts`/`max_ts` 计算相对偏置），也兼容不含 `timestamp` 字段的纯 `XYZI` 点云（自动退化为帧时间戳、跳过非法 `dt=0` 去畸变）。
4. **规划器显式覆盖 (`planner_m20.yaml` + `step1_navigation.launch.py`)**：`mode:=real` 强制设置 `grid_map.cloud_is_world: false` 与 `grid_map.need_extrinsic: false`，使 `GridMap::cloudCallback` 直接按 `sensor_r * pt_base_link + ray_pos` 投影至 `world`，完全绕开原版写死的 Go2 外参。
5. **TF 与 `body_height` 一致性**：
   - `odom_to_tf.py` 仅广播 `world -> base_link`，**绝不伪造 `lidar_link` TF**；
   - `body_height`（默认 `0.45 m`，上机以机身 `base_link` 原点实测离地高度为准）在 `route_recorder.py --body-height`、`config/planner_m20.yaml`、`config/step1_navigation.yaml` 三处保持严格一致（录制时减一次，规划器读 `/initial_path` 时加一次）。

---

## 3. 工作空间集成清单与核心算法零改动核验

### 3.1 仓库结构（已将 Super-LIO 与 `drdds` 完整纳入独立工作空间）

```text
SCAN-Planner-Ros2/
├── deploy.sh                                    # 隔离构建与 sim/real 一键启动脚本 (支持 --route/--dryrun/--live-chassis/--gait)
├── DEPLOYMENT_PLAN.md                           # 本真机部署方案
├── docker/
│   └── Dockerfile.m20_humble                    # GOS RK3588 ARM64 离线 Docker 镜像定义 (固定 humble-ros-base-jammy)
└── src/
    ├── drdds/                                   # [新增] 山猫 M20 Pro ROS 2 控制与状态消息包 (12 个 .msg, 含 NavCmd/MotionInfo/MotionState)
    ├── localization/                            # [新增] 已纳入 Super-LIO (ros2 分支, 锁定提交 f89f48d, GPL-3.0)
    │   ├── UPSTREAM_PIN.md / LICENSE_SUPER_LIO
    │   ├── basic/                               # 日志/工具库 (支持有/无 glog 自适应编译)
    │   └── super_lio/
    │       ├── config/{m20_mapping.yaml, m20_relocation.yaml}
    │       └── launch/{m20_mapping.launch.py, m20_relocation.launch.py}
    └── planner/
        ├── plan_env / path_searching / bspline_opt / traj_utils / scan_planner_msgs  # [受保护核心: 0 行改动]
        └── plan_manage/                         # [统一功能包 scan_planner]
            ├── config/
            │   ├── planner.yaml                 # [原版数值 0 改动]
            │   ├── planner_m20.yaml             # [新增] 真机 M20 参数覆盖 (Mode 3, 双圆柱 0.30/0.22m, 滑窗 8x8x5m, 限速 0.45m/s)
            │   ├── m20_cloud_filter.yaml        # [新增] base_link 机身自遮挡裁剪盒参数
            │   ├── nav_cmd_bridge.yaml          # [新增] /cmd_vel -> /NAV_CMD 桥接、死区与急停监控参数
            │   ├── route_1f_2f.example.yaml     # [新增] 1F->2F Mode 3 连续 3D 地面路线模板
            │   ├── step0_mapping.yaml           # [更新] Step 0 Super-LIO 建图、/ws/data 持久化路径与校验阈值
            │   └── step1_navigation.yaml        # [更新] Step 1 Super-LIO 重定位 + Mode 3 路线 + /NAV_CMD 桥接配置
            ├── launch/
            │   ├── step0_mapping.launch.py      # [更新] Super-LIO 建图 + odom_to_tf + rosbag2 (真机不加载 go2_description)
            │   └── step1_navigation.launch.py   # [更新] Super-LIO 重定位 + base_link 过滤 + Mode 3 规划 + 桥接
            ├── rviz/navigation.rviz             # [更新] 增加 /m20/lidar/points_filtered、/LIDAR/POINTS、/lio/path 显示层
            ├── scripts/
            │   ├── m20_sensor_check.py          # [新增] S1 门禁脚本：检查雷达/IMU 频率、字段、时钟偏差、自遮挡与重力模长
            │   ├── odom_to_tf.py                # [新增] /lio/odom -> world -> base_link 动态 TF 广播器
            │   ├── route_recorder.py            # [新增] Mode 3 3D 地面路线录制（减一次 body_height、平地锁高、一键生成反向 2F->1F）
            │   ├── validate_route.py            # [新增] Mode 3 路线离线校验（坐标系、NaN、间距、<=30° 坡度、Z 反转、先验图包围盒）
            │   ├── twist_to_nav_cmd_bridge.py   # [新增] /cmd_vel -> /NAV_CMD 桥接（20 Hz、0.40 s 看门狗、官方步态死区、dryrun）
            │   ├── save_map.py / validate_map.py# [更新] 适配 Super-LIO 退出存盘并读取 step0_mapping.yaml 阈值自动校验
            │   └── goal_3d_bridge.py            # [保留] 真机默认关闭，仅作仿真可选交互工具
            ├── src/
            │   ├── base_link_cloud_filter_node.cpp  # [新增] C++17 零外参 base_link 点云裁剪与帧名规范化节点
            │   ├── dual_lidar_fusion_node.cpp   # [保留] 外接双路 rslidar_sdk / 仿真演练节点
            │   └── (其余 7 个原版核心规划/控制 .cpp) # [严格 0 行改动]
            └── test/
                └── test_m20_pipeline_unit.py    # [新增] 桥接死区、路线录制/反向/校验、odom_to_tf 与 save_map 单元测试
```

---

## 4. 三主机网络隔离与 GOS ARM64 离线 Docker 部署

### 4.1 山猫 M20 Pro 三主机正确 IP 与操作边界（《05_网络配置》）

| 主机 | 31 网段 IP（ROS 2 通信） | 33 网段说明 | 职责与操作规范 |
| :--- | :---: | :---: | :--- |
| **AOS** | `10.21.31.103` | 内部网络 | 底层 RL 运控与安全层——**严禁登录或修改任何文件** |
| **NOS** | `10.21.31.106` | 接前后双雷达 (`10.21.33.201/.202`) | 原厂 `rsdriver`（保持 `send_separately: false`）与自带导航——**不部署二开代码**；仅在最终实车发 `/NAV_CMD` 时临时停止原厂 `planner.service` |
| **GOS** | `10.21.31.104` | 通过 `multicast-relay.service` 接收雷达 | **唯一机载部署主机**（RK3588 8 核 + 16 GB RAM）：运行离线 ARM64 Humble Docker 容器，并通过 `--cpuset-cpus=4-7` 绑定 Cortex-A76 大核 |

> **跨版本 DDS 互通（真机实测闭环方案）**：GOS 宿主机原厂 `rslidar`（DrDDS 2.14）与 Humble 容器内 FastDDS 2.6 存在点云跨版本兼容差异；实机验证主栈统一使用 `ROS_DOMAIN_ID=0` + `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` + `docker/cyclonedds_m20.xml`（无损接收 10 Hz `/LIDAR/POINTS`），同时由轻量 `m20_imu_relay.py`（`rmw_fastrtps_cpp`）将 AOS `/IMU` 零修改转发至本机 `/m20/imu`（实测 `200.044 Hz`，抖动 `0.27 ms`），`twist_to_nav_cmd_bridge.py` 亦以 `rmw_fastrtps_cpp` 对接 AOS `/NAV_CMD` 及急停状态话题。上述机制已内置于 `deploy.sh --mode real`、`step0/step1` launch 与一键防断网总控脚本 `scripts/m20_gos.sh`（详见 **[REPRODUCE_ON_M20.md](REPRODUCE_ON_M20.md)**）。

### 4.2 GOS 离线镜像构建、导入与防断网持久容器（GOS 通常无外网）

```bash
# 1) 在有网开发机构建 ARM64 镜像并离线打包，传至 GOS 59 GB 持久化数据盘
docker buildx build --platform linux/arm64 \
  -f docker/Dockerfile.m20_humble \
  -t m20-scan-planner:humble-arm64 --load .
docker save m20-scan-planner:humble-arm64 | gzip > m20-scan-planner-arm64.tar.gz
scp m20-scan-planner-arm64.tar.gz user@10.21.31.104:/var/opt/robot/data/fyp_nav_ws/

# 2) 在 GOS (10.21.31.104) 导入并用一键总控脚本启动持久后台容器 (CPUs 4-7) 与隔离编译
sudo docker load < /var/opt/robot/data/fyp_nav_ws/m20-scan-planner-arm64.tar.gz
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh up       # 启动持久容器 (无 --rm，楼梯间断网不死) + /m20/imu 转发
./scripts/m20_gos.sh build    # 编译 10 个真机包 (drdds, basic, super_lio, planner, map_generator)
```

### 4.3 底盘控制对接要点（`/NAV_CMD`）

- **控制前提**：机器狗处于 **导航模式 + RL 控制状态 (`state = 17`)**，且在进入闭环下发 `/NAV_CMD` 前临时停止 NOS 上原厂 `planner.service`（测试后立即 `systemctl start planner.service` 恢复），避免双源冲突。
- **步态死区适配（官方 V1.1.7+）**：
  - 敏捷-平地 `0x3002`：`|vx| >= 0.15 m/s, |vy| >= 0.25 m/s, |vyaw| >= 0.35 rad/s`
  - 敏捷-楼梯 `0x3003`：`|vx| >= 0.15 m/s, |vy| >= 0.30 m/s, |vyaw| >= 0.40 rad/s`
  - 控制器与桥接上限配置为 `max_vx=0.45, max_vy=0.35, max_vyaw=0.65`（确保横向与偏航上限大于楼梯步态死区，避免“发了指令狗不动”）；桥接以 **20 Hz** 发送且内置 **0.40 s** 输入超时归零（小于官方 500 ms 保护阈值），并监听 `/MOTION_INFO`、`/MOTION_STATE`、`/HES_STATUS`。

### 4.4 一键清理回滚

```bash
docker rm -f scan_planner_m20pro 2>/dev/null || true
# 若停过 NOS 原厂规划服务，恢复之:
# ssh nos@10.21.31.106 "sudo systemctl start planner.service"
```

---

## 5. 分阶段实测验收流程（S0 → S5）

> 现场实测全程双人协同（1 人手持遥控器/急停随行，1 人看终端/远程 RViz），前一级未通过不进下一级。

### S0：GOS 网络、容器与原厂服务确认（不动车）
1. 确认 NOS (`10.21.31.106`) 已开启 `multicast-relay.service`、GOS (`10.21.31.104`) 已开启 `rsdriver.service` 且保持原厂 `send_separately: false`。
2. 在 GOS 执行 `./scripts/m20_gos.sh up` 与 `./scripts/m20_gos.sh build`，确认容器与 `/m20/imu` 转发正常。
3. 核对山猫 M20 Pro 站立时 `base_link` 原点离地高度（S0 实机建图 1F 地面 `Z ≈ -0.45 m` 已精准印证 `body_height = 0.45 m`）。

### S1：传感器字段、时间戳、自遮挡与 `base_link` 体检（不动车）
1. 在 GOS 运行门禁脚本采样 5–10 秒：
   ```bash
   ./scripts/m20_gos.sh check 10
   ```
2. **通过标准**：`/LIDAR/POINTS` 稳定 ~10 Hz、`/IMU` 稳定 ~200 Hz；确认点云字段构成（是否含 `ring`/`timestamp`，无 `timestamp` 时 Super-LIO 自动降级为帧时间戳）与时钟偏差正常；确认 IMU 静止重力模长接近 `9.81 m/s²`（或归一化 `1.0 g`）；确认机器人正前方地面/障碍物点坐标位于 `+X` 方向且自遮挡盒未误裁台阶。

### S1b：Step 0 建图、Mode 3 路线录制与静态重定位空跑（不发 `/NAV_CMD`）
1. **Step 0 遥控建图**（静止 3–5 s 完成重力对齐后，匀速 `<= 0.4 m/s` 遥控走完 1F → 折返楼梯 → 2F，结束后按 `Ctrl+C` 触发 Super-LIO 落盘）：
   ```bash
   ./deploy.sh --mode real --step step0 --no-rviz --real-confirm
   # Ctrl+C 正常退出后校验落盘地图:
   source /opt/ros/humble/setup.bash && source install/local_setup.bash
   ros2 run scan_planner save_map.py --pcd /ws/data/maps/building_1f_2f.pcd
   ```
2. **启动 Step 1 静态重定位空跑**（默认 `--dryrun`，绝不发 `/NAV_CMD`），并在远程 RViz 用 `2D Pose Estimate` 给初值确认点云与先验地图重合（`< 0.10 m`）、静止 60 s 无漂移：
   ```bash
   ./deploy.sh --mode real --step step1 \
     --pcd /ws/data/maps/building_1f_2f.pcd \
     --dryrun --no-rviz --real-confirm
   ```
3. **在重定位收敛状态下，人工遥控走一遍 1F → 2F 录制 Mode 3 连续 3D 路线并离线校验**（平地按 `f` 锁高，楼梯每 2–3 级台阶按空格打一点，折返平台在转角前/顶点/后各打一点）：
   ```bash
   ros2 run scan_planner route_recorder.py \
     --odom /lio/odom --body-height 0.45 --frame-id world \
     --output /ws/data/routes/route_1f_2f.yaml
   ros2 run scan_planner route_recorder.py \
     --reverse-from /ws/data/routes/route_1f_2f.yaml \
     --output /ws/data/routes/route_2f_1f.yaml
   ros2 run scan_planner validate_route.py \
     --route /ws/data/routes/route_1f_2f.yaml \
     --pcd /ws/data/maps/building_1f_2f.pcd
   ```
4. **空跑预演**：带上 `--route /ws/data/routes/route_1f_2f.yaml --dryrun` 复跑 Step 1，在 RViz 中确认黄色 `/initial_path`（+`body_height`）居中贯穿楼梯且 `/cmd_vel_dryrun` 输出方向、死区抬升与限幅均正常。

### S2：1F 平地短距 Mode 3 闭环（3–5 m 无障 → 放纸箱绕障）
1. 临时停止 NOS 原厂 `planner.service`；切机器狗至导航模式 + `RL(17)` + `敏捷-平地(0x3002)`。
2. 录制一条 1F 短距平地 Mode 3 路线（`z` 恒定），开启 `--live-chassis` 启动：
   ```bash
   ./deploy.sh --mode real --step step1 \
     --pcd /ws/data/maps/building_1f_2f.pcd \
     --route /ws/data/routes/route_1f_flat_test.yaml \
     --gait flat --live-chassis --no-rviz --real-confirm
   ```
3. **通过标准**：平稳起步不卡死区、顺利绕开纸箱并回到参考路径、到终点自动停稳；遥控器随时接管无异常。

### S3：单段上楼（1F 楼梯口 → 折返平台）
1. 切山猫步态至 `敏捷-楼梯(0x3003)`，使用仅含“1F 入口 → 折返平台”的路线文件，传 `--gait stair --live-chassis`。
2. **通过标准**：对正楼梯入口不偏磨扶手，Super-LIO 重定位在俯仰变化中无丢帧跳变，稳停于折返平台。

### S4：1F → 折返平台 → 2F 全程连贯导航（核心验收）
1. 使用完整 `/ws/data/routes/route_1f_2f.yaml`，`--gait stair --live-chassis`。
2. **通过标准**：1F 平地入口 → 下段楼梯 → 折返平台原地转向对正 → 上段楼梯 → 2F 终点一气呵成，全程无碰撞、无定位跳变。

### S5：2F → 1F 反向全程下楼验收
1. 使用 `route_recorder.py --reverse-from` 生成的 `/ws/data/routes/route_2f_1f.yaml`，经 `validate_route.py` 校验后以 `--gait stair --live-chassis` 启动。
2. **通过标准**：2F 平地 → 上段下楼 → 折返平台转向 → 下段下楼 → 1F 终点平稳到达；测试完毕后在 NOS 恢复 `planner.service`。
