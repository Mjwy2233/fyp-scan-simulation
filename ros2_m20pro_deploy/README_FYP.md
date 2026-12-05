# FYP 四足机器人（山猫 M20 Pro）室内及跨楼层统一导航改造说明 (`README_FYP.md`)

> **分支与隔离说明**：
> - **`main` 分支**：100% 保持上游原版 [xiaoqi371317/SCAN-Planner-Ros2](https://github.com/xiaoqi371317/SCAN-Planner-Ros2)（提交 `103bce4`），一字未改。
> - **`fyp-m20pro-deploy` 分支（当前分支）**：基于导师审阅意见重构的 **山猫 M20 Pro + Super-LIO + 全程 Mode 3（连续 3D 参考路径）+ `drdds` `/NAV_CMD` 桥接** 真机部署工程。
> - **核心算法零改动**：`src/planner/plan_env/`、`path_searching/`、`bspline_opt/`、`traj_utils/`、`plan_manage/src/` 原版 7 个 C++ 文件以及 `config/planner.yaml` 改动均为 **0 行**。

---

## 1. 核心架构升级要点

1. **全程 Mode 3 统一导航（平地 + 楼梯不切模式）**：
   - 全程统一 `navi_mode:=3` + 一条人工示教录制的连续 3D 地面参考路径 YAML（平地段 `z` 恒定，楼梯段 `z` 沿踏面单调变化），消除平地/楼梯切模式与折返路由的不确定性。
   - 新增 [route_recorder.py](src/planner/plan_manage/scripts/route_recorder.py)（减一次 `body_height`、平地锁高、`--reverse-from` 一键生成 2F→1F 反向路线）与 [validate_route.py](src/planner/plan_manage/scripts/validate_route.py)（坐标系、NaN、间距、30° 坡度与先验图包围盒离线校验）。
2. **将 `Super-LIO` 完整纳入仓库（`src/localization/`）并适配 M20**：
   - 锁定并整合 [Liansheng-Wang/Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) `ros2` 分支（提交 `f89f48d`，GPL-3.0，详见 [src/localization/UPSTREAM_PIN.md](src/localization/UPSTREAM_PIN.md)）。
   - 新增 `LID_TYPE::ROBOSENSE = 8` 按 `PointField.name` 解析（同时兼容合并双雷达非单调逐点 `timestamp` 的 `XYZIRT` 与无 `timestamp` 的 `XYZI`）、修复绝对路径 `save_map_dir` 存图、补齐 `m20_mapping.launch.py` 与 `m20_relocation.launch.py`（不再使用硬编码 Livox 的上游 `relocation.py`）。
3. **严格落实 `base_link` 零二次变换约定**：
   - 山猫 M20 Pro 出厂 `send_separately=false` 时 `/LIDAR/POINTS` 与 `/IMU` 已在 `base_link`（仅点云 header 写 `lidar_link`）。
   - 新增 C++17 节点 [base_link_cloud_filter_node.cpp](src/planner/plan_manage/src/base_link_cloud_filter_node.cpp) 做零 TF / 零外参机身自遮挡盒裁剪与 `frame_id="base_link"` 规范化（字节级无损拷贝）；新增 [odom_to_tf.py](src/planner/plan_manage/scripts/odom_to_tf.py) 广播 `world -> base_link`（绝不伪造 `lidar_link` TF）；规划器叠加 [planner_m20.yaml](src/planner/plan_manage/config/planner_m20.yaml) 并强制 `cloud_is_world=false, need_extrinsic=false`。
4. **打通 `drdds` `/NAV_CMD` 底盘控制链与 S1 体检工具**：
   - 新增 [src/drdds](src/drdds) 消息包（12 个官方 `.msg` 定义，含 `NavCmd`、`MotionInfo`、`MotionState`、`Gait`、`StdMsgInt32`）。
   - 新增 [twist_to_nav_cmd_bridge.py](src/planner/plan_manage/scripts/twist_to_nav_cmd_bridge.py)（20 Hz、0.40 s 看门狗、V1.1.7+ 官方步态死区 `0x3002`/`0x3003`、软/硬急停监听，默认 `dryrun=true` 仅发 `/cmd_vel_dryrun`）与 [m20_sensor_check.py](src/planner/plan_manage/scripts/m20_sensor_check.py)。
5. **GOS (`10.21.31.104`) 离线 ARM64 Docker 隔离部署与一键防断网总控**：
   - 新增 [docker/Dockerfile.m20_humble](docker/Dockerfile.m20_humble)（固定 `ros:humble-ros-base-jammy`、`--cpuset-cpus=4-7` 大核绑定、`/ws/data` 持久化卷）、实机验证的 [docker/cyclonedds_m20.xml](docker/cyclonedds_m20.xml)、跨版本 FastDDS 转发节点 [m20_imu_relay.py](src/planner/plan_manage/scripts/m20_imu_relay.py)、一键机载防断网总控脚本 [scripts/m20_gos.sh](scripts/m20_gos.sh) 与更新版 [deploy.sh](deploy.sh)。

---

## 2. 机器狗 GOS 机载一键复现（导师复现入口）

所有建图、重定位、路线录制、规划与底盘桥接脚本均**直接运行在机器狗 GOS (`10.21.31.104`) 的持久后台容器内**，电脑仅作 SSH 终端（楼梯间断网不中断任务）。完整逐步复现手册见 **[REPRODUCE_ON_M20.md](REPRODUCE_ON_M20.md)**：

```bash
# SSH 登进 GOS (10.21.31.104) 并进入 /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2 后:
./scripts/m20_gos.sh up                                  # 启动持久容器 + /IMU->/m20/imu 转发
./scripts/m20_gos.sh build                               # 隔离编译 10 个真机包
./scripts/m20_gos.sh check                               # S1 传感器门禁体检
./scripts/m20_gos.sh map-start && ./scripts/m20_gos.sh map-stop   # Step 0 防断网建图与校验
./scripts/m20_gos.sh reloc-start && ./scripts/m20_gos.sh route-record  # S1b 重定位与录路线
./scripts/m20_gos.sh nav-dryrun                          # S1b 空跑 (/cmd_vel_dryrun)
./scripts/m20_gos.sh nav-live --gait stair               # S2-S5 实车闭环 (/NAV_CMD)
./scripts/m20_gos.sh stop                                # 一键安全停机
```

---

## 3. 电脑端一键编译与仿真链路验证（Ubuntu 22.04 / ROS 2 Humble）

> 说明：PC 仿真仅用于验证软件链路与配置完整性，不作为真机爬楼能力证明。

```bash
# 1. 全量隔离编译（含 drdds, basic, super_lio, scan_planner, simulator）
./deploy.sh --mode sim --build --build-only

# 2. 运行全部单元测试与 Launch 测试（含新增 test_m20_pipeline_unit）
source /opt/ros/humble/setup.bash && source install/local_setup.bash
colcon test --packages-select scan_planner --event-handlers console_direct+
colcon test-result --verbose

# 3. 运行 Mode 3 跨层 3D 仿真演练（无显示器可追加 --no-rviz）
./deploy.sh --mode sim --step demo3d

# 4. 校验 Mode 3 示例路线
ros2 run scan_planner validate_route.py \
  --route src/planner/plan_manage/config/route_1f_2f.example.yaml
```

---

## 4. 核心算法零改动自查命令

```bash
git diff main.. -- \
  src/planner/plan_env src/planner/path_searching src/planner/bspline_opt src/planner/traj_utils \
  src/planner/plan_manage/src/scan_planner_node.cpp \
  src/planner/plan_manage/src/scan_replan_fsm.cpp \
  src/planner/plan_manage/src/planner_manager.cpp \
  src/planner/plan_manage/src/closed_loop_controller.cpp \
  src/planner/plan_manage/src/open_loop_controller.cpp \
  src/planner/plan_manage/src/go2_kinematic_sim.cpp \
  src/planner/plan_manage/src/go2_gait_publisher.cpp \
  src/planner/plan_manage/config/planner.yaml
# 预期输出为空（0 行改动）
```

---

## 5. 详细部署方案与上游声明

- **导师机载一键复现手册（全流程在狗上执行）**：**[REPRODUCE_ON_M20.md](REPRODUCE_ON_M20.md)**
- 完整的 **山猫 M20 Pro 网络隔离、GOS 离线 Docker、`base_link` 对齐规范与 S0–S5 分级验收流程** 见：**[DEPLOYMENT_PLAN.md](DEPLOYMENT_PLAN.md)**。
- 单包说明见 [src/planner/plan_manage/README.md](src/planner/plan_manage/README.md)；Super-LIO 上游版本锁定与 GPL-3.0 说明见 [src/localization/UPSTREAM_PIN.md](src/localization/UPSTREAM_PIN.md)；原版说明保留于 [README.md](README.md) 与 [NOTICE](NOTICE)。
