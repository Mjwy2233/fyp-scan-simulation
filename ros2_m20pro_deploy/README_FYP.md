# FYP 四足机器人（山猫 M20 Pro）室内及跨楼层统一导航改造说明 (`README_FYP.md`)

> **2026-12-18 更新**　请先读 [M20 现场复测说明](M20_FIELD_UPDATE.md)。此次修改涉及 Super-LIO、GridMap 和跟踪控制，需要全量编译。默认平地步态，已标定楼梯区切换步态。旧图存在被拦截的路线，先做空跑验证。

> **分支与隔离说明**：
> - **`main` 分支**：100% 保持上游原版 [xiaoqi371317/SCAN-Planner-Ros2](https://github.com/xiaoqi371317/SCAN-Planner-Ros2)（提交 `103bce4`），一字未改。
> - **`ros2-m20pro-deploy` 分支（当前分支）**：基于导师审阅意见重构的 **山猫 M20 Pro + Super-LIO + 全程 Mode 3（连续 3D 参考路径）+ `drdds` `/NAV_CMD` 桥接** 真机部署工程。
> - 当前部署分支的算法修改与验证范围见上方更新说明。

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

## 2. 统一入口脚本与标准化操作手册

全部零散命令已整理为 3 个标准化入口脚本，无个人本机硬编码路径，完整分步操作请直接阅读 **[OPERATION_MANUAL.md](OPERATION_MANUAL.md)**：

- **电脑端 / 新环境入口 (`scripts/m20_pc.sh` & `scripts/setup_env.sh`)**：
  ```bash
  ./scripts/m20_pc.sh setup --sim                         # 新环境一键安装 ROS 2 / C++ / Python 依赖
  ./scripts/m20_pc.sh build sim                           # 隔离编译完整 16 个 ROS 2 包
  ./scripts/m20_pc.sh test --colcon                       # 24 项单元测试 + C++/Launch 集成测试
  ./scripts/m20_pc.sh editor stair_new2_204719.pcd 8088   # 启动电脑端离线 Web 控制台 (http://127.0.0.1:8088)
  ./scripts/m20_pc.sh sim-route --pcd stair_new2_204719.pcd --route stage3_1f_to_2f_full.yaml --gif out.gif
  ./scripts/m20_pc.sh gos-list                            # 查看 GOS 上已录地图与 rosbag
  ./scripts/m20_pc.sh pull-map --latest                   # 拉取最新 PCD 地图并自动校验
  ./scripts/m20_pc.sh pull-bag --latest                   # 拉取最新 rosbag2 数据包
  ./scripts/m20_pc.sh push-routes --all                   # 推送编辑好的路线 YAML 与楼梯间 JSON 到 GOS
  ./scripts/m20_pc.sh sync-code                           # 增量同步本仓库至 GOS
  ```
- **机器狗 GOS (`10.21.31.104`) 机载防断网入口 (`scripts/m20_gos.sh`)**：
  ```bash
  ./scripts/m20_gos.sh up                                 # 启动持久容器 (CPUs 4-7) + /IMU->/m20/imu 转发
  ./scripts/m20_gos.sh build                              # 隔离编译 10 个真机包
  ./scripts/m20_gos.sh check 5 && ./scripts/m20_gos.sh check-chassis 5
  ./scripts/m20_gos.sh map-start building_1f_3f           # Step 0 防断网建图 + rosbag2
  ./scripts/m20_gos.sh map-stop                           # 优雅落盘 + rosbag2 收尾 + 自动校验
  ./scripts/m20_gos.sh reloc-start --pcd stair_new2_204719.pcd [--init-pose x,y,z,r,p,yaw]
  ./scripts/m20_gos.sh editor stair_new2_204719.pcd 8088  # 启动在线 Web 控制台 (http://10.21.31.104:8088)
  ./scripts/m20_gos.sh nav-dryrun --pcd stair_new2_204719.pcd --route stage3_1f_to_2f_full.yaml --gait stair
  ./scripts/m20_gos.sh nav-live   --pcd stair_new2_204719.pcd --route stage3_1f_to_2f_full.yaml --gait stair
  ./scripts/m20_gos.sh stop                               # 一键安全停机
  ```

---

## 3. 电脑端一键编译与仿真链路验证（Ubuntu 22.04 / ROS 2 Humble）

> 说明：PC 仿真仅用于验证软件链路、Mode 3 局部避障重规划与路线可行性，不替代真机足端爬楼验收。

```bash
# 1. 新环境依赖检查与全量隔离编译（含 drdds, basic, super_lio, scan_planner, simulator）
./scripts/m20_pc.sh setup --sim --check
./scripts/m20_pc.sh build sim

# 2. 运行全部单元测试、C++ 测试与 Launch 测试
./scripts/m20_pc.sh test --colcon

# 3. 运行真实 C++ Mode 3 质点闭环仿真（stair_new2_204719.pcd 实测多楼层点云）
./scripts/m20_pc.sh sim-route --pcd stair_new2_204719.pcd --route stage1_1f_short.yaml

# 4. 运行 Mode 3 跨层 3D 坡道 RViz 仿真演练（无显示器可追加 --no-rviz）
./scripts/m20_pc.sh sim-demo3d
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

- **标准化全流程操作手册（新环境编译/录图/拉包/控制台/仿真/实机/重定位/Mode 3）**：**[OPERATION_MANUAL.md](OPERATION_MANUAL.md)**
- **实地三阶段安全验收执行清单**：**[FIELD_TEST_3STAGE_PLAN.md](FIELD_TEST_3STAGE_PLAN.md)**
- **导师机载一键复现精简手册（全流程在狗上执行）**：**[REPRODUCE_ON_M20.md](REPRODUCE_ON_M20.md)**
- 完整的 **山猫 M20 Pro 网络隔离、GOS 离线 Docker、`base_link` 对齐规范与 S0–S5 分级验收流程** 见：**[DEPLOYMENT_PLAN.md](DEPLOYMENT_PLAN.md)**。
- 单包说明见 [src/planner/plan_manage/README.md](src/planner/plan_manage/README.md)；Super-LIO 上游版本锁定与 GPL-3.0 说明见 [src/localization/UPSTREAM_PIN.md](src/localization/UPSTREAM_PIN.md)；原版说明保留于 [README.md](README.md) 与 [NOTICE](NOTICE)。
