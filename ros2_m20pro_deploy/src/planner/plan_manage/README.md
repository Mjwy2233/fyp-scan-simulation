# `scan_planner` 功能包说明

本包在**严格保持原版 `SCAN-Planner` 核心避障/规划算法与控制器代码 0 行改动**的前提下，整合了面向 **云深处山猫 M20 Pro（全程 Mode 3 + Super-LIO + `drdds` `/NAV_CMD`）** 室内平地与 1F–2F 楼梯部署所需的全部感知过滤、路线录制校验、底盘协议桥接、Launch 流水线与测试套件。

## 目录结构

- `src/`
  - `scan_planner_node.cpp`, `scan_replan_fsm.cpp`, `planner_manager.cpp`：原版核心规划器（0 行改动）
  - `closed_loop_controller.cpp`, `open_loop_controller.cpp`, `go2_kinematic_sim.cpp`, `go2_gait_publisher.cpp`：原版控制器与仿真节点（0 行改动）
  - `base_link_cloud_filter_node.cpp`：**真机主线** C++17 零外参/零 TF `base_link` 机身自遮挡裁剪与帧名规范化节点（无损字节拷贝 `XYZIRT`/`XYZI`）
  - `dual_lidar_fusion_node.cpp`：外接双路 `rslidar_sdk` 与仿真演练用双雷达融合节点
- `config/`
  - `planner.yaml`, `simulator.yaml`, `controllers.yaml`, `reference_path.map.yaml`, `keypoints.example.yaml`：原版配置（数值 0 改动）
  - `planner_m20.yaml`：山猫 M20 Pro 真机参数覆盖（`navi_mode=3`、`cloud_is_world=false`、`need_extrinsic=false`、双圆柱 `0.30/0.22 m`、滑窗 `8×8×5 m`、限速 `0.45 m/s`）
  - `m20_cloud_filter.yaml`：`base_link` 机身自遮挡盒与距离过滤参数
  - `nav_cmd_bridge.yaml`：`/cmd_vel` → `/NAV_CMD` 20 Hz 桥接、0.40 s 超时看门狗与官方步态死区配置
  - `route_1f_2f.example.yaml`：Mode 3 连续 3D 地面路线 YAML 模板
  - `step0_mapping.yaml` / `step1_navigation.yaml` / `dual_lidar_fusion.yaml`：Step 0 建图与 Step 1 导航流水线配置
- `launch/`
  - `step0_mapping.launch.py`：Step 0 Super-LIO M20 建图 + `world->base_link` TF + `ros2 bag record`
  - `step1_navigation.launch.py`：Step 1 Super-LIO 重定位 + `base_link` 点云过滤 + Mode 3 路线规划 + `/NAV_CMD` 桥接（真机不加载 `go2_description`）
  - `run.launch.py`, `simulator.launch.py`, `rviz.launch.py`：原版仿真与可视化启动入口
- `rviz/`
  - `navigation.rviz`：真机与仿真导航视图（含先验图、`/m20/lidar/points_filtered`、`/LIDAR/POINTS`、`/lio/path`、占据栅格、轨迹及 `2D Pose Estimate`）
  - `default.rviz`：原版视图
- `scripts/`
  - `m20_sensor_check.py`：S1 上机体检脚本（检查 `/LIDAR/POINTS` 与 `/IMU` 频率、字段、时钟偏差、自遮挡点与重力模长）
  - `odom_to_tf.py`：将 `/lio/odom` 广播为 `world -> base_link` 动态 TF
  - `route_recorder.py`：Mode 3 连续 3D 地面路线录制（减一次 `body_height`、平地锁高、`--reverse-from` 一键生成反向 2F→1F 路线）
  - `validate_route.py`：Mode 3 路线离线校验（坐标系、NaN、间距、<=30° 坡度、Z 反转、先验 PCD 包围盒）
  - `twist_to_nav_cmd_bridge.py`：`/cmd_vel` → `drdds/msg/NavCmd` (`/NAV_CMD`) 安全桥接节点（默认 `dryrun=true`）
  - `save_map.py` / `validate_map.py`：Super-LIO 退出存盘后的地图拷贝与自动完整性校验
  - `reference_path_publisher.py` / `keypoint_recorder.py` / `goal_3d_bridge.py` / `sim_dual_lidar_splitter.py`：参考路径发布与仿真辅助脚本
- `test/`
  - `test_m20_pipeline_unit.py`：新增 M20 桥接死区、路线录制/反向/校验、`odom_to_tf` 与 `save_map` 单元测试（与原版 5 套单元测试/Launch 测试并存）
