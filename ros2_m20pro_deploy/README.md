# ROS 2 Humble 四足机器人（山猫 M20 Pro + Super-LIO）全程 Mode 3 自主导航部署工程

> **与原仓库内容隔离说明**：
> - 本目录 **`ros2_m20pro_deploy/`** 位于独立分支 **`ros2-m20pro-deploy`**，与本仓库 `main` 分支原有 **ROS 1 Noetic 地形仿真实验**（`maps/`、`patches/`、`results/`、`scripts/` 与根目录 `README.md`）**完全隔离，原有文件改动为 0 行**。
> - 本工程基于上游 ROS 2 移植版 [xiaoqi371317/SCAN-Planner-Ros2](https://github.com/xiaoqi371317/SCAN-Planner-Ros2)（提交 `103bce4`，Apache-2.0，上游说明保留于 [README_UPSTREAM_ROS2.md](README_UPSTREAM_ROS2.md) 与 [NOTICE](NOTICE)）扩展构建，**严格保持原版核心避障规划与底层控制器 C++ 代码及 `config/planner.yaml` 零改动**。
> - **完整真机部署方案与 S0–S5 验收流程**：请直接审阅 **[DEPLOYMENT_PLAN.md](DEPLOYMENT_PLAN.md)**。

---

## 1. 核心架构升级总览

面向 **云深处山猫 M20 Pro**（AOS `10.21.31.103` / NOS `10.21.31.106` / GOS `10.21.31.104`，前后双 96 线速腾 RSAIRY 雷达 + 200 Hz IMU）室内平地与 **1F–2F 折返楼梯** 自主导航：

1. **全程 Mode 3 统一方案（平地 + 楼梯不切模式）**：
   - 平地段与楼梯段统一由一条人工遥控示教录制的连续 3D 地面参考路径 YAML 表达（平地 `z` 恒定，楼梯 `z` 沿踏面单调变化），全程运行 `navi_mode:=3`，消除平地/楼梯切模式与折返路由风险。
   - 新增 [route_recorder.py](src/planner/plan_manage/scripts/route_recorder.py)（减一次 `body_height`、平地锁高、`--reverse-from` 一键生成 2F→1F 反向路线）与 [validate_route.py](src/planner/plan_manage/scripts/validate_route.py)（坐标系、NaN、间距、<=30° 坡度、Z 反转及先验图包围盒校验）。
2. **`Super-LIO` 已完整纳入仓库（`src/localization/`）并适配 M20**：
   - 锁定纳入 [Liansheng-Wang/Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) `ros2` 分支（提交 `f89f48d`，GPL-3.0，详见 [src/localization/UPSTREAM_PIN.md](src/localization/UPSTREAM_PIN.md)）。
   - 新增按 `PointField.name` 解析的 `LID_TYPE::ROBOSENSE = 8`（同时兼容合并双雷达非单调时间戳 `XYZIRT` 与纯 `XYZI` 帧时间退化）、修复绝对路径 `save_map_dir` 落盘，提供 `m20_mapping.launch.py` 与 `m20_relocation.launch.py`。
3. **严格落实 `base_link` 零二次变换约定**：
   - 山猫 M20 Pro 出厂 `send_separately=false` 时 `/LIDAR/POINTS` 与 `/IMU` 已在 `base_link`（仅点云 header 写 `lidar_link`）。
   - 新增 C++17 [base_link_cloud_filter_node.cpp](src/planner/plan_manage/src/base_link_cloud_filter_node.cpp) 做零 TF / 零外参机身自遮挡盒裁剪与 `frame_id="base_link"` 规范化（无损字节拷贝）；新增 [odom_to_tf.py](src/planner/plan_manage/scripts/odom_to_tf.py) 广播 `world -> base_link`（绝不伪造 `lidar_link` TF）；规划器叠加 [planner_m20.yaml](src/planner/plan_manage/config/planner_m20.yaml) 并强制 `cloud_is_world=false, need_extrinsic=false`。
4. **打通 `drdds` `/NAV_CMD` 底盘桥接与 S1 体检门禁**：
   - 新增 [src/drdds](src/drdds)（12 个 M20 Pro 官方 ROS 2 消息定义，含 `NavCmd`、`MotionInfo`、`MotionState`、`Gait`、`StdMsgInt32`）。
   - 新增 [twist_to_nav_cmd_bridge.py](src/planner/plan_manage/scripts/twist_to_nav_cmd_bridge.py)（20 Hz、0.40 s 看门狗、V1.1.7+ 官方步态死区 `0x3002`/`0x3003`、急停/RL 状态监控，默认 `dryrun=true` 仅发 `/cmd_vel_dryrun`）与 [m20_sensor_check.py](src/planner/plan_manage/scripts/m20_sensor_check.py)。
5. **GOS (`10.21.31.104`) 离线 ARM64 Docker 隔离部署**：
   - 提供 [docker/Dockerfile.m20_humble](docker/Dockerfile.m20_humble)（固定 `osrf/ros:humble-ros-base-jammy`、`--cpuset-cpus=4-7` 大核绑定、`/ws/data` 持久化卷）与一键隔离脚本 [deploy.sh](deploy.sh)。

---

## 2. 电脑端编译与验证命令（Ubuntu 22.04 / ROS 2 Humble）

> 说明：PC 仿真仅用于软件链路与配置完整性演练，不代表真机爬楼性能。

```bash
cd ros2_m20pro_deploy

# 1. 全量隔离编译（含 drdds, basic, super_lio, scan_planner, simulator）
./deploy.sh --mode sim --build --build-only

# 2. 运行全部 6 套单元与 Launch 测试（含新增 test_m20_pipeline_unit）
source /opt/ros/humble/setup.bash && source install/local_setup.bash
colcon test --packages-select scan_planner --event-handlers console_direct+
colcon test-result --verbose

# 3. 跨层 Mode 3 仿真演练（无显示器追加 --no-rviz）
./deploy.sh --mode sim --step demo3d

# 4. 离线校验 Mode 3 路线模板
ros2 run scan_planner validate_route.py \
  --route src/planner/plan_manage/config/route_1f_2f.example.yaml
```

---

## 3. 自动化验证记录（WSL2 Ubuntu 22.04 / ROS 2 Humble）

| 验证项 | 内容 | 实测结果 |
| :--- | :--- | :--- |
| **全量隔离编译** | `./deploy.sh --mode sim --build --build-only`（16 个功能包，含 `drdds`、`basic`、`super_lio`、`scan_planner`） | **16/16 全部编译通过** |
| **单元与 Launch 测试** | `colcon test --packages-select scan_planner` | **6/6 套件、25/25 用例 100% 通过**（0 error / 0 failure） |
| **核心代码零改动核查** | `git diff` 全部受保护核心规划/控制 C++ 文件及 `config/planner.yaml` | **0 行改动** |
| **`base_link` 过滤节点实测** | 输入 `frame_id="lidar_link"` 32B `XYZIRT`（含机身自遮挡、NaN、超距点） | 输出 `frame_id="base_link"`、无损保留 32B `ring`/`timestamp`、精准剔除自遮挡点 |
| **`/NAV_CMD` 桥接实测** | `dryrun:=false`, `RL=17`, `0x3003` 楼梯步态 | 死区抬升 `(0.15, -0.30, 0.40)`、0.30 s 超时自动归零、`/HES_STATUS=1` 立即归零 |
| **`Super-LIO` 建图与重定位节点** | `m20_mapping.launch.py`（输入 `ROBOSENSE` `XYZIRT`+`XYZI`+`/IMU`）与 `m20_relocation.launch.py`（加载 `map.pcd`） | 稳定运行无崩溃 |
| **路线校验与真机互锁** | `validate_route.py` 校验示例路线；`deploy.sh --mode real`（无 `--real-confirm`） | 两条路线均 **PASSED**；真机互锁拦截退出码 `3` |

---

## 4. 真机部署入口

详细网络配置、GOS 离线 Docker 打包导入、`base_link` 对齐规范与 S0 → S5 分阶段验收清单见 **[DEPLOYMENT_PLAN.md](DEPLOYMENT_PLAN.md)**。
