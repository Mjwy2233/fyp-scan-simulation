# 山猫 M20 Pro 实地三阶段自主导航测试执行手册 (`FIELD_TEST_3STAGE_PLAN.md`)

> **适用地图**：`data/maps/stair_new2_204719.pcd`（381,614 点，1F `z=-0.492 m` / 2F `z=+4.529 m` / 3F `z=+9.140 m`，2026-12-09 最高精度实测图，地板厚度 2.04 cm、零跳帧）。  
> **适用版本**：本仓库 `fyp-m20pro-deploy` 分支（核心 SCAN-Planner C++ 算法与 `planner.yaml` **0 行改动**；已完成 `body_height=0.50 m` 全链路统一、`--gait flat` 区域覆盖修复、`--init-pose` 非原点重定位支持、楼梯间 3D 体素 A* 折返平台防越栏修复及底盘/规划双诊断工具）。  
> **安全铁律**：全程双人协同（安全员手持遥控器紧盯急停，终端员看网页 `http://10.21.31.104:8088` 与日志）；**每一阶段均先 `nav-dryrun` 空跑通过，再进 `nav-live` 实车闭环**；前一级未通过绝不进下一级。

---

## 0. 出发前同步到 GOS (`10.21.31.104`) 与现场开机门禁

### 0.1 同步最新代码与预生成路线到 GOS（在电脑 WSL / Ubuntu 仓库根目录执行）

```bash
# 1) 同步仓库代码、默认地图与三阶段路线（自动排除 build/install/log/.git 等大目录）
./scripts/m20_pc.sh sync-code

# 2) 将地图与三阶段 12 条预校验路线 + 楼梯间 JSON 同步至 GOS 持久化目录 (/ws/data)
./scripts/m20_pc.sh push-map stair_new2_204719.pcd
./scripts/m20_pc.sh push-routes --all
```

### 0.2 在 GOS (`10.21.31.104`) 增量更新安装并执行开机体检（不动车）

```bash
ssh user@10.21.31.104
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2

# 1) 启动持久容器 + /IMU->/m20/imu 转发
./scripts/m20_gos.sh up

# 2) 增量编译更新 launch/config/scripts（仅需 ~15-30s；若容器内已编过 drdds/super_lio 则极快）
./scripts/m20_gos.sh build

# 3) S1 传感器门禁体检（要求 /LIDAR/POINTS ~10Hz、/m20/imu ~200Hz、Gate Status: PASSED）
./scripts/m20_gos.sh check 5

# 4) 底盘控制前提体检（遥控器先起立并切入【导航模式 + RL(17)】，核对 height ≈ 0.50m 且 HES=False）
./scripts/m20_gos.sh check-chassis 5
```

> **现场环境必检（发车前逐条打钩）**：
> - [ ] 1F / 2F（及 3F）楼梯间防火门已用门挡**完全撑开**；
> - [ ] 操作员与安全员站位保持在狗**正后方 ≥ 1.5 m**，切勿挡在狗前方激光雷达视野内；
> - [ ] 准备进入任意 `nav-live` 实车运行前，停止 NOS 原厂规划服务防双源冲突：
>   ```bash
>   ssh user@10.21.31.106 "sudo systemctl stop planner.service"
>   ```

---

## 预生成三阶段路线与真实 C++ 闭环仿真验收汇总

所有路线均已使用 `validate_route.py` 对照 `stair_new2_204719.pcd` 静态校验通过（`0 Error, 0 Z反转`），核心路线均已通过真实 C++ `scan_planner_node (Mode 3)` + `closed_loop_controller` 闭环仿真验证：

| 阶段 | 路线文件（容器 `/ws/data/routes/`） | 路径范围与用途 | 长度 / 航点数 | 高程 Z (m) / 最大坡度 | C++ Mode 3 闭环仿真结果 |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **一阶段 1A** | `stage1_1f_short.yaml` (+`_rev`) | 1F 原点 `(0,0)` → 1F 宽敞大厅 `(1.5,-4.5)` | 5.58 m / 7 点 | `-0.49 → -0.49` / `0.0°` | **PASSED** (`16.8s`, RMSE `6.6 cm`, 终点误差 `7.5 cm`) |
| **一阶段 1B** | `stage1_1f_to_stair.yaml` (+`_rev`) | 1F 原点 `(0,0)` → 1F 楼梯间入口 `(5.0,-3.9)` | 6.85 m / 9 点 | `-0.49 → -0.49` / `0.0°` | 静态校验 **PASSED**（覆盖 1F 大厅转弯进门全段） |
| **二阶段 2A** | `stage2_stair_1f_to_mid.yaml` (+`_rev`) | 1F 楼梯口 → 下跑楼梯 → 1.5F 折返平台中心 | 6.43 m / 9 点 | `-0.49 → +2.04` / `33.0°` | 静态校验 **PASSED**（单跑爬楼 + 平台稳停验证） |
| **二阶段 2B** | `stage2_stair_1f_to_2f.yaml` (+`_rev`) | 1F 楼梯口 → 1.5F 折返 180° 掉头 → 2F 楼梯口 | 12.96 m / 17 点 | `-0.49 → +4.53` / `33.0°` | **PASSED** (`42.7s`, RMSE `7.3 cm`, 终点误差 `10.8 cm`, 16 次重规划) |
| **三阶段 3A** | `stage3_1f_to_2f_full.yaml` (+`_rev`) | 1F 原点 → 1F 平层 → 1F→2F 楼梯 → 2F 平台 | 19.81 m / 25 点 | `-0.49 → +4.53` / `33.0°` | **PASSED** (`65.5s`, RMSE `8.6 cm`, 终点误差 `13.1 cm`, 24 次重规划) |
| **三阶段 3B** | `stage3_1f_to_3f_full.yaml` (+`_rev`) | 1F 原点 → 1F→2F→3F 全程 → 3F 走廊 `(-6.0,-1.7)` | 42.89 m / 51 点 | `-0.49 → +9.14` / `36.1°` | 静态校验 **PASSED**（3A 顺畅后再尝试） |

---

## 一阶段：1F 单层定点 / 定轨迹自主跑

**测试目标**：验证 Super-LIO 先验重定位精度、Mode 3 轨迹跟踪、`/NAV_CMD` 桥接死区与急停响应，以及平层动态绕障能力。  
**起跑位置**：将机器狗放在 `stair_new2_204719.pcd` 建图起点附近（1F 大厅原点 `(0, 0)`，朝向与建图起始一致 `yaw ≈ 0°`）。

### 1.1 空跑验收（必做，不控车）

```bash
./scripts/m20_gos.sh nav-dryrun \
  --pcd stair_new2_204719.pcd \
  --route stage1_1f_short.yaml \
  --gait flat --auto-gait true --port 8088

# 等待 5 秒让 Super-LIO 完成初始 ICP 重定位，运行规划链路活检
./scripts/m20_gos.sh check-plan 6 --require-bspline
```
- **打开浏览器 `http://10.21.31.104:8088` 核对**：
  1. 顶部 `位姿` 稳定在 `(0.0, 0.0, 0.0)` 附近（静止 10 秒漂移 `< 0.05 m`）；
  2. `check-plan` 显示 `/m20/lidar/points_filtered` 为 `base_link` ~10 Hz、`/planning/bspline` 已规划出轨迹、`/cmd_vel_dryrun` 有正向合理速度输出；
  3. 顶部显示 `平层巡航`、步态 `agile_flat(0x3002)`。

### 1.2 实车定轨迹短距跑（`stage1_1f_short.yaml` → 返程 `_rev`）

> 确认已停 NOS `planner.service`，遥控器已切【导航模式 + RL(17)】，安全员手握遥控器。

```bash
# 去程：1F 原点 -> 宽敞大厅 (5.58 m，平地步态 0x3002)
./scripts/m20_gos.sh nav-live \
  --pcd stair_new2_204719.pcd \
  --route stage1_1f_short.yaml \
  --gait flat --auto-gait true --port 8088

# 观察日志（确认自动切入 0x3002 并正常跟踪）
./scripts/m20_gos.sh logs step1
```
- **通过标准**：自动切至 `0x3002`、平稳起步无左右抽搐、沿大厅中心走到 `(1.5, -4.5)` 后自动停稳；可在路径中放一个空纸箱复跑验证局部 3D 避障。
- **不重启原地跑返程或新定点**：机器狗停稳后，**无需重启节点**（保持重定位锁定！），直接在网页 `http://10.21.31.104:8088`：
  - **跑返程**：右侧卡片 4 下拉框选 `stage1_1f_short_rev.yaml` → 点 `📂 载入` → 点 `🚀 下发至 Mode 3 执行`；
  - **测试 1F 任意定点跑**：顶部点 `🎯 单点目标` → 在 1F 地图任意空旷处点击目标点 → 确认橙色 2D A* 路径无穿墙 → 点 `🚀 下发至 Mode 3 执行`；
  - **跑到楼梯间门口**：载入 `stage1_1f_to_stair.yaml` 并下发（验证从大厅进楼梯口对正）。

---

## 二阶段：楼梯间内自规划验证

**测试目标**：在真实混凝土楼梯间里验证 ① 3D 体素 A* 全局楼梯路径自动生成、② Super-LIO 在台阶/俯仰变化下重定位稳定无跳变、③ `scan_planner_node` 实时局部 B-spline 在窄楼梯与 180° 折返平台无误碰/不卡死、④ `twist_to_nav_cmd_bridge` 自动识别 `in_stairwell=true` 并锁定 `0x3003` + 爬楼限速 `(0.38, 0.35, 0.55)`。

### 2.1 进入楼梯间重定位方式（两种方式，强烈推荐方式 A！）

- **方式 A（强烈推荐 · 零重定位误差）**：
  延续一阶段已锁定收敛的 Super-LIO，**不关节点**，直接先用 `nav-dryrun`（或在网页触发急停后手动遥控把狗走到 1F 楼梯口 `(5.0, -3.9)` 朝向楼梯内部 `-Y`），此时网页上绿色狗箭头已经精准对齐 1F 楼梯口！
- **方式 B（在 1F 楼梯口直接重启启动 · 必须传 `--init-pose`！）**：
  将狗摆在 1F 楼梯口 `(4.8, -3.8)`、车头正对下跑楼梯（`-Y` 方向，`yaw = -90°`），**务必传入 `--init-pose`**（防止 Super-LIO 从原点 `(0,0,0)` 误收敛）：
  ```bash
  ./scripts/m20_gos.sh nav-dryrun \
    --pcd stair_new2_204719.pcd \
    --route stage2_stair_1f_to_2f.yaml \
    --gait stair --auto-gait true \
    --init-pose "4.8,-3.8,0.0,0,0,-90" --port 8088
  ```

### 2.2 阶段 2A：楼梯间纯自规划空跑验证（强烈建议先遥控走几级台阶观察规划器！）

1. 在 `nav-dryrun` 状态下（**不会向底盘发 `/NAV_CMD`**），运行诊断脚本：
   ```bash
   ./scripts/m20_gos.sh check-plan 8 --require-bspline
   ```
2. **人工用遥控器带狗缓步走上 3–5 级台阶甚至走到 1.5F 折返平台**，同时观察网页 `http://10.21.31.104:8088` 与再次运行 `check-plan 8 --require-bspline`：
   - **必检 5 项通过标准**：
     1. `/lio/odom` 随爬楼平滑上升，`max_jump < 0.15 m`，网页绿色箭头精准贴合楼梯跑道、不穿墙；
     2. `/m20/lidar/points_filtered` 保持 `base_link` ~10 Hz，未误报近身障碍；
     3. `/planning/bspline` 持续成功重规划（`replans > 0`，`dz > 0`），终端日志无连续 `Replan failed` 报错，网页蓝色实时 B-spline 曲线沿台阶居中延伸；
     4. 顶部状态栏自动变为紫色 **`🧗 爬楼模式 (楼梯间 1F→2F · 0x3003)`**，限速显示 `0.38/0.35/0.55`；
     5. `/cmd_vel_dryrun` 输出前进速度为正、在 1.5F 折返平台处自动输出原地转向 `vyaw`（`uturn_freeze` 生效）。
3. **验证网页实时楼梯间 3D 自规划**：在网页右侧卡片 2 点 `⚡ 体素化 + 膨胀层 · 自动生成楼梯路径`，核对耗时 `< 0.5 s`、最大坡度 `≈ 33°`、底部高程剖面无跳变、完整绕行 1.5F 折返平台。

### 2.3 阶段 2B：楼梯间半跑实车测试（1F 楼梯口 → 1.5F 折返平台稳停）

> 确认 2A 全部 5 项通过后，先只跑下半段直跑楼梯，验证爬楼稳停后再跑完整 180° 折返！

```bash
./scripts/m20_gos.sh nav-live \
  --pcd stair_new2_204719.pcd \
  --route stage2_stair_1f_to_mid.yaml \
  --gait stair --auto-gait true \
  --init-pose "4.8,-3.8,0.0,0,0,-90" --port 8088
# （注：若延续 2A 不断电重定位，只需停掉 dryrun 切 live 或在 live 模式下直接从网页载入 stage2_stair_1f_to_mid.yaml 下发）
```
- **通过标准**：自动切入 `0x3003`（敏捷-楼梯）、居中对正台阶不偏磨扶手、稳稳停在 1.5F 折返平台中心。

### 2.4 阶段 2C：1F→2F 完整楼梯间实车测试（含 1.5F 折返平台 180° 掉头）

```bash
./scripts/m20_gos.sh nav-live \
  --pcd stair_new2_204719.pcd \
  --route stage2_stair_1f_to_2f.yaml \
  --gait stair --auto-gait true \
  --init-pose "4.8,-3.8,0.0,0,0,-90" --port 8088
```
- **通过标准**：1F 入口 → 下跑爬升 → 1.5F 折返平台原地转向对正（安全员重点盯防机头/机尾离中隔栏与外墙间距）→ 上跑爬升 → 2F 楼梯口稳停。

---

## 三阶段：带平层 + 带楼梯完整跨层自主导航

**测试目标**：一气呵成完成“1F 平层大厅自主导航 → 自动进入楼梯间 → 1F→2F 连续爬楼折返 → 2F 平台停稳（及可选 2F→1F 下楼返回 / 1F→3F 走廊）”。

### 3.1 阶段 3A：1F 原点 → 1F 平层 → 1F→2F 楼梯 → 2F 平台（核心验收）

1. 将机器狗放回 **1F 大厅建图原点 `(0, 0)`**（朝向 `yaw ≈ 0°`），先空跑 10 秒确认重定位锁定：
   ```bash
   ./scripts/m20_gos.sh nav-dryrun \
     --pcd stair_new2_204719.pcd \
     --route stage3_1f_to_2f_full.yaml \
     --gait stair --auto-gait true --port 8088

   ./scripts/m20_gos.sh check-plan 6 --require-bspline
   ```
2. 确认网页绿色位姿准确且蓝色轨迹正常后，启动实车闭环（全程建议统一 `--gait stair`，避免在楼梯门口停顿切步态；如希望测试“平层 `0x3002` → 进楼梯自动停稳切 `0x3003`”，可改为 `--gait flat`）：
   ```bash
   ./scripts/m20_gos.sh nav-live \
     --pcd stair_new2_204719.pcd \
     --route stage3_1f_to_2f_full.yaml \
     --gait stair --auto-gait true --port 8088
   ```
3. **（可选）2F → 1F 全程下楼返回**：
   - 到达 2F 稳停后，**保持当前节点不重启**，在网页右侧卡片 4 选 `stage3_1f_to_2f_full_rev.yaml` → 点 `📂 载入` → 点 `🚀 下发至 Mode 3 执行`；
   - 或在 2F 重启启动时加 `--init-pose "5.0,-4.0,5.03,0,0,180"`。
4. **（可选进阶）1F → 3F 走廊全流程**：
   ```bash
   ./scripts/m20_gos.sh nav-live \
     --pcd stair_new2_204719.pcd \
     --route stage3_1f_to_3f_full.yaml \
     --gait stair --auto-gait true --port 8088
   ```
   - 也可不传 `--route`，在网页直接用 `✏️ 选平层路径` 现场在 1F 和 3F 选自定义目标点 → 点 `🔗 一键联通各楼层路径` → 点 `🚀 下发至 Mode 3 执行`！

---

## 急停、收尾与现场快查排障表

### 三重急停（任意时刻立即生效）
1. **手持遥控器急停 / 直接掰摇杆手动接管**（最高硬件优先级）；
2. **网页右上角红色 `⛔ 急停` 按钮**（立刻将 `/NAV_CMD` 归零）；
3. **GOS 终端**：`./scripts/m20_gos.sh stop`（退出前自动补发零速帧）。

### 测试结束收尾（恢复原厂状态）
```bash
# 1) 在 GOS 优雅停止本工程节点
./scripts/m20_gos.sh stop

# 2) 在 NOS 恢复原厂导航服务（确保后续使用官方 App 正常）
ssh user@10.21.31.106 "sudo systemctl start planner.service"
```

### 常见现场异常快查表

| 现场现象 | 原因 | 10 秒处理方案 |
| :--- | :--- | :--- |
| 狗站着不动，日志显示 `motion_state=1 != RL(17)` | 未切入 RL 控制或导航模式 | 遥控器切【导航模式 + RL】，再跑 `check-chassis` 确认 `state=17` |
| 狗站着不动，日志一直 `Waiting for gait ...` | 步态切换中或车身未完全静止 | 等静止 2 秒；或遥控器手动切到对应步态（平地/楼梯）后再发车 |
| 发了路径但车不走，且 `/cmd_vel` 非零 | 忘了停 NOS `planner.service` 抢占，或仍在 `nav-dryrun` | 确认已执行 `ssh user@10.21.31.106 "sudo systemctl stop planner.service"` 且用的是 `nav-live` |
| 重定位位姿跑偏（如在楼梯口启动却显示在 `(0,0)`） | Super-LIO 用默认原点 `(0,0,0)` 误收敛 | 停止节点，带上准确 `--init-pose "x,y,z,0,0,yaw_deg"` 重启 |
| 楼梯间局部规划提示 `Replan failed` 频繁失败 | 防火门未全开、前方站人、或双圆柱包络稍大 | 清场并全开门；若极窄段擦边，可临时调小 `planner_m20.yaml` `double_cylinder_radius` (`0.30 -> 0.27`) 后重编译 |
| 平地慢速微调时出现轻微左右横跳 | 死区抬升对小横向误差过于敏感 | 提高 `nav_cmd_bridge.yaml` 的 `stop_epsilon_y` (`0.12 -> 0.16`) 或 `stop_epsilon_yaw` (`0.12 -> 0.16`) |
