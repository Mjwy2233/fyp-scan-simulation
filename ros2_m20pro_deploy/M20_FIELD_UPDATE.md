# M20 现场复测说明 · 2026-12-19

**上行踏面识别与直梯速度**　更新后执行 `./scripts/m20_gos.sh build`。先看[手册第 4 节](OPERATION_MANUAL.md)和[楼梯复测](docs/STAIR_TERRAIN.md)。网页和桥接仍然检查障碍，只有直线上行可选 `--stair-up-vx 0.70`。旧图 `stair_new2_204719.pcd` 与旧路线 `stage3_1f_to_3f_full.yaml` 组合未通过净空检查，不能用于直接发车。本版 PC 闭环中，32 组无障碍到达，8 组有障碍拦停。真机爬楼仍需验收。以下保留各版本历史结果。

**连续弯与楼梯折返**　[测试记录、轨迹图和逐次数据](docs/LINKED_BENDS.md)覆盖 1 m 净宽左右弯和掉头弯。76 个平地场景均跑通，其中 1 个修复仿真启动时序后补跑。弯中障碍移走后 8/8 到达，持续封路 4/4 停车。楼梯平台和整段跨层分别验收，不等深台阶仍可能触发停车。标定楼梯区默认前向限速 0.15 m/s，待真机验证。升级涉及 `plan_env` 和 `scan_planner`，按[操作手册](OPERATION_MANUAL.md)全量编译后重新联通。PC 的 `colcon` 83 项通过，未实测 RK3588 或底盘。

**上版平地单弯（`84e042d`）**　升级涉及 `bspline_opt` 和 `scan_planner`，按[操作手册](OPERATION_MANUAL.md)完整执行 `./scripts/m20_gos.sh build`，从网页重新联通。PC 合成 1 m 直角弯 42/42 次到达，另有 4 次动态封路均按预期停车，`colcon` 75 项通过。最小保护框间隙 25.8 mm，实车、楼梯平台和 RK3588 耗时待测。见[轨迹、对照组与复现步骤](docs/CORNER_TESTS.md)。

**上一版窄路补测（`6f9edcc`）**　相对 `500518d`，更新了局部射线、停车复查、Mode 3 重试和网页细栅格回退。涉及 `plan_env`，升级须完整 `./scripts/m20_gos.sh build`。PC 回归更新为 70 项通过，另有 6 项 CPU 和启动脚本测试。合成 1 m 直廊与门洞闭环到达，1 m 等宽直角弯仍会停在转角前。详见[逐场景结果与复现步骤](docs/PASSAGE_TESTS.md)。

**前次补测**　请从[新版操作手册](OPERATION_MANUAL.md)升级。见[系统链路图与分核](docs/ARCHITECTURE.md)。新增 CPU 分组、跨 DDS 诊断和网页到速度出口的空跑检查。以下原始回归数字保留用于对照。

| 2026-12-18 PC 补测 | 结果 |
|---|---|
| Release 编译与自动测试 | ROS 2 Jazzy 编译 16 包，另用 `--mode real --build --build-only` 在独立目录从零编译 10 个真机目标包并重跑网页空跑，`scan_planner` 与 `super_lio` 共 67 项通过，另有 6 项 CPU 和启动脚本测试通过。 |
| 限制到 CPU 4–7 启动 | 建图 4 个进程、导航 8 个进程，逐线程核对实际亲和性。仅验证启动与调度，未接入实车雷达和 IMU。 |
| `smoke_m20_web.py` | 本机 Fast DDS，合成静止里程计与点云走无 RViz 的 Step 1。HTTP 联通及下发成功，`check-plan --require-bspline` 通过，收到空跑速度，网页急停归零。显示约 4 Hz。 |
| 单帧与移动回归 | 三路回波实验中，连续空闲观测的前方点在 4.08 s 仍可见，5.70 s 才恢复观测的侧方点在 5.78 s 仍可见，随后均清除。绕柱最小采样分离量 0.166 m，终点误差 0.054 m。单帧低障碍后恢复到达。断流后末速度为零。 |

上述两次构建均使用 x86-64 和 Fast DDS。编译有上游警告，包括旧 `PolynomialTraj::getMeanVel()` 缺少返回值。当前 M20 路线没有调用这个统计函数。尚未完成 ARM64、Humble 和混合 DDS 验证。

适用于 `ros2-m20pro-deploy` 分支，基于 12 月 17 日晚的 `643e8ba`。本次修改了 Super-LIO、GridMap、规划器和控制器的 C++ 源码。旧手册中的“核心零改动”、默认全程楼梯、网页自动放宽障碍等说明已过时。

**目前完成 PC 回归和 ROS 2 空跑仿真。尚未在 M20、RK3588 和真实楼梯验收。旧图 `stair_new2_204719.pcd` 配套的 12 条 stage 路线和 `building_sc_2.pcd` 的楼梯缓存均未通过通道检查，禁止直接发车。**

## 获取和升级

在 PC 仓库根目录使用干净工作区。保留本地地图和标定文件，避免把现场数据写回 Git。

```bash
git switch ros2-m20pro-deploy
git pull --ff-only
cd ros2_m20pro_deploy
./scripts/m20_pc.sh build sim
```

按原有 PC 到 GOS 的同步流程更新源码。确认机器人已停稳、旧导航已退出、现场地图和标定文件有备份。以下命令在 GOS 部署目录运行。本次不能只做 `build --fast`，它只编译 scan_planner。

```bash
./scripts/m20_gos.sh build
./scripts/m20_gos.sh check 10
./scripts/m20_gos.sh check-chassis 10
./scripts/m20_gos.sh nav-dryrun --pcd 现场已核对的地图.pcd --gait flat --port 8088
```

先检查现场点云、IMU、重定位质量和急停。空跑只发 `/cmd_vel_dryrun`，不会请求步态或驱动底盘。确认主栈 CycloneDDS 与桥接 FastDDS 互通，特别检查过滤后的 `/m20/lidar/points_filtered` 为可靠发布、frame 为 `base_link`、时间戳真实递增。手工关闭过滤器、切换雷达接法、改变 QoS 或使用旧桥接程序都需要重新核对接口。

## 实车链路与排查顺序

网页的“真机模式”将路线送到 `/api/publish_path`，实际能否驱动由 GOS 的 `nav-dryrun` 或 `nav-live` 决定。网页自身的仿真走独立预览逻辑。下面的 ROS 2 空跑工具可以覆盖 C++ 规划与跟踪及 Python 桥接。

```text
网页选点 → 平层 2D A* / 楼梯 3D A* → 地面航点 /initial_path
→ SCAN Mode 3 (REFERENCE_PATH) → 有序三维折线 → 局部 B 样条 /planning/bspline
→ closed_loop_controller → /cmd_vel → twist_to_nav_cmd_bridge.py
→ /cmd_vel_dryrun 或 /NAV_CMD
```

1. **网页选点**　用启动重定位的同一张地图。地图载入时建 2 m 分块索引，缓存最多六个楼层栅格。平层能直连就直连，绕障时用 A*、视线拉直、局部二次曲线圆角。每条新边用膨胀栅格检查，净空不够保留原拐点。只处理自动生成段，不移动人工指定的必经点。连续点选本身反复折返时仍会按点序走。网页在线执行和 GOS 的 `--route` 均检查整段机身高度带与地面支撑。直接向 ROS 发路径绕过先验地图检查。
2. **顺序跟踪**　`planner_m20.yaml` 中 `fsm.ordered_route` 仅对 Mode 3 生效。里程计在前方 0.85 m 弧长内向前投影，避免在回头弯、环路和上下层重叠时跳段。直路前瞻 2.4 m，弯道和平台按弦与航点偏差缩短。横向误差参与转向，偏航差超过 0.35 rad 原地转，回到 0.18 rad 内再推进。机身滞后超过 0.14 m 暂停推进参考时钟，回到约 0.10 m 内恢复。默认不倒车。
3. **重规划**　普通行驶每走约 0.45 m 刷新局部样条，末段不反复重算。从旧样条取位置、速度、加速度。水平滞后超过 0.18 m 或碰撞紧迫时从实测状态重算。平直区遇障优先尝试左右平移 0.68 或 0.78 m 的局部出口，保留原终点。新曲线起点与求解初态的位置差限 0.06 m、速度差限 0.12 m/s，整段按不超过 0.05 s 步长检查双圆柱碰撞和参考通道（水平 0.85 m、高度 0.35 m）。普通候选失败时，旧段仅在剩余超过 0.35 s 且复查通过时暂用，0.20 s 后再试。已知危险且无安全绕行时停车，停稳后限频重试。没有承诺任意接缝都能保持加速度和转向连续。
4. **占据与制动**　6×6×3.6 m 滚动栅格同帧命中优先。最后命中后保护 4 s，随后接受空闲射线。距机身中心超过 1.4 m 的旧占据还会随有效观测时间衰减，无新射线时单次命中约 6.1 s、饱和约 8 s 后退回未知。近处缺少穿透射线仍可能持续绕行，见[衰减规则与六组实测](docs/ARCHITECTURE.md#fading)。桥接按采集时间在世界坐标保留近距点 4 s，含前后与侧方。50 ms 安全定时器每 25 ms 采样一次局部轨迹，预计 2 s 内碰撞立即重算，1 s 内先制动。时间指沿当前轨迹撞到现有占据的时刻，不含行人运动外推。速度保护独立按当前速度、目标速度、限加速后的速度、点云时延和刹停距离扫掠矩形，包含原地转弯。低障碍可能只触发此保护。断流锁止要排除故障后重新下发，障碍消失后可能自动续走。接近机器人前先急停。
5. **检查步态。** 按[山猫 M20 软件开发指南](https://alidocs.dingtalk.com/i/p/OlnXRl7ed542DGLp/docs/qnYMoO1rWxDL7r6LHbad2kA9W47Z3je9)核对导航模式、原厂规划器冲突、实际 RL(17) 和步态反馈。桥接按机身坐标系发 10 Hz 速度。默认平地 0x3002，进入已标定楼梯区先停稳，切 0x3003 并等待确认。`--gait stair` 会把区外默认步态也改成楼梯。没有标定区就无法凭几何形状自动选楼梯步态。

## 到达判定与现场观察

网页下发消息与 `/planning/route_status` 按路径时间戳匹配。`TRACKING` 表示已接收。原终点水平误差 ≤0.12 m、高度误差 ≤0.18 m、剩余弧长 ≤0.24 m、实测速度 <0.06 m/s 和偏航角速度绝对值 <0.12 rad/s 连续满足 0.40 s 才报 `REACHED`。航点只有位置，终点没有指定朝向。无效或过时的里程计不能完成任务。

- `START_MISMATCH` 表示起点距实测位置水平超过 0.60 m 或高度差超过 0.35 m。`ODOM_LOST` 表示超过 0.35 s 未收到可用里程计。
- `STALLED` 表示 12 s 没有推进至少 0.10 m，`GOAL_MISSED` 表示末段超时仍未到位，`BLOCKED` 表示重算失败后停止。现场看 `/m20/bridge_status` 中的 `guard_reason`、`estop_wait_new_path` 和 `gait_confirmed`。先核查实际位置、避障和标定，再重新选点。
- 网页按已知楼层之间的中间高度检查交接处是否经过标定楼梯区，同时核对桥接回传的步态区域边界。区分上行和下行实测。折返平台、下行落差、脚下支撑和双雷达盲区仍是风险点。旧路线被拦截的原因包含机身带内密集回波，无法仅凭 PCD 判别是旧自反射、旁人还是实体障碍。保留原图。

## 建图启动与反射

Super-LIO 原有 0.25 m 近点过滤。导航点云过滤器还用 0.22 m 和机身盒。Step 0 直接读合并点云，建图与重定位现在也有机身裁剪，不会把导航过滤器的可视化输出误当作建图输入。

启动时保留 400 个 IMU 样本的最低要求，跨度至少 1.8 s、单次间隔不超过 50 ms，并检查重力模长、角速度和振动。在同一静止窗口保留最后四帧点云，`Map init done` 后可以走。200 Hz 时约 2 s，实际以日志为准。没有走廊倾斜度检测，不把可行坡道压平。[建图默认只录 IMU 与里程计](OPERATION_MANUAL.md#map)。需要复现漂移时，建图启动加 `--bag raw`，保留复现短段的输入点云，检查逐点时间、拼接方式、IMU 时间、队列延迟和走廊退化。只有 XYZI 或逐点时间无效时无法可靠去畸变。

## 方案取舍

| 对照实现 | 用在 M20 上的做法与边界 |
|---|---|
| [原始 SCAN](https://github.com/wuyi2121/SCAN-Planner/blob/b645d902d9a323a5f26e1da7d691d651fea916be/src/planner/plan_manage/src/scan_replan_fsm.cpp) 和 [EGO](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/plan_manage/src/ego_replan_fsm.cpp) | 保留局部样条和碰撞重算。替换 M20 的全局多项式投影与按样条超时结束逻辑。|
| [HKU SUPER](https://github.com/hku-mars/SUPER/blob/2ad3419c127a617c6d7df6925e81a14175a9c096/super_planner/src/super_core/super_planner.cpp) 和本地 super_super_apm | 候选通过接缝与余段复查之后才替换当前段。尚无独立的连续制动备用轨迹，也没有飞行器的升降绕障自由度。|
| [Nav2 目标及进度检查](https://docs.nav2.org/rolling/configuration_and_development/navigation_plugins/) 和 [碰撞监控](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/) | 分开判断到位、停稳、无进展和最终速度保护。后续应补动态障碍长期封路时的全局换路、故障分类恢复与任务取消回执。|
| [FFraankk/FYP 配置](https://github.com/FFraankk/FYP/blob/eb2ddabdb1224739cc72ed7bdc0e4f341548be9d/navigation/config/move_base_params.yaml) 和 [楼层管理](https://github.com/FFraankk/FYP/blob/eb2ddabdb1224739cc72ed7bdc0e4f341548be9d/navigation_manager/scripts/floor_manager.py) | 该项目用 ROS 1 move_base、TEB 和独立楼层管理。借鉴楼层连接显式校验，沿用统一三维坐标，不套用 Go2 的包络、限速或定时冲出平台。|
| [云深处 M20 部署示例](https://github.com/DeepRoboticsLab/sdk_deploy/blob/main/src/M20_sdk_deploy/README.md) | 关节控制和 MuJoCo 的接口层级不同。当前只测导航速度闭环，不引入策略推理或额外物理引擎。|

## PC 复现

在已编译的 ROS 2 工作区中运行。测试使用独立 ROS 域，在不连接真机的 PC 上逐项执行。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1
testdir=src/planner/plan_manage/test
fixture_dir=$(mktemp -d)
python3 "$testdir/benchmark_m20_routes.py" --fixtures "$fixture_dir"
./scripts/m20_pc.sh sim-route --with-bridge --pcd "$fixture_dir/hall.pcd" --route "$fixture_dir/hall.yaml"
./scripts/m20_pc.sh sim-route --with-bridge --pcd building_sc_2.pcd --route "$fixture_dir/straight.yaml"
python3 "$testdir/sim_m20_hit_memory.py"
python3 "$testdir/sim_m20_blocked.py" pole
python3 "$testdir/sim_m20_blocked.py" cleared
python3 "$testdir/sim_m20_blocked.py" early
python3 "$testdir/sim_m20_blocked.py" wall
python3 "$testdir/sim_m20_blocked.py" low
python3 "$testdir/sim_m20_blocked.py" outage
for leg in switchback down; do
  python3 src/planner/plan_manage/scripts/sim_mode3_route.py --with-bridge --pcd "$fixture_dir/switchback.pcd" --route "$fixture_dir/$leg.yaml" --max-time 46
done
colcon test --packages-select scan_planner super_lio
colcon test-result --verbose
```

WSL x86-64、ROS 2 Jazzy、Release 实测。16 个包编译通过，两个包的 67 项测试通过。机载目标环境为 ARM64 和 Humble，须另测。

| 场景 | 结果 |
|---|---|
| 646,076 点的 `building_sc_2.pcd` | 载图后索引 35.05 ms。平层六点规划函数首次 19.78 ms，热缓存中位 1.67 ms。4 m 单点目标本机 HTTP 首次 31.36 ms，十次热缓存中位 2.17 ms，下发校验 1.79 ms。HTTP 测试用模拟 ROS 发布器，未计 Wi-Fi 与浏览器渲染。|
| 1F 到 3F 已有楼梯缓存 | 生成候选约 22 ms。原图机身通道有点，在线校验拦截。此数字不代表首次计算楼梯或一次成功通行。|
| 4 m 直行、8 m 直角弯 | 终点三维误差 0.025 m、0.105 m。13 次直角弯任务换轨的最大参考位置差 0.0249 m、速度差 0.0097 m/s。|
| 6 m 走廊突然出现约 0.24 m 宽障碍 | 绕行回线，终点误差 0.050 m。未触发桥接保护停车。5 Hz 抽样的保护矩形与障碍最小分离量 0.143 m。9 次换轨最大参考位置差 0.0042 m、速度差 0.0018 m/s。|
| 整面墙、近墙、低障碍、点云中断 | 均停住。远墙在预测碰撞前 1.70 s 触发重算。单独撤掉一帧低障碍后约 4 s 恢复并到达。持续自由射线下栅格单帧命中在 4.08 s 仍可见，随后清除。|
| 合成 9.39 m 折返楼梯，双向 | 上、下行终点误差分别为 0.070 m 和 0.096 m，最大三维跟踪偏差 0.289 m 和 0.313 m。侧边余量可能不足。仿真使用踏面与参考高程混合估计 Z，不能验证爬楼能力。|
| `stair_new2_204719.pcd` 和 12 条 stage 路线 | 全部未通过原图通道检查。旧图起点原点附近半径 0.28 m、离地 0.29 至 0.80 m 内有 42 个回波。|

**如何解读**　几何与单元测试无需启动仿真。ROS 回归用带 0.08 s 一阶速度滞后的质点，100 Hz 积分、10 Hz 裁剪点云，逐条实时时长约 9 至 26 s。上表来自一次串行回归。换轨差值为控制器收到新样条时两段参考状态之差，跨次调度有波动，不能推断真机轮速、冲击或急停距离。

**实车边界**　仿真使用带速度滞后的质点与裁剪 PCD，无法复现双雷达真实视场、打滑、侧倾、跨步和 RK3588 负载。短期记忆只能保留已看到的点。保护矩形半长 0.49 m、半宽 0.33 m，反应时间 0.25 s、减速度 0.65 m/s² 均为初值。平地最低检查高度为机身原点下 0.32 m，楼梯区为下 0.10 m，矮物、落差和纯盲区仍存在风险。先在隔离平地、专人持实体急停的条件下核实测距、转弯扫掠、时钟、负载、反馈和不同速度刹停距离。未通过前不进入楼梯或人员混行环境。
