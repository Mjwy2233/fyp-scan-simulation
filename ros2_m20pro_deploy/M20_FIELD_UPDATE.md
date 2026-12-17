# M20 现场复测说明 · 2026-12-18

适用于 `ros2-m20pro-deploy` 分支，基于 12 月 17 日晚的 `643e8ba`。本次修改了 Super-LIO、GridMap、规划器和控制器的 C++ 源码。旧手册中的“核心零改动”、默认全程楼梯、网页自动放宽障碍等说明已过时。

**目前完成 PC 回归和 ROS 2 空跑仿真。尚未在 M20、RK3588 和真实楼梯验收。旧图有两条路线被拦截，先不要拿它们发车。**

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
→ SCAN Mode 3 (REFERENCE_PATH) → 全局多项式 → 局部 B 样条 /planning/bspline
→ closed_loop_controller → /cmd_vel → twist_to_nav_cmd_bridge.py
→ /cmd_vel_dryrun 或 /NAV_CMD
```

1. **检查路线。** 地图载入后建立 2 m 分块索引并缓存最多六个楼层栅格。网页显示服务端规划时间。在线模式禁止缩小膨胀、忽略低障碍或穿墙直连。导入、缓存和编辑后下发的路线重新检查整段机身高度带和地面支撑，包含当前位置到首点。此检查覆盖网页入口，独立向 ROS 发路径或用命令行 `--route` 不经过网页校验。
2. **检查跟踪。** 保留短拐点。局部轨迹起点相对实测位置偏差超过 0.18 m 时重新从里程计起算。横向误差参与转向，航向误差大于 0.35 rad 就地转，减到 0.18 rad 后退出。默认关闭自动倒车。局部样条按 0.1 s 采样，偏离输入折线超过水平 0.85 m 或高度 0.35 m 就停下等待新路，日志为 `DETOUR_LIMIT`。这些是本次测试值，窄楼梯需按场地进一步限制。
3. **检查障碍。** 原有 6×6×3.6 m 滚动地图具备概率记忆。旧参数使单次自由射线就能清除已占据体素，拼接雷达的统一射线原点也有误差。现在同帧命中优先，首帧即可占据，新命中需两次空闲观测、饱和体素需三次才能清除。M20 检查整条局部轨迹，预计 1 s 内碰撞时先发停车样条，等速度下降再重算。
4. **检查速度保护。** 桥接以最新里程计和偏航角把近距命中保存在世界坐标中。全向短时保留 0.45 s，侧方最长 2 s，最多 32 帧。检查目标、限加速度后的速度与实测速度对应的机身扫掠范围，包括原地转弯。保护停车时冻结轨迹时钟。检查 `/m20/bridge_status` 的 `guard_reason`、`cloud_age_sec`、`awaiting_spline`、`estop_wait_new_path` 和 `odom_fault_reason`。断流锁止后，查清原因，恢复数据，重新下发新路线。单纯障碍消失后有可能自动恢复，靠近机身前必须急停。
5. **检查步态。** 按[山猫 M20 软件开发指南](https://alidocs.dingtalk.com/i/p/OlnXRl7ed542DGLp/docs/qnYMoO1rWxDL7r6LHbad2kA9W47Z3je9)核对导航模式、原厂规划器冲突、实际 RL(17) 和步态反馈。桥接按机身坐标系发 10 Hz 速度。默认平地 0x3002，进入已标定楼梯区先停稳，切 0x3003 并等待确认。`--gait stair` 会把区外默认步态也改成楼梯。没有标定区就无法凭几何形状自动选楼梯步态。

## 走廊下倾怎么复查

本次保留 Super-LIO。建图启动用常数内存累计至少 400 个 IMU 样本，要求跨度至少 1.8 s、单次间隔不超过 50 ms，并检查重力模长、角速度和振动。最初四帧地图插入期间检测到运动会重新初始化。建图和重定位都裁掉合并雷达中的机身区域。没有强制压平 Z，以免破坏真实坡道和楼梯。

- 狗站稳后再开始建图，直到日志出现 `Map init done` 才移动。查看 `Gravity seed`、`hold still` 和 `ROBOSENSE` 日志。只有 XYZI 或逐点时间无效时会回退到整帧时间，此时无法做有效的逐点运动补偿。
- 挑一段**现场已确认水平**的长走廊，记录地面起止 XY 和大致 Z。下面的坐标仅用于复现仓库示例。工具只读地图，沿走廊每约 0.5 m 取截面，报告拟合高差和残差。
- 在同一段做往返和多次冷启动对照，保留成功、失败两组原始包。若全图从起步就固定倾斜，检查初始重力、姿态和传感器轴向。若随行程逐渐增大，优先对比原始 IMU 与逐点雷达时间、转弯前后误差、长廊几何退化和 CPU 排队。先核对驱动的拼接方式，避免重复应用[硬件安装外参](https://alidocs.dingtalk.com/i/p/OlnXRl7ed542DGLp/docs/R1zknDm0WR3dN62dS94vel1YVBQEx5rG)。

```bash
python3 src/planner/plan_manage/scripts/check_level_corridor.py \
  --pcd data/maps/building_sc_2.pcd --start 0 0 --end 5 0 --floor-z -0.5
```

在这段 PCD 测得约 −0.83°，5 m 拟合高差 −0.072 m。尚无实地水准对照和当天原始包，无法据此判定根因或估算录歪概率。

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
python3 "$testdir/sim_m20_blocked.py" wall
python3 "$testdir/sim_m20_blocked.py" low
python3 "$testdir/sim_m20_blocked.py" outage
colcon test --packages-select scan_planner super_lio
colcon test-result --verbose
```

WSL x86-64、ROS 2 Jazzy、Release 实测。16 个包编译通过，两个包的 56 项测试通过。机载目标环境为 ARM64 和 Humble，须另测。

| 场景 | 结果 |
|---|---|
| 646,076 点，1F 六点路线 | 原版规划函数约 120 ms。新索引及边界约 38 ms，仅载图时做一次。首次规划约 20 ms，之后五次中位约 1.7 ms。在线模拟接口含整段检查约 2.4 ms，未计网络与浏览器渲染 |
| 1F 到 3F 已有楼梯缓存 | 生成候选从约 150 ms 降至约 23 ms。原图机身通道有点，在线校验拦截。此数字不代表首次计算楼梯或一次成功通行 |
| 4 m 直行、8 m 直角弯 | 终点三维误差分别 0.046 m、0.085 m，最大三维偏差 0.047 m、0.166 m |
| 运动中突然加入墙面、低障碍、点云中断 | 均停稳。模型触发后记录的最大前移约 0.04、0.04、0.18 m，采样 5 Hz。这些数不能用作实车刹停距离 |
| `stair_new2_204719.pcd` 配 `stage1_1f_short.yaml` | 原图起点占障，停在起点附近，首段在线检查也不通过。保留原始点云，需现场核对自反射、遮挡和地图版本 |

**实车边界**　仿真使用带速度滞后的质点与裁剪 PCD，无法复现双雷达真实视场、打滑、侧倾、跨步和 RK3588 负载。短期记忆只能保留已看到的点。保护矩形半长 0.49 m、半宽 0.33 m，反应时间 0.25 s、减速度 0.65 m/s² 均为初值。平地最低检查高度为机身原点下 0.32 m，楼梯区为下 0.10 m，矮物、落差和纯盲区仍存在风险。先在隔离平地、专人持实体急停的条件下核实测距、转弯扫掠、时钟、负载、反馈和不同速度刹停距离。未通过前不进入楼梯或人员混行环境。
