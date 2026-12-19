# M20 Pro 导航系统架构与变更

适用版本为 `ros2-m20pro-deploy` 下的 `ros2_m20pro_deploy`。这张图按 [GOS 脚本](../scripts/m20_gos.sh) 的默认接法绘制，主机为 RK3588，雷达驱动已经合并前后点云。命令见[操作手册](../OPERATION_MANUAL.md)，场景、误差和未通过的旧路线见[现场复测记录](../M20_FIELD_UPDATE.md)。

## 闭环链路

读图时顺着粗线看导航主链，细线看先验、位姿和保护输入，虚线看回传。橙色模块都在 `scan_planner_node` 的同一个执行器内。浏览器只发任务和操作请求，闭环运行在 GOS。SSH 或网页掉线后，真机可能继续行走。

```mermaid
flowchart TB
  subgraph input["01　传感器与定位"]
    direction LR
    L["前后雷达合并<br/>/LIDAR/POINTS"] ==> F["base_link_cloud_filter_node<br/>自反射裁剪与体素去重"]
    I["/IMU"] ==> R["m20_imu_relay.py<br/>Fast DDS"]
    R ==>|/m20/imu| O["Super-LIO relocation_node<br/>ICP 初值对齐与里程计"]
    L ==> O
    O -->|/lio/odom| TF["odom_to_tf.py<br/>world 到 base_link"]
  end
  M[("现场 PCD<br/>world")] --> O
  subgraph mission["02　任务入口"]
    B["浏览器<br/>实机模式"] ==>|HTTP 选点与开始执行| W["map_route_editor.py<br/>选层、平层与楼梯寻路、通道复核"]
    Y["预载 YAML<br/>仅带 --route"] --> P["reference_path_publisher.py<br/>收到里程计后一次下发"]
    W ==> A["/initial_path<br/>地面三维点序列"]
    P --> A
  end
  M --> W
  O -->|当前位置| W
  O --> P
  subgraph local["03　scan_planner_node · 单线程"]
    G["滚动 GridMap<br/>命中保护、射线、远处衰减与膨胀"] ==> D["局部优化与碰撞检查<br/>接缝校验、换轨或停车"]
    S["Mode 3 FSM<br/>有序进度、前瞻、到达判定"] ==> D
  end
  A ==> S
  O ==>|/lio/odom| S
  O --> G
  F ==>|/m20/lidar/points_filtered| G
  subgraph drive["04　跟踪与底盘"]
    C["closed_loop_controller<br/>速度、横向纠偏、原地转向"] ==>|/cmd_vel| H["twist_to_nav_cmd_bridge.py<br/>新鲜度、近距扫掠、步态、急停"]
    H -->|dryrun| V["/cmd_vel_dryrun<br/>仅观测"]
    H ==>|live 才发 /NAV_CMD 与按需 /GAIT| X["M20 底盘"]
    X -.->|/MOTION_INFO · /MOTION_STATE · /HES_STATUS| H
  end
  D ==>|/planning/bspline| C
  O --> C
  O --> H
  F -->|独立近距保护| H
  W -->|楼梯标定区与网页急停| H
  H -.->|/m20/execution_hold| C
  C -.->|/planning/go2_execution_frozen| S
  S -.->|/planning/route_status| W
  H -.->|/m20/bridge_status| W
  classDef sense fill:#e3f4f1,stroke:#147b72,color:#103d37
  classDef task fill:#e8efff,stroke:#416ac2,color:#192f61
  classDef plan fill:#fff1d8,stroke:#b67214,color:#583407
  classDef out fill:#fce7eb,stroke:#aa4053,color:#68162b
  class L,I,F,R,O,TF sense
  class B,W,A,P,Y,M task
  class S,G,D plan
  class C,H,V,X out
```

还有三组容易漏接的信号。网页读 `/grid_map/occupancy` 和 `/planning/bspline` 画局部障碍和参考轨迹。桥接同时听 `/initial_path` 和 `/planning/bspline`，新任务先等新样条，防止把旧速度带到下一次执行。`/m20/stairwell_zones` 和 `/m20/editor_estop` 分别传楼梯区域与网页急停，实体急停独立于网页。

## 建图、定位与运行模式

```mermaid
flowchart LR
  RAW["/LIDAR/POINTS"] --> MAP["map-start<br/>super_lio_node"]
  IMU["/m20/imu"] --> MAP
  RAW -.->|仅 raw| BAG["ros2 bag record<br/>off 时不启动"]
  IMU -->|lite 或 raw| BAG
  MAP -->|map-stop 正常退出合并| PCD[("maps/地图名.pcd")]
  MAP -->|/lio/odom，lite 或 raw| BAG
  BAG --> LOG[("bags/地图名_时间戳_档位")]
  PCD --> LOC["reloc-start 或 Step 1<br/>relocation_node"]
  RAW --> LOC
  IMU --> LOC
  INIT["--init-pose 或 /initialpose"] --> LOC
  LOC -->|/lio/odom| REC["route-record<br/>示教与反向 YAML"]
  LOC --> NAV["nav-dryrun / nav-live<br/>自带定位和网页"]
  PCD --> OFF["PC editor --offline<br/>离线规划与预览"]
  OFF --> FILES[("routes/路线.yaml<br/>地图名.stairwell_zones.json")]
  REC --> FILES
  FILES --> NAV
  PCD --> SIM["PC sim-route --with-bridge<br/>运动学积分和裁剪点云"]
  FILES --> SIM
```

- **建图**　[Step 0](../src/planner/plan_manage/launch/step0_mapping.launch.py) 用原始合并点云和转发 IMU。近点过滤与机身裁剪在 Super-LIO 内也执行。静止初始化至少 400 个 IMU 样本、跨度至少 1.8 s，同时检查间隔、重力模长、旋转和振动。看到 `Map init done` 再起步。无走廊倾角判废逻辑。[录包档位](../OPERATION_MANUAL.md#map)只影响写盘。`map-start` 默认 `lite`，只录转发 IMU 和里程计。`--bag off` 关闭录包，`--bag raw` 加录原始合并点云。通过 `ros2 bag info` 核对数据。导航不启动录包。
- **定位**　[Step 1](../src/planner/plan_manage/launch/step1_navigation.launch.py) 默认自己启动 [重定位](../src/localization/super_lio/launch/m20_relocation.launch.py)。`reloc-start` 用于单独核位姿或录路线。两个启动流程互相替换。已完成定位后再拖初值不能保证重置滤波器。换地图应停止当前任务，按新图重启。
- **真机输入**　默认 `send_separately=false`，双雷达融合节点关闭。合并点必须已在 `base_link`，过滤器修改帧名无法校正装反的外参。主栈 Cyclone DDS，IMU 转发和底盘桥 Fast DDS。跨 DDS 的话题发现、可靠性和时钟要在车上验。
- **三种预演**　网页仿真是 Python 预览。`sim-route --with-bridge` 跑实际 C++ 规划、控制和空跑桥，位置由简化模型产生。`nav-dryrun` 使用实物传感器和实际里程计，机器不走时任务不会靠时间自动到达。只有 `nav-live` 能经本项目桥接输出底盘命令。

## 数据、坐标与频率

| 位置 | 接口或节拍 | 消费者与检查方法 |
|---|---|---|
| 合并雷达 | `/LIDAR/POINTS`，现场期望约 10 Hz | 原始输入并行送给定位和过滤器。过滤器不重打时间戳，输出可靠的 `PointCloud2`，供 GridMap 和桥接分别订阅。 |
| IMU | `/IMU` → `/m20/imu`，期望约 200 Hz | Fast DDS 转发，Super-LIO 按时间与雷达配对。`check` 只看基本频率，逐点时间、拼接和延迟要另查。 |
| 位姿 | `/lio/odom`，事件驱动 | `world` 中的机身位姿，TF 补发到 `base_link`。水平速度单位 m/s，角速度 rad/s。启动初值的三个角用度。 |
| 路线 | `/initial_path`，`nav_msgs/Path`，任务触发 | 网页或 YAML 发地面 Z，规划入口加一次机身高度，默认 0.50 m。显示、示教和起点校验反向减一次。 |
| 规划 | FSM 10 ms，安全检查 50 ms，合并点云到帧就更新占据 | 合并云在回调里直接投射和更新，同进程还保留 50 ms 更新定时器。单次优化过长能推迟下一次回调。样条按需发布，不能用固定 Hz 验收。 |
| 跟踪 | `/cmd_vel`，10 ms 定时器 | 机身坐标系平面 `vx, vy, wz`，底盘桥另做限速、死区补偿和制动保护。 |
| 桥接 | 10 Hz 速度出口，状态发布间隔至少 0.5 s | `dryrun` 与 `live` 互斥。点云和里程计接收超时均为 0.35 s，速度指令超时为 0.40 s。 |
| 显示 | GOS 无 RViz 时占据可视化 4 Hz | 仅每五个 50 ms 显示周期遍历一次体素。TF、占据更新和碰撞检查保留原节拍。无订阅者时跳过对应点云发布。 |

以上均为配置或预期值。实际频率受传感器、DDS、调度和求解耗时影响。

<a id="fading"></a>
## 障碍记忆与轨迹接手

拿“前雷达看到柱子，右转后柱子进入侧盲区”举例。最后一次看到它时，局部栅格和近距保护分别记了一笔，两边各自决定能否继续走。

| 记录位置 | 写入与刷新 | 清除条件及用途 |
|---|---|---|
| 已知地图 PCD | 建图正常退出时合并保存 | 导航时重定位和网页各自读取。临时障碍不写回。原图有人或自反射，等待 4 s 也不会消失。 |
| [GridMap](../src/planner/plan_env/src/grid_map.cpp) | 6 × 6 × 3.6 m 滑窗、5 cm 体素。合并雷达同一轮更新内只要有命中就优先计命中，达到饱和仍刷新时间。 | `grid_map.hit_memory_sec=4.0` 从最近处理命中计。之后接受空闲射线，1.4 m 外还允许时间衰减。滑出窗口或重置也会回收。供局部优化和碰撞检查。 |
| [速度保护](../src/planner/plan_manage/scripts/m20_collision_guard.py) | 过滤点中距机身原点 2 m 内、相对 Z 在 −0.35 至 0.32 m 的回波按当时可用位置和偏航存到世界系。 | `side_memory_sec=4.0` 按接收时刻扣去点云年龄计算，每批独立过期。随当前姿态投回机身系，检查直行、侧移和原地转角扫掠。位姿跳变清历史并触发故障。 |
| [网页显示](../src/planner/plan_manage/scripts/map_route_editor.py) | 订阅未膨胀的 `/grid_map/occupancy`，按机身高度切片并降采样。 | 显示最近一帧，新空帧清空，超过 4 s 无更新隐藏。界面颜色不参与控制。 |

### 柱子被移走后还会绕多久

以下按[真机参数](../src/planner/plan_manage/config/planner_m20.yaml)说明。时间从最后一次命中算起，假定点云和定位正常，障碍仍在滑窗内。

| 情形 | 规划栅格如何处理 |
|---|---|
| 前 4 s | 同一体素重新命中就重新计时。合并云从虚拟机身中心发出的空闲射线不能提前抹掉柱子。 |
| 4 s 后射线穿过原位置 | 恢复空闲更新。按当前概率，从最低值起仅命中一次通常还需两轮空闲，饱和需三轮。已衰减时可能更快。 |
| 没有射线穿过，距机身中心大于 1.4 m | 对数几率逐步下降。仅命中一帧约 6.1 s、饱和约 8 s 后退回未知，并撤销该体素贡献的膨胀。重叠障碍各自保留计数。 |
| 没有射线穿过，距机身中心不超过 1.4 m | 暂停时间衰减。此时搬走柱子与柱子仍在侧盲区可能产生相同观测，仍可能一直绕或停。移出保护圈后才继续衰减。 |
| 断流或旧消息 | 使用递增、非空的有效点云，云龄上限 0.35 s，位姿龄上限 0.40 s。过期、重复点云不驱动更新。恢复后不补扣长断流时间。 |

**为何选 1.4 m。** 用速度保护的带余量矩形算转动半径 `hypot(0.49, 0.33) ≈ 0.59 m`，按同时达到平移限速 `v = hypot(0.55, 0.35) ≈ 0.65 m/s` 估算。加上最大云龄与反应时间内的位移 `v × (0.35 + 0.25)` 和制动距离 `v² / (2 × 0.65)`，合计约 1.31 m。`grid_map.fading_keep_radius=1.40` 取少量余量，按当前位置量水平距离。这个初值依赖制动和时延假设，需要实测。提高速度或改变底盘限幅后要重算。

**实现和边界。** `grid_map.fading_time_sec=4.0` 表示从饱和降到阈值所需的额外有效时间。每秒扣除 `(logit(p_max) − logit(p_occ)) / fading_time_sec`。设为 `0.0` 可关闭时间衰减。复用命中时间数组，每次处理五分之一，10 Hz 下约每 0.5 s 扫一轮，实际消失时间还受调度与显示采样影响。置信度逐步降低，跨阈值时才解除阻挡。局部规划可通过未知体素，未观测到的真实物体仍有风险。原 PCD 和已生成的全局参考折线不会随之改写。

**现场处置。** 速度保护独立保留最近 4 s 回波。低障碍可能只有这一路能看到。整路点云中断按 0.35 s 超时处理，行进中锁止后要消除故障并重新下发。传感器正常时障碍移开可能自动续走，清障前先用实体急停。

### 停车复查

[Mode 3 状态机](../src/planner/plan_manage/src/scan_replan_fsm.cpp)在约 2 s 内沿路线未推进 10 cm，且实测平移速度低于 0.06 m/s、偏航角速度绝对值低于 0.10 rad/s 时报告 `REOBSERVING`。[GridMap](../src/planner/plan_env/src/grid_map.cpp) 继续处理有效点云，将落在局部窗口外的合并云射线裁至窗口边界，保留原先遗漏的 3–5 m 背景回波在窗口内的观测。边界不作命中。停车复查期间另以最高 5 Hz、每次至多 3000 条射线复查前方近区，在前方 ±45° 内轮换抽样起点，补充普通射线因重合提前终止而跳过的旧占据。射线各轴到达终点所在栅格后停止沿该轴步进，防止边界舍入造成越过终点后无限遍历。仍遵循同帧命中优先与 4 s 保护，不凭缺失的回波放行。

该状态不发探测动作，也不重置进展计时。重新起步优先按实测状态和当前局部目标生成初始轨迹，连续失败时每四次再尝试一次随机初值。恢复运动后退出复查。约 12 s 无进展仍结束任务。保护框在 1 m 直廊中横偏 10 cm 时，原地再转 10° 就可能扫墙，见[窄路与遮挡实测记录](PASSAGE_TESTS.md)。

### 轨迹接手

```mermaid
flowchart TB
  A["里程计向前投影<br/>进度不跨越折返平台"] --> B{"当前样条预计撞到<br/>已有占据吗"}
  B -->|"超过 2 s 或无碰撞"| N["按进度更新局部目标<br/>正常沿旧段取位置、速度、加速度"]
  B -->|"1 至 2 s 内"| R["从实测状态立即重算<br/>直段可试两侧出口"]
  B -->|"1 s 内"| Z["先制动，停稳后限频重试"]
  N --> F{"有适合沿参考线<br/>取样的平地弯道或单调坡段吗"}
  R --> F
  F -->|是| G{"按曲率估速，生成局部样条<br/>动力学、接缝、通道与碰撞检查通过吗"}
  F -->|否| H["调用 SCAN 局部优化器"]
  G -->|通过| T
  G -->|未通过| H
  H --> Q{"优化后的新段通过接缝、通道<br/>及整段碰撞检查吗"}
  Q -->|通过| T["发布新样条<br/>控制器按实际跟踪误差推进"]
  Q -->|未通过| U{"普通刷新且旧段<br/>余量充足并复查通过吗"}
  U -->|通过| K["短时沿旧段走，0.20 s 后重试"]
  U -->|未通过| Z
  T --> E{"原终点到位且停稳吗"}
  E -->|是| DONE["REACHED"]
  E -->|否| A
  Z -->|仍有安全重试机会| R
  K --> A
```

- [网页](../src/planner/plan_manage/scripts/map_route_editor.py) 在载图时建立 2 m 分块索引，最多缓存六个平层栅格。能直连就直连，绕障用 A*、视线拉直和逐段复核的圆角。粗栅格搜索失败时在有限范围用 5 cm 栅格重试，最多扩展 12000 次。平层单弯还用局部 5 cm 栅格复核圆角。保留地面支撑与膨胀半径，细搜索返回的每一段再与障碍点核对实际距离。人工指定的必经点保留。跨层用[楼梯规划](../src/planner/plan_manage/scripts/stairwell_planner.py)，校验楼层交接位置、地面支撑、机身净空和桥接区域。`--route` 走另一个发布器，GOS 脚本检查通道，但缺少网页的在线区域比对。
- [Mode 3](../src/planner/plan_manage/src/scan_replan_fsm.cpp) 按三维折线推进，向前投影上限 0.85 m，默认前瞻 2.4 m，原 SCAN 求解器在弯道收短目标距离。约每走 0.45 m 刷新，末段避免无效重算。滞后超过 0.18 m 时从实测状态重新接入。新段起点位置、速度偏差上限分别为 0.06 m、0.12 m/s，参考通道水平 0.85 m、高度 0.35 m。无法保证每次加速度连续。没有全局动态换路或行人运动预测。
- [控制器](../src/planner/plan_manage/src/closed_loop_controller.cpp) 偏航差超过 0.35 rad 原地转向，收至 0.18 rad 内再推进。水平滞后超过 0.14 m 冻结参考进度，约 0.10 m 内恢复。桥接保护独立于规划器，以半长 0.49 m、半宽 0.33 m 的矩形检查扫掠。反应时间 0.25 s、减速度 0.65 m/s² 为待实测初值。
- [底盘桥](../src/planner/plan_manage/scripts/twist_to_nav_cmd_bridge.py) 平地默认 0x3002，进入标定区预留的 XY 0.25 m、Z 0.35 m 缓冲后先停稳再申请 0x3003，等待反馈。平地上限 0.55 m/s，楼梯基础上限 0.15 m/s，符合条件的上行直段可单独指定巡航目标。空跑不发步态请求。跨层的规划模式保持 3。
- **到达**　原终点水平误差 ≤ 0.12 m、高差 ≤ 0.18 m、余下弧长 ≤ 0.24 m、实测速度 < 0.06 m/s、偏航角速度绝对值 < 0.12 rad/s 连续满足 0.40 s。终点无朝向约束。网页按时间戳匹配 `/planning/route_status`，下发成功、`TRACKING`、`REACHED` 是三个不同阶段。异常分支见[手册](../OPERATION_MANUAL.md)。

### 直梯上行如何授权

```mermaid
flowchart LR
  P["先验 PCD + 楼梯区 + /initial_path"] --> F["按上行直段预计算踏面索引"]
  L["过滤后的 base_link 点云"] --> B["桥接按采样时间和完整姿态变换"]
  O["/lio/odom"] --> B
  F --> T["核对横向支撑、前方连续观测和偏差"]
  B --> T
  L --> G["GridMap 保留原始输入"]
  G --> M["Mode 3 轨迹及碰撞检查"]
  T --> A["步态、剩余距离、速度上限"]
  A -->|"/m20/climb_ready，有效期 0.25 s"| M
  M --> C["闭环控制器"]
  C --> H["底盘桥检查目标、限幅输出和实测速度"]
  A --> H
  T --> H
  H --> N["/NAV_CMD 或空跑输出"]
  H -->|"/m20/execution_hold"| C
```

[踏面索引](../src/planner/plan_manage/scripts/m20_stair_terrain.py)只在指定梯段内解释与先验相符的回波。桥接保留原始近障记忆，路线变化、姿态不符或实时支持不足时恢复普通检查。`--stair-up-vx` 默认关闭提速。启用后只有已确认的直梯上行可使用专用弧长速度曲线，平台、转向、下行和普通绕障仍走原限速。详见[楼梯测试](STAIR_TERRAIN.md)。

### 平地弯道如何接入

网页从进出方向和墙面回波估计切线，用转角和可用长度生成圆弧候选，以带朝向的机身保护框余量排序，再复核地面支撑、通道和原始障碍点。无合格候选时保留原搜索结果。实机模式和空跑的 Mode 3 对平面弯道优先沿参考弧长生成局部三次 B 样条，按曲率、偏航速率和加速度限制估算速度。普通换段沿用接缝的位置、速度和加速度。候选未通过动力学、接缝、参考通道或局部占据检查时，退回原 SCAN 重规划。控制器根据实际样条前后两半的转向角和参考速度调节航向纠偏，桥接保护一直生效。见[新旧轨迹与分模块测试](CORNER_TESTS.md)。

### 连续弯和折返平台

平层 A* 路径出现近似平行或反向的进出口时，网页结合两侧墙面共同分配两个转弯占用的长度。短错位通道可在转满 90° 前开始反向转弯。两弯中间的人工必经点会分断这次拟合。

重新计算楼梯三维 A* 路线时，若能测得两条梯段、隔墙端点、对墙和平台支撑，尝试将折返圆弧放在同一高度的平台上。重新检查每一段的体素支撑和硬净空，失败则保留原路线。Mode 3 在单调坡段按三维弧长构造样条，`fsm.grade_speed` 默认 0.22 m/s，控制器加强坡段航向纠偏，上行时按局部坡度将横偏修正距离从 0.55 m 平滑增至最多 1.55 m，避免刚出平台就斜着抢回中心。下行保持正常回正力度。减速时相邻采样点小于 0.1 mm，候选和在线碰撞检查均回看最多 0.2 s 的轨迹来估计航向。标定区内前进与转向的组合指令遇阻，只有在上次输出平移归零、实测平移低于 0.05 m/s 且原指令已要求转向时，桥接才尝试保留同向纠偏。纯转向、实测制动和限速后的扫掠都要通过检查。[连续弯实测记录](LINKED_BENDS.md)区分平台通过与整段到达。

## RK3588 的进程与线程

原版只在创建容器时传 `--cpuset-cpus=4-7`。现在 [m20_cpu.py](../scripts/m20_cpu.py) 在各进程装载 ROS 和数学库前读取 Linux 实际允许的核，设好亲和性再 `exec`。默认四核下如下分组。

| 进程组 | 允许使用的逻辑 CPU | 进程及取舍 |
|---|---|---|
| lio | 4、5 | `super_lio_node` 或 `relocation_node`，建图和导航二选一。 |
| planner | 6 | `scan_planner_node`，包含航点推进、GridMap、碰撞检查和 B 样条优化。增加进程可用核不会让单线程回调同时运行。 |
| control | 7 | `closed_loop_controller`、`twist_to_nav_cmd_bridge.py`、`m20_imu_relay.py`，避免与网页寻路和规划求解共用核。三者仍共享 7。 |
| sense | 4、5、6 | `base_link_cloud_filter_node` 或可选融合，允许调度器避开繁忙核。 |
| aux | 4、5、6 | `map_route_editor.py` 的 HTTP 和 ROS 线程、TF、录包、示教、可选 YAML 发布。网页平层搜索和楼梯寻路都在编辑器进程内。 |

- 这是应用允许使用的核范围，内核、驱动和其他进程仍能竞争。`split` 取可用编号最高四核做主分组，超过四核时辅助组使用剩余许可核。少于四核时各组共享已有核。脚本不扩大容器权限，不自行启用 0–3。
- `M20_CPU_PROFILE=shared` 保留原亲和性，仅限制常见数学库线程。`off` 连数学库环境也保留原值。`split` 和 `shared` 将 OpenMP、OpenBLAS、MKL、NumExpr 等线程变量设为 1。DDS 线程数量、显式线程池和内核工作线程不能按 1 计算。构建阶段真机包串行，默认每包最多两个编译任务。
- `./scripts/m20_gos.sh cpu` 读取容器许可集和 `/proc/PID/task` 下每个线程的实际掩码，显示约一秒内 CPU 占用，100% 约为一个逻辑核。`Planned` 只表示本次命令选择的策略。必须同时看各进程行。已有进程不会因再次执行 `up` 就改变分组。切换后完整停启，详见手册。
- 无 RViz 时跳过额外的 `map_pub` 进程。网页和重定位仍各读一份 PCD。PC 仿真保留 `/map_generator/global_cloud`。上述分组由 GOS 启动脚本注入，裸跑 `ros2 launch` 不会自动分组。

## 调参时从哪里查

[启动文件](../src/planner/plan_manage/launch/step1_navigation.launch.py)读参数文件后，还会把命令行和实车覆盖值传入各节点。现场应核对实际进程与生效值。只改源码树里的 YAML 不会改变已经运行的节点。

| 问题 | 先查 | 再查 |
|---|---|---|
| 实车用了哪套规划与底盘接口 | [step1_navigation.yaml](../src/planner/plan_manage/config/step1_navigation.yaml) 的 `real_robot` | [deploy.sh](../deploy.sh) 和 GOS `cmd_nav`，尤其是 `--dryrun`、`--live-chassis`、`--route` 与 `--gait` |
| 体素、命中时间与重算时机 | [planner.yaml](../src/planner/plan_manage/config/planner.yaml) 基线 → [planner_m20.yaml](../src/planner/plan_manage/config/planner_m20.yaml) 实车覆盖 | 启动时再写入机身高度、坐标系、传感器类型与可视化间隔 |
| 转向、速度和刹停 | [controllers.yaml](../src/planner/plan_manage/config/controllers.yaml) 和 [nav_cmd_bridge.yaml](../src/planner/plan_manage/config/nav_cmd_bridge.yaml) | `real_robot.safety_limits` 覆盖控制器和桥接的平地上限。桥接独立配置楼梯上限、`side_memory_sec`、超时与死区 |
| 雷达安装与自身反射 | [m20_cloud_filter.yaml](../src/planner/plan_manage/config/m20_cloud_filter.yaml) 影响规划、近距保护 | 建图和定位另看 [m20_mapping.yaml](../src/localization/super_lio/config/m20_mapping.yaml) 与 [m20_relocation.yaml](../src/localization/super_lio/config/m20_relocation.yaml)。启动时 IMU 话题覆盖为转发后的 `/m20/imu` |
| 录包与检查 | [step0_mapping.yaml](../src/planner/plan_manage/config/step0_mapping.yaml) | [m20_sensor_check.py](../src/planner/plan_manage/scripts/m20_sensor_check.py) 查原始频率，[m20_field_diag.py](../src/planner/plan_manage/scripts/m20_field_diag.py) 查底盘、定位、过滤云、样条与桥接 |

## 改动依据与验证范围

| 对照 | 借鉴及差异 |
|---|---|
| [super_super_apm 已推送架构](https://github.com/wangfanxin/super_super_apm/blob/b8811cffee46d9cc9859c7f284450c4698997d7c/docs/ARCHITECTURE.md)、[进程调度](https://github.com/wangfanxin/super_super_apm/blob/b8811cffee46d9cc9859c7f284450c4698997d7c/scripts/run-mission.sh) | 对照 `main@16d40cb` 与 `codex/super-sitl-2ms@b8811cf`。沿用进程分组、数学库限线程、回读亲和性和重新接轨前校验。M20 按底盘速度、转向与视场重新分配。 |
| [ROG-Map 概率更新](https://github.com/wangfanxin/super_super_apm/blob/b8811cffee46d9cc9859c7f284450c4698997d7c/hku_super/rog_map/src/rog_map/prob_map.cpp) | 所查版本靠命中优先、空闲射线减分和滑窗回收。里程计超时只检查输入。没有在这段实现中发现按固定秒数删除全部障碍的定时器。 |
| [EGO-Planner-v2 的 fadingCallback](https://github.com/ZJU-FAST-Lab/EGO-Planner-v2/blob/9d85475ea7b9bf5c112cf7c3c3d0d3f9e96d9010/swarm-playground/tracking_ws/src/planner/plan_env/src/grid_map.cpp) | 沿用 `fading_time` 调节对数几率下降速度的思想。M20 额外限制保护期、保护半径和有效观测时间，速度保护独立计时。 |
| [Linux 线程亲和性](https://man7.org/linux/man-pages/man2/sched_setaffinity.2.html) 与 [ROS 2 Humble 启动前缀](https://github.com/ros2/launch/blob/humble/launch/launch/descriptions/executable.py) | 进程启动前设定，创建线程后核对实际结果。无实时调度权限要求。 |

**复测记录**　WSL x86-64、ROS 2 Jazzy、Fast DDS，本机限制到逻辑 CPU 4–7。Step 0 的四个进程与 Step 1 的八个进程均读回预期掩码。启动检查没有传入实车传感器数据。另用[网页空跑测试](../src/planner/plan_manage/test/smoke_m20_web.py)输入合成位姿和 10 Hz 点云，经过 HTTP 联通、下发、样条、控制、空跑桥和网页急停，实测占据可视化约 4 Hz。

独立[栅格测试](../src/planner/plan_manage/test/sim_m20_hit_memory.py)在同一场景中检查 C++ 节点的占据与膨胀两路输出。每秒发 10 帧，第 5.5 到 6.6 秒之间刻意停发，间隔 1.1 s。时间从第一次命中计，下表为一次运行中最后一次可见的膨胀采样，含回调和采样误差。

| 位置 | 观测条件 | 最后仍占据 |
|---|---|---|
| 前方 1 m | 只命中一帧，随后持续有空闲射线穿过 | 4.09 s |
| 侧方 1 m | 只命中一帧，到第 10 s 才重新有空闲射线穿过 | 10.09 s |
| 后方 1 m | 第 1.2 s 再次命中，其余各帧有空闲射线 | 5.49 s |
| 远处 1.8 m | 单次命中，无清空射线 | 7.29 s |
| 远处另一点 | 连续两帧命中至饱和，无清空射线 | 9.29 s |
| 远处第三点 | 第 2 s 再次命中，无清空射线 | 11.49 s |

测试控制了射线出现时刻，未模拟真实视场或机身遮挡。远处三点的时间均包含断流间隔。另一次去掉断流的对照中，远处三点最后仍占据的时刻分别是 6.29、8.29 和 10.49 s。将时间衰减关闭后，三点到测试结束的 12.49 s 仍在。

**录包验证。** 在本地独立 ROS 域用 Step 0 外部定位模式输入 3 s 合成数据，IMU 200 Hz、里程计与点云 10 Hz，每帧 5 万点、每点 26 字节。`lite` 只写入 600 条 IMU 和 30 条里程计，目录共 260,610 字节。`raw` 另写入 30 帧点云，共 39,278,897 字节。`off` 和 `record_bag:=false` 都未创建包。另按 GOS 后台命令启动录包，确认收到 `SIGINT` 能退出并写出元数据。该对比仅用于验证话题选择，真机占用取决于点数、时长和存储格式。

**仍需现场验收**　Humble ARM64、Cyclone DDS 与 Fast DDS 混用、雷达时间戳、机身反射、转弯盲区、负载峰值、真实停车距离及上下楼梯。请从隔离平地开始。旧图的检测失败和仿真误差保留在[复测记录](../M20_FIELD_UPDATE.md)。
