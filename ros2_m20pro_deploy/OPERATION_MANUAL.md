# 山猫 M20 Pro 导航操作手册

**2026-12-18 · `ros2-m20pro-deploy` · GOS 上的 ROS 2 Humble / ARM64**

已有系统更新从[第 1 节](#upgrade)开始。已经更新且地图可用，直接看[第 2 节](#known)。新机器先看[第 5 节](#first)。需要查信号流和参数时打开[系统链路图](docs/ARCHITECTURE.md)，测试证据见[现场复测记录](M20_FIELD_UPDATE.md)。

> **实车边界**　当前版本通过 PC 软件测试，尚未在 RK3588、M20 底盘或真实楼梯验收。首轮仅在隔离平地进行，专人持遥控器和实体急停。断网、关网页、清空路线、退出日志、SSH 断开都不能保证停车。急情优先使用实体急停，确认机器停稳后再处理软件。
>
> **禁止沿用旧路线直接发车**　`stair_new2_204719.pcd` 的 12 条 stage 路线、`building_sc_2.pcd` 的旧楼梯缓存未通过当前通道复核。先复核实物、地图和标定。不要删除原始点、放宽障碍校验或清空门洞来取得通过结果。

| 终端或位置 | 目录与用途 |
|---|---|
| PC | Ubuntu 或 WSL 的 Bash。Git 仓库内先进入 `ros2_m20pro_deploy`，运行 `./scripts/m20_pc.sh`。 |
| GOS | `ssh user@10.21.31.104`，然后 `cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2`，运行 `./scripts/m20_gos.sh`。每个新终端都要切目录。 |
| 容器 | 从 GOS 执行 `./scripts/m20_gos.sh shell` 进入。源码在 `/ws/SCAN-Planner-Ros2`，数据在 `/ws/data`。用 `exit` 返回 GOS。 |
| NOS | `10.21.31.106`。在 PC 通过 `nos-planner` 管理原厂规划服务。导航工作区装在 GOS。 |
| 浏览器 | 机载网页默认 [10.21.31.104:8088](http://10.21.31.104:8088)，PC 离线网页默认 [127.0.0.1:8088](http://127.0.0.1:8088)。仅在受控网络中开放控制台。 |

命令假设默认账号、地址和路径。自定义环境先核对 [PC 脚本](scripts/m20_pc.sh) 的 `M20_GOS_WS`、`M20_GOS_REPO_NAME`、`M20_GOS_HOST` 等变量与 [GOS 脚本](scripts/m20_gos.sh) 的实际挂载。GOS 持久数据默认在 `/var/opt/robot/data/fyp_nav_ws/data`，与源码目录同级。

<a id="upgrade"></a>
## 1　已有机器升级

**先在 GOS 停旧版本。** 机器人停稳后看 `status`。若在建图，先用第 6 节的 `map-stop` 合并、验图和备份。保存现场自定义源文件、配置、日志和持久数据。`down` 停节点和 IMU 转发，保留容器及数据。

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh status
./scripts/m20_gos.sh down
df -h . ../data
```

**PC 在仓库根目录更新。** 先检查未提交改动。若有本地修改，保留后再更新。无外网的现场应提前完成 Git 更新。`sync-code` 用 rsync 覆盖 GOS 源码目录中的同路径文件，不同步 PC 的 build、install 和日志。两端需要 rsync。它也携带仓库的示例数据，脚本和网页自动发现时只补缺失文件，保留持久目录已有的同名地图、路线及楼梯 JSON。明确执行 `push-map`、`push-routes` 仍可能覆盖同名文件。

```bash
git status --short
git switch ros2-m20pro-deploy
git pull --ff-only
git log -1 --oneline
cd ros2_m20pro_deploy
chmod +x deploy.sh scripts/*.sh
./scripts/m20_pc.sh sync-code
```

**GOS 全量编译。** 本轮修改了 `plan_env` 的射线遍历和 `scan_planner` 的规划与跟踪，此前还改过 `bspline_opt` 和 Super-LIO。`build --fast` 仅重编 `scan_planner`，这次不能用。若从压缩包解压，先恢复脚本执行权限。

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
chmod +x deploy.sh scripts/*.sh
./scripts/m20_gos.sh build && ./scripts/m20_gos.sh up
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh status
```

全量目标为 10 个真机包。只有看到 `Isolated build completed` 才继续启动，编译失败先排查。新镜像显式包含 `procps`。旧容器若缺 `ps` 或 `pgrep`，用第 5 节新建镜像并核对挂载。仅 `up` 时看到 IMU 转发一行很正常，启动导航后再看完整分组。

<a id="known"></a>
## 2　已知地图，先空跑

### 2.1　核对现场和控制权

PC 连上机器网络，确认 GOS 雷达驱动和 NOS 转发服务可用，沿用原厂合并雷达配置 `send_separately=false`。记录测试前原厂规划是否运行。以下 `status` 可见服务详情。执行 `stop` 前先把机器人停稳，确保现场允许切换控制权。

```bash
ssh user@10.21.31.104 'systemctl is-active rsdriver.service'
ssh user@10.21.31.106 'systemctl is-active multicast-relay.service'
./scripts/m20_pc.sh gos-list
./scripts/m20_pc.sh nos-planner status
```

若原厂规划正在运行，在 PC 停止并复核。`is-active` 只有确认 `inactive` 或 `dead` 才返回成功。`active`、`unknown`、SSH 失败或权限错误都不能视为已停。不要停雷达、转发或底层控制服务。

```bash
./scripts/m20_pc.sh nos-planner stop
./scripts/m20_pc.sh nos-planner is-active
```

GOS 启动转发并体检。按[山猫 M20 软件开发指南](https://alidocs.dingtalk.com/i/p/OlnXRl7ed542DGLp/docs/qnYMoO1rWxDL7r6LHbad2kA9W47Z3je9)核对站立、导航模式、RL(17)、步态及实体急停功能。

```bash
./scripts/m20_gos.sh up
./scripts/m20_gos.sh check 10
./scripts/m20_gos.sh check-chassis 10
ls -lh ../data/maps/*.pcd
```

| 检查 | 通过前要看到 |
|---|---|
| `check` | 合并雷达约 10 Hz，转发 IMU 约 200 Hz。脚本最低通过线分别为 5 和 100 Hz。静止加速度模长约 9.81 m/s²。核对雷达字段、实际帧和时钟，频率通过无法证明两路同步。 |
| `check-chassis` | `/MOTION_INFO` 有持续反馈，状态 RL(17)，`/HES_STATUS` 有实际反馈且未触发。未收到硬急停消息时状态未知，新版会提示核实。若设备只在状态变化时上报，先按本机文档核查接口与实体急停。 |
| 地图 | 选择本次现场已复核的 PCD。起点附近有固定结构可确认方向，实际楼层、立柱、门口与图相符。 |

### 2.2　GOS 启动，浏览器检查

下面的 `site_1f.pcd` 代表现场地图，请改成上一步列出的实际文件名。`--pcd` 接受文件名或容器里的绝对路径。默认不传 `--route`，系统等待网页下发。`nav-dryrun` 自带重定位、过滤、规划、控制、桥接和编辑器，启动前会停止旧工作负载。不要再单独启一个 `editor` 或 `reloc-start`。

```bash
MAP=site_1f.pcd
./scripts/m20_gos.sh nav-dryrun --pcd "$MAP" --gait flat --port 8088
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh logs step1
```

1. 打开 [GOS 网页](http://10.21.31.104:8088)，刷新页面并核对地图名。点击 **实机模式 (REAL ROBOT)** 和 **刷新自检**。核实桥接显示空跑，`dryrun=true`。网页“仿真模式”运行独立预览，“实机模式”将路径交给 ROS。是否能驱动由启动脚本决定。
2. 对照实物检查位置、车头、楼层和高度，静止几秒观察有无漂移或突跳。ICP 成功提示不能排除长走廊错位。换起点或定位失败见第 4 节。在线导航换地图需要停机重启。
3. 在 GOS 执行 `./scripts/m20_gos.sh check-plan 8`。应有连续 `/lio/odom`、`base_link` 非空过滤点云、桥接心跳和 `/cmd_vel_dryrun`。`guard` 为空，等待目标时可以没有样条。脚本早期启动检查只识别进程退出和部分日志错误，不等于整链路就绪。
4. 网页点 **全部清空** 清除上一次选择。确认“起点=机器狗”，选对楼层，在可视直走廊内先选 2–3 m 的目标，点击 **一键联通多层路径**。检查地面轨迹、高度剖面、拐角和机身余量。不要反复点击折返或把目标点放在墙上。路径修改后重新联通。
   - 单弯或连续弯先把目标放在最后一个弯后的直段，给两个弯留出共同调整的空间。短 S 弯和掉头弯避免在两弯之间强插必经点。需要指定必经点时放在前后直段，避开墙角。更新前保存的 YAML 不会自动重新拟合，需从网页重新联通并检查。
5. **先**在第二个 GOS 终端进入部署目录并启动下方检查，等终端显示 `[SPLINE_LISTENER]`，表示诊断节点已发现样条发布器。**再**在网页点击一次 **开始执行 (下发 /initial_path)**。样条按事件发布，先点执行再开检查可能错过第一条。

```bash
cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2
./scripts/m20_gos.sh check-plan 12 --require-bspline
```

如果直到检查结束仍没有提示，先排查里程计、过滤点云、控制器、桥接和样条发布器，再重跑检查。这条提示仅用于选择下发时机，必须实际收到样条才算通过。检查 `/planning/bspline`、`/cmd_vel`、`/cmd_vel_dryrun` 和桥接状态。看速度是否与目标方向一致，测试网页急停并确认空跑输出归零。只在安全时解除。中断任务后须重新下发。真机静止空跑不会给里程计虚构位移，约 2 s 无进展且已停稳会进入 `REOBSERVING`，约 12 s 无进展可能报 `STALLED`。需要模拟到达请用第 7 节。静态空跑没有验证轮速、刹停和实际转向。

<a id="live"></a>
## 3　切换实车与收尾

**各项检查通过且现场有人持实体急停后才执行。** 开始前在 PC 再核对 `./scripts/m20_pc.sh nos-planner is-active`。GOS 脚本会提示前提，不能代替现场确认。实车桥启动后可能已申请步态。首次不要带 `--route`，也不要在人员混行、楼梯口或落差边缘试车。

```bash
./scripts/m20_gos.sh stop
./scripts/m20_gos.sh check-chassis 10
./scripts/m20_gos.sh nav-live --pcd "${MAP:?先设置实际地图名}" --gait flat --port 8088
./scripts/m20_gos.sh cpu
```

- 若空跑用过 `--init-pose`，实车重启时按当前实际位置重新传入。重新打开网页，核对当前地图、定位、实际步态反馈和 `dryrun=false`，复跑 `check-plan 8`。只在状态正常时从当前位置重新选点、联通、开始执行。若 `check-plan` 通过但实际步态未确认，仍需等待并复核反馈。
- 观察 `TRACKING`、机身位置、局部轨迹和速度。先短直线，再原地转向、弯道、可控软障碍、遮挡后恢复。每项实测有余量才扩大范围。出现方向错、持续摆动、定位跳变或保护迟缓，立即实体急停。障碍移开后系统可能自动恢复，人员进入前必须停稳并锁止。
- `REACHED` 才表示到达并停稳。末点不约束朝向。网页显示已发布、轨迹画完或速度为零都不能单独证明任务成功。详细阈值见[链路图](docs/ARCHITECTURE.md)。

**收尾**　确认机器人停稳，GOS 执行以下命令。`stop` 保留 IMU，`down` 再停转发。`status` 会确保容器运行，重点看工作进程已退出。保留 `../data/logs/step1_nav.log`，下一次导航会覆盖同名日志。

```bash
./scripts/m20_gos.sh stop
./scripts/m20_gos.sh down
./scripts/m20_gos.sh status
```

确认项目已不发速度，再在 PC 按测试前的状态恢复原厂规划。若原来就停用，不要额外启动。

```bash
./scripts/m20_pc.sh nos-planner start
./scripts/m20_pc.sh nos-planner status
```

<a id="reloc"></a>
## 4　重定位、示教与多层通行

**只核定位**　在 GOS 指定现场图。以下假定建图原点附近起跑。单独定位流程不会启动完整规划和底盘桥。`editor` 可配合它看位姿，不能用来替换正在导航的网页进程。

```bash
MAP=site_1f.pcd
./scripts/m20_gos.sh reloc-start --pcd "$MAP"
./scripts/m20_gos.sh editor --pcd "$MAP" --port 8088
./scripts/m20_gos.sh logs reloc
```

**非原点起跑**　`--init-pose` 给出 `x,y,z,roll,pitch,yaw`。前三项用米，后三项用度，Z 是地图坐标中的机身高度。示例数值只演示格式，先替换为现场实测。初值只帮助配准，没有保证收敛的固定误差范围。

```bash
POSE='1.20,-0.80,0.03,0,0,90'
./scripts/m20_gos.sh nav-dryrun --pcd "$MAP" --init-pose "$POSE" --gait flat
```

若网页显示 `/initialpose` 有订阅，选对楼层，用“设起点/重定位”拖出朝向并核对高度。首次收敛后订阅可能已经释放。若显示锁定、坐标异常或楼层不符，先停稳，`stop` 后用正确初值重启。在线改显示图不能同步替换定位器内的 PCD。

**示教录路线**　在单独 `reloc-start` 成功且无项目底盘控制时，用遥控器慢走，在 GOS 的另一个交互终端记录。运行前确认输出文件名未被占用。

```bash
./scripts/m20_gos.sh route-record survey_a site_1f.pcd
```

空格或回车打点，`f` 切换平层锁高，`u` 撤销，`l` 列表，`s` 保存，`q` 保存退出。上下楼前关闭锁高。`--auto-dist 0.5` 可按位移自动记录。脚本生成反向文件并校验，反向通行和实际净空要另验。路线给的是地面 Z，默认由里程计 Z 减去 0.50 m 得到。

**跨层前置条件**

1. 核对楼层实际高度、名称和上下行方向。选择先验图对应的 `data/routes/地图名.stairwell_zones.json`，在网页“楼梯间信息”检查框、上下口、平台和剖面。自动标定结果需逐段复核，特别是折返平台和下楼口。备份旧文件后重新标定、计算三维通路并核对新路线。已有 `auto_path` 缓存和直接加载的 YAML 不会自动重拟合。检查折返点高度与平台一致，两段坡道各自在隔墙的一侧。
2. 按实际通行顺序在不同楼层选点，点“一键联通多层路径”。核对每次换层都通过正确楼梯区，网页与 `/m20/bridge_status` 的 `gait_zone_bounds` 一致。在路线执行期间不要改框。地图、标定或步态配置有变先重启再复核。
3. 保持 `--gait flat` 与默认 `--auto-gait true`。进入标定区缓冲带后停稳、切换 0x3003 并等待反馈，离开后恢复平地。`--gait stair` 会把区外默认步态也设成楼梯。核对 `gait_confirmed`、`active_gait_name` 与 `in_stairwell`。空跑不会实际换步态。
4. 平地前进上限为 0.55 m/s。平台、下行和未确认的楼梯区域为 0.15 m/s。仅在指定 `--stair-up-vx` 且地图、当前路线、实时踏面和姿态均符合要求时，直线上行才允许提速。`0.70` 是巡航目标，前后要加减速。若现场必须全段维持 0.70 才能上楼，这个配置不能保证通过。
5. 先做下方检查和空跑。`stair_flights` 只统计有地图支撑的上行直段。没有、少于实际梯段数或路线净空不通过时，逐段核对原图与路线。进入直梯后查看 `/m20/bridge_status` 的 `stair_confirmed`、`stair_matches`、`stair_extra_hits`、`limits` 和 `guard_reason`。站在入口不动不能验收整段。见[识别方法、逐次结果和退回条件](docs/STAIR_TERRAIN.md)。
6. 真机先在防护条件下单独核实步态、进梯速度、制动、急停及平台净空，再分别验上行、下行。`nav-live` 接受同名选项。未验证能在限速或失去匹配时安全停稳、没有防坠保护、实测速度不足或地图被否决时，不要自动跨层。

```bash
# PC 端，替换成同一次建图与确认路线的文件名
python3 src/planner/plan_manage/test/check_m20_stair_prior.py \
  --pcd data/maps/site.pcd --route data/routes/site_up.yaml --check

# GOS 端，首次更新需编译 C++ 和安装新增脚本
./scripts/m20_gos.sh build
./scripts/m20_gos.sh nav-dryrun --pcd site.pcd --gait flat --stair-up-vx 0.70
```

**关于 `--route`**　下方只演示空跑。GOS 先做 `validate_route.py --check-corridor`，然后发布器在收到里程计并满足等待与订阅条件后自动发一次。无需点网页，不能依靠页面确认来阻止动作。此入口没有网页的在线区域一致性检查。`--no-editor` 会去掉网页。直接向 ROS 发 `/initial_path` 还会绕过网页和 GOS 的地图复核。

```bash
./scripts/m20_gos.sh nav-dryrun --pcd site_1f.pcd --route survey_a.yaml --gait flat
```

<a id="first"></a>
## 5　首次接入与离线镜像

**有网 PC**　Ubuntu 22.04 或相应 WSL 环境，先安装 ROS 2 Humble 并配置软件源。ROS、Git、SSH、rsync、Docker Buildx 与 ARM64 构建支持需按用途备好。已有仓库用第 1 节更新，不必重复克隆。PC 仿真编译是可选验证，现场算法全部运行在 GOS。

```bash
git clone --branch ros2-m20pro-deploy https://github.com/Mjwy2233/fyp-scan-simulation.git
cd fyp-scan-simulation/ros2_m20pro_deploy
chmod +x deploy.sh scripts/*.sh
source /opt/ros/humble/setup.bash
./scripts/m20_pc.sh setup --sim
./scripts/m20_pc.sh build sim
./scripts/m20_pc.sh test --colcon
docker buildx inspect --bootstrap
./scripts/m20_pc.sh build-arm64-image
```

**接入机器网络**　确认现场网关和网段。只有在网关确为 `10.21.41.1` 且缺路由时，按操作系统选一条。Windows 管理员 PowerShell 运行 `route add 10.21.31.0 mask 255.255.255.0 10.21.41.1 metric 5`。原生 Ubuntu 运行 `sudo ip route add 10.21.31.0/24 via 10.21.41.1`。WSL 先检查 Windows 宿主机路由，避免重复配置。确认登录的设备身份。

```bash
ssh user@10.21.31.104 'hostname && uname -m && df -h /var/opt/robot/data'
ssh user@10.21.31.106 'systemctl is-active multicast-relay.service'
./scripts/m20_pc.sh push-arm64-image
./scripts/m20_pc.sh sync-code
```

**GOS 宿主机**　核对架构 `aarch64`，确认 Docker 可用。以下是默认工作区。首次启动由脚本创建名为 `scan_planner_m20pro` 的持久容器。

```bash
cd /var/opt/robot/data/fyp_nav_ws
sudo docker load < m20-scan-planner-arm64.tar.gz
cd SCAN-Planner-Ros2
./scripts/m20_gos.sh up
./scripts/m20_gos.sh build
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh status
```

`docker load` 不会替换已运行的旧容器。更换镜像、挂载目录或 `M20_CPUSET` 才考虑重建。先用 `sudo docker inspect scan_planner_m20pro` 核对源码和数据挂载，备份容器内未挂载的文件，正常停止作业。`./scripts/m20_gos.sh down --rm-container` 会删除容器可写层，确认备份后才执行，然后重新 `up` 和 `build`。日常更新源码无需移除容器。

<a id="map"></a>
## 6　建图、存图与数据转移

**GOS**　新建图建议用字母、数字和下划线组成唯一名称，不传名称时自动用 `site_日期_时间`。避免与现有图和楼梯文件混用。预留 PCD 分片和合并结果的空间，录包另计。没有参与遥控的导航进程后，选结构丰富且地面稳定的位置站好。

**选录包档位。** 每次建图只运行一条 `map-start`。三档均保留 Super-LIO 存图。重定位、`nav-dryrun` 和 `nav-live` 默认不启动 rosbag。示教 `route-record` 保存路线 YAML。

| 建图命令 | 写入 rosbag 的话题 | 适用情况 |
|---|---|---|
| `./scripts/m20_gos.sh map-start "$RUN"` | 默认 `lite`，只录 `/m20/imu` 和 `/lio/odom` | 看 IMU、时间间隔和里程计，无法离线重跑点云建图 |
| `./scripts/m20_gos.sh map-start "$RUN" --bag off` | 无 | 空间紧张，只要 PCD 与运行日志 |
| `./scripts/m20_gos.sh map-start "$RUN" --bag raw` | 在 `lite` 上加原频率 `/LIDAR/POINTS` | 排查下沉、去畸变或同步问题，建议只录复现短段。录前检查 `df -h ../data` |

没有任何一档订阅全部 ROS 话题。GOS 脚本对两种启动路径都使用单独的录包进程。`logs step0` 中的 `bag_mode=off` 仅表示 launch 内置录包已关，以 GOS 启动提示、`status` 和 `logs bag` 为准。直接从 `deploy.sh --step step0` 启动也支持 `--bag`。直接用 ROS launch 时传 `bag_mode:=lite`、`bag_mode:=off` 或 `bag_mode:=raw`，旧参数 `record_bag:=false` 始终关闭录包。直接启动的默认值见 [step0_mapping.yaml](src/planner/plan_manage/config/step0_mapping.yaml)。

**日常建图示例**

```bash
RUN="site_$(date +%Y%m%d_%H%M%S)"
./scripts/m20_gos.sh check 10
./scripts/m20_gos.sh map-start "$RUN"
./scripts/m20_gos.sh status
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh logs step0 -f
```

- 确认 `super_lio_node` 正在运行，核对启动提示的录包档位和话题。仅 `lite` 和 `raw` 需要 `ros2 bag record`。保持静止至看到 `Map init done`，再遥控慢走。初始化按 IMU 样本和稳定性判定，不能只倒数 3 秒。`Ctrl+C` 只结束日志查看。
- 保留真实坡道。合并云的 0.25 m 近点过滤和建图机身裁剪无法保证轮腿反射全部消失。若长走廊明显下沉，保存本次日志和已有数据。若此前未选 `raw`，复现时换新地图名并加 `--bag raw`。对照回程、逐点时间、IMU 同步、运动畸变及退化环境，勿用强制找平修改原图。
- 停稳后用下面的命令正常结束。若换了 SSH 终端，`map-stop` 不带文件名会读取上次记录。关闭前确认是本次建图，避免把它当作导航停机命令。

```bash
./scripts/m20_gos.sh map-stop
./scripts/m20_gos.sh status
ls -lht ../data/maps/*.pcd
du -sh ../data/maps ../data/bags
```

等待合并与录包退出。校验默认点数至少 5000、高度跨度至少 1 m、NaN 比例不超过 5%，只检查文件基本完整性。合并超时先看 `status` 和 `logs step0`，保留分片。新版拒绝同名成图，下一次开图前将旧 `PCD/` 分片移到 `maps/fragments.*/PCD`，注意存储占用。GOS 脚本的建图日志用 `./scripts/m20_gos.sh logs step0`，录包日志用 `./scripts/m20_gos.sh logs bag`。`map-stop` 核对本轮包目录和元数据。`off` 时跳过拉包步骤，别用 `--latest` 误拉旧包。

**PC 拉回与检查。** 请将下方示例文件和包目录名换成 `gos-list` 实际输出。按名拉图会自动校验，`--latest` 依赖机载系统时间，`--all` 批量拉图后建议逐个验。

```bash
./scripts/m20_pc.sh gos-list
./scripts/m20_pc.sh pull-map site_1f.pcd
./scripts/m20_pc.sh pull-bag site_1f_20261218_100000_lite
./scripts/m20_pc.sh pull-routes
ros2 bag info data/bags/site_1f_20261218_100000_lite
./scripts/m20_pc.sh validate-map site_1f.pcd
```

PC 离线编辑并回传特定文件。先确认目标名字和已有备份。楼梯标定文件与地图共用文件名前缀，存放在 routes。按实际大小写填写文件名。

```bash
./scripts/m20_pc.sh editor site_1f.pcd 8088
```

在浏览器 [127.0.0.1:8088](http://127.0.0.1:8088) 选层、选点、检查或保存路线后，另开 PC 终端按需执行。离线编辑需 Python 3、NumPy、PyYAML，无需运行 ROS。`push-routes --all` 会同步整个目录，通常只推本次文件。

```bash
./scripts/m20_pc.sh validate-route survey_a.yaml site_1f.pcd --check-corridor
./scripts/m20_pc.sh push-map site_1f.pcd
./scripts/m20_pc.sh push-routes survey_a.yaml
./scripts/m20_pc.sh push-routes site_1f.stairwell_zones.json
```

<a id="test"></a>
## 7　轻量复测与机载性能

**PC**　完成 `build sim` 后，在未接真机的独立环境运行。网页联调测试使用独立的本机 ROS 域 187，其他命令用 183。联调测试启动实际无 RViz 导航节点，用合成位姿替代定位，自动检查 HTTP 联通、发布、样条、空跑速度、桥接诊断、显示频率和网页急停。不会启动物理引擎。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1
TEST=src/planner/plan_manage/test
./scripts/m20_pc.sh test --colcon
python3 "$TEST/smoke_m20_web.py"
python3 "$TEST/sim_m20_hit_memory.py"
python3 "$TEST/sim_m20_blocked.py" pole
python3 "$TEST/sim_m20_blocked.py" cleared
python3 "$TEST/sim_m20_blocked.py" outage
python3 "$TEST/sim_m20_passage.py" straight 1.0 --check
python3 "$TEST/sim_m20_passage.py" cleared 1.0 --check
python3 "$TEST/sim_m20_passage.py" unseen 1.0 --check
python3 "$TEST/sim_m20_passage.py" corner 1.0 --check
python3 "$TEST/sim_m20_passage.py" corner 1.0 --right --block-exit --check
python3 "$TEST/sim_m20_passage.py" chicane 1.0 --middle 1.2 --check
python3 "$TEST/sim_m20_passage.py" hairpin 1.0 --middle 1.2 --check
python3 "$TEST/sim_m20_passage.py" hairpin 1.0 --middle 2.5 --middle-barrier clear --check
python3 "$TEST/sim_m20_landing.py" 1.6 --steps --down --check
python3 "$TEST/sim_m20_landing.py" 1.6 --width 1 --uneven --up-vx 0.70 --check
python3 "$TEST/sim_m20_landing.py" 1.6 --steps --pitch 23 --up-vx 0.70 --obstacle low --late --check
```

[直角弯分模块复测](docs/CORNER_TESTS.md)包含新旧轨迹图和复现命令。净宽 1 m 的平地单个直角弯在 PC 合成场景中 42/42 次到达，出口突然封死时 4/4 次停车报 `STALLED`。最紧的一次通过仅剩约 2.6 cm 保护框间隙，实车先从宽弯低风险场地复测。带突出物的门框需单独验证。

[连续弯与楼梯折返平台复测](docs/LINKED_BENDS.md)收录 1 m 净宽的左右弯、连续两次同向转弯、弯中封路及上下行。`--middle` 为两直角中心线交点间距，楼梯脚本的位置参数为隔墙端到平台对墙的净深，单位均为 m。楼梯能过平台也可能在下一段台阶停车，勿据此直接实车跨层。

[上一版窄通道与停车后复测](docs/PASSAGE_TESTS.md)保留直廊、偏心起步、门洞和旧版弯道基线。`cleared` 要求背景回波恢复后到达，`unseen` 要求没有新空闲证据时保持停车并结束任务。

自有路线用下方命令。默认输出 `data/sim_outputs/路线名_metrics.json`。模型为一阶速度滞后的运动学质点，不能模拟爬楼、侧滑、真实视场或机载负载。`sim-demo3d` 是开环演示，`sim-2d` 是 Mode 1，均不能代替 M20 验收。

```bash
./scripts/m20_pc.sh sim-route --with-bridge --pcd site_1f.pcd --route survey_a.yaml
```

**GOS**　分别在静止定位、网页连续规划、空跑跟踪时执行以下命令，记录相同场景下峰值、点云和定位延迟、丢帧及保护触发原因。若有积压，先排除另一套启动进程、重复网页、录包和后台编译。不要靠放宽超时或重打时间戳掩盖排队。

```bash
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh check-plan 10
./scripts/m20_gos.sh logs step1
```

默认 `split` 在容器允许 4–7 时使用 4、5 跑定位，6 跑规划和航点，7 跑控制、速度保护与 IMU 转发。过滤、网页、TF 等共享 4–6。`cpu` 同时打印预期分配和全部线程实测掩码，100% 对应约一个逻辑核。控制组也可能饱和，需要实测。若要比较共享核，先停稳，在同一 GOS 终端做一次完整空跑重启。

```bash
./scripts/m20_gos.sh down
export M20_CPU_PROFILE=shared
./scripts/m20_gos.sh nav-dryrun --pcd "${MAP:?先设置实际地图名}" --gait flat
./scripts/m20_gos.sh cpu
./scripts/m20_gos.sh check-plan 10
./scripts/m20_gos.sh down
unset M20_CPU_PROFILE
```

`shared` 只限制数学库线程，`off` 保留原线程环境和亲和性。在同一终端 `unset` 后重新 `up` 恢复默认分组。`stop` 保留 IMU 进程，切换策略时要用 `down`。分组依据实际可用集合，少于四核时共享。容器创建参数变化和进程策略变化是两件事。

<a id="fault"></a>
## 8　异常处置

| 现象 | 优先检查 |
|---|---|
| 脚本提示启动，网页仍打不开 | `status`、`logs step1`、端口占用、PC 路由和实际挂载。首次读大图需等待。确认网页显示在线、地图名正确、桥接模式与命令一致。 |
| `check` 通过，`check-plan` 失败 | 前者查原始输入，后者查定位、过滤云、跨 DDS 桥接和空跑输出。核对 `ROS_DOMAIN_ID`、时间戳、`base_link`、可靠 QoS、`guard_reason` 与 CPU。 |
| `START_MISMATCH` | 从当前位置重新联通。网页起点三维距离限 0.60 m、高差限 0.35 m，规划器另核对水平与高度。 |
| `ODOM_LOST`、`cloud_timeout` 或 `cloud_stamp` | 停稳排除断流、时间滞后、重复时间戳、定位跳变。恢复后看 `estop_wait_new_path`，核实安全再重新下发。 |
| 障碍移开仍绕或停 | 对照原图、局部占据、`guard_reason` 与观测方向。滚动栅格先保护 4 s。无空闲射线时，1.4 m 外单次命中约 6.1 s、饱和约 8 s 后退回未知，输入中断暂停。1.4 m 内缺少穿过旧位置的射线，可能持续绕行或停车。近距速度保护独立保留约 4 s。网页点消失不能证明可通行。 |
| `REOBSERVING` | 约 2 s 无进展且停稳后额外复查前方射线，不自动转身。有效观测恢复后可能自行续走。若已报 `STALLED`，任务已结束，确认实物与视野后重新联通再下发。重新下发不会清图。 |
| `BLOCKED`、`STALLED`、`GOAL_MISSED` | 分别核对安全候选、约 12 s 内是否有 0.10 m 进展、末段真实误差。持续封路时停稳重选路线，不会自动切全局路线。 |
| 无法切步态或楼梯口停住 | 检查 RL(17)、`gait_confirmed`、楼梯框、地图与 JSON 前缀、当前层与桥接回传边界。不要强行全程设成楼梯步态。 |
| 日志被刷屏或重连后不知状态 | `logs step0`、`logs step1`、`logs imu`、`logs reloc`、`logs editor` 可加 `-f`。内嵌网页看 `step1`。过滤掉的 DDS 行可查 `../data/logs/` 原文件。 |

需要保留现场证据时，记录代码提交、PCD 与标定文件名、运行模式、时间段、`cpu`、两项体检、`check-plan`、状态和日志。建图按需带回本轮包，用 `ros2 bag info` 核对话题与消息数。只有 `raw` 含输入点云。导航默认不会自动录包。
