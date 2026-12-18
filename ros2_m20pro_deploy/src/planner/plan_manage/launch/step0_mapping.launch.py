"""Step 0 启动文件：山猫 M20 Pro 手动遥控建图流水线（Super-LIO + world->base_link TF + rosbag2）。

Step 0 manual mapping pipeline launch file (Lynx M20 Pro + Super-LIO + rosbag2).

业务流程 / Workflow (Lynx M20 Pro 1F -> 2F Manual Mapping):
  1. 在 GOS (10.21.31.104) 启动本文件：拉起 Super-LIO M20 建图 (`m20_mapping.launch.py`，
     默认使用 `/LIDAR/POINTS` + `/m20/imu`、单位 `lidar_imu` 外参、`save_map=true`)、`odom_to_tf.py`
     (`world -> base_link`) 与可选的 `ros2 bag record`（默认仅 IMU 和里程计）。
  2. 原地静止至 Super-LIO 输出 Map init done，再匀速遥控走完 1F -> 楼梯 -> 平台 -> 2F。
  3. 结束后按 Ctrl+C (SIGINT) 正常退出，Super-LIO 自动合并并落盘 `<map_dir>/<map_name>.pcd`。
  4. 执行离线校验（自动读取 `step0_mapping.yaml` 阈值）：
       `ros2 run scan_planner save_map.py --pcd <map_dir>/<map_name>.pcd`
"""

import datetime
import os
import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def _default_repo_map(scan_share):
    ws_root = os.path.abspath(os.path.join(scan_share, "..", "..", "..", ".."))
    candidate = os.path.join(ws_root, "map.pcd")
    return candidate if os.path.isfile(candidate) else ""


def _resolve_writable_dir(preferred, fallback):
    try:
        os.makedirs(preferred, exist_ok=True)
        return preferred
    except OSError:
        os.makedirs(fallback, exist_ok=True)
        return fallback


def _setup(context):
    scan_share = get_package_share_directory("scan_planner")
    fusion_yaml = os.path.join(scan_share, "config", "dual_lidar_fusion.yaml")
    cloud_filter_yaml = os.path.join(scan_share, "config", "m20_cloud_filter.yaml")
    step0_yaml_path = os.path.join(scan_share, "config", "step0_mapping.yaml")
    with open(step0_yaml_path, "r", encoding="utf-8") as handle:
        cfg = yaml.safe_load(handle).get("step0_mapping", {})

    mode = LaunchConfiguration("mode").perform(context) or cfg.get("default_mode", "sim")
    if mode not in ("sim", "real"):
        raise RuntimeError("mode must be 'sim' or 'real'")

    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    record_bag_arg = LaunchConfiguration("record_bag").perform(context)
    record_bag = (
        _as_bool(record_bag_arg)
        if record_bag_arg != ""
        else bool(cfg.get("output", {}).get("record_bag", True))
    )
    bag_mode = LaunchConfiguration("bag_mode").perform(context) or cfg.get("output", {}).get("bag_mode", "lite")
    if bag_mode not in ("off", "lite", "raw"):
        raise RuntimeError("bag_mode must be off, lite or raw")
    if not record_bag:
        bag_mode = "off"
    fusion_arg = LaunchConfiguration("enable_dual_lidar_fusion").perform(context)
    enable_fusion = (
        _as_bool(fusion_arg)
        if fusion_arg != ""
        else (True if mode == "sim" else bool(cfg.get("real_enable_dual_lidar_fusion", False)))
    )
    enable_rviz = _as_bool(LaunchConfiguration("enable_rviz").perform(context))
    slam_backend = LaunchConfiguration("slam_backend").perform(context) or cfg.get(
        "slam_backend", "super_lio"
    )
    default_map_dir = (
        "/tmp/scan_planner_maps"
        if mode == "sim"
        else cfg.get("output", {}).get("map_dir", "/ws/data/maps")
    )
    default_bag_dir = (
        "/tmp/scan_planner_bags"
        if mode == "sim"
        else cfg.get("output", {}).get("bag_dir", "/ws/data/bags")
    )
    map_dir = _resolve_writable_dir(
        LaunchConfiguration("map_dir").perform(context) or default_map_dir,
        "/tmp/scan_planner_maps",
    )
    bag_dir = _resolve_writable_dir(
        LaunchConfiguration("bag_dir").perform(context) or default_bag_dir,
        "/tmp/scan_planner_bags",
    )
    map_name = LaunchConfiguration("map_name").perform(context) or cfg.get("output", {}).get(
        "map_name", "building_1f_2f"
    )
    map_filename = map_name if map_name.endswith(".pcd") else f"{map_name}.pcd"
    pcd_save_path = os.path.join(map_dir, map_filename)

    real_topics = cfg.get("real_topics", {})
    front_topic = real_topics.get("front_lidar", "/lidar_front/points")
    rear_topic = real_topics.get("rear_lidar", "/lidar_rear/points")
    fused_topic = real_topics.get("fused_lidar", "/fused_lidar/points")
    m20_lidar = real_topics.get("m20_merged_lidar", "/LIDAR/POINTS")
    raw_imu_topic = real_topics.get("raw_imu", "/IMU")
    imu_relay_arg = LaunchConfiguration("enable_imu_relay").perform(context)
    enable_imu_relay = (
        _as_bool(imu_relay_arg)
        if imu_relay_arg != ""
        else bool(cfg.get("real_enable_imu_relay", True))
    )
    imu_topic_arg = LaunchConfiguration("imu_topic").perform(context)
    imu_topic = imu_topic_arg or real_topics.get("imu", "/m20/imu")
    slam_odom = real_topics.get("slam_odom", "/lio/odom")
    slam_cloud_input = fused_topic if enable_fusion else m20_lidar

    actions = [
        LogInfo(
            msg=(
                f"[Step 0 Mapping] mode={mode}, slam_backend={slam_backend}, "
                f"dual_lidar_fusion={enable_fusion}, lidar='{slam_cloud_input}', "
                f"imu='{imu_topic}', imu_relay={enable_imu_relay}, "
                f"output_pcd='{pcd_save_path}', bag_mode={bag_mode}"
            )
        )
    ]

    # --------------------------------------------------------------------------
    # 1. 仿真建图演练前端 (仅 mode:=sim；仅用于软件链路演练，不代表真机建图验证)
    # --------------------------------------------------------------------------
    if mode == "sim":
        sim_pcd = LaunchConfiguration("sim_pcd_file").perform(context) or _default_repo_map(scan_share)
        if not sim_pcd or not os.path.isfile(sim_pcd):
            raise RuntimeError(
                "Step 0 sim mode requires sim_pcd_file (default: <workspace>/map.pcd)"
            )
        controllers_yaml = os.path.join(scan_share, "config", "controllers.yaml")
        actions.extend(
            [
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(scan_share, "launch", "simulator.launch.py")
                    ),
                    launch_arguments={
                        "is_real_world": "false",
                        "sensor_type": "lidar",
                        "use_gpu": "false",
                        "use_pcd_map": "true",
                        "pcd_map_file": sim_pcd,
                        "use_sim_time": str(use_sim_time).lower(),
                    }.items(),
                ),
                Node(
                    package="scan_planner",
                    executable="open_loop_controller",
                    name="sim_mapping_odom",
                    output="screen",
                    parameters=[
                        controllers_yaml,
                        {"use_sim_time": use_sim_time, "init_x": -5.5, "init_y": 5.5, "init_z": 0.5},
                    ],
                    remappings=[("body_pose", "/quad_0/body_pose")],
                ),
                Node(
                    package="scan_planner",
                    executable="sim_dual_lidar_splitter.py",
                    name="sim_dual_lidar_splitter",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "front_topic": front_topic,
                            "rear_topic": rear_topic,
                            "sim_base_frame": "base",
                            "target_frame": "base_link",
                        }
                    ],
                ),
            ]
        )

    # --------------------------------------------------------------------------
    # 2. 双雷达融合节点（仅仿真或外接双路 rslidar_sdk 时启用；GOS 直连默认关闭）
    # --------------------------------------------------------------------------
    if enable_fusion:
        actions.append(
            Node(
                package="scan_planner",
                executable="dual_lidar_fusion_node",
                name="dual_lidar_fusion",
                output="screen",
                parameters=[
                    fusion_yaml,
                    {
                        "use_sim_time": use_sim_time,
                        "front_topic": front_topic,
                        "rear_topic": rear_topic,
                        "output_topic": fused_topic,
                        "pcd_save_path": pcd_save_path,
                        "enable_map_accumulation": True,
                    },
                ],
            )
        )

    # --------------------------------------------------------------------------
    # 3. 真机主线：跨版本 FastDDS IMU 转发 + Super-LIO M20 建图 + world->base_link TF
    # --------------------------------------------------------------------------
    if mode == "real":
        if enable_imu_relay and imu_topic != raw_imu_topic:
            actions.append(
                Node(
                    package="scan_planner",
                    executable="m20_imu_relay.py",
                    name="m20_imu_relay",
                    output="screen",
                    additional_env={"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"},
                    parameters=[
                        {
                            "input_topic": raw_imu_topic,
                            "output_topic": imu_topic,
                            "queue_depth": 200,
                            "reliability": "best_effort",
                        }
                    ],
                )
            )

        slam_map = cfg.get("slam_launch", {})
        if slam_backend in slam_map:
            pkg_name = slam_map[slam_backend]["package"]
            launch_file = slam_map[slam_backend]["launch_file"]
            try:
                slam_share = get_package_share_directory(pkg_name)
                slam_launch_path = os.path.join(slam_share, "launch", launch_file)
                if os.path.isfile(slam_launch_path):
                    actions.append(
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(slam_launch_path),
                            launch_arguments={
                                "lidar_topic": slam_cloud_input,
                                "imu_topic": imu_topic,
                                "save_map": "true",
                                "save_map_dir": map_dir,
                                "map_name": map_filename,
                                "rviz": "false",
                                "use_sim_time": str(use_sim_time).lower(),
                            }.items(),
                        )
                    )
                else:
                    raise RuntimeError(f"Super-LIO launch file missing: {slam_launch_path}")
            except PackageNotFoundError:
                actions.append(
                    LogInfo(
                        msg=(
                            f"[Step 0] Package '{pkg_name}' not built yet. Run ./deploy.sh --build "
                            f"to compile src/localization/super_lio."
                        )
                    )
                )

        if bool(cfg.get("real_enable_odom_to_tf", True)):
            actions.append(
                Node(
                    package="scan_planner",
                    executable="odom_to_tf.py",
                    name="odom_to_tf",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "odom_topic": slam_odom,
                            "parent_frame": "world",
                            "child_frame": "base_link",
                        }
                    ],
                )
            )

        if not enable_fusion and enable_rviz:
            actions.append(
                Node(
                    package="scan_planner",
                    executable="base_link_cloud_filter_node",
                    name="base_link_cloud_filter",
                    output="screen",
                    parameters=[
                        cloud_filter_yaml,
                        {"use_sim_time": use_sim_time, "input_topic": m20_lidar},
                    ],
                )
            )

    # --------------------------------------------------------------------------
    # 4. 只有 raw 模式含离线重跑 Super-LIO 所需的输入点云。
    # --------------------------------------------------------------------------
    if bag_mode != "off":
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_stem = map_filename[:-4] if map_filename.endswith(".pcd") else map_filename
        bag_path = os.path.join(bag_dir, f"{bag_stem}_{stamp}_{bag_mode}")
        topics = [imu_topic, slam_odom]
        if bag_mode == "raw":
            topics.append(slam_cloud_input)
        actions.append(
            ExecuteProcess(
                cmd=["ros2", "bag", "record", "-o", bag_path] + topics,
                output="screen",
            )
        )
        actions.append(LogInfo(msg=f"[Step 0] Recording {topics} to {bag_path}"))

    if enable_rviz:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(scan_share, "launch", "rviz.launch.py")
                ),
                launch_arguments={
                    "rviz_config": "navigation.rviz",
                    "use_sim_time": str(use_sim_time).lower(),
                }.items(),
            )
        )

    if mode == "real":
        actions.append(
            LogInfo(
                msg=(
                    "[Step 0] 建图完成后按 Ctrl+C 正常退出，Super-LIO 将自动合并保存地图至:\n"
                    f"  {pcd_save_path}\n"
                    "随后执行离线校验:\n"
                    f"  ros2 run scan_planner save_map.py --pcd {pcd_save_path}"
                )
            )
        )
    else:
        actions.append(
            LogInfo(
                msg=(
                    "[Step 0 SIM] Save & validate simulated fusion cloud with:\n"
                    f"  ros2 run scan_planner save_map.py --call-fusion-service --pcd {pcd_save_path}"
                )
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="",
                                  description="运行模式: sim (PC仿真演练) 或 real (山猫M20 Pro真机建图)"),
            DeclareLaunchArgument("slam_backend", default_value="",
                                  description="定位/建图后端 (主线默认 super_lio)"),
            DeclareLaunchArgument("enable_dual_lidar_fusion", default_value="",
                                  description="是否启用双雷达融合 (GOS 直连 /LIDAR/POINTS 必须为 false)"),
            DeclareLaunchArgument("enable_imu_relay", default_value="",
                                  description="真机是否自动拉起 FastDDS /IMU -> /m20/imu 转发 (默认 true)"),
            DeclareLaunchArgument("imu_topic", default_value="",
                                  description="覆盖 Super-LIO 订阅的 IMU 话题 (默认 /m20/imu)"),
            DeclareLaunchArgument("map_dir", default_value="",
                                  description="持久化先验地图保存目录 (真机默认 /ws/data/maps)"),
            DeclareLaunchArgument("map_name", default_value="",
                                  description="先验地图文件名 (如 building_1f_2f)"),
            DeclareLaunchArgument("bag_dir", default_value="",
                                  description="持久化 rosbag2 录制目录 (真机默认 /ws/data/bags)"),
            DeclareLaunchArgument("bag_mode", default_value="",
                                  description="lite 仅录 IMU 和里程计，off 不录包，raw 加录 SLAM 输入点云"),
            DeclareLaunchArgument("record_bag", default_value="",
                                  description="是否录制 rosbag2 (true/false)"),
            DeclareLaunchArgument("enable_rviz", default_value="false",
                                  description="是否同时启动 RViz2 (RK3588 真机建议 false 降低 CPU 占用)"),
            DeclareLaunchArgument("sim_pcd_file", default_value="",
                                  description="仅 mode:=sim 使用的仿真场景 PCD 路径"),
            DeclareLaunchArgument("use_sim_time", default_value="false",
                                  description="是否使用仿真时钟 /clock"),
            OpaqueFunction(function=_setup),
        ]
    )
