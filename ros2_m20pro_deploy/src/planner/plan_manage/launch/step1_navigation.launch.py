"""Step 1 启动文件：山猫 M20 Pro Super-LIO 重定位 + 全程 Mode 3 连续 3D 路线导航 + /NAV_CMD 桥接。

Step 1 prior-map relocalization & unified Mode 3 3D reference-path navigation launch.

核心设计落实 (见 docs/ARCHITECTURE.md):
  1. 全程统一 `navi_mode:=3` + 一条连续 3D 参考路径 (网页或预载 YAML -> `/initial_path`)，
     按地面航点高度连续跟踪，桥接层按楼梯标定区切换步态。
  2. `mode:=real` 强制落实 `base_link` 约定：
     - `grid_map.cloud_is_world:=false`、`grid_map.need_extrinsic:=false`（显式覆写，绝不回退 true）；
     - 在规划器前串接 `base_link_cloud_filter_node` 对 `/LIDAR/POINTS` 做机身自遮挡裁剪并规范
       `frame_id="base_link"`（零 TF / 零外参变换）；
     - 启动 `odom_to_tf.py` 补发 `world -> base_link` TF（严禁为 `lidar_link` 伪造 TF）；
     - 启动 `super_lio` / `m20_relocation.launch.py`（单位 `lidar_imu` 外参，不使用硬编码 Livox 的 `relocation.py`）；
     - 不加载 `go2_description` / Go2 URDF；
     - 启动 `twist_to_nav_cmd_bridge.py`（默认 `bridge_dryrun:=true` 仅发 `/cmd_vel_dryrun`，
       确认安全验收通过后显式传 `bridge_dryrun:=false` 才发布 `/NAV_CMD`）。
  3. 使用 M20 的有序路线、局部换轨与到达检查，详见 docs/ARCHITECTURE.md。
"""

import os
import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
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

    planner_yaml = os.path.join(scan_share, "config", "planner.yaml")
    planner_m20_yaml = os.path.join(scan_share, "config", "planner_m20.yaml")
    controllers_yaml = os.path.join(scan_share, "config", "controllers.yaml")
    simulator_yaml = os.path.join(scan_share, "config", "simulator.yaml")
    fusion_yaml = os.path.join(scan_share, "config", "dual_lidar_fusion.yaml")
    cloud_filter_yaml = os.path.join(scan_share, "config", "m20_cloud_filter.yaml")
    nav_bridge_yaml = os.path.join(scan_share, "config", "nav_cmd_bridge.yaml")
    step1_yaml_path = os.path.join(scan_share, "config", "step1_navigation.yaml")

    with open(step1_yaml_path, "r", encoding="utf-8") as handle:
        cfg = yaml.safe_load(handle).get("step1_navigation", {})

    prior_cfg = cfg.get("prior_map", {})
    real_cfg = cfg.get("real_robot", {})
    nav_cfg = cfg.get("navigation", {})

    mode = LaunchConfiguration("mode").perform(context) or cfg.get("default_mode", "sim")
    if mode not in ("sim", "real"):
        raise RuntimeError("mode must be 'sim' or 'real'")
    is_real = mode == "real"

    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    enable_rviz = _as_bool(LaunchConfiguration("enable_rviz").perform(context))
    rviz_config = LaunchConfiguration("rviz_config").perform(context) or "navigation.rviz"

    default_navi_mode = int(real_cfg.get("navi_mode", 3) if is_real else nav_cfg.get("sim_navi_mode", 3))
    navi_mode_arg = LaunchConfiguration("navi_mode").perform(context)
    navi_mode = int(navi_mode_arg) if navi_mode_arg != "" else default_navi_mode
    if navi_mode not in (1, 2, 3):
        raise RuntimeError("navi_mode must be 1, 2, or 3")

    controller_arg = LaunchConfiguration("controller_mode").perform(context)
    controller_mode = (
        "closed_loop"
        if is_real
        else (controller_arg or nav_cfg.get("sim_controller_mode", "open_loop"))
    )
    if controller_mode not in ("open_loop", "closed_loop"):
        raise RuntimeError("controller_mode must be 'open_loop' or 'closed_loop'")

    fusion_arg = LaunchConfiguration("enable_dual_lidar_fusion").perform(context)
    if fusion_arg != "":
        enable_fusion = _as_bool(fusion_arg)
    else:
        enable_fusion = bool(
            real_cfg.get("enable_dual_lidar_fusion", False)
            if is_real
            else nav_cfg.get("sim_enable_dual_lidar_fusion", True)
        )

    pcd_map_file = (
        LaunchConfiguration("pcd_map_file").perform(context)
        or prior_cfg.get("pcd_file", "")
        or (_default_repo_map(scan_share) if not is_real else "")
    )
    if not pcd_map_file or not os.path.isfile(pcd_map_file):
        raise RuntimeError(
            "Step 1 requires an existing prior PCD map via pcd_map_file:=<path> "
            "or step1_navigation.yaml (prior_map.pcd_file)"
        )

    reference_path_file = (
        LaunchConfiguration("reference_path_file").perform(context)
        or (real_cfg.get("reference_path_file", "") if is_real else "")
    )
    if not is_real and navi_mode == 3 and not reference_path_file:
        default_sim_ref = os.path.join(scan_share, "config", "reference_path.map.yaml")
        if os.path.isfile(default_sim_ref):
            reference_path_file = default_sim_ref

    body_height_arg = LaunchConfiguration("body_height").perform(context)
    body_height = (
        float(body_height_arg)
        if body_height_arg != ""
        else float(real_cfg.get("body_height", 0.50) if is_real else 0.40)
    )

    init_x = float(LaunchConfiguration("init_x").perform(context) or nav_cfg.get("sim_init_x", -5.5))
    init_y = float(LaunchConfiguration("init_y").perform(context) or nav_cfg.get("sim_init_y", 5.5))
    init_z = float(LaunchConfiguration("init_z").perform(context) or nav_cfg.get("sim_init_z", 0.5))

    common = {"use_sim_time": use_sim_time}
    actions = [
        LogInfo(
            msg=(
                f"[Step 1 Navigation] mode={mode}, navi_mode={navi_mode}, "
                f"controller={controller_mode}, body_height={body_height:.3f}m, "
                f"prior_pcd='{pcd_map_file}', route='{reference_path_file or '<none>'}'"
            )
        )
    ]

    # --------------------------------------------------------------------------
    # 1. 先验点云地图发布（供仿真和 RViz 使用，实机导航无 RViz 时跳过）
    # --------------------------------------------------------------------------
    map_frame_id = (
        real_cfg.get("planner_frame_id", "world")
        if is_real
        else prior_cfg.get("frame_id", "world")
    )
    # Web and localization read the PCD directly. The simulator needs global_cloud.
    if not is_real or enable_rviz:
        actions.append(
            Node(
                package="map_generator",
                executable="map_pub",
                name="map_pub",
                namespace="map_generator",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "file_name": pcd_map_file,
                        "frame_id": map_frame_id,
                        "publish_rate": float(prior_cfg.get("publish_rate", 0.2)),
                        "downsample_res": float(prior_cfg.get("downsample_res", 0.1)),
                    }
                ],
            )
        )

    # --------------------------------------------------------------------------
    # 2. 按 sim / real 组装感知、base_link 过滤、Super-LIO 重定位、TF 与底盘桥接
    # --------------------------------------------------------------------------
    planner_param_files = [planner_yaml]

    if is_real:
        if os.path.isfile(planner_m20_yaml):
            planner_param_files.append(planner_m20_yaml)

        topics = real_cfg.get("topics", {})
        loc_backend = (
            LaunchConfiguration("localization_backend").perform(context)
            or real_cfg.get("localization_backend", "super_lio")
        )
        front_topic = topics.get("front_lidar", "/lidar_front/points")
        rear_topic = topics.get("rear_lidar", "/lidar_rear/points")
        fused_topic = topics.get("fused_lidar", "/fused_lidar/points")
        m20_lidar = topics.get("m20_merged_lidar", "/LIDAR/POINTS")
        filtered_lidar = topics.get("filtered_lidar", "/m20/lidar/points_filtered")
        raw_imu_topic = topics.get("raw_imu", "/IMU")
        imu_relay_arg = LaunchConfiguration("enable_imu_relay").perform(context)
        enable_imu_relay = (
            _as_bool(imu_relay_arg)
            if imu_relay_arg != ""
            else bool(real_cfg.get("enable_imu_relay", True))
        )
        imu_topic = LaunchConfiguration("imu_topic").perform(context) or topics.get(
            "imu", "/m20/imu"
        )
        bridge_rmw_arg = LaunchConfiguration("bridge_rmw").perform(context)
        bridge_rmw = (
            ""
            if bridge_rmw_arg == "inherit"
            else (bridge_rmw_arg or str(real_cfg.get("bridge_rmw", "rmw_fastrtps_cpp")))
        )
        body_pose_topic = topics.get("body_pose", "/lio/odom")
        sensor_pose_topic = topics.get("sensor_pose", body_pose_topic)

        filter_arg = LaunchConfiguration("enable_base_link_cloud_filter").perform(context)
        enable_cloud_filter = (
            _as_bool(filter_arg)
            if filter_arg != ""
            else bool(real_cfg.get("enable_base_link_cloud_filter", True))
        )
        bridge_arg = LaunchConfiguration("enable_nav_cmd_bridge").perform(context)
        enable_bridge = (
            _as_bool(bridge_arg)
            if bridge_arg != ""
            else bool(real_cfg.get("enable_nav_cmd_bridge", True))
        )
        dryrun_arg = LaunchConfiguration("bridge_dryrun").perform(context)
        bridge_dryrun = (
            _as_bool(dryrun_arg)
            if dryrun_arg != ""
            else bool(real_cfg.get("bridge_dryrun", True))
        )
        default_gait = (
            LaunchConfiguration("default_gait").perform(context)
            or str(real_cfg.get("default_gait", "flat"))
        )
        auto_gait_arg = LaunchConfiguration("auto_set_gait").perform(context)
        auto_set_gait = (
            _as_bool(auto_gait_arg)
            if auto_gait_arg != ""
            else bool(real_cfg.get("auto_set_gait", True))
        )
        editor_arg = LaunchConfiguration("enable_map_editor").perform(context)
        enable_map_editor = (
            _as_bool(editor_arg)
            if editor_arg != ""
            else bool(real_cfg.get("enable_map_editor", True))
        )
        editor_port = int(
            LaunchConfiguration("editor_port").perform(context)
            or real_cfg.get("editor_port", 8088)
        )
        routes_dir_arg = LaunchConfiguration("routes_dir").perform(context) or "/ws/data/routes"
        ws_root = os.path.abspath(os.path.join(scan_share, "..", "..", "..", ".."))
        fallback_routes_dir = (
            os.path.join(ws_root, "data", "routes")
            if os.path.isdir(os.path.join(ws_root, "data"))
            else "/tmp/scan_planner_routes"
        )
        routes_dir = _resolve_writable_dir(routes_dir_arg, fallback_routes_dir)
        stair_skeleton_file = LaunchConfiguration("stair_skeleton_file").perform(context)
        init_pose = LaunchConfiguration("init_pose").perform(context).strip()
        stairwell_zones_file = LaunchConfiguration("stairwell_zones_file").perform(context).strip()
        if not stairwell_zones_file:
            pcd_stem = os.path.splitext(os.path.basename(os.path.abspath(pcd_map_file)))[0]
            pcd_dir = os.path.dirname(os.path.abspath(pcd_map_file))
            for cand in (
                os.path.join(routes_dir, f"{pcd_stem}.stairwell_zones.json"),
                os.path.join(pcd_dir, f"{pcd_stem}.stairwell_zones.json"),
                os.path.join(os.path.abspath(os.path.join(pcd_dir, "..", "routes")), f"{pcd_stem}.stairwell_zones.json"),
            ):
                if os.path.isfile(cand):
                    stairwell_zones_file = cand
                    break

        if enable_fusion:
            lio_cloud_topic = fused_topic
            planner_cloud_topic = fused_topic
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
                            "enable_map_accumulation": False,
                        },
                    ],
                )
            )
        else:
            # M20 主线：/LIDAR/POINTS 已在 base_link，直接喂给 Super-LIO；
            # 规划器前经 base_link_cloud_filter_node 裁剪机身自遮挡点并规范 frame_id="base_link"
            lio_cloud_topic = m20_lidar
            if enable_cloud_filter:
                planner_cloud_topic = filtered_lidar
                actions.append(
                    Node(
                        package="scan_planner",
                        executable="base_link_cloud_filter_node",
                        name="base_link_cloud_filter",
                        output="screen",
                        parameters=[
                            cloud_filter_yaml,
                            {
                                "use_sim_time": use_sim_time,
                                "input_topic": m20_lidar,
                                "output_topic": filtered_lidar,
                                "target_frame": "base_link",
                            },
                        ],
                    )
                )
            else:
                planner_cloud_topic = m20_lidar

        # 强制 base_link 约定，防止 planner.yaml 覆盖回 true
        cloud_is_world = False
        need_extrinsic = False

        cmd_vel_topic = (
            LaunchConfiguration("cmd_vel_topic").perform(context)
            or topics.get("cmd_vel", "/cmd_vel")
        )
        safety = real_cfg.get("safety_limits", {})
        max_vx = float(safety.get("max_vx", 0.80))
        stair_up_vx = float(LaunchConfiguration("stair_up_vx").perform(context))
        if stair_up_vx != 0. and not .15 <= stair_up_vx <= .70:
            raise ValueError("stair_up_vx must be 0 or 0.15..0.70 m/s")
        if stair_up_vx and not enable_bridge:
            raise ValueError("stair_up_vx requires the M20 safety bridge")
        max_vx_reverse = float(safety.get("max_vx_reverse", max_vx))
        max_vy = float(safety.get("max_vy", 0.40))
        max_vyaw = float(safety.get("max_vyaw", 0.65))
        heading_error_threshold = float(safety.get("heading_error_threshold", 0.48))
        allow_reverse = bool(safety.get("allow_reverse", False))
        controller_overrides = {
            **common,
            "max_vx": max(max_vx, stair_up_vx),
            "stair_up_vx": stair_up_vx,
            "max_vx_reverse": max_vx_reverse,
            "max_vy": max_vy,
            "max_vyaw": max_vyaw,
            "time_forward": float(safety.get("time_forward", 0.20)),
            "kp_pos": float(safety.get("kp_pos", 1.15)),
            "kp_yaw": float(safety.get("kp_yaw", 1.75)),
            "kd_yaw": float(safety.get("kd_yaw", 0.25)),
            "turn_boost_gain": float(safety.get("turn_boost_gain", 0.0)),
            "turn_slowdown_factor": float(safety.get("turn_slowdown_factor", 0.0)),
            "cross_track_recovery": float(safety.get("cross_track_recovery", 0.65)),
            "max_cross_track_yaw": float(safety.get("max_cross_track_yaw", 0.40)),
            "heading_error_threshold": heading_error_threshold,
            "allow_reverse": allow_reverse,
            "m20_tracking": True,
            "max_tracking_lag": float(safety.get("max_tracking_lag", 0.35)),
            "finish_dist": float(safety.get("finish_dist", 0.45)),
        }

        # GOS 跨版本 DDS IMU 转发：以 FastDDS 接收 AOS /IMU 并转发至本机 /m20/imu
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

        # Super-LIO M20 重定位后端（唯一主线定位链）
        loc_hooks = real_cfg.get("localization_launch", {})
        if loc_backend in loc_hooks:
            pkg_name = loc_hooks[loc_backend]["package"]
            launch_file = loc_hooks[loc_backend]["launch_file"]
            try:
                loc_share = get_package_share_directory(pkg_name)
                loc_launch = os.path.join(loc_share, "launch", launch_file)
                if os.path.isfile(loc_launch):
                    loc_args = {
                        "lidar_topic": lio_cloud_topic,
                        "imu_topic": imu_topic,
                        "save_map_dir": os.path.dirname(os.path.abspath(pcd_map_file)),
                        "map_name": os.path.basename(os.path.abspath(pcd_map_file)),
                        "rviz": "false",
                        "use_sim_time": str(use_sim_time).lower(),
                    }
                    if init_pose:
                        loc_args["init_pose"] = init_pose
                    actions.append(
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(loc_launch),
                            launch_arguments=loc_args.items(),
                        )
                    )
                else:
                    raise RuntimeError(f"Super-LIO reloc launch missing: {loc_launch}")
            except PackageNotFoundError:
                actions.append(
                    LogInfo(
                        msg=(
                            f"[Step 1] Package '{pkg_name}' not built yet. Run ./deploy.sh --build "
                            f"or launch Super-LIO externally publishing '{body_pose_topic}'."
                        )
                    )
                )
        else:
            actions.append(
                LogInfo(
                    msg=(
                        f"[Step 1] External localization mode ('{loc_backend}'): "
                        f"expecting odom='{body_pose_topic}', cloud='{planner_cloud_topic}'."
                    )
                )
            )

        # 补发 world -> base_link TF（Super-LIO 默认仅发 world -> imu；不造 lidar_link TF）
        if bool(real_cfg.get("enable_odom_to_tf", True)):
            actions.append(
                Node(
                    package="scan_planner",
                    executable="odom_to_tf.py",
                    name="odom_to_tf",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "odom_topic": body_pose_topic,
                            "parent_frame": map_frame_id,
                            "child_frame": "base_link",
                        }
                    ],
                )
            )

        # Twist -> /NAV_CMD 底盘协议桥接节点（默认 dryrun=true；live 时按楼梯标定区选择步态）
        if enable_bridge:
            bridge_env = {"RMW_IMPLEMENTATION": bridge_rmw} if bridge_rmw else None
            actions.append(
                Node(
                    package="scan_planner",
                    executable="twist_to_nav_cmd_bridge.py",
                    name="twist_to_nav_cmd_bridge",
                    output="screen",
                    additional_env=bridge_env,
                    parameters=[
                        nav_bridge_yaml,
                        {
                            "use_sim_time": use_sim_time,
                            "cmd_vel_topic": cmd_vel_topic,
                            "cloud_topic": planner_cloud_topic,
                            "odom_topic": body_pose_topic,
                            "dryrun": bridge_dryrun,
                            "default_gait": default_gait,
                            "target_gait": default_gait,
                            "flat_zone_gait": default_gait,
                            "auto_set_gait": auto_set_gait,
                            "stair_map_file": pcd_map_file,
                            "stair_map_frame": map_frame_id,
                            "stair_body_height": body_height,
                            "stair_up_vx": stair_up_vx,
                            "stairwell_zones_file": stairwell_zones_file,
                            "max_vx": max_vx,
                            "max_vy": max_vy,
                            "max_vyaw": max_vyaw,
                        },
                    ],
                )
            )

        # Web 俯视地图选点编辑器（浏览器打开 http://10.21.31.104:<port> 选 x,y 下发 /initial_path 与急停）
        if enable_map_editor:
            editor_args = [
                "--pcd",
                pcd_map_file,
                "--maps-dir",
                os.path.dirname(os.path.abspath(pcd_map_file)),
                "--routes-dir",
                routes_dir,
                "--body-height",
                f"{body_height:.4f}",
                "--frame-id",
                map_frame_id,
                "--odom",
                body_pose_topic,
                "--port",
                str(editor_port),
            ]
            if reference_path_file and os.path.isfile(reference_path_file):
                editor_args.extend(["--route", reference_path_file])
            if stair_skeleton_file and os.path.isfile(stair_skeleton_file):
                editor_args.extend(["--stair-skeleton", stair_skeleton_file])
            actions.append(
                Node(
                    package="scan_planner",
                    executable="map_route_editor.py",
                    name="map_route_editor",
                    output="screen",
                    arguments=editor_args,
                )
            )
    else:
        body_pose_topic = "/quad_0/body_pose"
        cmd_vel_topic = (
            LaunchConfiguration("cmd_vel_topic").perform(context) or "/quad_0/cmd_vel"
        )
        controller_overrides = dict(common)

        if enable_fusion:
            sensor_pose_topic = "/quad_0/body_pose"
            planner_cloud_topic = "/fused_lidar/points"
            cloud_is_world = False
            need_extrinsic = False
            actions.extend(
                [
                    Node(
                        package="scan_planner",
                        executable="sim_dual_lidar_splitter.py",
                        name="sim_dual_lidar_splitter",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": use_sim_time,
                                "sim_cloud_topic": "/quad_0/cloud",
                                "body_pose_topic": body_pose_topic,
                                "front_topic": "/lidar_front/points",
                                "rear_topic": "/lidar_rear/points",
                                "sim_base_frame": "base",
                                "target_frame": "base_link",
                            }
                        ],
                    ),
                    Node(
                        package="scan_planner",
                        executable="dual_lidar_fusion_node",
                        name="dual_lidar_fusion",
                        output="screen",
                        parameters=[
                            fusion_yaml,
                            {
                                "use_sim_time": use_sim_time,
                                "front_topic": "/lidar_front/points",
                                "rear_topic": "/lidar_rear/points",
                                "output_topic": "/fused_lidar/points",
                                "target_frame": "base_link",
                                "enable_map_accumulation": False,
                            },
                        ],
                    ),
                ]
            )
        else:
            sensor_pose_topic = "/quad_0/lidar_pose"
            planner_cloud_topic = "/quad_0/cloud"
            cloud_is_world = True
            need_extrinsic = False

        # 仅仿真模式加载 Go2 URDF 与仿真器节点（真机不依赖 go2_description）
        go2_share = get_package_share_directory("go2_description")
        actions.extend(
            [
                Node(
                    package="local_sensing_node",
                    executable="pcl_render_node",
                    name="pcl_render_node",
                    output="screen",
                    parameters=[
                        simulator_yaml,
                        {
                            "use_sim_time": use_sim_time,
                            "sensor_type": "lidar",
                            "body_pose_topic": "body_pose",
                            "use_global_map_topic": True,
                            "pcd_map_file": pcd_map_file,
                        },
                    ],
                    remappings=[
                        ("global_map", "/map_generator/global_cloud"),
                        ("body_pose", body_pose_topic),
                        ("cloud", "/quad_0/cloud"),
                        ("sensor_cloud", "/quad_0/sensor_cloud"),
                        ("depth", "/quad_0/depth"),
                        ("dyn_cloud", "/quad_0/dyn_cloud"),
                        ("uav_cloud", "/quad_0/uav_cloud"),
                    ],
                ),
                Node(
                    package="odom_visualization",
                    executable="odom_visualization",
                    name="odom_visualization",
                    output="screen",
                    parameters=[simulator_yaml, common],
                    remappings=[
                        ("body_pose", body_pose_topic),
                        ("pose", "/quad_0/pose"),
                        ("path", "/quad_0/path"),
                        ("velocity", "/quad_0/velocity"),
                        ("trajectory", "/quad_0/trajectory"),
                        ("robot", "/quad_0/robot"),
                        ("height", "/quad_0/height"),
                    ],
                ),
                Node(
                    package="scan_planner",
                    executable="go2_gait_publisher",
                    name="go2_gait_publisher",
                    output="screen",
                    parameters=[controllers_yaml, common],
                    remappings=[("body_pose", body_pose_topic)],
                ),
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    name="go2_robot_state_publisher",
                    output="screen",
                    parameters=[
                        common,
                        {
                            "robot_description": Command(
                                [
                                    "xacro ",
                                    os.path.join(go2_share, "xacro", "robot.xacro"),
                                    " use_gazebo:=false",
                                ]
                            )
                        },
                    ],
                ),
            ]
        )

    # --------------------------------------------------------------------------
    # 3. 核心 SCAN-Planner 规划与避障节点
    # --------------------------------------------------------------------------
    actions.append(
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            parameters=planner_param_files
            + [
                {
                    **common,
                    "fsm.navi_mode": navi_mode,
                    "fsm.stair_up_vx": stair_up_vx if is_real else 0.0,
                    "fsm.bend_yaw_limit": max_vyaw if is_real else 0.0,
                    "grid_map.frame_id": map_frame_id,
                    "grid_map.sensor_type": "lidar",
                    "grid_map.body_height": body_height,
                    # Only the visualization clouds. Keep TF, occupancy and safety timers intact.
                    "grid_map.visualization_stride": 5 if is_real and not enable_rviz else 1,
                    "grid_map.cloud_is_world": cloud_is_world,
                    "grid_map.need_extrinsic": need_extrinsic,
                }
            ],
            remappings=[
                ("body_pose", body_pose_topic),
                ("sensor_pose", sensor_pose_topic),
                ("cloud", planner_cloud_topic),
                ("move_base_simple/goal", "/move_base_simple/goal"),
                ("initial_path", "/initial_path"),
            ],
        )
    )

    # --------------------------------------------------------------------------
    # 4. 轨迹跟踪控制器（真机仅用 closed_loop_controller 输出平面 Twist）
    # --------------------------------------------------------------------------
    if controller_mode == "open_loop":
        actions.append(
            Node(
                package="scan_planner",
                executable="open_loop_controller",
                name="open_loop_controller",
                output="screen",
                parameters=[
                    controllers_yaml,
                    common,
                    {"init_x": init_x, "init_y": init_y, "init_z": init_z},
                ],
                remappings=[
                    ("planning/bspline", "/planning/bspline"),
                    ("body_pose", body_pose_topic),
                ],
            )
        )
    else:
        actions.append(
            Node(
                package="scan_planner",
                executable="closed_loop_controller",
                name="closed_loop_controller",
                output="screen",
                parameters=[controllers_yaml, controller_overrides],
                remappings=[
                    ("body_pose", body_pose_topic),
                    ("cmd_vel", cmd_vel_topic),
                ],
            )
        )
        if not is_real:
            actions.append(
                Node(
                    package="scan_planner",
                    executable="go2_kinematic_sim",
                    name="go2_kinematic_sim",
                    output="screen",
                    parameters=[
                        controllers_yaml,
                        common,
                        {
                            "init_x": init_x,
                            "init_y": init_y,
                            "init_z": init_z,
                            "publish_tf": False,
                        },
                    ],
                    remappings=[
                        ("body_pose", body_pose_topic),
                        ("cmd_vel", cmd_vel_topic),
                    ],
                )
            )

    # --------------------------------------------------------------------------
    # 5. Mode 3 参考路径发布器（主线：一条连续 3D 地面路线 YAML -> /initial_path）
    # --------------------------------------------------------------------------
    if navi_mode == 3:
        if reference_path_file:
            if not os.path.isfile(reference_path_file):
                raise RuntimeError(f"reference_path_file not found: {reference_path_file}")
            actions.append(
                Node(
                    package="scan_planner",
                    executable="reference_path_publisher.py",
                    name="reference_path_publisher",
                    output="screen",
                    parameters=[reference_path_file, common],
                    remappings=[
                        ("body_pose", body_pose_topic),
                        ("initial_path", "/initial_path"),
                    ],
                )
            )
        elif not is_real and bool(nav_cfg.get("enable_3d_goal_bridge", False)):
            actions.append(
                Node(
                    package="scan_planner",
                    executable="goal_3d_bridge.py",
                    name="goal_3d_bridge",
                    output="screen",
                    parameters=[
                        {
                            **common,
                            "frame_id": map_frame_id,
                            "body_height": body_height,
                            "floor_change_z_threshold": float(
                                nav_cfg.get("floor_change_z_threshold", 0.8)
                            ),
                            "stair_anchors": nav_cfg.get("stair_anchors", []),
                        }
                    ],
                    remappings=[
                        ("body_pose", body_pose_topic),
                        ("clicked_point", "/clicked_point"),
                        ("goal_pose", "/move_base_simple/goal"),
                        ("initial_path", "/initial_path"),
                    ],
                )
            )
        else:
            actions.append(
                LogInfo(
                    msg=(
                        "[Step 1] Mode 3 started without reference_path_file. "
                        "Pass reference_path_file:=<route.yaml> (or publish /initial_path manually; "
                        "note reference_path_publisher publishes once per run)."
                    )
                )
            )

    # --------------------------------------------------------------------------
    # 6. RViz2 可视化界面（RK3588 真机建议优先 --no-rviz 或外接主机查看，防占用单线程 CPU）
    # --------------------------------------------------------------------------
    if enable_rviz:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(scan_share, "launch", "rviz.launch.py")
                ),
                launch_arguments={
                    "rviz_config": rviz_config,
                    "use_sim_time": str(use_sim_time).lower(),
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="",
                                  description="运行模式: sim (PC仿真) 或 real (山猫M20 Pro真机)"),
            DeclareLaunchArgument("pcd_map_file", default_value="",
                                  description="Step 0 先验 PCD 地图绝对路径 (Super-LIO 重定位、网页与可选 RViz)"),
            DeclareLaunchArgument("navi_mode", default_value="",
                                  description="导航模式 (真机主线默认 3 = 全程 3D 参考路径)"),
            DeclareLaunchArgument("reference_path_file", default_value="",
                                  description="Mode 3 连续 3D 地面路线 YAML 绝对路径 (route_recorder.py 录制)"),
            DeclareLaunchArgument("body_height", default_value="",
                                  description="机身原点离地高度(m)，与路线录制一致 (M20 默认 0.50)"),
            DeclareLaunchArgument("init_pose", default_value="",
                                  description="Super-LIO 重定位初始位姿 'x,y,z,roll_deg,pitch_deg,yaw_deg'（非原点起跑时必填）"),
            DeclareLaunchArgument("stairwell_zones_file", default_value="",
                                  description="可选楼梯间范围 JSON 路径（留空则自动匹配 <routes_dir>/<pcd_stem>.stairwell_zones.json）"),
            DeclareLaunchArgument("controller_mode", default_value="",
                                  description="closed_loop (真机固定) 或 open_loop (3D 仿真)"),
            DeclareLaunchArgument("cmd_vel_topic", default_value="",
                                  description="覆盖控制器速度话题 (默认真机 /cmd_vel)"),
            DeclareLaunchArgument("localization_backend", default_value="",
                                  description="定位后端: super_lio (主线) 或 external"),
            DeclareLaunchArgument("enable_dual_lidar_fusion", default_value="",
                                  description="是否启用双雷达融合 (GOS 直连 /LIDAR/POINTS 必须为 false)"),
            DeclareLaunchArgument("enable_base_link_cloud_filter", default_value="",
                                  description="是否启用 base_link 自遮挡裁剪节点 (真机默认 true)"),
            DeclareLaunchArgument("enable_nav_cmd_bridge", default_value="",
                                  description="是否启用 Twist->/NAV_CMD 桥接节点 (真机默认 true)"),
            DeclareLaunchArgument("enable_imu_relay", default_value="",
                                  description="真机是否自动拉起 FastDDS /IMU -> /m20/imu 转发 (默认 true)"),
            DeclareLaunchArgument("imu_topic", default_value="",
                                  description="覆盖 Super-LIO 重定位订阅的 IMU 话题 (默认 /m20/imu)"),
            DeclareLaunchArgument("bridge_rmw", default_value="",
                                  description="桥接节点 RMW 实现 (真机默认 rmw_fastrtps_cpp 对接 AOS; inherit 沿用主栈)"),
            DeclareLaunchArgument("bridge_dryrun", default_value="",
                                  description="桥接空跑开关 (true=仅发 /cmd_vel_dryrun, false=实发 /NAV_CMD)"),
            DeclareLaunchArgument("default_gait", default_value="",
                                  description="桥接目标与默认步态: stair (0x3003 敏捷楼梯) 或 flat (0x3002 敏捷平地)"),
            DeclareLaunchArgument("auto_set_gait", default_value="",
                                  description="实车非 dryrun 下进入 RL 静止时是否自动发 /GAIT 切至目标步态 (默认 true)"),
            DeclareLaunchArgument("enable_map_editor", default_value="",
                                  description="是否启动 Web 地图选点编辑器 (真机默认 true)"),
            DeclareLaunchArgument("editor_port", default_value="",
                                  description="Web 地图选点编辑器监听端口 (默认 8088)"),
            DeclareLaunchArgument("routes_dir", default_value="",
                                  description="Mode 3 路线 YAML 目录 (默认 /ws/data/routes)"),
            DeclareLaunchArgument("stair_up_vx", default_value="0.0",
                                  description="Optional verified straight ascent target, 0 or 0.15..0.70 m/s"),
            DeclareLaunchArgument("stair_skeleton_file", default_value="",
                                  description="可选跨楼层楼梯中轴骨架 YAML 路径"),
            DeclareLaunchArgument("enable_rviz", default_value="true",
                                  description="是否启动 RViz2 (RK3588 真机建议 false)"),
            DeclareLaunchArgument("rviz_config", default_value="navigation.rviz",
                                  description="RViz2 配置文件名"),
            DeclareLaunchArgument("init_x", default_value="", description="仿真初始 X (m)"),
            DeclareLaunchArgument("init_y", default_value="", description="仿真初始 Y (m)"),
            DeclareLaunchArgument("init_z", default_value="", description="仿真初始 Z (m)"),
            DeclareLaunchArgument("use_sim_time", default_value="false",
                                  description="是否使用仿真时钟 /clock"),
            OpaqueFunction(function=_setup),
        ]
    )
