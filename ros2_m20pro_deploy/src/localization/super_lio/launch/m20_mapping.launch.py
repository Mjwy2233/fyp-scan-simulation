"""山猫 M20 Pro 专用 Super-LIO Step 0 建图启动文件。

Lynx M20 Pro Super-LIO mapping launch file (replaces hardcoded Livox/Hesai launches).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def _setup(context):
    pkg_super_lio = get_package_share_directory("super_lio")
    config_file = LaunchConfiguration("config_file").perform(context) or os.path.join(
        pkg_super_lio, "config", "m20_mapping.yaml"
    )
    rviz_config_file = os.path.join(pkg_super_lio, "rviz", "lio.rviz")

    overrides = {}
    lidar_topic = LaunchConfiguration("lidar_topic").perform(context)
    imu_topic = LaunchConfiguration("imu_topic").perform(context)
    save_map_dir = LaunchConfiguration("save_map_dir").perform(context)
    map_name = LaunchConfiguration("map_name").perform(context)
    save_map = LaunchConfiguration("save_map").perform(context)
    lidar_type = LaunchConfiguration("lidar_type").perform(context)
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))

    overrides["use_sim_time"] = use_sim_time
    if lidar_topic:
        overrides["lio.ros.lidar_topic"] = lidar_topic
    if imu_topic:
        overrides["lio.ros.imu_topic"] = imu_topic
    if save_map_dir:
        overrides["lio.map.save_map_dir"] = save_map_dir
    if map_name:
        overrides["lio.map.map_name"] = map_name
    if save_map != "":
        overrides["lio.map.save_map"] = _as_bool(save_map)
    if lidar_type != "":
        overrides["lio.sensor.lidar_type"] = int(lidar_type)

    actions = [
        Node(
            package="super_lio",
            executable="super_lio_node",
            name="super_lio_node",
            output="screen",
            parameters=[config_file, overrides],
            arguments=["--ros-args", "--log-level", "info"],
        )
    ]

    if _as_bool(LaunchConfiguration("rviz").perform(context)):
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="super_lio_rviz",
                arguments=["-d", rviz_config_file],
                parameters=[{"use_sim_time": use_sim_time}],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value="",
                                  description="Super-LIO M20 建图参数 YAML 路径"),
            DeclareLaunchArgument("lidar_topic", default_value="",
                                  description="覆盖点云输入话题 (默认 /LIDAR/POINTS)"),
            DeclareLaunchArgument("imu_topic", default_value="",
                                  description="覆盖 IMU 输入话题 (默认 /IMU)"),
            DeclareLaunchArgument("lidar_type", default_value="",
                                  description="覆盖雷达解析类型 (8=ROBOSENSE, 2=HESAI16)"),
            DeclareLaunchArgument("save_map", default_value="true",
                                  description="退出时自动保存合并后的先验 PCD 地图"),
            DeclareLaunchArgument("save_map_dir", default_value="",
                                  description="持久化地图目录绝对路径 (如 /ws/data/maps)"),
            DeclareLaunchArgument("map_name", default_value="",
                                  description="输出先验地图文件名 (如 building_1f_2f.pcd)"),
            DeclareLaunchArgument("rviz", default_value="false",
                                  description="是否同时启动 Super-LIO 自带 RViz2"),
            DeclareLaunchArgument("use_sim_time", default_value="false",
                                  description="是否使用仿真时钟 /clock"),
            OpaqueFunction(function=_setup),
        ]
    )
