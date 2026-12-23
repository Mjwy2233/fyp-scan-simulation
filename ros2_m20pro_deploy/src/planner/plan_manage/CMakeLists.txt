cmake_minimum_required(VERSION 3.8)
project(scan_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# ------------------------------------------------------------------------------
# 查找 ROS 2 与第三方库依赖 / Find ROS 2 and system dependencies
# ------------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

# ------------------------------------------------------------------------------
# 核心规划器节点 (原版算法保持完全不变) / Core planner node (untouched)
# ------------------------------------------------------------------------------
set(scan_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp scan_planner_msgs sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(scan_planner_node
  src/scan_planner_node.cpp
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp)
target_include_directories(scan_planner_node PRIVATE include)
ament_target_dependencies(scan_planner_node ${scan_planner_dependencies})
target_link_libraries(scan_planner_node Eigen3::Eigen)

# ------------------------------------------------------------------------------
# 轨迹跟踪控制器与仿真运动学节点 (原版保持不变) / Controllers & sim helpers
# ------------------------------------------------------------------------------
foreach(target open_loop_controller closed_loop_controller go2_kinematic_sim go2_gait_publisher)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE include)
  ament_target_dependencies(${target}
    bspline_opt geometry_msgs nav_msgs rclcpp scan_planner_msgs sensor_msgs
    std_msgs tf2 tf2_geometry_msgs tf2_ros)
  target_link_libraries(${target} Eigen3::Eigen)
endforeach()

# ------------------------------------------------------------------------------
# 新增前端模块：
#   1. dual_lidar_fusion_node: 外接 rslidar_sdk 双路融合节点（可选/仿真演练）
#   2. base_link_cloud_filter_node: M20 /LIDAR/POINTS 零外参 base_link 自遮挡裁剪节点（真机主线）
# ------------------------------------------------------------------------------
add_executable(dual_lidar_fusion_node src/dual_lidar_fusion_node.cpp)
target_include_directories(dual_lidar_fusion_node PRIVATE include ${PCL_INCLUDE_DIRS})
ament_target_dependencies(dual_lidar_fusion_node
  geometry_msgs message_filters pcl_conversions rclcpp sensor_msgs std_srvs
  tf2 tf2_eigen tf2_ros)
target_link_libraries(dual_lidar_fusion_node Eigen3::Eigen ${PCL_LIBRARIES})

add_executable(base_link_cloud_filter_node src/base_link_cloud_filter_node.cpp)
ament_target_dependencies(base_link_cloud_filter_node rclcpp sensor_msgs)

# ------------------------------------------------------------------------------
# 安装可执行文件、头文件、Launch、配置、RViz 与 Python 脚本
# ------------------------------------------------------------------------------
install(TARGETS
  scan_planner_node
  open_loop_controller
  closed_loop_controller
  go2_kinematic_sim
  go2_gait_publisher
  dual_lidar_fusion_node
  base_link_cloud_filter_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config rviz web DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(PROGRAMS
  scripts/keypoint_recorder.py
  scripts/reference_path_publisher.py
  scripts/route_recorder.py
  scripts/validate_route.py
  scripts/save_map.py
  scripts/validate_map.py
  scripts/goal_3d_bridge.py
  scripts/sim_dual_lidar_splitter.py
  scripts/odom_to_tf.py
  scripts/twist_to_nav_cmd_bridge.py
  scripts/m20_collision_guard.py
  scripts/m20_stair_terrain.py
  scripts/m20_sensor_check.py
  scripts/m20_field_diag.py
  scripts/m20_imu_relay.py
  scripts/stairwell_planner.py
  scripts/map_route_editor.py
  scripts/m20_fire_mission.py
  scripts/m20_basic_client.py
  scripts/m20_charge_mission.py
  scripts/sim_mode3_route.py
  DESTINATION lib/${PROJECT_NAME} OPTIONAL)

# ------------------------------------------------------------------------------
# 单元测试与 Launch 集成测试 (保留全部原版测试 + 新增 M20 流水线单元测试)
# ------------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_reference_path_utils test/test_reference_path_utils.cpp)
  target_include_directories(test_reference_path_utils PRIVATE include)
  ament_target_dependencies(test_reference_path_utils nav_msgs plan_env)
  target_link_libraries(test_reference_path_utils Eigen3::Eigen)
  set(_pytest_disable_plugin_autoload "$ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD}")
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "1")
  ament_add_pytest_test(
    test_reference_path_publisher_unit
    test/test_reference_path_publisher_unit.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(
    test_m20_pipeline_unit
    test/test_m20_pipeline_unit.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "${_pytest_disable_plugin_autoload}")
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_reference_path_publisher_launch.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
endif()

ament_package()
