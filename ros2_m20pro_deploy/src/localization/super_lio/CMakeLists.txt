cmake_minimum_required(VERSION 3.16)
project(super_lio VERSION 2.0 LANGUAGES CXX C)

set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE STRING "Suppress developer warnings" FORCE)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -pthread -fexceptions -flto=auto")
set(CMAKE_C_FLAGS_RELEASE "-O3 -Wall -fPIC")
add_definitions(-DROOT=\"${CMAKE_CURRENT_SOURCE_DIR}/\")


find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 QUIET)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED)
find_package(TBB QUIET)
find_package(glog QUIET)
if(NOT glog_FOUND)
  find_package(Glog QUIET)
endif()
find_package(basic REQUIRED)

set(SUPER_LIO_OPTIONAL_AMENT_DEPS "")
set(SUPER_LIO_OPTIONAL_LIBS "")
set(SUPER_LIO_OPTIONAL_INCLUDES "")

if(livox_ros_driver2_FOUND)
  add_compile_definitions(HAVE_LIVOX_ROS_DRIVER2)
  list(APPEND SUPER_LIO_OPTIONAL_AMENT_DEPS livox_ros_driver2)
  message(STATUS "[super_lio] livox_ros_driver2 found: Livox CustomMsg support enabled.")
else()
  message(STATUS "[super_lio] livox_ros_driver2 not found: building without Livox CustomMsg (PointCloud2 / M20 RoboSense enabled).")
endif()

if(glog_FOUND OR Glog_FOUND)
  add_compile_definitions(HAVE_GLOG)
  if(TARGET glog::glog)
    list(APPEND SUPER_LIO_OPTIONAL_LIBS glog::glog)
  else()
    list(APPEND SUPER_LIO_OPTIONAL_INCLUDES ${Glog_INCLUDE_DIRS})
    list(APPEND SUPER_LIO_OPTIONAL_LIBS glog)
  endif()
endif()

if(TBB_FOUND AND TARGET TBB::tbb)
  list(APPEND SUPER_LIO_OPTIONAL_LIBS TBB::tbb)
else()
  find_library(TBB_LIBRARY NAMES tbb)
  if(TBB_LIBRARY)
    list(APPEND SUPER_LIO_OPTIONAL_LIBS ${TBB_LIBRARY})
  endif()
endif()


rosidl_generate_interfaces(${PROJECT_NAME}
  msg/CloudPose.msg
  msg/CloudPose2.msg
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

include_directories(
  include
  3rdparty
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${SUPER_LIO_OPTIONAL_INCLUDES}
)

file(GLOB_RECURSE LIO_LIB_SRC "src/lio/*.cpp" "src/ros/*.cpp")
file(GLOB_RECURSE LIO_LIB_HEADERS "include/lio/*.hpp" "include/lio/*.h")

add_library(lio ${LIO_LIB_SRC} ${LIO_LIB_HEADERS})

ament_target_dependencies(lio PUBLIC
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  nav_msgs
  pcl_conversions
  tf2_ros
  ${SUPER_LIO_OPTIONAL_AMENT_DEPS}
  basic
  rosidl_default_runtime
)

target_link_libraries(lio PUBLIC
  Eigen3::Eigen
  ${PCL_LIBRARIES}
  ${SUPER_LIO_OPTIONAL_LIBS}
  pthread
  ${cpp_typesupport_target}
)

add_executable(super_lio_node src/apps/super_lio_node.cpp)
target_link_libraries(super_lio_node
  lio
  ${cpp_typesupport_target}
)

add_executable(relocation_node src/apps/relocation_node.cpp)
target_link_libraries(relocation_node
  lio
  ${cpp_typesupport_target}
)

install(TARGETS
  lio
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(TARGETS
  super_lio_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  relocation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  3rdparty/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_static_imu test/test_static_imu.cpp)
  target_include_directories(test_static_imu PRIVATE include)
  target_link_libraries(test_static_imu Eigen3::Eigen)
endif()

ament_package()
