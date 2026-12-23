
#include "ros/ROSWrapper.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include <algorithm>
#include <cctype>
#include <cstring>
#include <limits>


using namespace BASIC;

namespace LI2Sup{

void LoadParamFromRos(rclcpp::Node& node)
{
  node.declare_parameter<bool>("lio.map.save_map", false);
  node.get_parameter("lio.map.save_map", g_save_map);

  LOG(INFO) << GREEN << " ---> [Param] map/save_map: "
            << (g_save_map ? "true" : "false") << RESET;

  node.declare_parameter<bool>("lio.eva.timer", false);
  node.get_parameter("lio.eva.timer", g_time_eva);

  node.declare_parameter<bool>("lio.map.if_filter", false);
  node.get_parameter("lio.map.if_filter", g_if_filter);

  node.declare_parameter<std::string>("lio.map.save_map_dir", "map");
  node.get_parameter("lio.map.save_map_dir", g_save_map_dir);
  if (g_save_map_dir.empty()) {
    g_save_map_dir = g_root_dir + "map";
  } else if (g_save_map_dir[0] != '/') {
    g_save_map_dir = g_root_dir + g_save_map_dir;
  }

  node.declare_parameter<std::string>("lio.map.map_name", "default");
  node.get_parameter("lio.map.map_name", g_map_name);

  node.declare_parameter<double>("lio.map.ds_size", 0.5);
  node.get_parameter("lio.map.ds_size", g_map_ds_size);

  node.declare_parameter<int>("lio.map.save_interval", 1);
  node.get_parameter("lio.map.save_interval", g_pcd_save_interval);

  node.declare_parameter<std::string>("lio.ros.lidar_topic", "/lidar");
  node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

  node.declare_parameter<std::string>("lio.ros.imu_topic", "/imu");
  node.get_parameter("lio.ros.imu_topic", g_imu_topic);

  node.declare_parameter<int>("lio.ros.max_lidar_buffer", 0);
  node.get_parameter("lio.ros.max_lidar_buffer", g_max_lidar_buffer);
  g_check_static_init = node.declare_parameter<bool>("lio.kf.check_static_init", false);
  g_m20_self_filter = node.declare_parameter<bool>("lio.sensor.m20_self_filter", false);

  node.declare_parameter<int>("lio.sensor.lidar_type", 0);
  node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

  double temp_range_dis;
  node.declare_parameter<double>("lio.sensor.blind", 0.0);
  node.get_parameter("lio.sensor.blind", temp_range_dis);
  g_blind2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<double>("lio.sensor.maxrange", 100.0);
  node.get_parameter("lio.sensor.maxrange", temp_range_dis);
  g_maxrange2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<int>("lio.sensor.filter_rate", 1);
  node.get_parameter("lio.sensor.filter_rate", g_filter_rate);

  node.declare_parameter<bool>("lio.sensor.enable_downsample", false);
  node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

  node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.2);
  node.get_parameter("lio.sensor.voxel_fliter_size", g_voxel_fliter_size);

  node.declare_parameter<double>("lio.sensor.gravity_norm", 9.81);
  node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

  node.declare_parameter<int>("lio.sensor.imu_type", 0);
  node.get_parameter("lio.sensor.imu_type", g_imu_type);

  node.declare_parameter<double>("lio.sensor.imu_na", 0.0);
  node.get_parameter("lio.sensor.imu_na", g_imu_na);

  node.declare_parameter<double>("lio.sensor.imu_ng", 0.0);
  node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

  node.declare_parameter<double>("lio.sensor.imu_nba", 0.0);
  node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

  node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0);
  node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

  // ================= extrinsic =================
  std::vector<double> extrinsic_lidar_imu;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.lidar_imu", std::vector<double>(12, 0.0));
  node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);

  V3 __t(extrinsic_lidar_imu[0],
         extrinsic_lidar_imu[1],
         extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) {
    r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  }
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);

  std::vector<double> extrinsic_odom_robo;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);

  __t = V3(extrinsic_odom_robo[0],
           extrinsic_odom_robo[1],
           extrinsic_odom_robo[2]);

  auto temp_R =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0,
                          Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0,
                          Eigen::Vector3d::UnitX());

  g_odom_robo.R_ = temp_R.cast<scalar>();
  g_odom_robo.R_ = g_odom_robo.R_.transpose().eval();
  g_odom_robo = SE3(g_odom_robo.R_, __t);

  auto temp_R_yaw =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                        Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

  // ================= hash map =================
  node.declare_parameter<int>("lio.hash_map.hash_capacity", 1000000);
  node.get_parameter("lio.hash_map.hash_capacity", g_ivox_capacity);

  node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
  node.get_parameter("lio.hash_map.vox_resolution", g_ivox_resolution);

  // kf
  node.declare_parameter<int>("lio.kf.kf_type", 0);
  node.get_parameter("lio.kf.kf_type", g_kf_type);

  node.declare_parameter<int>("lio.kf.kf_max_iterations", 0);
  node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

  node.declare_parameter<bool>("lio.kf.kf_align_gravity", false);
  node.get_parameter("lio.kf.kf_align_gravity", g_kf_align_gravity);

  node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.0);
  node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

  // submaps
  node.declare_parameter<double>("lio.submap.submap_resolution", 0.0);
  node.get_parameter("lio.submap.submap_resolution", g_submap_resolution);

  node.declare_parameter<int>("lio.submap.submap_capacity", 0);
  node.get_parameter("lio.submap.submap_capacity", g_submap_capacity);

  // visual
  node.declare_parameter<bool>("lio.output.robot", false);
  node.get_parameter("lio.output.robot", g_2_robot);

  node.declare_parameter<bool>("lio.output.planner", false);
  node.get_parameter("lio.output.planner", g_planner_enable);

  node.declare_parameter<bool>("lio.output.plan_env_world", false);
  node.get_parameter("lio.output.plan_env_world", g_2_plan_env_world);

  node.declare_parameter<bool>("lio.output.plan_env_body", false);
  node.get_parameter("lio.output.plan_env_body", g_2_plan_env_body);

  node.declare_parameter<bool>("lio.output.ml_map", false);
  node.get_parameter("lio.output.ml_map", g_2_ml_map);

  node.declare_parameter<bool>("lio.output.map", false);
  node.get_parameter("lio.output.map", g_visual_map);

  node.declare_parameter<bool>("lio.output.dense", false);
  node.get_parameter("lio.output.dense", g_visual_dense);

  node.declare_parameter<int>("lio.output.pub_step", 0);
  node.get_parameter("lio.output.pub_step", g_pub_step);

  // ================= relocation =================
  node.declare_parameter<bool>("lio.relocation.update_map", false);
  node.get_parameter("lio.relocation.update_map", g_update_map);

  std::vector<double> init_pose;
  node.declare_parameter<std::vector<double>>(
      "lio.relocation.init_pose", std::vector<double>(6, 0.0));
  node.get_parameter("lio.relocation.init_pose", init_pose);

  g_init_px    = init_pose[0];
  g_init_py    = init_pose[1];
  g_init_pz    = init_pose[2];
  g_init_roll  = init_pose[3];
  g_init_pitch = init_pose[4];
  g_init_yaw   = init_pose[5];

  LOG(INFO) << GREEN << " ---> [Params]: Load from ROS2 parameter server."
            << RESET;
}


#ifdef HAVE_LIVOX_ROS_DRIVER2
void livox2pcl(const livox_ros_driver2::msg::CustomMsg::SharedPtr& msg, CloudPtr& point_cloud){
  point_cloud->clear();
  CloudPtr cloud_full(new PointCloudType());
  int plsize = msg->point_num;
  cloud_full->resize(plsize);
  point_cloud->reserve(plsize);
  std::vector<bool> is_valid_pt(plsize, false);
  std::vector<std::size_t> index(plsize - 1);
  std::iota(std::begin(index), std::end(index), 1);

  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
    if((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)
    {
      // if (i % g_filter_rate == 0) 
      {
        cloud_full->at(i).x = msg->points[i].x;
        cloud_full->at(i).y = msg->points[i].y;
        cloud_full->at(i).z = msg->points[i].z;
        cloud_full->at(i).intensity = msg->points[i].reflectivity;

        if ((abs(cloud_full->at(i).x - cloud_full->at(i - 1).x) > 1e-7) ||
            (abs(cloud_full->at(i).y - cloud_full->at(i - 1).y) > 1e-7) ||
            (abs(cloud_full->at(i).z - cloud_full->at(i - 1).z) > 1e-7))
        {
          double normal_dis = cloud_full->at(i).x * cloud_full->at(i).x + 
                              cloud_full->at(i).y * cloud_full->at(i).y +
                              cloud_full->at(i).z * cloud_full->at(i).z;
          if(normal_dis > g_blind2 and normal_dis < g_maxrange2){
            is_valid_pt[i] = true;
          }
        }
      }
    }
  });

  for (int i = 1; i < plsize; i++) {
    if (is_valid_pt[i]) {
      point_cloud->points.push_back(cloud_full->at(i));
    }
  }
}
#endif


std::string lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size())) return "UNKNOWN";
  return LID_TYPE_NAMES[type];
}


inline bool validPoint(double x, double y, double z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return false;

  double d2 = x * x + y * y + z * z;
  return (d2 > g_blind2 && d2 < g_maxrange2);
}


inline double stampToSec(const builtin_interfaces::msg::Time& t)
{
  return static_cast<double>(t.sec) +
         static_cast<double>(t.nanosec) * 1e-9;
}


inline builtin_interfaces::msg::Time toRosTime(double t_sec)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(std::floor(t_sec));
  t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
  return t;
}


ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options)
: rclcpp::Node("super_lio", options)
{
  LoadParamFromRos(*this);
  LOG(INFO) << GREEN << " ---> Using Lidar type: "
            << lidarTypeToString(g_lidar_type) << RESET;

  msg2uav_.header.frame_id = "world";
  path_.header.frame_id = "world";

  setupIO();
}


void ROSWrapper::setupIO(){
  //// input ======================================
  cb_sensor_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = cb_sensor_;

  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(500))
                 .best_effort()
                 .durability_volatile();

  const int lidar_qos_depth =
      (g_max_lidar_buffer > 0) ? std::max(2, g_max_lidar_buffer + 1) : 20;
  auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(lidar_qos_depth))
                   .best_effort()
                   .durability_volatile();

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      g_imu_topic,
      imu_qos,
      std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sub_opt);

  auto smoke_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  sub_smoke_mode_ = this->create_subscription<std_msgs::msg::String>(
      "/m20/smoke_filter_mode",
      smoke_qos,
      [this](const std_msgs::msg::String::SharedPtr m) {
        if (!m) return;
        std::string s = m->data;
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
          return static_cast<char>(std::tolower(c));
        });
        int lvl = 2;
        if (s == "off" || s == "none" || s == "false" || s == "0") lvl = 0;
        else if (s == "standard" || s == "normal") lvl = 1;
        else lvl = 2;
        smoke_filter_level_.store(lvl, std::memory_order_relaxed);
        LOG(INFO) << GREEN << " ---> [SuperLIO-SmokeFilter] mode='" << s
                  << "' (level=" << lvl << ")" << RESET;
      });

  sub_fire_hold_ = this->create_subscription<std_msgs::msg::Bool>(
      "/m20/fire_hold",
      smoke_qos,
      [this](const std_msgs::msg::Bool::SharedPtr m) {
        if (!m) return;
        const bool active = m->data;
        const bool prev = fire_hold_active_.exchange(active, std::memory_order_relaxed);
        if (active != prev) {
          LOG(INFO) << YELLOW << " ---> [SuperLIO-FireHold] /m20/fire_hold -> "
                    << (active ? "TRUE (in-place anchor active)" : "FALSE (full 6-DOF resumed)")
                    << RESET;
        }
      });

  if (g_lidar_type == LID_TYPE::LIVOX) {
#ifdef HAVE_LIVOX_ROS_DRIVER2
    sub_lidar_ =
        this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            g_lidar_topic,
            lidar_qos,
            std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1),
            sub_opt);
#else
    LOG(ERROR) << RED
               << " ---> lidar_type=LIVOX requested, but super_lio was built without livox_ros_driver2!"
               << RESET;
#endif
  } else {
    sub_lidar_std_ =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            g_lidar_topic,
            lidar_qos,
            std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
            sub_opt);
  }

  /// output ======================================
  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/odom", 100);

  pub_imu_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/imu/odom", 10);

  pub_robo_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/robo/odom", 10);

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
      "/lio/path", 10);

  pub_cloud_world_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_world", 10);

  tf_broadcaster_ =
      std::make_shared<tf2_ros::TransformBroadcaster>(this);
}


void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  IMUData data;
  data.secs = stampToSec(msg->header.stamp);
  data.acc  = V3(msg->linear_acceleration.x,
                 msg->linear_acceleration.y,
                 msg->linear_acceleration.z);
  data.gyr  = V3(msg->angular_velocity.x,
                 msg->angular_velocity.y,
                 msg->angular_velocity.z);

  if (data.secs < last_timestamp_imu_) {
    LOG(WARNING) << "imu loop back, clear buffer";
    imu_buffer_.clear();
    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;
    // eskf_->Reset();   // todo:
    return;
  }

  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;

  DynamicState imu_state, robo_state;
  if(eskf_->Predict(data, imu_state, robo_state)){
    nav_msgs::msg::Odometry odom_imu, odom_robo;

    {
      odom_imu.pose.pose.position.x = imu_state.p(0);
      odom_imu.pose.pose.position.y = imu_state.p(1);
      odom_imu.pose.pose.position.z = imu_state.p(2);

      Quat q(imu_state.R);
      q.normalize();

      odom_imu.pose.pose.orientation.x = q.x();
      odom_imu.pose.pose.orientation.y = q.y();
      odom_imu.pose.pose.orientation.z = q.z();
      odom_imu.pose.pose.orientation.w = q.w();

      odom_imu.twist.twist.linear.x = imu_state.v(0);
      odom_imu.twist.twist.linear.y = imu_state.v(1);
      odom_imu.twist.twist.linear.z = imu_state.v(2);

      odom_imu.twist.twist.angular.x = imu_state.w(0);
      odom_imu.twist.twist.angular.y = imu_state.w(1);
      odom_imu.twist.twist.angular.z = imu_state.w(2);
    }

    {
      odom_robo.pose.pose.position.x = robo_state.p(0);
      odom_robo.pose.pose.position.y = robo_state.p(1);
      odom_robo.pose.pose.position.z = robo_state.p(2);

      Quat q(robo_state.R);
      q.normalize();

      odom_robo.pose.pose.orientation.x = q.x();
      odom_robo.pose.pose.orientation.y = q.y();
      odom_robo.pose.pose.orientation.z = q.z();
      odom_robo.pose.pose.orientation.w = q.w();

      // Populate world-frame linear velocity and body angular velocity for downstream planners
      odom_robo.twist.twist.linear.x = imu_state.v(0);
      odom_robo.twist.twist.linear.y = imu_state.v(1);
      odom_robo.twist.twist.linear.z = imu_state.v(2);
      odom_robo.twist.twist.angular.x = imu_state.w(0);
      odom_robo.twist.twist.angular.y = imu_state.w(1);
      odom_robo.twist.twist.angular.z = imu_state.w(2);
    }

    odom_imu.header.stamp = msg->header.stamp;
    odom_robo.header.stamp = msg->header.stamp;
    odom_imu.header.frame_id = "world";
    odom_imu.child_frame_id = "imu";
    odom_robo.header.frame_id = "world";
    odom_robo.child_frame_id = "base_link";
    pub_imu_odom_->publish(odom_imu);
    pub_robo_odom_->publish(odom_robo);
  }
}


#ifdef HAVE_LIVOX_ROS_DRIVER2
void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){
  if(msg->point_num < 10) return;
  LidarData lidar_data;
  std::size_t ptsize = msg->point_num;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  lidar_data.pc->reserve(ptsize / g_filter_rate + 1);

  double offset_time = 0.0;
  for(std::size_t _i = 0; _i < ptsize; _i += g_filter_rate){
    auto& pt = msg->points[_i];
    auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00){
      auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if(dis > g_blind2 && dis < g_maxrange2){
        offset_time = pt.offset_time * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
      }
    }
  }
  lidar_data.start_time = stampToSec(msg->header.stamp);
  lidar_data.end_time   = lidar_data.start_time + offset_time;
  lidar_buffer_.push_back(lidar_data);
  if (g_max_lidar_buffer > 0 &&
      static_cast<int>(lidar_buffer_.size()) > g_max_lidar_buffer) {
    static std::size_t dropped_total = 0;
    std::size_t dropped_now = 0;
    while (static_cast<int>(lidar_buffer_.size()) > g_max_lidar_buffer) {
      lidar_buffer_.pop_front();
      lidar_pushed_ = false;
      ++dropped_now;
      ++dropped_total;
    }
    if (!lidar_buffer_.empty()) {
      const double min_imu_t = lidar_buffer_.front().start_time - 0.5;
      while (imu_buffer_.size() > 2 && imu_buffer_.front().secs < min_imu_t) {
        imu_buffer_.pop_front();
      }
    }
    if (dropped_total == dropped_now || dropped_total % 20 == 0) {
      LOG(WARNING) << YELLOW
                   << " ---> [SuperLIO] Dropped " << dropped_now
                   << " stale lidar frame(s) (total=" << dropped_total
                   << ", cap=" << g_max_lidar_buffer
                   << ") to prevent odom backlog latency." << RESET;
    }
  }
}
#endif


namespace {
const sensor_msgs::msg::PointField* findCloudField(
    const sensor_msgs::msg::PointCloud2& msg, const std::string& name) {
  for (const auto& f : msg.fields) {
    if (f.name == name) return &f;
  }
  return nullptr;
}

double readCloudNumericField(
    const std::uint8_t* base_ptr, const sensor_msgs::msg::PointField& f) {
  const std::uint8_t* ptr = base_ptr + f.offset;
  switch (f.datatype) {
    case sensor_msgs::msg::PointField::FLOAT32: {
      float v = 0.0f;
      std::memcpy(&v, ptr, sizeof(float));
      return static_cast<double>(v);
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double v = 0.0;
      std::memcpy(&v, ptr, sizeof(double));
      return v;
    }
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<double>(*ptr);
    case sensor_msgs::msg::PointField::UINT16: {
      std::uint16_t v = 0;
      std::memcpy(&v, ptr, sizeof(std::uint16_t));
      return static_cast<double>(v);
    }
    case sensor_msgs::msg::PointField::UINT32: {
      std::uint32_t v = 0;
      std::memcpy(&v, ptr, sizeof(std::uint32_t));
      return static_cast<double>(v);
    }
    default:
      return 0.0;
  }
}
}  // namespace


void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  if(msg->data.size() < 10 || msg->point_step == 0) return;
  
  LidarData lidar_data;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

  double offset_time = 0.0;
  const std::size_t stride = static_cast<std::size_t>(std::max(1, g_filter_rate));

  switch (g_lidar_type) {

  case LID_TYPE::ROBOSENSE:
  {
    // Field-name-based parser for M20 Pro / RoboSense RSAIRY (/LIDAR/POINTS or /fused_lidar/points):
    // Supports both XYZIRT (including merged front+rear non-monotonic timestamps) and pure XYZI.
    const auto* fx = findCloudField(*msg, "x");
    const auto* fy = findCloudField(*msg, "y");
    const auto* fz = findCloudField(*msg, "z");
    if (!fx || !fy || !fz) return;

    const auto* fi = findCloudField(*msg, "intensity");
    const auto* fts_abs = findCloudField(*msg, "timestamp");
    const auto* fts_rel = findCloudField(*msg, "time");
    const auto* fts_ns = findCloudField(*msg, "offset_time");
    if (!fts_ns) fts_ns = findCloudField(*msg, "t");

    const std::size_t total_pts = std::min<std::size_t>(
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height),
        msg->data.size() / msg->point_step);
    if (total_pts == 0) return;

    const double header_sec = stampToSec(msg->header.stamp);
    struct RawPt { float x, y, z, intensity; double ts; };
    const int smoke_lvl = (g_m20_self_filter && fi != nullptr)
                              ? smoke_filter_level_.load(std::memory_order_relaxed)
                              : 0;
    std::vector<RawPt> temp_pts;
    std::vector<RawPt> fallback_pts;
    temp_pts.reserve(total_pts / stride + 1);
    if (smoke_lvl > 0) fallback_pts.reserve(512);

    double min_ts = std::numeric_limits<double>::infinity();
    double max_ts = -std::numeric_limits<double>::infinity();
    bool has_valid_per_point_ts = (fts_abs != nullptr || fts_rel != nullptr || fts_ns != nullptr);
    std::size_t lio_smoke_dropped = 0;
    std::size_t floor_seen = 0;
    // 仅在重定位/导航模式下（非建图保存模式）对平滑天花板裁剪并适度稀疏化地面点，
    // 显著提高机身高度切片内（货架/立柱/墙角凹凸）特征在 IESKF 中的权重，抑制长直隧道纵向漂移！
    const bool reloc_feature_balance = (g_m20_self_filter && !g_save_map);

    for (std::size_t i = 0; i < total_pts; i += stride) {
      const std::uint8_t* base = msg->data.data() + i * msg->point_step;
      const double x = readCloudNumericField(base, *fx);
      const double y = readCloudNumericField(base, *fy);
      const double z = readCloudNumericField(base, *fz);
      if (!validPoint(x, y, z)) continue;
      // Merged M20 returns are already in base_link. Keep the floor under the robot.
      // Expanded self-filter box (+0.20 m around larger body/dorsal payload, preserving floor z < -0.38).
      if (g_m20_self_filter && std::abs(x) <= 0.66 && std::abs(y) <= 0.50 &&
          z >= -0.38 && z <= 0.55) continue;

      if (reloc_feature_balance) {
        // 裁掉离地 >2.0m 的光滑顶棚/上升烟层 (z > 1.50m)
        if (z > 1.50) continue;
        // 地面点 (z < -0.30m) 1/5 稀疏保留：足够稳锁高程与俯仰横滚，不淹没货架/立柱纵向几何特征
        if (z < -0.30) {
          ++floor_seen;
          if ((floor_seen % 5) != 0) continue;
        }
      }

      float intensity = 1.0f;
      if (fi) {
        const double iv = readCloudNumericField(base, *fi);
        if (std::isfinite(iv)) intensity = static_cast<float>(iv);
      }

      // 定位点云烟雾滤除：在浓烟中剔除低反射率飘动烟雾团（防止 IESKF 把烟团当墙导致穿烟后漂移/发散），
      // 同时完整保留脚下地面 (z <= -0.32m) 与穿透烟雾的实体墙/柱/天花板高强度点。
      bool dropped_as_smoke = false;
      if (smoke_lvl > 0) {
        const double r2 = x * x + y * y + z * z;
        const bool is_floor = (z <= -0.32);
        if (is_floor) {
          const float floor_min_i = (smoke_lvl >= 2) ? 6.0f : 5.0f;
          if (intensity < floor_min_i) dropped_as_smoke = true;
        } else if (smoke_lvl >= 2) {
          // 浓烟强力模式：近距 <1.5m 需 >=24，中距 <7.0m 需 >=16
          if ((r2 < 2.25 && intensity < 24.0f) || (r2 < 49.0 && intensity < 16.0f)) {
            dropped_as_smoke = true;
          }
        } else {
          // 标准模式：近距 <1.2m 需 >=16，中距 <6.0m 需 >=10
          if ((r2 < 1.44 && intensity < 16.0f) || (r2 < 36.0 && intensity < 10.0f)) {
            dropped_as_smoke = true;
          }
        }
      }

      double pt_ts = header_sec;
      if (fts_abs) {
        const double tv = readCloudNumericField(base, *fts_abs);
        if (std::isfinite(tv) && tv > 1.0) {
          pt_ts = tv;
        } else {
          has_valid_per_point_ts = false;
        }
      } else if (fts_rel) {
        const double tv = readCloudNumericField(base, *fts_rel);
        if (std::isfinite(tv)) {
          pt_ts = header_sec + tv;
        } else {
          has_valid_per_point_ts = false;
        }
      } else if (fts_ns) {
        const double tv = readCloudNumericField(base, *fts_ns);
        if (std::isfinite(tv)) {
          pt_ts = header_sec + tv * 1e-9;
        } else {
          has_valid_per_point_ts = false;
        }
      }

      if (dropped_as_smoke) {
        ++lio_smoke_dropped;
        if (intensity >= 8.0f && fallback_pts.size() < 600) {
          fallback_pts.push_back(RawPt{
              static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), intensity, pt_ts});
        }
        continue;
      }

      if (has_valid_per_point_ts) {
        if (pt_ts < min_ts) min_ts = pt_ts;
        if (pt_ts > max_ts) max_ts = pt_ts;
      }
      temp_pts.push_back(RawPt{
          static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), intensity, pt_ts});
    }

    // 极端白盲兜底：若滤烟后有效点数 < 250，补入中等强度候补点防止 IESKF 饿死
    if (smoke_lvl > 0 && temp_pts.size() < 250 && !fallback_pts.empty()) {
      for (const auto& p : fallback_pts) {
        if (has_valid_per_point_ts) {
          if (p.ts < min_ts) min_ts = p.ts;
          if (p.ts > max_ts) max_ts = p.ts;
        }
        temp_pts.push_back(p);
      }
    }

    static std::size_t rs_frame_cnt = 0;
    ++rs_frame_cnt;
    if (smoke_lvl > 0 && (rs_frame_cnt == 1 || (rs_frame_cnt % 100 == 0 && lio_smoke_dropped > 50))) {
      LOG(INFO) << GREEN << " ---> [SuperLIO-SmokeFilter] frame #" << rs_frame_cnt
                << " (lvl=" << smoke_lvl << "): kept=" << temp_pts.size()
                << ", smoke_dropped=" << lio_smoke_dropped << RESET;
    }

    if (temp_pts.empty()) return;

    static int logged_cloud_mode = -1;
    const bool use_per_point_ts =
        has_valid_per_point_ts && std::isfinite(min_ts) && std::isfinite(max_ts) &&
        (max_ts - min_ts) > 1e-6 && (max_ts - min_ts) < 0.5 &&
        (!g_m20_self_filter || std::abs(max_ts - header_sec) < 0.5);

    if (logged_cloud_mode != int(use_per_point_ts)) {
      logged_cloud_mode = int(use_per_point_ts);
      if (use_per_point_ts) {
        LOG(INFO) << GREEN << " ---> [ROBOSENSE] Per-point timestamp detected (span="
                  << (max_ts - min_ts) << " s); deskewing enabled." << RESET;
      } else {
        LOG(WARNING) << YELLOW
                     << " ---> [ROBOSENSE] No valid per-point timestamp (pure XYZI or zero ts); "
                        "falling back to header.stamp with offset_time=0.0."
                     << RESET;
      }
    }

    lidar_data.pc->reserve(temp_pts.size());
    if (use_per_point_ts) {
      lidar_data.start_time = min_ts;
      lidar_data.end_time = max_ts;
      for (const auto& p : temp_pts) {
        lidar_data.pc->emplace_back(p.x, p.y, p.z, p.intensity, p.ts - min_ts);
      }
    } else {
      lidar_data.start_time = header_sec;
      lidar_data.end_time = header_sec;
      for (const auto& p : temp_pts) {
        lidar_data.pc->emplace_back(p.x, p.y, p.z, p.intensity, 0.0);
      }
    }
    break;
  }

  case LID_TYPE::HESAI16:
  {
    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    if (pl_orig.empty()) return;
    lidar_data.pc->reserve(pl_orig.size() / stride + 1);
    const double time_begin = pl_orig.points[0].timestamp;
    lidar_data.start_time = time_begin;
    for(std::size_t i = 0; i < pl_orig.size(); i += stride)
    {
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.timestamp - time_begin;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    if (lidar_data.pc->empty()) return;
    lidar_data.end_time = time_begin + offset_time;
    break;
  }
  case LID_TYPE::VEL_NCLT:
  {
    pcl::PointCloud<NCLT::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);
    
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.time * 1e-6;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, 1.0, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  case LID_TYPE::VELO16:
  case LID_TYPE::VELO32:
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, pt.time);
    }
    lidar_data.end_time = lidar_data.start_time + lidar_data.pc->points.back().offset_time;
    break;
  }
  case OUSTER:
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.t * 1e-9;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  default:
    return;
  }
  
  lidar_buffer_.push_back(lidar_data);
  if (g_max_lidar_buffer > 0 &&
      static_cast<int>(lidar_buffer_.size()) > g_max_lidar_buffer) {
    static std::size_t dropped_total = 0;
    std::size_t dropped_now = 0;
    while (static_cast<int>(lidar_buffer_.size()) > g_max_lidar_buffer) {
      lidar_buffer_.pop_front();
      lidar_pushed_ = false;
      ++dropped_now;
      ++dropped_total;
    }
    if (!lidar_buffer_.empty()) {
      const double min_imu_t = lidar_buffer_.front().start_time - 0.5;
      while (imu_buffer_.size() > 2 && imu_buffer_.front().secs < min_imu_t) {
        imu_buffer_.pop_front();
      }
    }
    if (dropped_total == dropped_now || dropped_total % 20 == 0) {
      LOG(WARNING) << YELLOW
                   << " ---> [SuperLIO] Dropped " << dropped_now
                   << " stale lidar frame(s) (total=" << dropped_total
                   << ", cap=" << g_max_lidar_buffer
                   << ") to prevent odom backlog latency." << RESET;
    }
  }
}


bool ROSWrapper::sync_measure(MeasureGroup& meas){
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }

  if(last_timestamp_lidar_ > meas.lidar.end_time){
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }

  if (last_timestamp_imu_ < meas.lidar.end_time) {
    return false;
  }

  double imu_time = imu_buffer_.front().secs;
  meas.imu.clear();
  while ((!imu_buffer_.empty()) && (imu_time < meas.lidar.end_time)) {
    imu_time = imu_buffer_.front().secs;
    if (imu_time > meas.lidar.end_time) break;
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  last_timestamp_lidar_ = meas.lidar.end_time;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}


void ROSWrapper::pub_odom(const NavState& state){
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";

  odom.header.stamp = toRosTime(state.timestamp);
  odom.pose.pose.position.x = state.p[0];
  odom.pose.pose.position.y = state.p[1];
  odom.pose.pose.position.z = state.p[2];

  V4 temp_q = state.R.coeffs();
  odom.pose.pose.orientation.x = temp_q[0];
  odom.pose.pose.orientation.y = temp_q[1];
  odom.pose.pose.orientation.z = temp_q[2];
  odom.pose.pose.orientation.w = temp_q[3];

  odom.twist.twist.linear.x = state.v[0];
  odom.twist.twist.linear.y = state.v[1];
  odom.twist.twist.linear.z = state.v[2];

  pub_odom_->publish(odom);    // imu frame -> lidar frequency

  V3 robo_position = state.R.R_ * ( - g_odom_robo.R_ * g_odom_robo.t_) + state.p;

  if(g_2_robot){
    static auto pub_msg2uav_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose", 10);
    M3 robo_rotation = state.R.R_ * g_odom_robo.R_;
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.pose.position.x = robo_position[0];
    msg2uav_.pose.position.y = robo_position[1];
    msg2uav_.pose.position.z = robo_position[2];
    Quat robo_quat(robo_rotation);
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if((last_path_point_ - robo_position).norm() > 0.1)
  {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_->publish(path_);
    last_path_point_ = robo_position;
  }

  geometry_msgs::msg::TransformStamped tf_msg;

  tf_msg.header.stamp = odom.header.stamp;
  tf_msg.header.frame_id = "world";
  tf_msg.child_frame_id = "imu";

  tf_msg.transform.translation.x = state.p[0];
  tf_msg.transform.translation.y = state.p[1];
  tf_msg.transform.translation.z = state.p[2];

  tf_msg.transform.rotation.x = temp_q.x();
  tf_msg.transform.rotation.y = temp_q.y();
  tf_msg.transform.rotation.z = temp_q.z();
  tf_msg.transform.rotation.w = temp_q.w();

  tf_broadcaster_->sendTransform(tf_msg);

  // tf_msg.child_frame_id = "god";
  // tf_msg.transform.rotation.x = 0.0;
  // tf_msg.transform.rotation.y = 0.0;
  // tf_msg.transform.rotation.z = 0.0;
  // tf_msg.transform.rotation.w = 1.0;
  // tf_broadcaster_->sendTransform(tf_msg);

}


void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time){
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = toRosTime(time);
  pub_cloud_world_->publish(cloud);
}


void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time){
  static auto pub_cloud2robot_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/robo/cloud_world", 10);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = toRosTime(time);
  pub_cloud2robot_->publish(cloud);
}


void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, 
  const NavState& state)
{
  static auto pub_cloud_body_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/body/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp); 
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_cloud_body_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, 
   const NavState& state)
{
  static auto pub_cloud_world_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/world/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);  
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];
  pub_cloud_world_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_processing_time(double time, 
  double current_time, double mean_time, double std_time)
{
  static auto pub_processing_time_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lio/processing_time", 10);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = toRosTime(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_processing_time_->publish(msg);
}


void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map){
  pcl::toROSMsg(*global_map, global_map_msg_);
  global_map_msg_.header.frame_id = "world";

  static auto global_map_pub =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/lio/global_map", 10);

  static auto global_map_timer =
    this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        static int count = -1;
        static int publish_interval = 1;

        count++;
        if (count % publish_interval != 0) {
          return;
        }

        count = 0;
        publish_interval++;
        if (publish_interval > 10) {
          publish_interval = 10;
        }
        global_map_msg_.header.stamp = this->now();
        global_map_pub->publish(global_map_msg_);
      });
}


void ROSWrapper::set_initial_data(BASIC::SE3& init_pose, bool& flg_get_init_guess, bool flg_finish_init)
{
  static auto init_pose_sub =
    this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 1,
        [this, &init_pose, &flg_get_init_guess](
          const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) 
        {
          V3 init_translation;
          const double init_z = std::isfinite(msg->pose.pose.position.z)
                                    ? msg->pose.pose.position.z
                                    : 0.0;
          init_translation << msg->pose.pose.position.x,
                              msg->pose.pose.position.y,
                              init_z;

          double x = msg->pose.pose.orientation.x;
          double y = msg->pose.pose.orientation.y;
          double z = msg->pose.pose.orientation.z;
          double w = msg->pose.pose.orientation.w;

          Quat init_rotation(w, x, y, z);

          init_pose = BASIC::SE3(SO3(init_rotation.toRotationMatrix()), init_translation);

          flg_get_init_guess = true;

          LOG(INFO) << YELLOW
                  << " ---> GET Initial guess: "
                  << init_translation.transpose()
                  << " yaw: "
                  << init_rotation.toRotationMatrix()
                          .eulerAngles(0, 1, 2)
                          .transpose()
                  << RESET;
        });

  if (flg_finish_init) {
    init_pose_sub.reset();
  }
}


} // namespace END.