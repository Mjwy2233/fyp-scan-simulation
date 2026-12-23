
#include "lio/super_lio_reloc.h"

#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>

#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/kdtree/kdtree_flann.h>


using namespace BASIC;

namespace LI2Sup{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void SuperLIOReLoc::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());
  point_map_.reset(new PointCloudType());
  target_map_ds_.reset(new PointCloudType());
  init_obs_data_.reset(new PointCloudType());
  
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  // [调优批注 2026-12-06] 与基类 SuperLIO::init() 同步初始化动态观测掩码及滑窗历史轨迹，防越界并支持重定位重叠帧去畸变
  effect_mask_.assign(20000, 0);
  effect_knn_mask_.assign(20000, 0);
  state_history_.clear();
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;

  auto start_time = std::chrono::high_resolution_clock::now();
  SuperLIOReLoc::map_init();
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
  LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init success. Time: " << duration.count() << " ms." << RESET;

  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
}


bool SuperLIOReLoc::map_init(){
  if(pcd_loaded_) return true;

  std::string map_name = g_save_map_dir + "/" + g_map_name;
  if(pcl::io::loadPCDFile<PointType>(map_name, *point_map_) == -1){
    LOG(ERROR) << RED << " ---> Load map failed. File: " << map_name << RESET;
    return false;
  }

  std::vector<int> useless_indices;
  pcl::removeNaNFromPointCloud(*point_map_, *point_map_, useless_indices);

  VV3 point_map_v3;
  point_map_v3.reserve(point_map_->size());
  for(const auto& point: *point_map_){
    V3 pt(point.x, point.y, point.z);
    point_map_v3.push_back(pt);
  }

  ivox_->insert(point_map_v3);

  // Pre-downsample prior map once for fast (<1.5s) NDT+ICP relocalization on RK3588
  pcl::VoxelGrid<PointType> map_vg;
  map_vg.setLeafSize(0.35f, 0.35f, 0.35f);
  map_vg.setInputCloud(point_map_);
  map_vg.filter(*target_map_ds_);
  if (target_map_ds_->empty()) {
    *target_map_ds_ = *point_map_;
  }

  LOG(INFO) << GREEN << " ---> Load map success. File: " << map_name << RESET;
  LOG(INFO) << GREEN << " ---> Map size: " << point_map_->size()
            << " (ICP ds target: " << target_map_ds_->size() << ")" << RESET;
  ivox_->printInfo();

  pcd_loaded_ = true;

  data_wrapper_->set_global_map(point_map_);
  data_wrapper_->set_initial_data(re_init_pose_, flg_get_init_guess_, false);
  return true;
}


void SuperLIOReLoc::process() {
  if (flg_get_init_guess_ && kf_->init_) {
    LOG(INFO) << YELLOW
              << " ---> [SuperLIO-ReLoc]: Received /initialpose, re-triggering relocalization..."
              << RESET;
    kf_->init_ = false;
    state_history_.clear();
    data_wrapper_->clear();
    init_imu_count_ = 0;
    init_frame_count_ = 0;
    init_obs_data_->clear();
    init_mean_gyro_ = V3::Zero();
    init_mean_acce_ = V3::Zero();
    fire_hold_latched_ = false;
    zupt_still_frames_ = 0;
    zupt_latched_ = false;
    state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
    return;
  }
  SuperLIO::process();
}


bool SuperLIOReLoc::kf_init(){
  const int need_init_frames = 8;

  /// get init guess from ROS topic.
  if(flg_get_init_guess_){
    init_imu_count_ = 0;
    init_frame_count_ = 0;
    init_obs_data_->clear();
    init_mean_gyro_ = V3::Zero();
    init_mean_acce_ = V3::Zero();
    flg_get_init_guess_ = false;
    return false;
  }

  CloudPtr point_cloud_pcl = CloudPtr(new PointCloudType());
  point_cloud_pcl->reserve(measures_.lidar.pc->size());
  for(std::size_t i = 0; i < measures_.lidar.pc->size(); i++){
    auto p = measures_.lidar.pc->points[i];
    PointType point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point_cloud_pcl->points.push_back(point);
  }

  if(init_frame_count_ < need_init_frames){
    *init_obs_data_ += *point_cloud_pcl;
  }
  init_frame_count_++;

  for(auto& imu: measures_.imu){
    init_imu_count_++;
    init_mean_gyro_ += (imu.gyr - init_mean_gyro_) / init_imu_count_;
    init_mean_acce_ += (imu.acc - init_mean_acce_) / init_imu_count_;
  }

  if(init_imu_count_ < 20){
    return false;
  }

  if(init_frame_count_ < need_init_frames){
    return false;
  }

  auto t_icp_start = std::chrono::steady_clock::now();

  V3 gravity = - init_mean_acce_ * g_gravity_norm / init_mean_acce_.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix();
  M3 rot = R_yaw_inv * init_rot;

  M3 init_guess_R_ = re_init_pose_.R_ * rot;
  V3 init_guess_t_ = re_init_pose_.t_;
  M4 init_guess_T = M4::Identity();
  init_guess_T.block<3, 3>(0, 0) = init_guess_R_;
  init_guess_T.block<3, 1>(0, 3) = init_guess_t_;

  pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_src_raw(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::transformPointCloud(*init_obs_data_, *tmp_src_raw, g_lidar_imu.matrix().cast<float>());

  pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_src(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::VoxelGrid<PointType> src_vg;
  src_vg.setLeafSize(0.30f, 0.30f, 0.30f);
  src_vg.setInputCloud(tmp_src_raw);
  src_vg.filter(*tmp_src);
  if (tmp_src->size() < 50) {
    tmp_src = tmp_src_raw;
  }

  CloudPtr target_cloud = (target_map_ds_ && !target_map_ds_->empty()) ? target_map_ds_ : point_map_;
  LOG(INFO) << YELLOW << " ---> INIT start... obs_ds: " << tmp_src->size()
            << " (raw: " << init_obs_data_->size() << ") target_ds: " << target_cloud->size() << RESET;

  pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
  ndt.setTransformationEpsilon(1e-3);
  ndt.setEuclideanFitnessEpsilon(1e-3);
  ndt.setMaximumIterations(25);
  ndt.setResolution(1.0);
  ndt.setInputTarget(target_cloud);

  pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
  icp.setMaxCorrespondenceDistance(2.5);
  icp.setMaximumIterations(35);
  icp.setTransformationEpsilon(1e-4);
  icp.setEuclideanFitnessEpsilon(1e-4);
  icp.setRANSACIterations(0);
  icp.setInputTarget(target_cloud);

  ndt.setInputSource(tmp_src);
  icp.setInputSource(tmp_src);

  pcl::PointCloud<pcl::PointXYZI>::Ptr unused_result(new pcl::PointCloud<pcl::PointXYZI>());
  ndt.align(*unused_result, init_guess_T.matrix().cast<float>());
  icp.align(*unused_result, ndt.getFinalTransformation());

  auto icp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t_icp_start).count();

  M4 icp_T = icp.getFinalTransformation().cast<scalar>();
  M3 R_icp = icp_T.block<3, 3>(0, 0);
  M3 R_delta = R_icp * rot.transpose();
  const double tilt_cos = static_cast<double>(R_delta(2, 2));

  // Verify geometric inlier ratio within 0.50 m and truncated fitness within 0.80 m:
  // resists 10-20% dynamic bystanders/spotters while strictly rejecting rotated hallway false minima
  double inlier_ratio = 0.0;
  auto target_tree = icp.getSearchMethodTarget();
  if (target_tree && unused_result && !unused_result->empty()) {
    std::vector<int> nn_idx(1);
    std::vector<float> nn_sq_dist(1);
    size_t inliers = 0;
    for (const auto& pt : unused_result->points) {
      if (target_tree->nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= 0.25f) {
        ++inliers;
      }
    }
    inlier_ratio = static_cast<double>(inliers) / static_cast<double>(unused_result->size());
  }

  const double fitness_08 = icp.getFitnessScore(0.8);
  if (icp.hasConverged() == false || fitness_08 > 0.14 || tilt_cos < 0.94 || inlier_ratio < 0.58)
  {
    init_imu_count_ = 0;
    init_frame_count_ = 0;
    init_obs_data_->clear();
    init_mean_gyro_ = V3::Zero();
    init_mean_acce_ = V3::Zero();
    data_wrapper_->clear();
    LOG(INFO) << RED << " ---> Global ICP Converged Fail! FitnessScore(0.8m): " << fitness_08
              << " inlier_ratio(0.5m): " << inlier_ratio << " tilt_cos: " << tilt_cos
              << " time: " << icp_ms << " ms" << RESET;
    return false;
  } else{
    // Preserve IMU gravity alignment (roll/pitch) while adopting ICP yaw + translation
    const scalar icp_yaw = std::atan2(R_delta(1, 0), R_delta(0, 0));
    const M3 R_leveled = Eigen::AngleAxis<scalar>(icp_yaw, V3::UnitZ()).toRotationMatrix() * rot;
    init_guess_T = M4::Identity();
    init_guess_T.block<3, 3>(0, 0) = R_leveled;
    init_guess_T.block<3, 1>(0, 3) = icp_T.block<3, 1>(0, 3);
    LOG(INFO) << GREEN << " ---> Global ICP Converged Succeed! FitnessScore(0.8m): " << fitness_08
              << " inlier_ratio(0.5m): " << inlier_ratio << " tilt_cos: " << tilt_cos
              << " time: " << icp_ms << " ms" << RESET;
  }

  LOG(INFO) << GREEN << "\n" << init_guess_T << RESET;

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  float imu_scale = g_gravity_norm / init_mean_acce_.norm();
  kf_->SetInitialConditions(options, init_mean_gyro_, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  /// The horizontal initial state of the imu in the robot coordinate system.
  state.R = SO3(init_guess_T.block<3, 3>(0, 0));
  state.p = init_guess_T.block<3, 1>(0, 3);
  state.v = V3::Zero();
  state.timestamp = -1.0;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();

  // Flush stale LiDAR/IMU buffers accumulated during ICP to prevent dt jump explosion,
  // and keep target_map_ds_ + /initialpose subscription alive for on-demand re-relocalization.
  init_imu_count_ = 0;
  init_frame_count_ = 0;
  init_obs_data_->clear();
  init_mean_gyro_ = V3::Zero();
  init_mean_acce_ = V3::Zero();
  state_history_.clear();
  data_wrapper_->clear();

  return true;
}


void SuperLIOReLoc::UpdateMap() {
  if(!g_update_map) return;
  
  static int __update_delay = 100;
  if(__update_delay > 0){
    __update_delay--;
    std::cout << "Update map Delay: " << 100 - __update_delay << " %" << std::endl;
    return;
  }

  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void SuperLIOReLoc::Output() {
  // 1) IMU 静止零速更新 (ZUPT)：在长直隧道等纵向退化场景下，只要机器人物理静止，
  //    绝不允许未受约束的加计零偏把速度积飞（例如静止时 vy 飙到 2.5m/s 漂走 25m）！
  const bool fire_hold = data_wrapper_ && data_wrapper_->is_fire_hold();
  auto sys_s = kf_->GetSysState();
  bool imu_stationary = false;
  if (measures_.imu.size() >= 4) {
    V3 acc_mean = V3::Zero();
    float max_gyro = 0.0f;
    for (const auto& m : measures_.imu) {
      acc_mean += m.acc;
      const float wn = (m.gyr - sys_s.bg).norm();
      if (wn > max_gyro) max_gyro = wn;
    }
    acc_mean /= static_cast<float>(measures_.imu.size());
    float acc_var_sum = 0.0f;
    for (const auto& m : measures_.imu) {
      acc_var_sum += (m.acc - acc_mean).squaredNorm();
    }
    const float acc_std = std::sqrt(acc_var_sum / static_cast<float>(measures_.imu.size()));
    imu_stationary = (max_gyro < 0.055f && acc_std < 0.14f);
  }
  if (imu_stationary) {
    if (zupt_still_frames_ < 1000) ++zupt_still_frames_;
  } else {
    if (zupt_latched_) {
      zupt_latched_ = false;
    }
    zupt_still_frames_ = 0;
  }

  // 2) 狭长隧道侧身灭火防退化锚定：/m20/fire_hold=true（原地驻停/侧身对准喷射期间）
  //    锚定 XYZ 位置、清零/强阻尼线速度并冻结加计零偏 ba，同时保持 R（航向/姿态）自由追踪；
  //    退出 fire_hold 瞬间同步清零速度并无缝交接给 ZUPT，绝不出现“解除火警瞬间飞走”！
  if (fire_hold && !fire_hold_latched_) {
    if (sys_s.p.allFinite() && sys_s.v.allFinite() && sys_s.v.norm() < 3.5f) {
      fire_hold_anchor_p_ = sys_s.p;
      fire_hold_anchor_ba_ = sys_s.ba;
      fire_hold_latched_ = true;
      LOG(INFO) << YELLOW << " ---> [SuperLIO-FireHold] Anchored standoff p=("
                << sys_s.p.transpose() << "), freezing ba during stationary/sideways extinguishing."
                << RESET;
    }
  } else if (!fire_hold && fire_hold_latched_) {
    fire_hold_latched_ = false;
    // 解除瞬间强清速度并同步给 ZUPT 锚点，防止未受约束隧道轴向立刻起飞
    if (sys_s.p.allFinite()) {
      sys_s.v = V3::Zero();
      sys_s.ba = fire_hold_anchor_ba_;
      kf_->SetX(sys_s);
      zupt_anchor_p_ = sys_s.p;
      zupt_anchor_ba_ = sys_s.ba;
      zupt_latched_ = imu_stationary;
      zupt_still_frames_ = imu_stationary ? 3 : 0;
    }
    LOG(INFO) << GREEN << " ---> [SuperLIO-FireHold] Anchor released (v zeroed); resuming normal 6-DOF SLAM."
              << RESET;
  }

  if (fire_hold && fire_hold_latched_) {
    auto s = kf_->GetSysState();
    if (!s.p.allFinite() || !s.v.allFinite()) {
      s.p = fire_hold_anchor_p_;
      s.v = V3::Zero();
    } else {
      const float dx = s.p.x() - fire_hold_anchor_p_.x();
      const float dy = s.p.y() - fire_hold_anchor_p_.y();
      const float r_xy = std::hypot(dx, dy);
      constexpr float kMaxHoldXY = 0.20f;
      if (r_xy > kMaxHoldXY) {
        const float sc = kMaxHoldXY / r_xy;
        s.p.x() = fire_hold_anchor_p_.x() + dx * sc;
        s.p.y() = fire_hold_anchor_p_.y() + dy * sc;
      }
      const float dz = s.p.z() - fire_hold_anchor_p_.z();
      constexpr float kMaxHoldZ = 0.08f;
      if (std::abs(dz) > kMaxHoldZ) {
        s.p.z() = fire_hold_anchor_p_.z() + (dz > 0.0f ? kMaxHoldZ : -kMaxHoldZ);
      }
      s.v *= 0.10f;
      const float vn = s.v.norm();
      if (vn > 0.15f) {
        s.v *= (0.15f / vn);
      }
    }
    s.ba = fire_hold_anchor_ba_;
    kf_->SetX(s);
  } else if (zupt_still_frames_ >= 3) {
    auto s = kf_->GetSysState();
    if (!zupt_latched_) {
      if (s.p.allFinite() && s.ba.allFinite()) {
        zupt_anchor_p_ = s.p;
        zupt_anchor_ba_ = s.ba;
        zupt_latched_ = true;
      }
    }
    if (zupt_latched_) {
      s.p = zupt_anchor_p_;
      s.v = V3::Zero();
      s.ba = zupt_anchor_ba_;
      kf_->SetX(s);
    }
  } else {
    // 正常行走防退化超速护栏（M20 实机限速 0.80 m/s，阻断退化走廊加计零偏积分失控）
    auto s = kf_->GetSysState();
    if (s.v.allFinite()) {
      const float vn = s.v.norm();
      constexpr float kMaxPhysVel = 2.2f;
      if (vn > kMaxPhysVel) {
        s.v *= (kMaxPhysVel / vn);
        kf_->SetX(s);
      }
    }
  }

  auto state = kf_->GetNavState();
  const bool diverged =
      !state.p.allFinite() ||
      !state.v.allFinite() ||
      state.v.norm() > 8.0f ||
      state.p.lpNorm<Eigen::Infinity>() > 300.0f;
  if (diverged) {
    LOG(ERROR) << RED
               << " ---> [SuperLIO-ReLoc] ESKF diverged (p=" << state.p.transpose()
               << ", |v|=" << state.v.norm()
               << " m/s); halting /lio/odom publication & resetting to wait for /initialpose."
               << RESET;
    kf_->init_ = false;
    fire_hold_latched_ = false;
    zupt_still_frames_ = 0;
    zupt_latched_ = false;
    state_history_.clear();
    data_wrapper_->clear();
    init_imu_count_ = 0;
    init_frame_count_ = 0;
    init_obs_data_->clear();
    init_mean_gyro_ = V3::Zero();
    init_mean_acce_ = V3::Zero();
    state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
    return;
  }
  data_wrapper_->pub_odom(state);  

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }

}



} // namespace END.