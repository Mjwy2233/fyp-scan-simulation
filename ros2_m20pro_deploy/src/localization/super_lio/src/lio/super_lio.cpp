
#include "lio/super_lio.h"

#include <algorithm>
#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>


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


void SuperLIO::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());

  if(g_save_map){
    point_map_.reset(new PointCloudType());
  }
  
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  // [调优批注 2026-12-06] 初始化动态观测掩码与历史轨迹滑窗，支持 voxel_fliter_size 调小至 0.15 m 不越界
  effect_mask_.assign(20000, 0);
  effect_knn_mask_.assign(20000, 0);
  state_history_.clear();
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  init_window_ = {};
  state_fn_ = &SuperLIO::stateWaitKFInit;

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;
}


void SuperLIO::stateWaitKFInit()
{
  if (kf_init()) {
    state_fn_ = &SuperLIO::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: KF init done" << RESET;
  }
}

void SuperLIO::stateWaitMapInit()
{
  if (map_init()) {
    kf_->init_ = true;
    state_fn_ = &SuperLIO::stateProcess;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init done" << RESET;
  }
}

void SuperLIO::process(){
  if(!data_wrapper_->sync_measure(measures_)){
    return;
  }
  (this->*state_fn_)();
}


bool SuperLIO::kf_init(){
  if (measures_.imu.empty()) return false;
  for (const auto& imu : measures_.imu) {
    if (!init_window_.add(imu.secs, imu.acc.cast<double>(), imu.gyr.cast<double>(), g_check_static_init)) {
      LOG_EVERY_N(WARNING, 10) << "[mapping] IMU motion, gap or invalid sample; hold still";
    }
  }
  if (init_window_.count < 400) return false;
  if (g_check_static_init && (init_window_.last - init_window_.first < 1.8 ||
                              !init_window_.stationary(g_gravity_norm))) {
    LOG(WARNING) << "[mapping] Rejecting gravity seed. Hold still. duration="
                 << init_window_.last - init_window_.first << " |a|=" << init_window_.acc.norm()
                 << " |w|=" << init_window_.gyro.norm()
                 << " rms(a)=" << std::sqrt(init_window_.acc_m2 / init_window_.count)
                 << " rms(w)=" << std::sqrt(init_window_.gyro_m2 / init_window_.count);
    init_window_ = {};
    return false;
  }
  const V3 mean_gyro = init_window_.gyro.cast<scalar>();
  const V3 mean_acce = init_window_.acc.cast<scalar>();
  if (mean_acce.norm() < 1e-6) {
    init_window_ = {};
    return false;
  }
  LOG(INFO) << "[mapping] Gravity seed n=" << init_window_.count
            << " acc=" << mean_acce.transpose() << " gyro=" << mean_gyro.transpose();

  V3 gravity = - mean_acce * g_gravity_norm / mean_acce.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix(); 

  // init_rot represents the IMU orientation after gravity alignment (level orientation).
  // Perform LiDAR leveling correction, then transform the orientation into the robot frame.
  M3 rot = g_lidar_robo_yaw * R_yaw_inv * init_rot;  

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  float imu_scale = g_gravity_norm / mean_acce.norm();
  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  state.p = g_odom_robo.t_;        // By default, the robot frame is used as the reference origin.
  state.timestamp = measures_.imu.back().secs;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool SuperLIO::map_init(){
  // These first four scans are inserted at a fixed transform, so they must
  // also be stationary. Never seed a new run with points from a rejected one.
  if (g_check_static_init) {
    StaticImuWindow scan;
    bool valid = !measures_.imu.empty();
    for (const auto& imu : measures_.imu)
      valid &= scan.add(imu.secs, imu.acc.cast<double>(), imu.gyr.cast<double>(), true);
    if (!valid || scan.first <= init_window_.last || scan.first - init_window_.last > 0.05 ||
        !scan.stationary(g_gravity_norm) || (scan.acc - init_window_.acc).norm() > 0.25) {
      LOG(WARNING) << "[mapping] Motion or IMU gap during map seed; restarting. Hold still";
      frame_num_ = 0;
      ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
      init_window_ = {};
      state_fn_ = &SuperLIO::stateWaitKFInit;
      return false;
    }
    init_window_.last = scan.last;
    // Seed the first midpoint integration with a real sample.
    kf_->SetLastObsTime(measures_.lidar.end_time);
    kf_->Predict(measures_.imu.back());
  }
  frame_num_++;

  std::size_t ptsize = measures_.lidar.pc->size();
  points_world_v3_.resize(ptsize);

  const SE3 transform = sys_init_pose_ * g_lidar_imu;

  tbb::parallel_for(
    tbb::blocked_range<size_t>(0, ptsize),
    [&](const tbb::blocked_range<size_t>& r) {
      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
        auto& point_pcl = measures_.lidar.pc->points[idx];
        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
        points_world_v3_[idx] = transform * point_body;
      }
    }
  );

  ivox_->insert(points_world_v3_);
  kf_->SetLastObsTime(measures_.lidar.end_time);

  // 20 Hz for 1.0 seconds. Integral coverage area > 70%
  if(frame_num_ > 3){
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void SuperLIO::stateProcess(){
  frame_num_++;
  if(g_time_eva){
    time_record_.Evaluate([this](){Propagation_Undistort();}, "[Undistort]");
    time_record_.Evaluate([this]() { DownSample(); }, "[DownSample]");
    time_record_.Evaluate([this]() { Observe(); }, "[Observe]");
    // [调优批注 2026-12-06] 每次 IESKF 更新后同步缓存后验对齐轨迹，供下一帧双雷达重叠区插值去畸变
    cacheStateHistory();
    time_record_.Evaluate([this]() { UpdateMap(); }, "[UpdateMap]");
  }else{
    Propagation_Undistort();
    DownSample();
    Observe();
    // [调优批注 2026-12-06] 每次 IESKF 更新后同步缓存后验对齐轨迹，供下一帧双雷达重叠区插值去畸变
    cacheStateHistory();
    UpdateMap();
  }
  Output();
  caceData();
}


void SuperLIO::caceData(){
  if(!g_save_map) return;
  auto state = kf_->GetNavState();
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  if(g_if_filter){
    pcl::transformPointCloud(*ds_undistort_, *world_pc_, transformation);
  }else{
    pcl::transformPointCloud(*scan_undistort_full_, *world_pc_, transformation);
  }

  static int scan_wait_num = 0;
  if(!world_pc_->empty()){
    *point_map_ += *world_pc_;
    scan_wait_num++;
  }

  if(g_pcd_save_interval < 0) {
    scan_wait_num = 0;
    return;
  }

  static bool rm_PCD_dir = false;
  if(!rm_PCD_dir){
    rm_PCD_dir = true;
    std::error_code ec;
    std::filesystem::remove_all(g_save_map_dir + "/PCD", ec);
    std::filesystem::create_directories(g_save_map_dir + "/PCD", ec);
  }

  if (point_map_->size() > 0 && scan_wait_num >= g_pcd_save_interval) {
    pcd_index_++;
    std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                               std::string(".pcd"));
    LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
    pcl::io::savePCDFileBinary(map_name, *point_map_);
    point_map_->clear();
    scan_wait_num = 0;
  }
}


void SuperLIO::ProcessCaceMap(){
  namespace fs = std::filesystem;

  std::string pcd_folder = g_save_map_dir + "/PCD";
  std::string output_map_name = g_save_map_dir + "/" + g_map_name;

  LOG(INFO) << YELLOW << " ---> Merging PCD fragments in: " << pcd_folder << RESET;

  PointCloudType::Ptr merged_map(new PointCloudType());

  int count = 0;
  for (const auto& entry : fs::directory_iterator(pcd_folder)) {
    if (entry.path().extension() == ".pcd" &&
      entry.path().filename().string().find("scans_") != std::string::npos) {
      PointCloudType::Ptr tmp_cloud(new PointCloudType());
      if (pcl::io::loadPCDFile<PointType>(entry.path().string(), *tmp_cloud) == 0) {
        *merged_map += *tmp_cloud;
        count++;
        // LOG(INFO) << GREEN << " ---> Merged: " << entry.path().filename().string() 
        //           << "   size: " << tmp_cloud->size() << RESET;
      } else {
        LOG(WARNING) << RED << " ---> Failed to load: " << entry.path().string() << RESET;
      }
    }
  }

  LOG(INFO) << YELLOW << " ---> Total merged fragments: " << count << RESET;

  PointCloudType filtered_map;

  if(g_if_filter){
    LOG(INFO) << YELLOW << " ---> Downsampling merged map before final save..." << RESET;
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    
    voxel_filter.setInputCloud(merged_map);
    voxel_filter.filter(filtered_map);
  }else{
    LOG(INFO) << YELLOW << " ---> Not Downsampling merged map before final save..." << RESET;
    filtered_map = *merged_map;
  }
  
  if (filtered_map.size() > 0) {
    filtered_map.width = filtered_map.size();
    filtered_map.height = 1;
    filtered_map.is_dense = false;
  }

  pcl::io::savePCDFileBinary(output_map_name, filtered_map);

  LOG(INFO) << GREEN << " ---> Final map saved to: " << output_map_name << RESET;
  LOG(INFO) << GREEN << " ---> Final map size: " << filtered_map.size() << RESET;
}


void SuperLIO::saveMap(){
  if(!g_save_map) return;
  std::error_code dir_ec;
  std::filesystem::create_directories(g_save_map_dir, dir_ec);
  if(g_pcd_save_interval > 0){
    std::filesystem::create_directories(g_save_map_dir + "/PCD", dir_ec);
    LOG(INFO) << YELLOW << " ---> Saving last cace ... " << RESET;
    if (point_map_->size() > 0) {
      pcd_index_++;
      std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                                 std::string(".pcd"));
      LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
      pcl::io::savePCDFileBinary(map_name, *point_map_);
      point_map_->clear();
    }
    LOG(INFO) << GREEN << " ---> Save last cace success. " << RESET;
    LOG(INFO) << YELLOW << " ---> Process cace map ... " << RESET;
    ProcessCaceMap();
    LOG(INFO) << GREEN << " ---> Process cace map success. " << RESET;
    return;
  }

  LOG(INFO) << YELLOW << " ---> Saving map..... " << RESET;
  if(!point_map_->empty()){
    std::string map_name = g_save_map_dir + "/" + g_map_name;
    LOG(INFO) << YELLOW << " ---> Save map to: " << map_name << RESET;
    pcl::VoxelGrid<PointType> voxel_fliter;
    PointCloudType latst_map;
    voxel_fliter.setInputCloud(point_map_);
    voxel_fliter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    voxel_fliter.filter(latst_map);
    if(latst_map.size() > 0){
      latst_map.width = latst_map.size();
      latst_map.height = 1;
      latst_map.is_dense = false;
    }
    pcl::io::savePCDFileBinary(map_name, latst_map);
    LOG(INFO) << GREEN << " ---> Save map success. File: " << map_name << RESET;
    LOG(INFO) << GREEN << " ---> Map size: " << latst_map.size() << RESET;
  }
}


inline double get_cpu_time_seconds() {
  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  return usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6 +
         usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6;
}


void SuperLIO::cacheStateHistory() {
  // [调优批注 2026-12-06] 在 IESKF Observe() 完成后，用帧末后验与先验的刚性修正量 (T_post * T_pred^-1)
  // 对齐本帧前向传播轨迹并写入滑动历史队列 state_history_（保留 0.6 s）。当下一帧 M20 双雷达合并点云
  // 存在帧间时间重叠 (curr_start_time < prev_end_time) 时，可无跳变地拼接出完整覆盖 [start_time, end_time]
  // 的连续运动轨迹，根治前半段点云跳过纠偏导致的 ±5°~10° 旋转重影。
  if (propagate_states_.empty() || cur_frame_state_begin_ >= propagate_states_.size()) {
    return;
  }

  const SE3 T_post = kf_->GetSE3();
  const M3 R_corr = T_post.R_ * pred_end_pose_.R_.transpose();
  const V3 t_corr = T_post.t_ - R_corr * pred_end_pose_.t_;

  for (auto& s : state_history_) {
    s.R = R_corr * s.R;
    s.p = R_corr * s.p + t_corr;
    s.v = R_corr * s.v;
    s.a = R_corr * s.a;
  }

  for (std::size_t i = cur_frame_state_begin_; i < propagate_states_.size(); ++i) {
    DynamicState aligned = propagate_states_[i];
    if (aligned.time <= 0.0) continue;
    aligned.R = R_corr * aligned.R;
    aligned.p = R_corr * aligned.p + t_corr;
    aligned.v = R_corr * aligned.v;
    aligned.a = R_corr * aligned.a;
    if (state_history_.empty() || aligned.time > state_history_.back().time) {
      state_history_.push_back(aligned);
    }
  }

  constexpr double kHistoryWindowSec = 0.6;
  if (!state_history_.empty()) {
    const double latest_t = state_history_.back().time;
    while (state_history_.size() > 2 &&
           (latest_t - state_history_.front().time) > kHistoryWindowSec) {
      state_history_.pop_front();
    }
  }
}


void SuperLIO::Propagation_Undistort(){
  const double start_time = measures_.lidar.start_time;
  const DynamicState init_state = kf_->GetDynamicState();

  propagate_states_.clear();
  // [调优批注 2026-12-06] 拼接上一帧留存的历史轨迹尾部，覆盖 [start_time - 0.02, init_state.time)，
  // 解决双雷达合并帧时间跨度 0.10-0.20 s > 帧周期 0.10 s 造成的重叠区无 IMU 姿态可查问题。
  if (init_state.time > 0.0) {
    for (const auto& hist : state_history_) {
      if (hist.time >= start_time - 0.02 && hist.time < init_state.time) {
        if (propagate_states_.empty() || hist.time > propagate_states_.back().time) {
          propagate_states_.emplace_back(hist);
        }
      }
    }
  }

  cur_frame_state_begin_ = propagate_states_.size();
  if (init_state.time > 0.0 &&
      (propagate_states_.empty() || init_state.time > propagate_states_.back().time)) {
    propagate_states_.emplace_back(init_state);
  }

  kf_->SetObsTime(measures_.lidar.end_time);
  for (auto &imu : measures_.imu) {
    if (kf_->Predict(imu)) {
      const DynamicState ds = kf_->GetDynamicState();
      // [调优批注 2026-12-06] 仅推入严格递增的有效时间戳状态，确保后续二分查找无重复时间区间
      if (ds.time > 0.0 &&
          (propagate_states_.empty() || ds.time > propagate_states_.back().time)) {
        propagate_states_.emplace_back(ds);
      }
    }
  }

  static const M3 TLI_R = g_lidar_imu.R_;
  static const V3 TLI_t = g_lidar_imu.t_;
  const SE3 T_end = kf_->GetSE3();
  pred_end_pose_ = T_end;
  const M3  R_inv = T_end.R_.transpose();
  const V3  T_end_t = T_end.t_;
  auto& raw_pc = measures_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  tbb::parallel_for(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    M3 R_h, R_t; V3 p_h, v_h, acc_t, w_t;
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {  
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      double query_time = start_time + pt.offset_time;
      if (propagate_states_.size() < 2 || query_time >= propagate_states_.back().time) {
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = TLI_R * raw + TLI_t;
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      if (query_time <= propagate_states_.front().time) {
        // [调优批注 2026-12-06] 原逻辑遇到 query_time <= front.time 会直接跳过纠偏当作帧末点投影，
        // 导致最老点误差最大化；改为钳位到最早可用姿态 front 变换至帧末（首帧兜底，正常帧已由滑窗覆盖）。
        const auto& front = propagate_states_.front();
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = R_inv * (front.R * (TLI_R * raw + TLI_t) + (front.p - T_end_t));
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      // [调优批注 2026-12-06] 改用 O(log N) 二分查找替代原 O(N) 线性遍历，弥补滑窗变长开销并提升 RK3588 速度
      auto match_iter_n = std::lower_bound(
          propagate_states_.begin() + 1,
          propagate_states_.end(),
          query_time,
          [](const DynamicState& st, double t) { return st.time < t; });
      if (match_iter_n == propagate_states_.end()) {
        match_iter_n = std::prev(propagate_states_.end());
      }
      auto match_iter = std::prev(match_iter_n);
      double dt = match_iter_n->time - match_iter->time;
      if (dt < 1e-9) {
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = TLI_R * raw + TLI_t;
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      double tau = query_time - match_iter->time;
      double s   = tau / dt;
      R_h = match_iter->R;
      R_t = match_iter_n->R;
      p_h = match_iter->p;
      v_h = match_iter->v;
      acc_t = match_iter_n->a;
      w_t = match_iter_n->w;
      M3 R_i = Quat(R_h).slerp(s, Quat(R_t)).toRotationMatrix();
      V3 p_i = p_h + v_h * tau + 0.5 * acc_t * tau * tau;
      V3 t_ei = p_i - T_end_t;
      V3 raw(pt.x, pt.y, pt.z);
      V3 eigen_point = R_inv * (R_i * (TLI_R * raw + TLI_t) + t_ei);
      pt_full.x = eigen_point[0];
      pt_full.y = eigen_point[1];
      pt_full.z = eigen_point[2];
    }
  });
}


void SuperLIO::DownSample(){
  voxel_grid_fliter_.setInputCloud(scan_undistort_full_);
  voxel_grid_fliter_.filter(ds_undistort_);
}


struct ThreadACC{
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void SuperLIO::Observe(){
  size_t ptsize = ds_undistort_->size();
  // [调优批注 2026-12-06] 当 voxel_fliter_size 降至 0.15 m 后，开阔区域单帧点数可能超过 20,000；
  // 动态扩容观测缓存与掩码数组，彻底消除原静态数组越界崩溃风险。
  if (ptsize > abcd_vec_.size()) {
    const size_t new_cap = std::max(ptsize, abcd_vec_.size() * 2);
    abcd_vec_.resize(new_cap);
    effect_knn_idxs_.resize(new_cap);
    effect_mask_.resize(new_cap, 0);
    effect_knn_mask_.resize(new_cap, 0);
  }
  
  static std::vector<float> _lengths;
  points_body_v3_.resize(ptsize);
  _lengths.resize(ptsize);

  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    _lengths[i] = points_body_v3_[i].norm();
  }

  ivox_->reset_max_group();
  int iter_num = 0;

  kf_->UpdateObserve([&, this](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    const SE3 pose = kf_state.pose;
    const bool need_converge = kf_state.need_converge;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();

    tbb::enumerable_thread_specific<ThreadACC> tls_acc;

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& r) {
        KNNHeapType top_K;
        auto& local_acc = tls_acc.local();
        for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          if(!need_converge){
            top_K.reset();
            ivox_->getTopK(point_world, top_K);
            if(top_K.count < 4){
              effect_mask_[idx] = false;
              effect_knn_mask_[idx] = false;
              continue;
            }
            effect_knn_mask_[idx] = true;
            effect_mask_[idx] = calc_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);
          }

          if(!effect_mask_[idx]) continue;

          auto& abcd = abcd_vec_[idx];
          scalar error;
          effect_mask_[idx] = compute_error(abcd, point_world, _lengths[idx], error);
          if(!effect_mask_[idx]) continue;
          
          {
            V3d normvec(abcd[0], abcd[1], abcd[2]);
            V3d nb = R_transpose * normvec;
            V3d point_body_d = point_body.cast<double>();
            V6d J;
            J.head<3>() = point_body_d.cross(nb);
            J.tail<3>() = normvec;
      
            local_acc.HTVH += J * 1000 * J.transpose();
            local_acc.HTVr -= J * 1000 * error;
          }
        }
    });

    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
    }
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    if(need_converge) return;

    int _effect_knn_num = 0;
    for(size_t i = 0; i < effect_knn_num_; ++i){
      int idx = effect_knn_idxs_[i];
      if(!effect_knn_mask_[idx]) continue;
      effect_knn_idxs_[_effect_knn_num] = idx;
      _effect_knn_num++;
    }

    // LOG(INFO) << "effect_knn_num_: " << effect_knn_num_ << ", _effect_knn_num: " << _effect_knn_num;
    effect_knn_num_ = _effect_knn_num;

    iter_num++;
  });

  frame_num_++;
}


void SuperLIO::UpdateMap() {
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


void SuperLIO::Output(){
  auto state = kf_->GetNavState();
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

void SuperLIO::printTimeRecord(){
  if(!g_time_eva) return;
  time_record_.PrintAll();
}

} // namespace END.