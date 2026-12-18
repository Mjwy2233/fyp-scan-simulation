

#ifndef SUPER_LIO_H_
#define SUPER_LIO_H_

#include <queue>
#include <deque>
#include <cstdint>
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "common/timer.h"
#include "params.h"
#include "static_imu.h"
#include "ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"
#include "ros/ROSWrapper.h"

namespace LI2Sup{

class SuperLIO{
public:
  SuperLIO(){};
  ~SuperLIO(){};

  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  virtual void init();
  virtual void process();
  void saveMap();
  void printTimeRecord();

protected:
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  virtual bool kf_init();
  virtual bool map_init();
  void Propagation_Undistort();
  // [调优批注 2026-12-06] 在 Observe() 后将本帧轨迹对齐到后验位姿并写入滑窗历史，供下一帧双雷达重叠区去畸变
  void cacheStateHistory();
  void DownSample();
  void Observe();
  virtual void UpdateMap();
  virtual void Output();
  void caceData();
  void ProcessCaceMap();

  using StateFn = void (SuperLIO::*)();
  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  StaticImuWindow init_window_;
  std::deque<LidarData> seed_frames_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  // [调优批注 2026-12-06] 滚动缓存最近 ~0.6 s 轨迹状态，解决 M20 双雷达合并帧跨度 0.10-0.20 s 导致
  // 前半段点云 (query_time <= prev_end_time) 跳过运动纠偏而产生 ±5°~10° 旋转重影的问题
  std::deque<DynamicState> state_history_;
  BASIC::SE3 pred_end_pose_;
  std::size_t cur_frame_state_begin_ = 0;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr ds_undistort_;
  BASIC::CloudPtr point_map_, world_pc_, ds_world_;
  int frame_num_ = 0;
  BASIC::SE3 sys_init_pose_;
  BASIC::SE3 last_pose_;

  std::size_t effect_knn_num_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  // [调优批注 2026-12-06] 原静态数组 effect_mask_[20000] 存在固定点数上限；改为 std::vector<uint8_t>
  // （不采用 vector<bool> 以确保 tbb::parallel_for 多线程写不同下标安全），在 Observe() 中动态扩容防越界
  std::vector<uint8_t> effect_mask_;
  std::vector<uint8_t> effect_knn_mask_;
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<BASIC::M6, BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  int pcd_index_ = -1;

  Timer time_record_;
};

} // namespace END.

#endif


