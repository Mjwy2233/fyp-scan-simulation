

#ifndef SUPER_LIO_RELOCATION_H_
#define SUPER_LIO_RELOCATION_H_


#include "super_lio.h"


namespace LI2Sup{

class SuperLIOReLoc : public SuperLIO {
public:
  SuperLIOReLoc(){
    BASIC::V3 init_t = BASIC::V3(g_init_px, g_init_py, g_init_pz);
    Eigen::Matrix3d init_R = (Eigen::AngleAxisd(g_init_yaw / 180 * M_PI, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(g_init_pitch /180 * M_PI, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(g_init_roll / 180 * M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
                
    BASIC::M3 init_R2 = init_R.cast<BASIC::scalar>();             
      
    re_init_pose_ = BASIC::SE3(BASIC::SO3(init_R2), init_t);
  };
  ~SuperLIOReLoc(){};

  void init() override;
  void process() override;

private:
  bool kf_init() override;
  bool map_init() override;
  void UpdateMap() override;
  void Output() override;

private:
  BASIC::CloudPtr init_obs_data_;
  BASIC::CloudPtr target_map_ds_;
  bool pcd_loaded_ = false;
  int init_imu_count_ = 0;
  int init_frame_count_ = 0;
  BASIC::V3 init_mean_gyro_ = BASIC::V3::Zero();
  BASIC::V3 init_mean_acce_ = BASIC::V3::Zero();
  bool flg_get_init_guess_ = false;
  BASIC::SE3 re_init_pose_;
  bool fire_hold_latched_ = false;
  BASIC::V3 fire_hold_anchor_p_ = BASIC::V3::Zero();
  BASIC::V3 fire_hold_anchor_ba_ = BASIC::V3::Zero();
  // IMU 静止零速更新 (ZUPT)：在长直隧道等纵向退化场景中，静止时锁住位置并清零速度，杜绝静止飘移
  int zupt_still_frames_ = 0;
  bool zupt_latched_ = false;
  BASIC::V3 zupt_anchor_p_ = BASIC::V3::Zero();
  BASIC::V3 zupt_anchor_ba_ = BASIC::V3::Zero();
};

} // namespace END.

#endif


