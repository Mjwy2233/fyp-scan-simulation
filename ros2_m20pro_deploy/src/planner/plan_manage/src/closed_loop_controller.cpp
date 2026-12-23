#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include "bspline_opt/uniform_bspline.h"

namespace scan_planner
{
class ClosedLoopController : public rclcpp::Node
{
public:
  ClosedLoopController() : Node("closed_loop_controller")
  {
    m20_tracking_ = declare_parameter<bool>("m20_tracking", false);
    fast_ascent_ = m20_tracking_ && declare_parameter<double>("stair_up_vx", 0.0) > .30;
    if (m20_tracking_) {
      hold_sub_ = create_subscription<std_msgs::msg::Bool>(
          "/m20/execution_hold", 1, [this](const std_msgs::msg::Bool::ConstSharedPtr msg) {
            bridge_hold_ = msg->data;
          });
      auto rev_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
      reverse_return_sub_ = create_subscription<std_msgs::msg::Bool>(
          "/m20/reverse_return", rev_qos, [this](const std_msgs::msg::Bool::ConstSharedPtr msg) {
            if (reverse_return_mode_ != msg->data) {
              reverse_return_mode_ = msg->data;
              reverse_driving_ = reverse_return_mode_;
              aligning_ = false;
              RCLCPP_INFO(get_logger(), "Reverse-return (rear-as-front) mode = %s",
                          reverse_return_mode_ ? "ON" : "OFF");
            }
          });
    }
    time_forward_ = declare_parameter<double>("time_forward", 0.8);
    heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
    kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
    kd_yaw_ = declare_parameter<double>("kd_yaw", 0.0);
    turn_boost_gain_ = declare_parameter<double>("turn_boost_gain", 1.0);
    cross_track_recovery_ = declare_parameter<double>("cross_track_recovery", 0.90);
    max_cross_track_yaw_ = declare_parameter<double>("max_cross_track_yaw", 0.45);
    turn_slowdown_factor_ = declare_parameter<double>("turn_slowdown_factor", 0.45);
    max_vx_ = declare_parameter<double>("max_vx", 0.75);
    max_vx_reverse_ = declare_parameter<double>("max_vx_reverse", max_vx_);
    max_vy_ = declare_parameter<double>("max_vy", 0.35);
    max_vyaw_ = std::min(declare_parameter<double>("max_vyaw", 1.0), kMaxVYawLimit);
    finish_dist_ = declare_parameter<double>("finish_dist", 0.15);
    finish_timeout_sec_ = declare_parameter<double>("finish_timeout_sec", 2.0);
    max_tracking_lag_ = declare_parameter<double>("max_tracking_lag", 0.35);
    allow_reverse_ = declare_parameter<bool>("allow_reverse", false);
    reverse_enter_angle_ = declare_parameter<double>("reverse_enter_angle", 1.92);  // ~110 deg
    reverse_exit_angle_ = declare_parameter<double>("reverse_exit_angle", 1.22);    // ~70 deg

    bspline_sub_ = create_subscription<scan_planner_msgs::msg::Bspline>(
        "planning/bspline", 10,
        std::bind(&ClosedLoopController::bsplineCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&ClosedLoopController::odomCallback, this, std::placeholders::_1));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
    execution_frozen_pub_ = create_publisher<std_msgs::msg::Bool>("planning/go2_execution_frozen", 10);
    cmd_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                   std::bind(&ClosedLoopController::cmdCallback, this));
    last_update_time_ = now();
    RCLCPP_INFO(get_logger(),
                "Closed-loop controller ready (allow_reverse=%s, heading_thresh=%.2frad, max_lag=%.2fm, max_vx=%.2f/%.2f, kp_yaw=%.2f, kd_yaw=%.2f, turn_boost=%.2f)",
                allow_reverse_ ? "true" : "false", heading_error_threshold_, max_tracking_lag_, max_vx_, max_vx_reverse_,
                kp_yaw_, kd_yaw_, turn_boost_gain_);
  }

private:
  static constexpr double kMaxVYawLimit = 1.0;

  static double normalizeAngle(double angle)
  {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  static Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm)
  {
    const double norm = value.norm();
    return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
  }

  double estimateDesiredYaw(double t_cur, const Eigen::Vector3d &pos_des) const
  {
    if (time_forward_ > 1e-4)
    {
      double t_look = std::min(traj_duration_, t_cur + time_forward_);
      Eigen::Vector3d direction = traj_[0].evaluateDeBoorT(t_look) - pos_des;
      // 起步初速为 0 时前 0.20s 位移仅 1~2cm，自动向前探至位移 >= 0.15m 处算稳定朝向，免疫首段微扰
      if (t_cur < 0.45 || direction.head<2>().norm() < 0.15)
      {
        const double t_max = std::min(traj_duration_, t_cur + 1.20);
        for (double probe = t_look; probe <= t_max + 1e-4; probe += 0.10)
        {
          const Eigen::Vector3d cand = traj_[0].evaluateDeBoorT(std::min(t_max, probe)) - pos_des;
          if (cand.head<2>().norm() >= 0.15)
          {
            direction = cand;
            break;
          }
          if (cand.head<2>().norm() > direction.head<2>().norm())
            direction = cand;
        }
      }
      if (direction.head<2>().squaredNorm() >= 1e-4)
        return std::atan2(direction.y(), direction.x());
    }
    Eigen::Vector3d direction = traj_[1].evaluateDeBoorT(t_cur);
    if (direction.head<2>().squaredNorm() < 1e-4)
    {
      const double t_probe = std::min(traj_duration_, t_cur + 0.35);
      direction = traj_[0].evaluateDeBoorT(t_probe) - pos_des;
    }
    return direction.head<2>().squaredNorm() < 1e-4
        ? odom_yaw_ : std::atan2(direction.y(), direction.x());
  }

  void publishStop(double yaw_rate = 0.0)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
    cmd_vel_pub_->publish(cmd);
  }

  void publishExecutionFrozen(bool frozen)
  {
    std_msgs::msg::Bool msg;
    msg.data = frozen;
    execution_frozen_pub_->publish(msg);
  }

  void bsplineCallback(const scan_planner_msgs::msg::Bspline::ConstSharedPtr msg)
  {
    if (msg->pos_pts.empty() || msg->knots.empty() || msg->order <= 0)
    {
      RCLCPP_WARN(get_logger(), "Ignoring invalid B-spline");
      return;
    }
    Eigen::MatrixXd points(3, msg->pos_pts.size());
    for (size_t i = 0; i < msg->pos_pts.size(); ++i)
      points.col(i) << msg->pos_pts[i].x, msg->pos_pts[i].y, msg->pos_pts[i].z;
    // SCAN encodes an emergency stop as six identical control points.
    // Chasing that pose during braking can cause a steering correction.
    if (m20_tracking_ && points.cols() == 6 &&
        (points.colwise() - points.col(0)).squaredNorm() < 1e-12)
    {
      receive_traj_ = false;
      aligning_ = false;
      publishStop();
      publishExecutionFrozen(false);
      return;
    }
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t i = 0; i < msg->knots.size(); ++i) knots(i) = msg->knots[i];
    UniformBspline position(points, msg->order, 0.1);
    position.setKnot(knots);
    if (m20_tracking_ && receive_traj_)
    {
      const double t = std::min(exec_time_, traj_duration_);
      const double dp = (position.evaluateDeBoorT(0.) - traj_[0].evaluateDeBoorT(t)).norm();
      const double dv = (position.getDerivative().evaluateDeBoorT(0.) - traj_[1].evaluateDeBoorT(t)).norm();
      RCLCPP_INFO(get_logger(), "Splice dp=%.4f dv=%.4f", dp, dv);
    }
    traj_ = {position, position.getDerivative()};
    traj_.push_back(traj_[1].getDerivative());
    traj_duration_ = traj_[0].getTimeSum();
    // A small yaw bias after a landing keeps a front corner pointed
    // at the next riser. Correct it before it accumulates on the flight.
    const double height_span = points.row(2).maxCoeff() - points.row(2).minCoeff();
    boost_heading_ = m20_tracking_ && height_span >= 0.08;
    // Compare the two halves of the actual spline. A small sideways bow
    // in a straight doorway must not enable stronger turn steering.
    if (m20_tracking_ && height_span < 0.06)
    {
      const Eigen::Vector3d mid = position.evaluateDeBoorT(0.5 * traj_duration_);
      const Eigen::Vector2d in = (mid - position.evaluateDeBoorT(0.)).head<2>();
      const Eigen::Vector2d out = (position.evaluateDeBoorT(traj_duration_) - mid).head<2>();
      boost_heading_ = in.norm() > 0.20 && out.norm() > 0.20 &&
              in.dot(out) < std::cos(heading_error_threshold_) * in.norm() * out.norm();
    }
    traj_id_ = msg->traj_id;
    lag_paused_ = false;
    lag_pause_time_ = 0.0;
    exec_time_ = 0.0;
    post_end_time_ = 0.0;
    last_update_time_ = now();
    receive_traj_ = true;
    RCLCPP_INFO(get_logger(), "Received trajectory %lld, duration %.3fs",
                static_cast<long long>(traj_id_), traj_duration_);
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    odom_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    const double new_yaw = tf2::getYaw(msg->pose.pose.orientation);
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    double raw_wz = msg->twist.twist.angular.z;
    if (!std::isfinite(raw_wz)) raw_wz = 0.0;
    if (have_odom_ && stamp > last_odom_stamp_ + 1e-3 && stamp - last_odom_stamp_ < 0.25)
    {
      const double fd_wz = normalizeAngle(new_yaw - odom_yaw_) / (stamp - last_odom_stamp_);
      if (std::abs(raw_wz) < 1e-4 && std::abs(fd_wz) > 1e-3)
        raw_wz = fd_wz;
    }
    raw_wz = std::clamp(raw_wz, -3.0, 3.0);
    odom_yaw_rate_ = have_odom_ ? (0.65 * odom_yaw_rate_ + 0.35 * raw_wz) : raw_wz;
    last_odom_stamp_ = stamp;
    odom_yaw_ = new_yaw;
    have_odom_ = true;
  }

  void cmdCallback()
  {
    if (!receive_traj_ || !have_odom_)
    {
      aligning_ = false;
      publishExecutionFrozen(false);
      publishStop();
      return;
    }
    const auto current_time = now();
    double dt = (current_time - last_update_time_).seconds();
    if (dt < 0.0 || dt > 0.2) dt = 0.0;
    const double t_eval = std::min(exec_time_, traj_duration_);
    Eigen::Vector3d pos_des = traj_[0].evaluateDeBoorT(t_eval);
    const Eigen::Vector2d pre_pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());

    // 轨迹已执行完毕：到位停稳、已越过终点或超时后彻底释放旧轨迹，防止回头 180° 追旧终点
    if (exec_time_ >= traj_duration_)
    {
      if (!bridge_hold_) post_end_time_ += dt;
      const Eigen::Vector2d end_tan = traj_[1].evaluateDeBoorT(std::max(0.0, traj_duration_ - 0.15)).head<2>();
      const bool passed_end = end_tan.norm() > 0.05 && pre_pos_error.dot(end_tan) < -0.05;
      if (pre_pos_error.norm() < finish_dist_ || passed_end || post_end_time_ >= finish_timeout_sec_)
      {
        receive_traj_ = false;
        reverse_driving_ = false;
        post_end_time_ = 0.0;
        publishExecutionFrozen(false);
        publishStop();
        last_update_time_ = current_time;
        RCLCPP_INFO(get_logger(),
                    "Trajectory %lld completed (pos_err=%.2fm); released idle hold",
                    static_cast<long long>(traj_id_), pre_pos_error.norm());
        return;
      }
    }

    double desired_yaw = estimateDesiredYaw(t_eval, pos_des);
    if (m20_tracking_) {
      // 原地对准阶段（aligning_=true）不叠加 cross_track 航向偏置，避免重心微移把目标角带偏打转
      if (!aligning_) {
        const double cross = -std::sin(desired_yaw) * pre_pos_error.x()
                            + std::cos(desired_yaw) * pre_pos_error.y();
        const Eigen::Vector3d tangent = traj_[1].evaluateDeBoorT(t_eval);
        const double slope = tangent.z() / std::max(0.08, tangent.head<2>().norm());
        const double recovery = cross_track_recovery_ + std::clamp((slope - 0.10) / 0.25, 0., 1.);
        desired_yaw += std::clamp(std::atan2(cross, recovery), -max_cross_track_yaw_, max_cross_track_yaw_);
      }
      if (traj_duration_ - t_eval < 0.25 && pre_pos_error.norm() > finish_dist_)
      {
        // Only point toward pos_des if it is still AHEAD of the robot; never snap 180 deg backward!
        const Eigen::Vector2d tan2 = traj_[1].evaluateDeBoorT(std::max(0.0, t_eval - 0.10)).head<2>();
        if (tan2.norm() < 0.05 || pre_pos_error.dot(tan2) > 0.0)
          desired_yaw = std::atan2(pre_pos_error.y(), pre_pos_error.x());
      }
    }
    const double yaw_err_fwd = normalizeAngle(desired_yaw - odom_yaw_);
    double yaw_error = yaw_err_fwd;
    const bool eff_allow_reverse = allow_reverse_ || reverse_return_mode_;
    if (reverse_return_mode_)
    {
      // 屁股变头模式：直接以车尾对准行进方向（不原地掉头 180°）
      reverse_driving_ = true;
      yaw_error = normalizeAngle(desired_yaw + M_PI - odom_yaw_);
    }
    else if (allow_reverse_)
    {
      const double yaw_err_rev = normalizeAngle(desired_yaw + M_PI - odom_yaw_);
      if (!reverse_driving_ && std::abs(yaw_err_fwd) > reverse_enter_angle_)
      {
        reverse_driving_ = true;
      }
      else if (reverse_driving_ && std::abs(yaw_err_fwd) < reverse_exit_angle_)
      {
        reverse_driving_ = false;
      }
      if (reverse_driving_)
      {
        yaw_error = yaw_err_rev;
      }
    }
    else
    {
      reverse_driving_ = false;
    }
    // At speed, the slow heading loop can accumulate several centimetres
    // of lateral error before it crosses the M20 yaw command dead zone.
    // Blend back to normal gain at rest rather than inducing a spin.
    const double turn_weight = boost_heading_ ?
        turn_boost_gain_ * std::clamp(traj_[1].evaluateDeBoorT(t_eval).head<2>().norm() / 0.24, 0., 1.) : 0.;
    // Correct uphill drift before the rear corner runs out of turning
    // space at the exit. Keep the ordinary gain on landings and descent.
    const auto ref_vel = traj_[1].evaluateDeBoorT(t_eval);
    const double run_speed = ref_vel.head<2>().norm();
    const double uphill = m20_tracking_ && ref_vel.z() > .18*run_speed
        ? std::clamp(run_speed/.16, 0., 1.) : 0.;
    const double fast_up = fast_ascent_ ? std::clamp((run_speed-.30)/.25, 0., 1.) : 0.;
    const double gain = (1. + turn_weight + uphill*(.85 + .65*fast_up)) * kp_yaw_;
    const double yaw_command = std::clamp(gain * yaw_error - kd_yaw_ * odom_yaw_rate_, -max_vyaw_, max_vyaw_);
    // Keep the exit threshold above the bridge yaw cutoff (stop_epsilon_yaw / kp_yaw).
    const double align_threshold = (m20_tracking_ && aligning_)
        ? std::min(0.24, heading_error_threshold_) : heading_error_threshold_;
    aligning_ = std::abs(yaw_error) > align_threshold;
    if (aligning_)
    {
      publishExecutionFrozen(true);
      publishStop(yaw_command);
      last_update_time_ = current_time;
      return;
    }

    // 跟踪滞后配速：仅在沿轨迹切向真正落后超过 max_tracking_lag_（且未超时）时才暂停推进
    // exec_time_，避免拐角停转后轻微侧偏落入底盘死区导致永久冻结时间轴引发 STALLED
    const double threshold = max_tracking_lag_ * (m20_tracking_ && lag_paused_ ? 0.70 : 1.0);
    const Eigen::Vector2d ref_vel_xy = ref_vel.head<2>();
    const double along_lag = ref_vel_xy.norm() > 0.05
        ? pre_pos_error.dot(ref_vel_xy.normalized())
        : 0.0;
    bool want_lag_pause = max_tracking_lag_ > 0.0 && exec_time_ < traj_duration_ &&
        (along_lag > threshold || pre_pos_error.norm() > std::max(0.55, 2.2 * threshold));
    if (want_lag_pause)
    {
      lag_pause_time_ += dt;
      if (lag_pause_time_ >= 1.5) want_lag_pause = false;
    }
    else
    {
      lag_pause_time_ = 0.0;
    }
    lag_paused_ = want_lag_pause;
    // Keep sending the proposed twist so the bridge can re-evaluate it on
    // fresh returns. Freeze both trajectory clocks while the bridge holds zero.
    if (lag_paused_ || bridge_hold_)
    {
      publishExecutionFrozen(true);
    }
    else
    {
      publishExecutionFrozen(false);
      exec_time_ = std::min(traj_duration_, exec_time_ + dt);
    }
    last_update_time_ = current_time;
    pos_des = traj_[0].evaluateDeBoorT(exec_time_);
    const Eigen::Vector3d vel_des = traj_[1].evaluateDeBoorT(exec_time_);
    const Eigen::Vector2d pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());
    const double eff_max_vx = (eff_allow_reverse && reverse_driving_) ? max_vx_reverse_ : max_vx_;
    const Eigen::Vector2d vel_world = clampNorm(
        Eigen::Vector2d(vel_des.x(), vel_des.y()) + kp_pos_ * pos_error,
        std::max(eff_max_vx, max_vy_));
    const double c = std::cos(odom_yaw_);
    const double s = std::sin(odom_yaw_);
    geometry_msgs::msg::Twist command;
    command.linear.x = std::clamp(c * vel_world.x() + s * vel_world.y(), -eff_max_vx, max_vx_);
    command.linear.y = std::clamp(-s * vel_world.x() + c * vel_world.y(), -max_vy_, max_vy_);
    if (m20_tracking_) {
      if (!eff_allow_reverse) command.linear.x = std::max(0.0, command.linear.x);
      else if (reverse_return_mode_) command.linear.x = std::min(0.0, command.linear.x);
      // Reduce forward speed during alignment, before switching to pure spin.
      const double turn_fraction = std::min(1.0, std::abs(yaw_error) / std::max(0.01, heading_error_threshold_));
      // On a fast uphill spline the bridge discards tiny yaw/lateral
      // corrections. Preserve the requested planar speed inside that
      // deadband instead of attenuating it twice after a switchback.
      if (fast_ascent_ && vel_des.z() > .18*vel_des.head<2>().norm() && vel_des.head<2>().norm() > .55 &&
          command.linear.x > .55 && std::abs(command.linear.y) < .10 && std::abs(yaw_command) < .22)
        command.linear.x = std::min(max_vx_, vel_world.norm());
      else
        command.linear.x *= 1.0 - turn_slowdown_factor_ * turn_fraction * turn_fraction;
    }
    command.angular.z = yaw_command;
    if (exec_time_ >= traj_duration_ && pos_error.norm() < finish_dist_)
    {
      command = geometry_msgs::msg::Twist();
      receive_traj_ = false;
      reverse_driving_ = false;
      post_end_time_ = 0.0;
    }
    cmd_vel_pub_->publish(command);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
  rclcpp::Subscription<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reverse_return_sub_;
  bool boost_heading_{false};
  bool fast_ascent_{false};
  bool lag_paused_{false}, m20_tracking_{false}, aligning_{false}, bridge_hold_{false};
  bool receive_traj_{false};
  bool have_odom_{false};
  bool allow_reverse_{false};
  bool reverse_return_mode_{false};
  bool reverse_driving_{false};
  std::vector<UniformBspline> traj_;
  double traj_duration_{0.0};
  std::int64_t traj_id_{0};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double odom_yaw_rate_{0.0};
  double last_odom_stamp_{-1.0};
  double lag_pause_time_{0.0};
  double exec_time_{0.0};
  double post_end_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_, kd_yaw_;
  double turn_boost_gain_, cross_track_recovery_, max_cross_track_yaw_, turn_slowdown_factor_;
  double max_vx_, max_vx_reverse_, max_vy_, max_vyaw_, finish_dist_;
  double finish_timeout_sec_, max_tracking_lag_;
  double reverse_enter_angle_, reverse_exit_angle_;
};
}  // namespace scan_planner

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_planner::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
