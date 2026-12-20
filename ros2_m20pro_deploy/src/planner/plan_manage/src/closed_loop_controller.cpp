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
    }
    time_forward_ = declare_parameter<double>("time_forward", 0.8);
    heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
    kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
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
                "Closed-loop controller ready (allow_reverse=%s, heading_thresh=%.2frad, max_lag=%.2fm, max_vx=%.2f/%.2f)",
                allow_reverse_ ? "true" : "false", heading_error_threshold_, max_tracking_lag_, max_vx_, max_vx_reverse_);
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
    const double t_look = std::min(traj_duration_, t_cur + time_forward_);
    Eigen::Vector3d direction = traj_[0].evaluateDeBoorT(t_look) - pos_des;
    if (direction.head<2>().squaredNorm() < 1e-4)
      direction = traj_[1].evaluateDeBoorT(t_cur);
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
    odom_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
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

    // 轨迹已执行完毕：到位停稳或超时后彻底释放旧轨迹，防止后续手动牵狗再切导航模式时突然冲回旧终点
    if (exec_time_ >= traj_duration_)
    {
      if (!bridge_hold_) post_end_time_ += dt;
      if (pre_pos_error.norm() < finish_dist_ || post_end_time_ >= finish_timeout_sec_)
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
      // Use cross-track error to steer back to the spline. Small body-y
      // corrections alone are suppressed by the M20 lateral dead zone.
      const double cross = -std::sin(desired_yaw) * pre_pos_error.x()
                          + std::cos(desired_yaw) * pre_pos_error.y();
      // Going up, steer parallel to the riser normal first. A fast
      // recentering turn off a landing swings a front corner into the next
      // step. On descent keep normal centering authority to avoid
      // carrying a lateral offset all the way to the bottom wall.
      const Eigen::Vector3d tangent = traj_[1].evaluateDeBoorT(t_eval);
      const double slope = tangent.z() / std::max(0.08, tangent.head<2>().norm());
      const double recovery = 0.90 + std::clamp((slope - 0.10) / 0.25, 0., 1.);
      desired_yaw += std::clamp(std::atan2(cross, recovery), -0.45, 0.45);
      if (traj_duration_ - t_eval < 0.25 && pre_pos_error.norm() > finish_dist_)
        desired_yaw = std::atan2(pre_pos_error.y(), pre_pos_error.x());
    }
    const double yaw_err_fwd = normalizeAngle(desired_yaw - odom_yaw_);
    double yaw_error = yaw_err_fwd;
    if (allow_reverse_)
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
    // At speed, the slow heading loop can accumulate several centimetres
    // of lateral error before it crosses the M20 yaw command dead zone.
    // Blend back to normal gain at rest rather than inducing a spin.
    const double turn_weight = boost_heading_ ?
        std::clamp(traj_[1].evaluateDeBoorT(t_eval).head<2>().norm() / 0.24, 0., 1.) : 0.;
    // Correct uphill drift before the rear corner runs out of turning
    // space at the exit. Keep the ordinary gain on landings and descent.
    const auto ref_vel = traj_[1].evaluateDeBoorT(t_eval);
    const double run_speed = ref_vel.head<2>().norm();
    const double uphill = m20_tracking_ && ref_vel.z() > .18*run_speed
        ? std::clamp(run_speed/.16, 0., 1.) : 0.;
    const double fast_up = fast_ascent_ ? std::clamp((run_speed-.30)/.25, 0., 1.) : 0.;
    const double gain = (1. + turn_weight + uphill*(.85 + .65*fast_up)) * kp_yaw_;
    const double yaw_command = std::clamp(gain * yaw_error, -max_vyaw_, max_vyaw_);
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

    // 跟踪滞后配速：仅在沿轨迹切向真正落后超过 max_tracking_lag_（或总体偏离极大）时才暂停推进
    // exec_time_，避免十几厘米横向偏离落入底盘死区后永久冻结时间轴导致 12s 无进展卡死
    const double threshold = max_tracking_lag_ * (m20_tracking_ && lag_paused_ ? 0.70 : 1.0);
    const Eigen::Vector2d ref_vel_xy = ref_vel.head<2>();
    const double along_lag = ref_vel_xy.norm() > 0.05
        ? pre_pos_error.dot(ref_vel_xy.normalized())
        : pre_pos_error.norm();
    lag_paused_ = max_tracking_lag_ > 0.0 && exec_time_ < traj_duration_ &&
        (along_lag > threshold || pre_pos_error.norm() > std::max(0.45, 2.0 * threshold));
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
    const double eff_max_vx = (allow_reverse_ && reverse_driving_) ? max_vx_reverse_ : max_vx_;
    const Eigen::Vector2d vel_world = clampNorm(
        Eigen::Vector2d(vel_des.x(), vel_des.y()) + kp_pos_ * pos_error,
        std::max(eff_max_vx, max_vy_));
    const double c = std::cos(odom_yaw_);
    const double s = std::sin(odom_yaw_);
    geometry_msgs::msg::Twist command;
    command.linear.x = std::clamp(c * vel_world.x() + s * vel_world.y(), -eff_max_vx, max_vx_);
    command.linear.y = std::clamp(-s * vel_world.x() + c * vel_world.y(), -max_vy_, max_vy_);
    if (m20_tracking_) {
      if (!allow_reverse_) command.linear.x = std::max(0.0, command.linear.x);
      // Reduce forward speed during alignment, before switching to pure spin.
      const double turn_fraction = std::min(1.0, std::abs(yaw_error) / std::max(0.01, heading_error_threshold_));
      // On a fast uphill spline the bridge discards tiny yaw/lateral
      // corrections. Preserve the requested planar speed inside that
      // deadband instead of attenuating it twice after a switchback.
      if (fast_ascent_ && vel_des.z() > .18*vel_des.head<2>().norm() && vel_des.head<2>().norm() > .55 &&
          command.linear.x > .55 && std::abs(command.linear.y) < .10 && std::abs(yaw_command) < .22)
        command.linear.x = std::min(max_vx_, vel_world.norm());
      else
        command.linear.x *= 1.0 - 0.45 * turn_fraction * turn_fraction;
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
  bool boost_heading_{false};
  bool fast_ascent_{false};
  bool lag_paused_{false}, m20_tracking_{false}, aligning_{false}, bridge_hold_{false};
  bool receive_traj_{false};
  bool have_odom_{false};
  bool allow_reverse_{false};
  bool reverse_driving_{false};
  std::vector<UniformBspline> traj_;
  double traj_duration_{0.0};
  std::int64_t traj_id_{0};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double exec_time_{0.0};
  double post_end_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_;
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
