
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/reference_path_utils.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }
} // namespace

namespace scan_planner
{

  void SCANReplanFSM::init(rclcpp::Node *node)
  {
    node_ = node;
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = node_->now();

    /*  fsm param  */
    stop_before_replan_ = load_parameter<bool>(node_, "fsm.stop_before_replan", false);
    max_detour_xy_ = load_parameter<double>(node_, "fsm.max_detour_xy", 0.0);
    max_detour_z_ = load_parameter<double>(node_, "fsm.max_detour_z", 0.0);
    reference_min_spacing_ = load_parameter<double>(node_, "fsm.reference_min_spacing", 0.5);
    reference_reanchor_m_ = load_parameter<double>(node_, "fsm.reference_reanchor_m", 0.0);
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    ordered_route_ = load_parameter<bool>(node_, "fsm.ordered_route", false) &&
                     navi_mode_ == NAVI_MODE::REFERENCE_PATH;
    flat_follow_odom_z_ = load_parameter<bool>(node_, "fsm.flat_follow_odom_z", false);
    stop_at_corners_ = load_parameter<bool>(node_, "fsm.stop_at_corners", false);
    goal_tolerance_ = load_parameter<double>(node_, "fsm.goal_tolerance", 0.12);
    route_.setFlatMode(flat_follow_odom_z_);
    route_.setGoalTolerance(goal_tolerance_);
    if (ordered_route_)
      result_pub_ = node_->create_publisher<std_msgs::msg::String>("planning/route_status", 10);
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    collision_replan_sec_ = load_parameter<double>(node_, "fsm.collision_replan_sec", 0.0);
    grade_speed_ = load_parameter<double>(node_, "fsm.grade_speed", 0.0);
    stair_up_vx_ = load_parameter<double>(node_, "fsm.stair_up_vx", 0.0);
    if (!(stair_up_vx_ >= 0. && stair_up_vx_ <= .70))
      throw std::invalid_argument("Invalid stair ascent speed");
    if (ordered_route_ && stair_up_vx_ > 0.)
      climb_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
          "/m20/climb_ready", 1, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
            climb_ready_until_ = msg->data ? node_->now().seconds()+.25 : -1.;
          });
    bend_yaw_limit_ = load_parameter<double>(node_, "fsm.bend_yaw_limit", 0.0);
    if (collision_replan_sec_ > 0.0 && collision_replan_sec_ < emergency_time_)
      throw std::invalid_argument("Collision replan time must cover the emergency stop window");
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.0);
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(node_, visualization_);
    if (ordered_route_)
      planner_manager_->accept_candidate = [this](UniformBspline& spline) {
        return admissible(spline, 0., true);
      };

    /* callback */
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&SCANReplanFSM::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&SCANReplanFSM::checkCollisionCallback, this));
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
    go2_execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/go2_execution_frozen", 10,
        std::bind(&SCANReplanFSM::go2ExecutionFrozenCallback, this, std::placeholders::_1));

    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<scan_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "move_base_simple/goal", 1,
          std::bind(&SCANReplanFSM::rvizGoalCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          "initial_path", 1, std::bind(&SCANReplanFSM::pathCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      RCLCPP_INFO(node_->get_logger(), "Preset waypoint mode will start after the first odometry message");
    else
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
  {
    if (!msg)
      return;

    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
      return;
    }

    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void SCANReplanFSM::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Empty waypoint message; ignoring");
      return;
    }

    if (msg->poses[0].pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (waypoints.size() < 2)
    {
      RCLCPP_WARN(node_->get_logger(), "Reference path requires at least two points");
      return false;
    }

    end_pt_ = waypoints.back();
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
      return true;

    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        RCLCPP_WARN(node_->get_logger(),
                    "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]",
                    raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
  }

  bool SCANReplanFSM::admissible(UniformBspline& spline, double start, bool joining)
  {
    const double duration = spline.getTimeSum();
    if (!std::isfinite(duration) || duration <= start || !spline.getControlPoint().allFinite())
      return false;
    // Least-squares B-spline fitting and time scaling can move the boundary
    // state. Check the actual curve, not just the requested seed.
    if (joining && ((spline.evaluateDeBoorT(0.) - start_pt_).norm() > 0.06 ||
                    (spline.getDerivative().evaluateDeBoorT(0.) - start_vel_).norm() > 0.12))
      return false;
    const int steps = std::max(1, static_cast<int>(std::ceil((duration - start) / 0.05)));
    Eigen::Vector3d a = spline.evaluateDeBoorT(start);
    for (int i = 1; i <= steps; ++i)
    {
      const Eigen::Vector3d b = spline.evaluateDeBoorT(start + (duration - start) * i / steps);
      const double t = start + (duration - start) * (i - 1) / steps;
      const double yaw = estimateYawFromSegment(sweepOrigin(spline, start, t, a, b), b);
      const double allowed_corridor_z = flat_follow_odom_z_ ? 100.0 : max_detour_z_;
      const bool flat_z_ok = !flat_follow_odom_z_ ||
                             std::abs(b.z() - odom_pos_.z()) <= std::max(0.25, max_detour_z_);
      if (!flat_z_ok ||
          !withinReferenceCorridor(b, reference_route_, max_detour_xy_, allowed_corridor_z) ||
          planner_manager_->grid_map_->getInflateOccupancy(a, yaw) != 0 ||
          (i == steps && planner_manager_->grid_map_->getInflateOccupancy(b, yaw) != 0))
        return false;
      a = b;
    }
    return true;
  }

  void SCANReplanFSM::reportRoute(const std::string& state)
  {
    std_msgs::msg::String msg;
    msg.data = std::to_string(route_stamp_) + " " + state;
    result_pub_->publish(msg);
    RCLCPP_INFO(node_->get_logger(), "M20 route %s", msg.data.c_str());
  }

  void SCANReplanFSM::endRoute(const std::string& state)
  {
    callEmergencyStop(odom_pos_);
    observing_ = false;
    final_goal_occupied_clamped_ = false;
    clamped_settled_since_ = -1.0;
    planner_manager_->grid_map_->setFrontRecheck(false);
    have_target_ = trigger_ = need_hover_stop_ = false;
    replan_fail_count_ = 0;
    reportRoute(state);
    changeFSMExecState(WAIT_TARGET, state);
  }

  void SCANReplanFSM::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Received empty initial_path; ignoring");
      return;
    }

    if (!have_odom_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "No odometry yet; ignoring initial_path");
      return;
    }

    std::vector<Eigen::Vector3d> waypoints;
    std::string path_error;
    // The editor already resamples flat segments. Keep close corner anchors
    // on M20 instead of deleting turns through a wall.
    if (!prepareReferenceWaypoints(*msg, body_height_, reference_min_spacing_, waypoints, &path_error))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring initial_path: %s", path_error.c_str());
      return;
    }

    trigger_ = true;
    end_pt_ = waypoints.back();
    if (ordered_route_)
    {
      // The editor already checked these edges. Avoid fitting a dense global
      // polynomial that can overshoot turns or skip a nearby return leg.
      route_stamp_ = rclcpp::Time(msg->header.stamp).nanoseconds();
      const Eigen::Vector3d initial_error = waypoints.front() - odom_pos_;
      if (initial_error.head<2>().norm() > 0.60 ||
          (!flat_follow_odom_z_ && std::abs(initial_error.z()) > 0.35))
        return endRoute("START_MISMATCH");
      if (flat_follow_odom_z_)
      {
        for (auto &wp : waypoints) wp.z() = odom_pos_.z();
        end_pt_.z() = odom_pos_.z();
      }
      const double init_dist = flat_follow_odom_z_ ? initial_error.head<2>().norm() : initial_error.norm();
      if (init_dist > 0.08)
        waypoints.insert(waypoints.begin(), odom_pos_);
      reference_route_ = waypoints;
      route_.reset(waypoints, node_->now().seconds());
      visualization_->displayGlobalPathList(waypoints, 0.1, 0);
      have_target_ = have_new_target_ = true;
      observing_ = false;
      final_goal_occupied_clamped_ = false;
      clamped_settled_since_ = -1.0;
      planner_manager_->grid_map_->setFrontRecheck(false);
      settled_ = need_hover_stop_ = false;
      replan_fail_count_ = 0;
      retry_after_ = 0.;
      reportRoute("TRACKING");
      changeFSMExecState(GEN_NEW_TRAJ, "M20_ROUTE");
      return;
    }
    bool success = planGlobalTrajByWaypoints(waypoints);

    if (success)
    {
      reference_route_ = waypoints;
      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      RCLCPP_INFO(node_->get_logger(), "Reference path accepted");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from reference path");
    }
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const auto& p = msg->pose.pose.position;
    const auto& v = msg->twist.twist.linear;
    const auto& q = msg->pose.pose.orientation;
    const double age = node_->now().seconds() - stamp;
    if (ordered_route_ && (!std::isfinite(p.x+p.y+p.z+v.x+v.y+v.z+msg->twist.twist.angular.z) ||
        !std::isfinite(q.x+q.y+q.z+q.w) || stamp <= last_odom_stamp_ || age > 0.80 || age < -0.10))
    {
      settled_ = false;
      return;
    }
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    const double prev_stamp = last_odom_stamp_;
    last_odom_stamp_ = stamp;
    last_odom_sec_ = node_->now().seconds();
    const double cur_yaw = getOdomYaw();
    double eff_yaw_rate = msg->twist.twist.angular.z;
    if (!std::isfinite(eff_yaw_rate)) eff_yaw_rate = 0.0;
    if (have_prev_odom_yaw_ && stamp > prev_stamp + 1e-3 && stamp - prev_stamp < 0.30)
    {
      double dy = cur_yaw - prev_odom_yaw_;
      while (dy > M_PI) dy -= 2.0 * M_PI;
      while (dy < -M_PI) dy += 2.0 * M_PI;
      const double fd_wz = dy / (stamp - prev_stamp);
      if (std::abs(eff_yaw_rate) < 1e-4 && std::abs(fd_wz) > 1e-3)
        eff_yaw_rate = fd_wz;
    }
    last_odom_yaw_rate_ = have_prev_odom_yaw_
        ? (0.65 * last_odom_yaw_rate_ + 0.35 * std::clamp(eff_yaw_rate, -3.0, 3.0))
        : std::clamp(eff_yaw_rate, -3.0, 3.0);
    prev_odom_yaw_ = cur_yaw;
    have_prev_odom_yaw_ = true;
    if (ordered_route_ && have_target_)
    {
      const double yaw_rate = last_odom_yaw_rate_;
      settled_ = route_.observe(odom_pos_, odom_vel_.norm(), yaw_rate, last_odom_sec_);
      // Extra observations do not command motion, advance the route or
      // reset the 12 s watchdog. A new return still wins in the same scan.
      const bool stopped = odom_vel_.norm() < 0.06 && std::abs(yaw_rate) < 0.10;
      const bool recheck = stopped && route_.secondsWithoutProgress(last_odom_sec_) >= 2.;
      if (recheck != observing_)
      {
        observing_ = recheck;
        planner_manager_->grid_map_->setFrontRecheck(recheck);
        reportRoute(recheck ? "REOBSERVING" : "TRACKING");
      }
    }
    have_odom_ = true;
    publishSelfInflationMarker();
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_)
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    go2_execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback()
  {
    updateLocalTrajTimeFreeze();

    if (ordered_route_ && have_target_)
    {
      const double now = node_->now().seconds();
      // Single-threaded rclcpp::spin: a heavy A* replan can delay odometryCallback
      // beyond 0.35s even while /lio/odom is healthy (nav_cmd_bridge enforces 0.35s
      // real-time braking independently). Allow 1.50s and 0.30s post-replan grace.
      if (now - last_odom_sec_ > 1.50 && now - last_replan_end_sec_ > 0.30)
        return endRoute("ODOM_LOST");
      if (final_goal_occupied_clamped_)
      {
        Eigen::Vector3d end_eval = end_pt_;
        if (flat_follow_odom_z_) end_eval.z() = odom_pos_.z();
        const double end_yaw = estimateYawFromSegment(odom_pos_, end_eval);
        const bool still_occ = planner_manager_->grid_map_->getInflateOccupancy(end_eval, end_yaw) != 0;
        if (!still_occ)
        {
          final_goal_occupied_clamped_ = false;
          clamped_settled_since_ = -1.0;
        }
        else
        {
          const double d_clamped = (clamped_final_pt_ - odom_pos_).head<2>().norm();
          if (d_clamped <= 0.35 && odom_vel_.norm() < 0.08)
          {
            if (clamped_settled_since_ < 0.0) clamped_settled_since_ = now;
            if (now - clamped_settled_since_ >= 2.5)
            {
              RCLCPP_INFO(node_->get_logger(),
                          "[M20_TARGET_RECOVERY] Final goal remains occupied; settled at nearest reachable point (%.2f, %.2f), %.2fm from goal",
                          odom_pos_.x(), odom_pos_.y(), (end_pt_ - odom_pos_).head<2>().norm());
              return endRoute("REACHED");
            }
            if (exec_state_ == GEN_NEW_TRAJ)
            {
              retry_after_ = now + 0.35;
              return;
            }
          }
          else
          {
            clamped_settled_since_ = -1.0;
          }
        }
      }
      if (route_.stalled(now)) return endRoute("STALLED");
      if (settled_ && !need_hover_stop_ && exec_state_ == EXEC_TRAJ)
        return endRoute("REACHED");
    }
    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (ordered_route_ && node_->now().seconds() < retry_after_) return;
      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      // A previously blocked corridor may now be clear. A random first
      // seed after waiting can turn a straight restart into a wall sweep.
      const bool repeated = timesOfConsecutiveStateCalls().first != 1;
      bool success = callReboundReplan(true, !ordered_route_ && repeated);
      if (!success && ordered_route_ && exec_state_ != EMERGENCY_STOP &&
          repeated && replan_fail_count_ % 4 == 3)
        success = callReboundReplan(true, true);
      if (exec_state_ == EMERGENCY_STOP) return;
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        if (ordered_route_) retry_after_ = node_->now().seconds() + 0.25;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      const bool success = planFromCurrentTraj();
      if (exec_state_ == EMERGENCY_STOP) return;
      if (success)
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        if (ordered_route_)
        {
          auto& prev = planner_manager_->local_data_;
          const double t = std::max(0., (node_->now() - prev.start_time_).seconds());
          retry_after_ = node_->now().seconds() + 0.20;
          if (prev.duration_ - t > 0.35 && admissible(prev.position_traj_, t, false))
            changeFSMExecState(EXEC_TRAJ, "KEEP_CHECKED_TRAJ");
          else
          {
            callEmergencyStop(odom_pos_);
            flag_escape_emergency_ = false;
            changeFSMExecState(EMERGENCY_STOP, "NO_SAFE_CONTINUATION");
          }
          break;
        }
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      if (ordered_route_)
      {
        // Allow the controller to finish braking. A spline expiring is
        // never proof of arrival, and a blocked goal stays the original goal.
        const double distance = flat_follow_odom_z_
            ? (end_pt_ - odom_pos_).head<2>().norm()
            : (end_pt_ - odom_pos_).norm();
        const double local_to_end = flat_follow_odom_z_
            ? (local_target_pt_ - end_pt_).head<2>().norm()
            : (local_target_pt_ - end_pt_).norm();
        const bool last_leg = local_to_end < 0.02 &&
                              route_.remaining() < planning_horizon_ + 0.25;
        if (last_leg && distance < std::max(0.45, goal_tolerance_))
        {
          if (goal_tolerance_ > 0.20 && distance <= goal_tolerance_)
            return endRoute("REACHED");
          if ((time_now - info->start_time_).seconds() > info->duration_ + 2.5)
            endRoute("GOAL_MISSED");
          return;
        }
        if (time_now.seconds() < retry_after_) return;
        // Only unfreeze if robot is truly idle (neither translating NOR spinning in place)
        // and enforce a 3.0s cooldown + 2.5s trajectory age so we never spam replans at 50 Hz.
        const double now_s = time_now.seconds();
        const bool traj_old_enough = (now_s - info->start_time_.seconds()) >= 2.5;
        const bool unfreeze_cooled = (now_s - last_unfreeze_sec_) >= 3.0;
        const bool stuck_in_exec = !last_leg && traj_old_enough && unfreeze_cooled &&
                                   odom_vel_.norm() < 0.06 &&
                                   std::abs(last_odom_yaw_rate_) < 0.12 &&
                                   route_.secondsWithoutProgress(now_s) >= 3.0;
        if (stuck_in_exec)
        {
          last_unfreeze_sec_ = now_s;
          RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                               "[M20_UNFREEZE] Robot idle %.1fs in EXEC_TRAJ (wz=%.2f); replanning from current odom",
                               route_.secondsWithoutProgress(now_s), last_odom_yaw_rate_);
          go2_execution_frozen_ = false;
          changeFSMExecState(GEN_NEW_TRAJ, "M20_UNFREEZE");
          return;
        }
        if (t_cur >= info->duration_ - 0.01 ||
            (!last_leg && (info->start_pos_ - pos).norm() >= replan_thresh_))
          changeFSMExecState(REPLAN_TRAJ, "M20_PROGRESS");
        return;
      }

      /* && (end_pt_ - pos).norm() < 0.5 */
      if (t_cur > info->duration_ - 1e-2)
      {
        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
            return;
          }
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          if (ordered_route_) return endRoute("BLOCKED");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    finishProcess();

    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
  }

  void SCANReplanFSM::finishProcess()
  {
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Replan failed %d times; emergency stop and wait for a new target", replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj(bool anchor_to_odom)
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
      start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
      start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

      // A stopped or lagging M20 cannot start a new spline from the old
      // virtual pose. Preserve the global 3-D route and reset the local seed.
      const bool reanchor = anchor_to_odom || (reference_reanchor_m_ > 0.0 &&
          (start_pt_ - odom_pos_).head<2>().norm() > reference_reanchor_m_);
      if (reanchor) {
        start_pt_ = odom_pos_;
        start_vel_ = odom_vel_;
        const double limit = planner_manager_->pp_.max_vel_;
        if (!start_vel_.allFinite()) start_vel_.setZero();
        if (flat_follow_odom_z_) start_vel_.z() = 0.0;
        // 静止/刹停微漂或反向回弹速度直接归零，避免多项式起手先倒走导致原地 180° 绕圈
        if (start_vel_.head<2>().norm() < 0.12) {
          start_vel_.setZero();
        } else if (ordered_route_ && route_.remaining() > 0.10) {
          const Eigen::Vector2d fwd = (route_.ahead(std::min(1.0, route_.remaining())) - odom_pos_).head<2>();
          if (fwd.norm() > 0.10 && start_vel_.head<2>().dot(fwd.normalized()) < 0.0)
            start_vel_.setZero();
        }
        if (start_vel_.norm() > limit) start_vel_ = start_vel_.normalized() * limit;
        start_acc_.setZero();
      }
      if (callReboundReplan(reanchor, false)) return true;
      if (exec_state_ == EMERGENCY_STOP) return false;
      if (!reanchor && callReboundReplan(true, false)) return true;
      return exec_state_ != EMERGENCY_STOP && callReboundReplan(true, true);
    }

    start_pt_ = odom_pos_;
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    if (ordered_route_)
    {
      if (!start_vel_.allFinite()) start_vel_.setZero();
      if (flat_follow_odom_z_) start_vel_.z() = 0.0;
      // 起步静止微漂 (<0.12 m/s) 或反向速度直接清零，杜绝首段 B 样条倒钩引发原地打转
      if (start_vel_.head<2>().norm() < 0.12)
      {
        start_vel_.setZero();
      }
      else if (route_.remaining() > 0.10)
      {
        const Eigen::Vector2d fwd = (route_.ahead(std::min(1.0, route_.remaining())) - odom_pos_).head<2>();
        if (fwd.norm() > 0.10 && start_vel_.head<2>().dot(fwd.normalized()) < 0.0)
          start_vel_.setZero();
      }
      if (start_vel_.norm() > planner_manager_->pp_.max_vel_)
        start_vel_ = start_vel_.normalized() * planner_manager_->pp_.max_vel_;
      return;
    }

    LocalTrajData *info = &planner_manager_->local_data_;
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::checkCollisionCallback()
  {
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    // A stop spline represents the current pose. Do not replan against it
    // while the chassis is still braking or waiting for a fresh target.
    if (stop_before_replan_ && exec_state_ != EXEC_TRAJ && exec_state_ != REPLAN_TRAJ)
      return;

    /* ---------- check trajectory ---------- */
    const double time_step = stop_before_replan_ ? 0.025 : 0.01;
    double t_cur = (node_->now() - info->start_time_).seconds();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (!stop_before_replan_ && t_cur < t_2_3 && t >= t_2_3)
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      const double yaw = estimateYawFromSegment(
          ordered_route_ ? sweepOrigin(info->position_traj_, 0., t, pos, pos_next) : pos, pos_next);
      if (map->getInflateOccupancy(pos, yaw))
      {
        if (stop_before_replan_ && t - t_cur <= emergency_time_)
        {
          // Send zero before an expensive search, then wait for measured
          // speed to fall and re-seed from odometry in GEN_NEW_TRAJ.
          callEmergencyStop(odom_pos_);
          flag_escape_emergency_ = false;
          changeFSMExecState(EMERGENCY_STOP, "NEAR_OBSTACLE");
          return;
        }
        // Outside the urgent window the usual distance-based refresh still
        // sees the map. Inside, start immediately from the measured pose.
        if (collision_replan_sec_ > 0.0 && t - t_cur > collision_replan_sec_ + 1e-6)
          return;
        const bool urgent = collision_replan_sec_ > 0.0;
        if (urgent)
          RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
                               "COLLISION_REPLAN ttc=%.3f s, starting from odometry", t - t_cur);
        const bool success = planFromCurrentTraj(urgent);
        if (exec_state_ == EMERGENCY_STOP) return;
        if (success)
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (ordered_route_)
          {
            // The active spline is known to collide. Do not keep sending it
            // during retries, even if the numerical optimizer needs more time.
            callEmergencyStop(odom_pos_);
            flag_escape_emergency_ = false;
            retry_after_ = node_->now().seconds() + 0.25;
            changeFSMExecState(EMERGENCY_STOP, "NO_SAFE_BYPASS");
            return;
          }
          if (t - t_cur < emergency_time_)
          {
            RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::tryOrderedSpline()
  {
    if (stop_at_corners_) return false;
    double length = std::min(planning_horizon_, route_.remaining());
    // 紧致过弯：小窗口仅做极轻微内切圆角，不提前大绕弯
    const double window = 0.14;
    const auto& limits = planner_manager_->pp_;
    const bool graded = grade_speed_ > 0. && route_.gradedLeg(length);
    Eigen::Vector3d route_origin = route_.ahead(0.);
    if (flat_follow_odom_z_) route_origin.z() = odom_pos_.z();
    if (!(length >= 0.8 && length <= 4. && limits.max_vel_ > 0. && limits.max_acc_ > 0. &&
          bend_yaw_limit_ > 0.) || (!graded && !route_.flatBend(length, window)) ||
        (route_origin - start_pt_).norm() > 0.28) return false;
    auto pt = [&](double s) {
      Eigen::Vector3d p = route_.rounded(s, window);
      if (flat_follow_odom_z_) p.z() = odom_pos_.z();
      return p;
    };
    const double step = 0.04;
    const Eigen::Vector3d tangent = (pt(step) - pt(0.)).normalized();
    const double from = std::clamp(tangent.dot(start_pt_ - pt(0.)), -0.12, 0.22);
    const Eigen::Vector3d bias = start_pt_ - pt(from);
    // Leave some yaw authority for tracking error. Speed is set by both
    // angular speed (v*k) and centripetal acceleration (v*v*k).
    const double k = std::max(.01, route_.peakCurvature(length, window));
    const double v = std::min({limits.max_vel_, .90*bend_yaw_limit_/k, std::sqrt(limits.max_acc_/k),
                               graded ? grade_speed_ : limits.max_vel_});
    if (v < .15) return false;  // below the chassis dead zone
    double v0 = std::clamp(start_vel_.dot(tangent), 0., limits.max_vel_);
    double v1 = length >= route_.remaining() - 1e-4 ? 0. : v;
    double dist = length - from;
    ClimbProfile profile{};
    bool climbing = false;
    if (graded && node_->now().seconds() <= climb_ready_until_ && stair_up_vx_ > grade_speed_)
    {
      double scale = 1.;
      const double room = route_.straightAscent(scale)-from-window;
      const double initial = std::max(0., start_vel_.dot(tangent));
      // Only an observed, straight ascent. Do not increase max_vel for
      // SCAN detours, ordinary flat segments, descent or a switchback.
      if (room >= .80 && profile.plan(std::min(dist, room), room, initial,
                                     stair_up_vx_*scale, v, limits.max_acc_))
      {
        climbing = true;
        dist = profile.distance;
        length = from+dist;
        v0 = profile.start;
        v1 = profile.finish;
      }
    }
    const double duration = climbing ? profile.duration :
        dist / v + (std::max(0., v - v0) + (v - v1)) / (2.*limits.max_acc_);
    if (!std::isfinite(duration) || duration > 20. || std::max(v0,v1)*duration > 2.8*dist)
      return false;
    const int n = std::max(6, static_cast<int>(std::ceil(duration / 0.22)));
    const double dt = duration / n;
    Eigen::MatrixXd controls(3, n + 3);
    for (int i = 0; i <= n; ++i)
    {
      const double u = i / double(n);
      const double s = climbing ? profile.at(u*duration) : dist * u*u*(3. - 2.*u) +
                       duration * u*(1.-u) * (v0*(1.-u) - v1*u);
      const double b = std::clamp(s / 0.60, 0., 1.);
      controls.col(i+1) = pt(from + s) + bias * (1. - b*b*(3. - 2.*b));
    }
    // Uniform cubic boundary equations enforce the actual position,
    // velocity and acceleration of the previous spline at the splice.
    controls.col(1) = start_pt_ - (dt * dt / 6.) * start_acc_;
    controls.col(0) = start_pt_ - dt * start_vel_ + (dt * dt / 3.) * start_acc_;
    controls.col(2) = start_pt_ + dt * start_vel_ + (dt * dt / 3.) * start_acc_;
    if (v1 == 0.) controls.col(n) = controls.col(n+1);
    controls.col(n+2) = 2. * controls.col(n+1) - controls.col(n);
    UniformBspline curve(controls, 3, dt);
    if (!planner_manager_->tryReferenceSpline(curve)) return false;
    local_target_pt_ = pt(length);
    RCLCPP_INFO(node_->get_logger(), "M20 reference %s %.2fm, %.2fs, curvature %.2f, cruise %.2f",
                climbing ? "ascent" : (graded ? "grade" : "bend"), dist, duration, k, climbing ? profile.peak : v);
    return true;
  }

  bool SCANReplanFSM::findNearestReachableBeforeObstacle(Eigen::Vector3d& out_pt) const
  {
    const double max_scan = std::min(planning_horizon_, route_.remaining());
    if (max_scan < 0.40) return false;
    auto routePt = [&](double d) {
      Eigen::Vector3d p = route_.ahead(d);
      if (flat_follow_odom_z_) p.z() = odom_pos_.z();
      return p;
    };
    double last_free_d = -1.0;
    bool hit_obstacle = false;
    for (double d = 0.25; d <= max_scan; d += 0.12)
    {
      const Eigen::Vector3d p = routePt(d);
      const Eigen::Vector3d prev = routePt(std::max(0.0, d - 0.15));
      const double yaw = estimateYawFromSegment(prev, p);
      if (planner_manager_->grid_map_->getInflateOccupancy(p, yaw) != 0)
      {
        hit_obstacle = true;
        break;
      }
      last_free_d = d;
    }
    double chosen_d = hit_obstacle ? (last_free_d - 0.18) : (0.55 * max_scan);
    if (chosen_d < 0.35) return false;
    const Eigen::Vector3d cand = routePt(chosen_d);
    const double yaw = estimateYawFromSegment(start_pt_, cand);
    if (planner_manager_->grid_map_->getInflateOccupancy(cand, yaw) != 0) return false;
    if ((cand - start_pt_).head<2>().norm() < 0.35) return false;
    if ((cand - local_target_pt_).head<2>().norm() < 0.30) return false;
    // Never pick a fallback target behind the robot's current pose along the route!
    const Eigen::Vector2d seg_dir = (routePt(std::min(route_.remaining(), chosen_d + 0.20)) -
                                     routePt(std::max(0.0, chosen_d - 0.20))).head<2>();
    if (seg_dir.norm() > 1e-4 &&
        (cand - odom_pos_).head<2>().dot(seg_dir.normalized()) <= 0.25)
      return false;
    out_pt = cand;
    return true;
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    bool plan_success = ordered_route_ && !flag_randomPolyTraj && tryOrderedSpline();
    if (!plan_success)
    {
      getLocalTarget();
      plan_success = planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_,
          local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
      if (!plan_success && ordered_route_ && !flag_randomPolyTraj)
      {
        Eigen::Vector3d fallback_pt;
        if (findNearestReachableBeforeObstacle(fallback_pt))
        {
          local_target_pt_ = fallback_pt;
          local_target_vel_.setZero();
          plan_success = planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_,
              local_target_pt_, local_target_vel_, true, false);
          if (plan_success)
          {
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[M20_TARGET_RECOVERY] Corridor blocked ahead; advancing to nearest reachable point (%.2f, %.2f) before replanning onward",
                                 local_target_pt_.x(), local_target_pt_.y());
          }
        }
      }
    }
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      auto info = &planner_manager_->local_data_;
      if (!ordered_route_ && navi_mode_ == NAVI_MODE::REFERENCE_PATH && max_detour_xy_ > 0.0 && max_detour_z_ > 0.0)
      {
        // Never send an excessive detour to the tracking controller, even
        // when SCAN reports optimization success. Require a new reference.
        const int steps = std::max(1, static_cast<int>(std::ceil(info->duration_ / 0.10)));
        for (int i = 0; i <= steps; ++i)
        {
          const auto pt = info->position_traj_.evaluateDeBoorT(info->duration_ * i / steps);
          if (!withinReferenceCorridor(pt, reference_route_, max_detour_xy_, max_detour_z_))
          {
            RCLCPP_WARN(node_->get_logger(), "Detour outside reference corridor; stopping for a new route");
            callEmergencyStop(odom_pos_);
            flag_escape_emergency_ = false;
            need_hover_stop_ = true;
            replan_fail_count_ = 0;
            changeFSMExecState(EMERGENCY_STOP, "DETOUR_LIMIT");
            return false;
          }
        }
      }

      /* publish traj */
      scan_planner_msgs::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      bspline_pub_->publish(bspline);

      visualization_->displayOptimalTraj(info->position_traj_, 0);
    }

    last_replan_end_sec_ = node_->now().seconds();
    return plan_success;
  }

  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void SCANReplanFSM::getLocalTarget()
  {
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    if (ordered_route_)
    {
      auto routePt = [&](double d) {
        Eigen::Vector3d p = route_.ahead(d);
        if (flat_follow_odom_z_) p.z() = odom_pos_.z();
        return p;
      };
      auto routeTangent = [&](double d) {
        const double d0 = std::max(0.0, d - 0.18);
        const double d1 = std::min(route_.remaining(), d + 0.18);
        Eigen::Vector3d dir = routePt(d1) - routePt(d0);
        if (flat_follow_odom_z_) dir.z() = 0.0;
        if (dir.head<2>().norm() < 1e-4)
        {
          const double y = getOdomYaw();
          return Eigen::Vector3d(std::cos(y), std::sin(y), 0.0);
        }
        return dir.normalized();
      };
      auto ptOccupied = [&](const Eigen::Vector3d &p, double yaw) {
        return planner_manager_->grid_map_->getInflateOccupancy(p, yaw) != 0;
      };
      auto setVelocityForDistance = [&](double d_arc, bool force_stop) {
        local_target_vel_.setZero();
        if (force_stop) return;
        const double after = route_.remaining() - d_arc;
        if (after > 0.02 && max_acc > 0.)
        {
          Eigen::Vector3d dir = routeTangent(d_arc);
          const double cruise = max_vel;
          double v_mag = std::min(cruise, std::sqrt(2. * max_acc * after));
          // 弯道防外摆/防猛提前绕弯：若末端切向与起止弦线夹角较大，将末端速度收敛到弦线方向并顺势减速，
          // 避免 5 次多项式为凑出弯切向而向外甩大弯（允许紧贴折线或轻微内切）。
          Eigen::Vector2d chord = (local_target_pt_ - start_pt_).head<2>();
          if (chord.norm() > 0.20)
          {
            const Eigen::Vector2d chord_dir = chord.normalized();
            const Eigen::Vector2d tang_dir = dir.head<2>().normalized();
            const double cos_ang = std::clamp(chord_dir.dot(tang_dir), -1.0, 1.0);
            if (cos_ang < 0.96)
            {
              Eigen::Vector2d blended = chord_dir * 0.75 + tang_dir * 0.25;
              if (blended.norm() > 1e-4)
              {
                blended.normalize();
                dir.x() = blended.x();
                dir.y() = blended.y();
              }
              v_mag *= std::clamp(cos_ang, 0.15, 1.0);
            }
          }
          local_target_vel_ = dir * v_mag;
          if (flat_follow_odom_z_) local_target_vel_.z() = 0.0;
        }
      };

      double ahead = route_.lookahead(planning_horizon_);
      bool stopping_at_corner = false;
      if (stop_at_corners_)
      {
        // Stop cleanly at sharp corners (>35 deg) instead of curving early;
        // once within 0.28m of the apex, advance target onto the outgoing leg
        // so the controller spins in place and departs straight.
        const double corner_d = route_.nextCornerDist(ahead, 0.61, 0.28);
        if (corner_d > 0.0 && corner_d < ahead - 0.05)
        {
          ahead = corner_d;
          stopping_at_corner = true;
        }
      }
      local_target_pt_ = routePt(ahead);

      // Track whether the final route endpoint itself is occupied in live GridMap.
      Eigen::Vector3d end_eval = end_pt_;
      if (flat_follow_odom_z_) end_eval.z() = odom_pos_.z();
      const double end_yaw = estimateYawFromSegment(
          routePt(std::max(0.0, route_.remaining() - 0.30)), end_eval);
      const bool final_end_occ =
          (route_.remaining() <= planning_horizon_ + 0.5) && ptOccupied(end_eval, end_yaw);
      if (!final_end_occ)
      {
        final_goal_occupied_clamped_ = false;
        clamped_settled_since_ = -1.0;
      }

      // A local goal on the far edge of a box forces SCAN to return too
      // soon. Try a parallel exit on straight flat sections only. The full
      // optimized curve must still pass admissible() before publication.
      const Eigen::Vector3d origin = routePt(0.);
      const Eigen::Vector3d delta = local_target_pt_ - origin;
      const double length = delta.head<2>().norm();
      if (length > 1.0 && length >= 0.99 * ahead &&
          (flat_follow_odom_z_ || std::abs(delta.z()) < 0.08))
      {
        const Eigen::Vector3d tangent(delta.x()/length, delta.y()/length, 0.);
        const Eigen::Vector3d normal(-tangent.y(), tangent.x(), 0.);
        const double yaw = std::atan2(delta.y(), delta.x());
        auto occupied = [&](double d, double offset) {
          return ptOccupied(routePt(d) + offset * normal, yaw);
        };
        double first = -1., last = -1.;
        for (double d = 0.; d <= ahead; d += 0.05)
        {
          if (!occupied(d, 0.)) continue;
          if (first < 0.) first = d;
          last = d;
        }
        if (first >= 0.)
        {
          const double side = (start_pt_ - origin).dot(normal) < -0.04 ? -1. : 1.;
          const double exit = std::min(ahead, std::max(1.15, last + 0.15));
          for (double offset : {0.48 * side, 0.68 * side, 0.78 * side,
                                -0.48 * side, -0.68 * side, -0.78 * side})
          {
            if (max_detour_xy_ > 0. && std::abs(offset) > max_detour_xy_) continue;
            bool clear = true;
            for (double d = first; clear && d < exit; d += 0.04)
              clear = !occupied(d, offset);
            if (!clear || occupied(exit, offset)) continue;
            local_target_pt_ = routePt(exit) + offset * normal;
            local_target_vel_ = tangent * (0.65 * max_vel);
            if (flat_follow_odom_z_) local_target_vel_.z() = 0.0;
            return;
          }
        }
      }

      setVelocityForDistance(ahead, stopping_at_corner);

      // Automatic occupied-target recovery: if the local target (or a clicked
      // waypoint) falls inside a live obstacle, shift laterally, skip forward
      // to the next clear point on the route, or clamp to the nearest reachable
      // free point before the obstacle so the robot advances and keeps replanning.
      const double target_yaw = estimateYawFromSegment(
          routePt(std::max(0.0, ahead - 0.30)), local_target_pt_);
      if (ptOccupied(local_target_pt_, target_yaw))
      {
        const double max_lat = max_detour_xy_ > 0.05 ? max_detour_xy_ : 0.85;
        const Eigen::Vector3d t_hat = routeTangent(ahead);
        const Eigen::Vector3d n_hat(-t_hat.y(), t_hat.x(), 0.0);
        const double side = (start_pt_ - routePt(0.)).dot(n_hat) < -0.04 ? -1. : 1.;

        // Tier 1: lateral bypass right around the occupied local target
        for (double mag : {0.18, 0.32, 0.48, 0.64, 0.80})
        {
          if (mag > max_lat) continue;
          for (double sgn : {side, -side})
          {
            const Eigen::Vector3d cand = local_target_pt_ + (mag * sgn) * n_hat;
            const double yaw = estimateYawFromSegment(start_pt_, cand);
            if (!ptOccupied(cand, yaw))
            {
              local_target_pt_ = cand;
              setVelocityForDistance(ahead, route_.remaining() - ahead < 0.25);
              RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                   "[M20_TARGET_RECOVERY] Target occupied at ahead=%.2fm; shifted laterally by %.2fm",
                                   ahead, mag * sgn);
              return;
            }
          }
        }

        // Tier 2: skip forward along the route to the next clear point (replan onward)
        const double max_fwd = std::min(route_.remaining(), ahead + 3.0);
        for (double d = ahead + 0.15; d <= max_fwd + 1e-6; d += 0.15)
        {
          const Eigen::Vector3d base = routePt(d);
          const Eigen::Vector3d td = routeTangent(d);
          const Eigen::Vector3d nd(-td.y(), td.x(), 0.0);
          for (double off : {0.0, 0.25 * side, -0.25 * side, 0.48 * side, -0.48 * side,
                             0.70 * side, -0.70 * side})
          {
            if (std::abs(off) > max_lat) continue;
            const Eigen::Vector3d cand = base + off * nd;
            const double yaw = estimateYawFromSegment(routePt(std::max(0.0, d - 0.30)), cand);
            if (!ptOccupied(cand, yaw))
            {
              local_target_pt_ = cand;
              setVelocityForDistance(d, false);
              route_.noteOccupiedSkip(route_.progress() + d);
              RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                   "[M20_TARGET_RECOVERY] Waypoint occupied at ahead=%.2fm; skipped forward to d=%.2fm (lat=%.2fm)",
                                   ahead, d, off);
              return;
            }
          }
        }

        // Tier 3: pull back to the farthest reachable free point before the obstacle
        for (double d = ahead - 0.15; d >= 0.25; d -= 0.15)
        {
          const Eigen::Vector3d base = routePt(d);
          const Eigen::Vector3d td = routeTangent(d);
          const Eigen::Vector3d nd(-td.y(), td.x(), 0.0);
          for (double off : {0.0, 0.20 * side, -0.20 * side, 0.42 * side, -0.42 * side,
                             0.65 * side, -0.65 * side})
          {
            if (std::abs(off) > max_lat) continue;
            const Eigen::Vector3d cand = base + off * nd;
            // Never pull back to a point behind the robot's current pose along the route
            if (td.head<2>().norm() > 1e-4 &&
                (cand - odom_pos_).head<2>().dot(td.head<2>().normalized()) <= 0.20)
              continue;
            const double yaw = estimateYawFromSegment(start_pt_, cand);
            if (!ptOccupied(cand, yaw))
            {
              local_target_pt_ = cand;
              local_target_vel_.setZero();
              if (final_end_occ)
              {
                final_goal_occupied_clamped_ = true;
                clamped_final_pt_ = local_target_pt_;
              }
              RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                   "[M20_TARGET_RECOVERY] Target occupied; clamped to nearest reachable point d=%.2fm (lat=%.2fm, final_occ=%d)",
                                   d, off, final_end_occ ? 1 : 0);
              return;
            }
          }
        }

        if (final_end_occ && route_.remaining() <= 1.8)
        {
          final_goal_occupied_clamped_ = true;
          clamped_final_pt_ = odom_pos_;
        }
      }
      return;
    }
    const double duration = planner_manager_->global_data_.global_duration_;
    double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    double t_proj = 0.0;
    double min_dist_to_start = 9999.0;
    for (double t = 0.0; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist_to_start = (pos_t - start_pt_).norm();
      if (dist_to_start < min_dist_to_start)
      {
        min_dist_to_start = dist_to_start;
        t_proj = t;
      }
    }

    double target_t = duration;
    double total_dist = 0.0;
    bool target_found = false;
    Eigen::Vector3d prev_pos = planner_manager_->global_data_.getPosition(t_proj);
    local_target_pt_ = end_pt_;

    for (double t = t_proj; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      total_dist += (pos_t - prev_pos).norm();
      if (total_dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        target_found = true;
        break;
      }
      prev_pos = pos_t;
    }
    planner_manager_->global_data_.last_progress_time_ = target_found ? target_t : duration;

    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      for (double dt = 0.0; dt <= duration; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= duration)
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, t_proj))
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target was adjusted to a nearby collision-free point");
        target_t = adjusted_t;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target is in collision and no nearby free target was found");
      }
    }

    const double braking_distance = max_acc > 1e-6
        ? (max_vel * max_vel) / (2.0 * max_acc)
        : std::numeric_limits<double>::infinity();
    if ((end_pt_ - local_target_pt_).norm() < braking_distance)
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }
  }

} // namespace scan_planner
