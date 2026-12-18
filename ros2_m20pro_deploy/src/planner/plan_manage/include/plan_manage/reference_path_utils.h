#ifndef PLAN_MANAGE_REFERENCE_PATH_UTILS_H
#define PLAN_MANAGE_REFERENCE_PATH_UTILS_H

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <nav_msgs/msg/path.hpp>

namespace scan_planner
{

// Braking can produce several consecutive sub-0.1 mm chords, even
// before the last sample. Use the approach tangent for those chords so
// the future collision footprint does not snap to the current odometry yaw.
template <typename Curve>
inline Eigen::Vector3d sweepOrigin(Curve& curve, double start, double t,
                                   const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
  if (t > start && (b-a).head<2>().squaredNorm() < 1e-8)
    return curve.evaluateDeBoorT(std::max(start, t - 0.20));
  return a;
}

// A wheel-legged platform cannot realize a 3-D detour over a blockade.
// Compare with the requested body-height polyline, including intermediate
// positions on long segments, so waypoint sampling density is immaterial.
inline bool withinReferenceCorridor(const Eigen::Vector3d& sample,
                                    const std::vector<Eigen::Vector3d>& path,
                                    double max_xy, double max_z)
{
  if (!sample.allFinite()) return false;
  for (size_t i = 1; i < path.size(); ++i)
  {
    const Eigen::Vector3d d = path[i] - path[i - 1];
    const Eigen::Vector3d offset = sample - path[i - 1];
    const double t = std::clamp(offset.head<2>().dot(d.head<2>()) /
                                std::max(1e-10, d.head<2>().squaredNorm()), 0.0, 1.0);
    const Eigen::Vector3d err = offset - t * d;
    if (err.head<2>().squaredNorm() <= max_xy * max_xy && std::abs(err.z()) <= max_z)
      return true;
  }
  return false;
}

inline bool prepareReferenceWaypoints(
    const nav_msgs::msg::Path &path,
    double body_height,
    double min_distance,
    std::vector<Eigen::Vector3d> &waypoints,
    std::string *error = nullptr)
{
  waypoints.clear();
  if (path.poses.empty())
  {
    if (error) *error = "reference path is empty";
    return false;
  }
  if (!std::isfinite(body_height) || !std::isfinite(min_distance) || min_distance < 0.0)
  {
    if (error) *error = "body height and minimum distance must be finite and non-negative";
    return false;
  }

  waypoints.reserve(path.poses.size());
  Eigen::Vector3d final_waypoint = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_waypoint;
  bool first = true;

  for (const auto &pose_stamped : path.poses)
  {
    const auto &position = pose_stamped.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z))
    {
      waypoints.clear();
      if (error) *error = "reference path contains a non-finite coordinate";
      return false;
    }

    Eigen::Vector3d waypoint(position.x, position.y, position.z + body_height);
    final_waypoint = waypoint;
    if (first || (waypoint - last_waypoint).norm() >= min_distance)
    {
      waypoints.push_back(waypoint);
      last_waypoint = waypoint;
      first = false;
    }
  }

  if ((waypoints.back() - final_waypoint).norm() > 1e-6)
    waypoints.push_back(final_waypoint);

  if (waypoints.size() < 2)
  {
    waypoints.clear();
    if (error) *error = "reference path requires at least two distinct points";
    return false;
  }
  return true;
}

}  // namespace scan_planner

#endif  // PLAN_MANAGE_REFERENCE_PATH_UTILS_H
