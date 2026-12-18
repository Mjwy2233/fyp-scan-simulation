#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace scan_planner
{
// Arc length on the confirmed, ground-supported polyline. No global nearest
// point search: a returning flight of stairs can be very close in XY.
class M20Route
{
  using Point = Eigen::Vector3d;
  std::vector<Point> points_;
  std::vector<double> arc_;
  double progress_{0};
  double settled_since_{-1};
  double last_update_{-1};
  double last_progress_{0}, progress_time_{0};

  size_t segment(double s) const
  {
    return std::upper_bound(arc_.begin() + 1, arc_.end() - 1, s) - arc_.begin() - 1;
  }

public:
  void reset(const std::vector<Point>& pts, double now)
  {
    points_ = pts;
    arc_.assign(pts.size(), 0.);
    for (size_t i = 1; i < pts.size(); ++i)
      arc_[i] = arc_[i-1] + (pts[i] - pts[i-1]).norm();
    progress_ = last_progress_ = 0.;
    settled_since_ = last_update_ = -1.;
    progress_time_ = now;
  }

  double remaining() const { return arc_.back() - progress_; }
  double secondsWithoutProgress(double now) const { return now - progress_time_; }
  bool stalled(double now) const { return secondsWithoutProgress(now) > 12.; }

  Point at(double s) const
  {
    s = std::clamp(s, 0., arc_.back());
    const size_t i = segment(s);
    return points_[i] + (points_[i+1] - points_[i]) *
        ((s - arc_[i]) / std::max(1e-9, arc_[i+1] - arc_[i]));
  }

  // Call only on new odometry. Timers cannot make a stale pose "settle".
  bool observe(const Point& pos, double speed, double yaw_rate, double now)
  {
    const double limit = std::min(arc_.back(), progress_ + 0.85);
    double best = (at(progress_) - pos).squaredNorm();
    for (size_t i = segment(progress_); i + 1 < points_.size() && arc_[i] < limit; ++i)
    {
      const Point d = points_[i+1] - points_[i];
      const double s = std::clamp(arc_[i] + (pos - points_[i]).dot(d) / std::max(1e-9, d.norm()),
                                  std::max(progress_, arc_[i]), std::min(limit, arc_[i+1]));
      const double dist = (at(s) - pos).squaredNorm();
      if (dist < best) { progress_ = s; best = dist; }
    }
    if (progress_ - last_progress_ >= 0.10)
    {
      last_progress_ = progress_;
      progress_time_ = now;
    }
    const Point err = points_.back() - pos;
    if (now - last_update_ > 0.30 || now < last_update_) settled_since_ = -1.;
    last_update_ = now;
    if (remaining() > 0.24 || err.head<2>().norm() > 0.12 || std::abs(err.z()) > 0.18 ||
        !(speed < 0.06 && std::abs(yaw_rate) < 0.12))
    {
      settled_since_ = -1.;
      return false;
    }
    if (settled_since_ < 0.) settled_since_ = now;
    return now - settled_since_ >= 0.40;
  }

  // Shorten the lookahead at landings and bends where a straight chord
  // would cut the inside of the turn or interpolate through a floor.
  double lookahead(double horizon) const
  {
    const Point a = at(progress_);
    double end = std::min(arc_.back(), progress_ + horizon);
    while (end - progress_ > 0.75)
    {
      const Point d = at(end) - a;
      bool clear = d.norm() > 0.35;
      for (size_t i = segment(progress_) + 1; clear && i < arc_.size() && arc_[i] < end; ++i)
      {
        const Point offset = points_[i] - a;
        const Point err = offset - d * std::clamp(offset.dot(d) / d.squaredNorm(), 0., 1.);
        clear = err.head<2>().norm() <= 0.30 && std::abs(err.z()) <= 0.12;
      }
      if (clear) break;
      end -= 0.15;
    }
    return end - progress_;
  }

  Point ahead(double dist) const { return at(progress_ + dist); }
};
}
