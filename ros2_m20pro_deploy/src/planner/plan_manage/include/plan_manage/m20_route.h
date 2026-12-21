#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace scan_planner
{
struct ClimbProfile
{
  double start, finish, peak, acc, up, down, duration, distance;

  // Traverse the straight run with a bounded acceleration. Reserve room
  // past this local horizon for braking before the actual landing.
  bool plan(double dist, double room, double initial, double cruise,
            double landing, double acceleration)
  {
    if (dist < .5 || acceleration <= 0. || cruise <= landing) return false;
    distance = dist;
    acc = acceleration;
    start = initial;
    finish = std::min({cruise, std::sqrt(landing*landing+2.*acc*std::max(0.,room-dist)),
                       std::sqrt(start*start+2.*acc*dist)});
    if (start*start > finish*finish+2.*acc*dist) return false;
    peak = std::max(start, std::min(cruise, std::sqrt(acc*dist+.5*(start*start+finish*finish))));
    up = (peak-start)/acc;
    down = (peak-finish)/acc;
    duration = (dist + .5*acc*(up*up+down*down))/peak;
    return std::isfinite(duration) && duration >= .5;
  }

  double at(double t) const
  {
    if (t < up) return t*(start+.5*acc*t);
    const double left = duration-t;
    if (left < down) return distance-left*(finish+.5*acc*left);
    return peak*t-.5*acc*up*up;
  }
};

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
  bool flat_mode_{false};
  double occupied_skip_s_{0};
  double goal_tolerance_{0.12};

  size_t segment(double s) const
  {
    return std::upper_bound(arc_.begin() + 1, arc_.end() - 1, s) - arc_.begin() - 1;
  }

public:
  void setFlatMode(bool flat) { flat_mode_ = flat; }
  bool flatMode() const { return flat_mode_; }
  void setGoalTolerance(double tol) { goal_tolerance_ = std::max(0.12, tol); }
  double goalTolerance() const { return goal_tolerance_; }
  double progress() const { return progress_; }
  double totalLength() const { return arc_.empty() ? 0. : arc_.back(); }
  void noteOccupiedSkip(double target_s)
  {
    if (!arc_.empty())
      occupied_skip_s_ = std::max(occupied_skip_s_, std::clamp(target_s, 0., arc_.back()));
  }

  void reset(const std::vector<Point>& pts, double now)
  {
    points_ = pts;
    arc_.assign(pts.size(), 0.);
    for (size_t i = 1; i < pts.size(); ++i)
      arc_[i] = arc_[i-1] + (pts[i] - pts[i-1]).norm();
    progress_ = last_progress_ = 0.;
    occupied_skip_s_ = 0.;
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
    const double limit = std::min(arc_.back(), std::max(progress_ + 0.85, occupied_skip_s_));
    auto distSq = [&](const Point& a, const Point& b) {
      return flat_mode_ ? (a - b).head<2>().squaredNorm() : (a - b).squaredNorm();
    };
    double best = distSq(at(progress_), pos);
    for (size_t i = segment(progress_); i + 1 < points_.size() && arc_[i] < limit; ++i)
    {
      const Point d = points_[i+1] - points_[i];
      double s_proj = arc_[i];
      if (flat_mode_)
      {
        const double seg_xy = d.head<2>().norm();
        const double seg_arc = std::max(1e-9, arc_[i+1] - arc_[i]);
        const double ratio = seg_xy > 1e-9
            ? std::clamp((pos - points_[i]).head<2>().dot(d.head<2>()) / (seg_xy * seg_xy), 0., 1.)
            : 0.;
        s_proj = arc_[i] + ratio * seg_arc;
      }
      else
      {
        s_proj = arc_[i] + (pos - points_[i]).dot(d) / std::max(1e-9, d.norm());
      }
      const double s = std::clamp(s_proj,
                                  std::max(progress_, arc_[i]), std::min(limit, arc_[i+1]));
      const double dist = distSq(at(s), pos);
      if (dist < best) { progress_ = s; best = dist; }
    }
    if (progress_ >= occupied_skip_s_ - 0.05) occupied_skip_s_ = 0.;
    if (progress_ - last_progress_ >= 0.10)
    {
      last_progress_ = progress_;
      progress_time_ = now;
    }
    const Point err = points_.back() - pos;
    if (now - last_update_ > 0.30 || now < last_update_) settled_since_ = -1.;
    last_update_ = now;
    const bool relaxed = goal_tolerance_ > 0.20;
    const double rem_tol = relaxed ? (goal_tolerance_ + 0.35) : 0.24;
    const double settle_sec = relaxed ? 0.10 : 0.40;
    const bool speed_ok = relaxed ? true : (speed < 0.06 && std::abs(yaw_rate) < 0.12);
    if (remaining() > rem_tol || err.head<2>().norm() > goal_tolerance_ ||
        (!flat_mode_ && std::abs(err.z()) > 0.18) || !speed_ok)
    {
      settled_since_ = -1.;
      return false;
    }
    if (settled_since_ < 0.) settled_since_ = now;
    return now - settled_since_ >= settle_sec;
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
      bool clear = (flat_mode_ ? d.head<2>().norm() : d.norm()) > 0.35;
      for (size_t i = segment(progress_) + 1; clear && i < arc_.size() && arc_[i] < end; ++i)
      {
        const Point offset = points_[i] - a;
        if (flat_mode_)
        {
          const Eigen::Vector2d d2 = d.head<2>();
          const Eigen::Vector2d o2 = offset.head<2>();
          const Eigen::Vector2d err2 = o2 - d2 * std::clamp(o2.dot(d2) / std::max(1e-9, d2.squaredNorm()), 0., 1.);
          clear = err2.norm() <= 0.35;
        }
        else
        {
          const Point err = offset - d * std::clamp(offset.dot(d) / d.squaredNorm(), 0., 1.);
          clear = err.head<2>().norm() <= 0.30 && std::abs(err.z()) <= 0.12;
        }
      }
      if (clear) break;
      end -= 0.15;
    }
    return end - progress_;
  }

  // A target position and tangent alone need not describe the intervening
  // bend. Keep the ordered geometry when the live map allows it.
  bool flatBend(double length, double window) const
  {
    const double s0 = std::max(0., progress_ - std::max(.5, window));
    const double s1 = std::min(arc_.back(), progress_ + length + window);
    const Point origin = at(s0);
    const Point d = at(s1) - origin;
    if ((flat_mode_ ? d.head<2>().norm() : d.norm()) < 0.6 || (!flat_mode_ && std::abs(d.z()) > 0.05))
      return false;
    double deviation = 0.;
    for (size_t i = segment(s0) + 1; i < arc_.size() && arc_[i] < s1; ++i)
    {
      const Point offset = points_[i] - origin;
      if (!flat_mode_ && std::abs(offset.z()) > 0.05) return false;
      if (flat_mode_)
      {
        const Eigen::Vector2d d2 = d.head<2>();
        const Eigen::Vector2d o2 = offset.head<2>();
        deviation = std::max(deviation, (o2 - d2 * o2.dot(d2) / std::max(1e-9, d2.squaredNorm())).norm());
      }
      else
      {
        deviation = std::max(deviation, (offset - d * offset.dot(d) / d.squaredNorm()).norm());
      }
    }
    return deviation > 0.075;
  }

  // On a flight or the transition to a landing, sample the ordered 3-D
  // reference only for supported, consistently graded legs. Never bridge
  // opposite grades or a nearly vertical discontinuity with one candidate.
  bool gradedLeg(double length) const
  {
    if (flat_mode_) return false;
    // Include one half-body at either end so a splice exactly on a
    // landing edge cannot drop the grade profile for a single cycle.
    const double begin = std::max(0., progress_ - .5);
    const double end = std::min(arc_.back(), progress_ + length + .5);
    const double rise = at(end).z() - at(begin).z();
    if (std::abs(rise) < .08) return false;
    Point a = at(begin);
    for (size_t i = segment(begin) + 1; i < arc_.size(); ++i)
    {
      const Point b = at(std::min(arc_[i], end));
      const Point d = b - a;
      if (d.z() * std::copysign(1., rise) < -.01 ||
          std::abs(d.z()) > .80*d.head<2>().norm() + .001)
        return false;
      if (arc_[i] >= end) break;
      a = b;
    }
    return true;
  }

  // Stop the accelerated profile at the first change of pitch or turn.
  // Return 3-D arc length and the conversion from horizontal to arc speed.
  double straightAscent(double& scale) const
  {
    if (flat_mode_) return 0.;
    const size_t first = segment(progress_);
    const Point d = points_[first+1] - points_[first];
    const double run = d.head<2>().norm();
    if (run < .04 || d.z() < .18*run || d.z() > .70*run) return 0.;
    scale = d.norm()/run;
    double end = arc_[first+1];
    for (size_t i = first+1; i+1 < points_.size(); ++i)
    {
      const Point step = points_[i+1]-points_[i];
      const double xy = step.head<2>().norm();
      if (xy < .04 || step.head<2>().dot(d.head<2>()) < .995*run*xy ||
          std::abs(step.z()/xy-d.z()/run) > .09) break;
      end = arc_[i+1];
    }
    return end-progress_;
  }

  Point rounded(double offset, double window) const
  {
    const double s = std::clamp(progress_ + offset, 0., arc_.back());
    window = std::min({window, s, arc_.back() - s});
    Point result = Point::Zero();
    for (int i = -8; i <= 8; ++i)
      result += at(s + window * i / 8.);
    return result / 17.;
  }

  // Estimate curvature over the footprint, not between adjacent grid points.
  double peakCurvature(double length, double span) const
  {
    double peak = 0.;
    if (!(span > 0.)) return peak;
    const double end = std::min(remaining(), length + span);
    for (double s = 0.; s + 2.*span <= end; s += span/2.)
    {
      // Use the same kernel for all three samples. Shrinking it at just
      // one endpoint creates artificial curvature even on a circular arc.
      const double w = std::max(0., std::min({span, progress_+s, remaining()-s-2.*span}));
      const Point a = rounded(s, w);
      const Point b = rounded(s + span, w);
      const Point c = rounded(s + 2.*span, w);
      const Point u = b-a, v = c-b;
      const double denom = u.norm()*v.norm()*(c-a).norm();
      if (denom > 1e-6)
        peak = std::max(peak, 2.*std::abs(u.x()*v.y() - u.y()*v.x())/denom);
    }
    return peak;
  }

  // Find the first significant corner (> angle_rad) along the upcoming route
  // within (min_dist, max_dist] so the robot can brake cleanly at the apex,
  // turn in place, and then depart straight down the next leg without early turning.
  double nextCornerDist(double max_dist, double angle_rad = 0.61, double min_dist = 0.28) const
  {
    if (arc_.size() < 3 || max_dist <= min_dist) return -1.0;
    const double s_start = progress_ + min_dist;
    const double s_end = std::min(arc_.back() - 0.15, progress_ + max_dist);
    if (s_start >= s_end) return -1.0;
    const double cos_thresh = std::cos(angle_rad);
    double peak_s = -1.0;
    double worst_cos = cos_thresh;
    bool in_corner = false;
    for (double s = s_start; s <= s_end; s += 0.10)
    {
      const double s_prev = std::max(0.0, s - 0.35);
      const double s_next = std::min(arc_.back(), s + 0.35);
      const Eigen::Vector2d v_in = (at(s) - at(s_prev)).head<2>();
      const Eigen::Vector2d v_out = (at(s_next) - at(s)).head<2>();
      const double n1 = v_in.norm(), n2 = v_out.norm();
      if (n1 < 0.08 || n2 < 0.08) continue;
      const double cos_a = v_in.dot(v_out) / (n1 * n2);
      if (cos_a < cos_thresh)
      {
        in_corner = true;
        if (cos_a < worst_cos)
        {
          worst_cos = cos_a;
          peak_s = s;
        }
      }
      else if (in_corner)
      {
        // Finished scanning the first corner cluster; return its apex.
        break;
      }
    }
    return peak_s > 0.0 ? (peak_s - progress_) : -1.0;
  }

  Point ahead(double dist) const { return at(progress_ + dist); }
};
}
