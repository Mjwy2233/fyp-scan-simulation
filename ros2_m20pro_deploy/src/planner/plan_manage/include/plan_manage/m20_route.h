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

  // A target position and tangent alone need not describe the intervening
  // bend. Keep the ordered geometry when the live map allows it.
  bool flatBend(double length, double window) const
  {
    const double s0 = std::max(0., progress_ - std::max(.5, window));
    const double s1 = std::min(arc_.back(), progress_ + length + window);
    const Point origin = at(s0);
    const Point d = at(s1) - origin;
    if (d.norm() < 0.6 || std::abs(d.z()) > 0.05) return false;
    double deviation = 0.;
    for (size_t i = segment(s0) + 1; i < arc_.size() && arc_[i] < s1; ++i)
    {
      const Point offset = points_[i] - origin;
      if (std::abs(offset.z()) > 0.05) return false;
      deviation = std::max(deviation, (offset - d * offset.dot(d) / d.squaredNorm()).norm());
    }
    return deviation > 0.075;
  }

  // On a flight or the transition to a landing, sample the ordered 3-D
  // reference only for supported, consistently graded legs. Never bridge
  // opposite grades or a nearly vertical discontinuity with one candidate.
  bool gradedLeg(double length) const
  {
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

  Point ahead(double dist) const { return at(progress_ + dist); }
};
}
