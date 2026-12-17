#pragma once

#include <cmath>
#include <Eigen/Core>

namespace LI2Sup {

// Only used before the first map frame. Welford updates require constant memory.
struct StaticImuWindow {
  int count = 0;
  double first = 0, last = 0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero(), gyro = Eigen::Vector3d::Zero();
  double acc_m2 = 0, gyro_m2 = 0;

  bool add(double t, const Eigen::Vector3d& a, const Eigen::Vector3d& w, bool check) {
    if (!std::isfinite(t) || !a.allFinite() || !w.allFinite() ||
        (check && ((count && (t <= last || t - last > 0.05)) || w.norm() > 0.06))) {
      *this = {};
      return false;
    }
    if (!count++) first = t;
    last = t;
    const Eigen::Vector3d da = a - acc, dw = w - gyro;
    acc += da / count;
    gyro += dw / count;
    acc_m2 += da.dot(a - acc);
    gyro_m2 += dw.dot(w - gyro);
    return true;
  }

  bool stationary(double gravity) const {
    return count > 0 && std::abs(acc.norm() - gravity) < 0.6 &&
           gyro.norm() < 0.035 && acc_m2 < count * 0.35 * 0.35 &&
           gyro_m2 < count * 0.025 * 0.025;
  }
};

}  // namespace LI2Sup
