#include <gtest/gtest.h>
#include "lio/static_imu.h"

using LI2Sup::StaticImuWindow;
using Vec = Eigen::Vector3d;

TEST(StaticImu, ContinuousGravityWindow) {
  StaticImuWindow window;
  const Vec gravity(0, 0, 9.81);
  for (int i = 0; i < 400; ++i)
    ASSERT_TRUE(window.add(i * 0.005, gravity, Vec::Zero(), true));
  EXPECT_TRUE(window.stationary(9.81));
  EXPECT_EQ(window.count, 400);
  EXPECT_FALSE(window.add(2.0, gravity, Vec(0., .08, 0.), true));
  EXPECT_EQ(window.count, 0);
  EXPECT_TRUE(window.add(2.01, gravity, Vec::Zero(), true));
  EXPECT_FALSE(window.add(2.10, gravity, Vec::Zero(), true));
  EXPECT_EQ(window.count, 0);
  EXPECT_FALSE(window.add(2.11, Vec(NAN, 0., 0.), Vec::Zero(), true));
}

TEST(StaticImu, RejectMotionEvenWithCorrectMeanGravity) {
  StaticImuWindow shake, spin, wrong_units;
  for (int i = 0; i < 400; ++i) {
    const double t = i * .005;
    shake.add(t, Vec(i % 2 ? .45 : -.45, 0, 9.81), Vec::Zero(), true);
    spin.add(t, Vec(0, 0, 9.81), Vec(.04, 0, 0), true);
    wrong_units.add(t, Vec(0, 0, 1), Vec::Zero(), true);
  }
  EXPECT_FALSE(shake.stationary(9.81));
  EXPECT_FALSE(spin.stationary(9.81));
  EXPECT_FALSE(wrong_units.stationary(9.81));
}
