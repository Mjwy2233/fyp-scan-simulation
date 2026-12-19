#include <limits>

#include <gtest/gtest.h>

#include <plan_manage/reference_path_utils.h>
#include <plan_manage/m20_route.h>
#include <plan_env/raycast.h>

namespace
{

geometry_msgs::msg::PoseStamped pose(double x, double y, double z)
{
  geometry_msgs::msg::PoseStamped result;
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.position.z = z;
  result.pose.orientation.w = 1.0;
  return result;
}

TEST(ReferencePathUtils, DetourEnvelopeUsesInterpolatedReferenceHeight)
{
  const std::vector<Eigen::Vector3d> route = {{0, 0, 0}, {3, 0, 1.5}, {3, 2, 1.5}};
  using scan_planner::withinReferenceCorridor;
  EXPECT_TRUE(withinReferenceCorridor({1.5, .5, .75}, route, .85, .35));
  EXPECT_FALSE(withinReferenceCorridor({1.5, .9, .75}, route, .85, .35));
  EXPECT_FALSE(withinReferenceCorridor({1.5, 0, 1.15}, route, .85, .35));
  EXPECT_TRUE(withinReferenceCorridor({3, 1, 1.5}, route, .85, .35));
}

TEST(ReferencePathUtils, RejectsEmptyAndSinglePointPaths)
{
  std::vector<Eigen::Vector3d> waypoints;
  std::string error;
  nav_msgs::msg::Path path;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());

  path.poses.push_back(pose(0.0, 0.0, 0.0));
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());
}

TEST(ReferencePathUtils, DownsamplesInThreeDimensionsAndPreservesFinalPoint)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.1),
      pose(0.0, 0.0, 0.1),
      pose(0.2, 0.0, 0.1),
      pose(0.4, 0.0, 0.1),
      pose(0.6, 0.0, 0.1),
      pose(0.7, 0.0, 0.1),
  };

  std::vector<Eigen::Vector3d> waypoints;
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 3u);
  EXPECT_NEAR(waypoints.front().z(), 0.5, 1e-9);
  EXPECT_NEAR(waypoints[1].x(), 0.6, 1e-9);
  EXPECT_NEAR(waypoints.back().x(), 0.7, 1e-9);
  EXPECT_NEAR(waypoints.back().z(), 0.5, 1e-9);

  path.poses = {pose(1.0, 2.0, 0.0), pose(1.0, 2.0, 0.6)};
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 2u);
  EXPECT_NEAR(waypoints.back().z(), 1.0, 1e-9);
}

TEST(ReferencePathUtils, RejectsNonFiniteCoordinates)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.0),
      pose(std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0),
  };

  std::vector<Eigen::Vector3d> waypoints;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  EXPECT_TRUE(waypoints.empty());
}

TEST(M20Route, StopsAtOriginalGoalOnFreshSamplesOnly)
{
  scan_planner::M20Route route;
  route.reset({{0.,0.,0.},{0.6,0.,0.}}, 0.);
  const Eigen::Vector3d goal(0.6, 0., 0.);
  EXPECT_FALSE(route.observe(goal, 0.4, 0., 0.1));
  EXPECT_FALSE(route.observe(goal, 0., 0.25, 0.2));
  EXPECT_FALSE(route.observe(goal, 0., 0., 0.3));
  EXPECT_FALSE(route.observe(goal, 0., 0., 1.0));  // gap resets dwell
  EXPECT_FALSE(route.observe({0.6,0.,0.25}, 0., 0., 1.1));
  EXPECT_FALSE(route.observe(goal, 0., 0., 1.2));
  EXPECT_FALSE(route.observe(goal, 0., 0., 1.4));
  EXPECT_TRUE(route.observe(goal, 0., 0., 1.65));
}

TEST(M20Route, OverlappingReturnDoesNotSkipOutboundLeg)
{
  scan_planner::M20Route route;
  route.reset({{0.,0.,0.},{3.,0.,0.},{3.,1.,0.},{0.,1.,0.},{0.,0.,0.}}, 0.);
  for (int i = 0; i <= 125; i++)
    EXPECT_FALSE(route.observe({0.,0.,0.}, 0., 0., 0.1*i));
  EXPECT_NEAR(route.remaining(), 8., 1e-6);
  EXPECT_TRUE(route.stalled(12.5));
  EXPECT_DOUBLE_EQ(route.lookahead(2.4), 2.4);
}

TEST(M20Route, ShortensBeforeLandingAndTracksBothDirections)
{
  std::vector<Eigen::Vector3d> pts{{0.,0.,0.},{2.,0.,1.},{2.,1.,1.},{0.,1.,2.}};
  for (int dir = 0; dir < 2; ++dir)
  {
    scan_planner::M20Route route;
    route.reset(pts, 0.);
    double t = 0.;
    for (size_t i = 0; i + 1 < pts.size(); ++i)
      for (int j = 0; j < 10; ++j)
      {
        EXPECT_FALSE(route.observe(pts[i] + 0.1*j*(pts[i+1]-pts[i]), 0.3, 0., t += 0.1));
        if (i == 0 && j == 6) { EXPECT_LT(route.lookahead(2.4), 1.7); }
      }
    EXPECT_LT(route.remaining(), 0.3);
    std::reverse(pts.begin(), pts.end());
  }
}

TEST(M20Route, RestrictsSmoothedCandidateToFlatTurns)
{
  scan_planner::M20Route route;
  route.reset({{0.,0.,0.}, {1.,0.,0.}, {2.,0.,0.}}, 0.);
  EXPECT_FALSE(route.flatBend(2., .22));
  EXPECT_NEAR(route.peakCurvature(2., .22), 0., 1e-8);
  route.reset({{0.,0.,0.}, {1.,0.,0.}, {1.,1.,.2}}, 0.);
  EXPECT_FALSE(route.flatBend(2., .22));
  route.reset({{0.,0.,0.}, {1.,0.,0.}, {1.,1.,0.}}, 0.);
  EXPECT_TRUE(route.flatBend(2., .22));
  EXPECT_LT(route.rounded(1., .22).x(), 1.);
  EXPECT_GT(route.rounded(1., .22).y(), 0.);
  EXPECT_NEAR(route.rounded(0., .22).norm(), 0., 1e-9);
  EXPECT_NEAR((route.rounded(2., .22)-Eigen::Vector3d(1.,1.,0.)).norm(), 0., 1e-9);
}

TEST(M20Route, CurvatureDependsOnGeometryAndNotTurnSign)
{
  for (double radius : {0.65, 1.15})
    for (double sign : {-1., 1.})
    {
      std::vector<Eigen::Vector3d> pts;
      for (int i = 0; i <= 60; ++i)
      {
        const double theta = i * std::acos(-1.) / 120.;
        pts.emplace_back(radius*std::sin(theta), sign*radius*(1.-std::cos(theta)), 0.);
      }
      scan_planner::M20Route route;
      route.reset(pts, 0.);
      EXPECT_TRUE(route.flatBend(route.remaining(), .22));
      EXPECT_NEAR(route.peakCurvature(route.remaining(), .22), 1./radius, .12);
    }
}

TEST(M20Route, OrderedGradeDoesNotBridgeReversalsOrVerticalSteps)
{
  scan_planner::M20Route route;
  for (double dz : {0.5, -0.5})
  {
    route.reset({{0.,0.,0.}, {1.,0.,dz}, {1.5,0.,dz}, {1.5,1.,dz}}, 0.);
    EXPECT_TRUE(route.gradedLeg(2.4));
    EXPECT_FALSE(route.flatBend(2.4, .22));
    route.reset({{0.,0.,0.}, {1.,0.,dz}, {1.5,0.,dz*.5}}, 0.);
    EXPECT_FALSE(route.gradedLeg(2.4));
    route.reset({{0.,0.,0.}, {0.,0.,dz}, {1.,0.,dz}}, 0.);
    EXPECT_FALSE(route.gradedLeg(2.4));
  }
}

TEST(M20Route, BrakingChordsRetainApproachYawBeforeLastSample)
{
  struct ReturnLeg {
    Eigen::Vector3d evaluateDeBoorT(double t) const {
      return {std::pow(1.-t, 3) * .11, 1.117, 0.};
    }
  } leg;
  for (double t : {.90, .95})
  {
    const auto a = leg.evaluateDeBoorT(t);
    const auto b = leg.evaluateDeBoorT(t+.05);
    ASSERT_LT((a-b).norm(), 1e-4);
    const auto start = scan_planner::sweepOrigin(leg, 0., t, a, b);
    EXPECT_GT(start.x()-b.x(), 1e-4);
    EXPECT_EQ(start.y(), b.y());
    EXPECT_TRUE(scan_planner::sweepOrigin(leg, t, t, a, b).isApprox(a));
  }
  const auto a = leg.evaluateDeBoorT(.5);
  EXPECT_TRUE(scan_planner::sweepOrigin(leg, 0., .5, a, leg.evaluateDeBoorT(.55)).isApprox(a));
}

TEST(M20Grid, RayStopsAtLandingVoxelEvenWithNearIntegerRoundoff)
{
  // Previously the first ray stepped to (0,-7,0), beyond y=-6, and
  // never reached its final voxel. Bound the test itself on regression.
  for (int axis = 0; axis < 3; ++axis)
  {
    for (double epsilon : {0., 1e-15, 1e-12, -.00001})
    {
      Eigen::Vector3d start = Eigen::Vector3d::Zero(), end = Eigen::Vector3d::Zero(), p;
      start[(axis+1)%3] = epsilon;
      end[axis] = 1.1;
      end[(axis+1)%3] = -5.9;
      RayCaster ray;
      ASSERT_TRUE(ray.setInput(start, end));
      const Eigen::Vector3d target = end.array().floor();
      int remaining = static_cast<int>((start.array().floor().matrix()-target).lpNorm<1>());
      while (remaining > 0)
      {
        ASSERT_TRUE(ray.step(p));
        EXPECT_EQ((p-target).lpNorm<1>(), remaining--);
      }
      EXPECT_FALSE(ray.step(p));
      EXPECT_TRUE(p.isApprox(target));
    }
  }
}

}  // namespace

TEST(M20Route, ClimbEndsAtLandingAndIgnoresDescendingFlight)
{
  scan_planner::M20Route route;
  std::vector<Eigen::Vector3d> pts{{0.,0.,0.},{1.,0.,.5},{3.,0.,1.5},{3.,1.,1.5},{0.,1.,3.}};
  double scale = 0.;
  route.reset(pts, 0.);
  EXPECT_NEAR(route.straightAscent(scale), 3.*std::sqrt(1.25), 1e-6);
  EXPECT_NEAR(scale, std::sqrt(1.25), 1e-6);
  std::reverse(pts.begin(), pts.end());
  route.reset(pts, 0.);
  EXPECT_DOUBLE_EQ(route.straightAscent(scale), 0.);
}

TEST(M20Route, ClimbPreservesSpliceAndBrakesBeforeTurn)
{
  scan_planner::ClimbProfile profile{};
  EXPECT_FALSE(profile.plan(.7, .7, .95, .78, .22, .40));
  ASSERT_TRUE(profile.plan(2.9, 2.9, .20, .78, .22, .40));
  EXPECT_DOUBLE_EQ(profile.peak, .78);
  EXPECT_DOUBLE_EQ(profile.finish, .22);
  EXPECT_NEAR(profile.at(0.), 0., 1e-6);
  EXPECT_NEAR(profile.at(profile.duration), 2.9, 1e-6);
  const double dt = profile.duration / 500.;
  double v = profile.start;
  for (int i = 1; i <= 500; ++i)
  {
    const double next = (profile.at(i*dt) - profile.at((i-1)*dt))/dt;
    EXPECT_GE(next, 0.);
    EXPECT_LE(next, .780001);
    EXPECT_LE(std::abs(next-v), .40*dt + 1e-6);
    v = next;
  }
  EXPECT_NEAR(v, profile.finish, .40*dt);
}
