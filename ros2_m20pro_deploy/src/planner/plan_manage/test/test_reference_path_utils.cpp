#include <limits>

#include <gtest/gtest.h>

#include <plan_manage/reference_path_utils.h>
#include <plan_manage/m20_route.h>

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

}  // namespace
