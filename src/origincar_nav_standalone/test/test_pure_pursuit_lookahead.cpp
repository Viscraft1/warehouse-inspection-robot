#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#define private public
#include "origincar_nav_standalone/origincar_ackermann_pure_pursuit_controller.hpp"
#undef private

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{

geometry_msgs::msg::Quaternion quatFromYaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw = 0.0)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "map";
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.orientation = quatFromYaw(yaw);
  return msg;
}

double distance(
  const geometry_msgs::msg::PoseStamped & lhs,
  const geometry_msgs::msg::PoseStamped & rhs)
{
  const double dx = lhs.pose.position.x - rhs.pose.position.x;
  const double dy = lhs.pose.position.y - rhs.pose.position.y;
  return std::hypot(dx, dy);
}

std::vector<geometry_msgs::msg::PoseStamped> makePath(
  std::initializer_list<geometry_msgs::msg::PoseStamped> poses)
{
  return std::vector<geometry_msgs::msg::PoseStamped>(poses);
}

origincar_nav_standalone::OrigincarAckermannPurePursuitController makeController()
{
  origincar_nav_standalone::OrigincarAckermannPurePursuitController controller;
  controller.min_lookahead_distance_ = 0.5;
  controller.max_lookahead_distance_ = 2.0;
  controller.lookahead_ratio_ = 0.6;
  controller.curve_detection_window_distance_ = 0.20;
  controller.curve_curvature_threshold_ = 0.5;
  controller.curve_min_turn_angle_ = 0.2;
  controller.curve_turn_consistency_ratio_ = 0.0;
  controller.curve_slowdown_min_factor_ = 0.35;
  return controller;
}

}  // namespace

TEST(PurePursuitLookahead, UsesNominalPointOnLongPath)
{
  auto controller = makeController();
  const auto robot = pose(0.0, 0.0);
  const auto plan = makePath({
    pose(0.0, 0.0),
    pose(0.4, 0.0),
    pose(0.7, 0.0),
    pose(1.0, 0.0),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 0.9);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 0.9, true);

  EXPECT_NEAR(target.pose.position.x, 1.0, 1.0e-9);
  EXPECT_NEAR(target.pose.position.y, 0.0, 1.0e-9);
  EXPECT_GE(distance(target, robot), 0.9);
}

TEST(PurePursuitLookahead, ExtendsTerminalYawWhenRemainingPathIsShort)
{
  auto controller = makeController();
  const auto robot = pose(0.0, 0.0);
  const auto plan = makePath({
    pose(0.0, 0.0),
    pose(0.3, 0.0, 0.0),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 1.0);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 1.0, true);

  EXPECT_GT(target.pose.position.x, plan.back().pose.position.x);
  EXPECT_NEAR(target.pose.position.y, 0.0, 1.0e-9);
  EXPECT_GE(distance(target, robot), 1.0);
}

TEST(PurePursuitLookahead, ShortCurvedTailDoesNotReturnNearRealPoint)
{
  auto controller = makeController();
  const auto robot = pose(0.0, 0.0);
  const auto plan = makePath({
    pose(0.0, 0.0, 0.0),
    pose(0.18, 0.0, 0.0),
    pose(0.25, 0.12, M_PI_2),
    pose(0.25, 0.30, M_PI_2),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 1.0);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 1.0, true);

  EXPECT_GE(distance(target, robot), 1.0);
  EXPECT_GT(target.pose.position.y, plan.back().pose.position.y);
}

TEST(PurePursuitLookahead, CurveDetectedBeforeMinimumLookaheadClampsToMinimumPoint)
{
  auto controller = makeController();
  const auto robot = pose(0.0, 0.55);
  const auto plan = makePath({
    pose(0.0, 1.0, -M_PI_2),
    pose(0.0, 0.8, -M_PI_2),
    pose(0.0, 0.65, -M_PI_2),
    pose(0.0, 0.55, -M_PI_2),
    pose(0.0, 0.45, -M_PI_2),
    pose(0.0, 0.30, -M_PI_2),
    pose(0.0, 0.15, -M_PI_2),
    pose(0.0, 0.0, 0.0),
    pose(0.15, 0.0, 0.0),
    pose(0.30, 0.0, 0.0),
    pose(0.45, 0.0, 0.0),
    pose(0.60, 0.0, 0.0),
    pose(0.75, 0.0, 0.0),
    pose(0.90, 0.0, 0.0),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 0.86);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 0.86, true);

  ASSERT_EQ(window.min_lookahead_idx, 7u);
  ASSERT_EQ(window.nominal_lookahead_idx, 12u);
  EXPECT_NEAR(target.pose.position.x, plan[window.min_lookahead_idx].pose.position.x, 1.0e-9);
  EXPECT_NEAR(target.pose.position.y, plan[window.min_lookahead_idx].pose.position.y, 1.0e-9);
  EXPECT_LT(distance(target, robot), distance(plan[window.nominal_lookahead_idx], robot));
  EXPECT_GE(distance(target, robot), controller.min_lookahead_distance_);
}

TEST(PurePursuitLookahead, CurveTargetUsesActualCurveStartInsideDetectionWindow)
{
  auto controller = makeController();
  controller.curve_detection_window_distance_ = 0.55;
  const auto robot = pose(0.0, 0.0);
  const auto plan = makePath({
    pose(0.00, 0.00, 0.0),
    pose(0.25, 0.00, 0.0),
    pose(0.45, 0.00, 0.0),
    pose(0.60, 0.00, 0.0),
    pose(0.75, 0.00, 0.0),
    pose(0.75, 0.15, M_PI_2),
    pose(0.75, 0.30, M_PI_2),
    pose(0.75, 0.45, M_PI_2),
    pose(0.75, 0.70, M_PI_2),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 0.9);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 0.9, true);
  const auto curve = controller.analyzeCurveAhead(plan, 1);

  ASSERT_EQ(window.min_lookahead_idx, 3u);
  ASSERT_TRUE(curve.detected);
  EXPECT_EQ(curve.curve_index, 4u);
  EXPECT_NEAR(target.pose.position.x, plan[curve.curve_index].pose.position.x, 1.0e-9);
  EXPECT_NEAR(target.pose.position.y, plan[curve.curve_index].pose.position.y, 1.0e-9);
  EXPECT_LT(distance(target, robot), distance(plan[window.nominal_lookahead_idx], robot));
  EXPECT_GE(distance(target, robot), controller.min_lookahead_distance_);
}

TEST(PurePursuitLookahead, ReverseCheckKeepsTerminalFallbackWithoutExtension)
{
  auto controller = makeController();
  const auto robot = pose(0.0, 0.0);
  const auto plan = makePath({
    pose(0.0, 0.0),
    pose(0.3, 0.0),
  });

  const auto window =
    controller.lookaheadWindow(plan, robot, controller.closestPoseIndex(plan, robot), 1.0);
  const auto target = controller.getLookaheadPoint(plan, robot, window, 1.0, false);

  EXPECT_NEAR(target.pose.position.x, plan.back().pose.position.x, 1.0e-9);
  EXPECT_NEAR(target.pose.position.y, plan.back().pose.position.y, 1.0e-9);
}
