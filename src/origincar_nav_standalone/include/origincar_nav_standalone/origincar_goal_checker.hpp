#ifndef ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GOAL_CHECKER_HPP_
#define ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GOAL_CHECKER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace origincar_nav_standalone
{

// Nav2 官方 SimpleGoalChecker 默认带有 stateful 语义：一旦先满足 xy，
// 后续只继续检查 yaw。这与本项目控制器内部“位置和朝向同时满足才到点”
// 的判定不一致，因此需要一个和控制器完全同源的 GoalChecker。
class OrigincarGoalChecker
{
public:
  OrigincarGoalChecker() = default;
  ~OrigincarGoalChecker() = default;

  void initialize(
    rclcpp::Node * node,
    const std::string & plugin_name);

  void reset();

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity);

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance);

private:
  std::string scopedParam(const std::string & param_name) const;

  rclcpp::Node * node_{nullptr};
  std::string plugin_name_;
  double goal_tolerance_{0.08};
  double yaw_goal_tolerance_{1.05};
};

}  // namespace origincar_nav_standalone

#endif  // ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GOAL_CHECKER_HPP_
