#ifndef ORIGINCAR_NAV_STANDALONE__ORIGINCAR_ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_
#define ORIGINCAR_NAV_STANDALONE__ORIGINCAR_ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"

namespace origincar_nav_standalone
{

class OrigincarAckermannPurePursuitController
{
public:
  OrigincarAckermannPurePursuitController() = default;
  ~OrigincarAckermannPurePursuitController() = default;

  void configure(
    rclcpp::Node * node,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf);

  void cleanup();
  void activate();
  void deactivate();

  void setPlan(const nav_msgs::msg::Path & path);

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

  bool isGoalReached() const;

  void setSpeedLimit(const double & speed_limit, const bool & percentage);

private:
  struct CurvePreview
  {
    bool detected{false};
    size_t curve_index{0};
    double distance_to_curve{0.0};
    double preview_distance{0.0};
    double curvature{0.0};
    double turn_angle{0.0};
    double speed_factor{1.0};
  };

  struct LookaheadWindow
  {
    size_t closest_idx{0};
    size_t min_lookahead_idx{0};
    size_t nominal_lookahead_idx{0};
    size_t scan_end_idx{0};
    double scan_distance{0.0};
  };

  std::string scopedParam(const std::string & param_name) const;
  void loadParameters();

  bool transformPose(
    const geometry_msgs::msg::PoseStamped & in_pose,
    const std::string & target_frame,
    geometry_msgs::msg::PoseStamped & out_pose) const;

  std::vector<geometry_msgs::msg::PoseStamped> transformedPlan(
    const nav_msgs::msg::Path & path,
    const std::string & target_frame) const;

  size_t closestPoseIndex(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & pose) const;

  LookaheadWindow lookaheadWindow(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & robot_pose,
    size_t closest_idx,
    double lookahead_distance) const;

  geometry_msgs::msg::PoseStamped getLookaheadPoint(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const LookaheadWindow & window,
    double lookahead_distance,
    bool allow_goal_extension) const;
  double terminalExtensionYaw(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan) const;
  CurvePreview analyzeCurveAhead(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    size_t start_idx) const;
  CurvePreview previewCurveAhead(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const LookaheadWindow & window) const;
  bool hasSustainedCurveAhead(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    size_t start_idx) const;
  double turnSpeedFactor(double steering_angle_degrees, bool require_threshold) const;
  double previewSpeedFactor(
    double turn_angle,
    double distance_to_curve,
    double preview_distance) const;

  double adaptiveLookaheadDistance(double current_speed) const;
  bool shouldReverse(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & robot_pose) const;
  double steeringAngle(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & target,
    const geometry_msgs::msg::PoseStamped & robot_pose) const;
  double targetLinearVelocity(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const geometry_msgs::msg::PoseStamped & goal_pose,
    double steering_angle_degrees,
    const CurvePreview & curve_preview);
  void publishDebug(
    const std::vector<geometry_msgs::msg::PoseStamped> & plan,
    const geometry_msgs::msg::PoseStamped & target_pose,
    bool goal_reached);

  rclcpp::Node * node_{nullptr};
  std::shared_ptr<tf2_ros::Buffer> tf_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_plan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_reached_pub_;

  std::string name_;
  std::string robot_base_frame_{"base_footprint"};
  std::string global_frame_{"map"};
  nav_msgs::msg::Path base_plan_;

  double min_lookahead_distance_{0.50};
  double max_lookahead_distance_{2.00};
  double lookahead_ratio_{0.60};
  double transform_tolerance_{0.20};
  double max_linear_velocity_{1.00};
  double max_reverse_velocity_{0.90};
  double accel_limit_per_cycle_{0.30};
  double decel_limit_per_cycle_{0.40};
  double speed_filter_alpha_{0.80};
  double decel_angle_threshold_{15.0};
  double decel_ratio_{0.40};
  double max_angular_vel_{0.50};
  double decel_velocity_threshold_{0.20};
  double wheelbase_{0.143};
  double max_steering_angle_degrees_{30.0};
  double curve_detection_window_distance_{0.35};
  double curve_curvature_threshold_{0.90};
  double curve_min_turn_angle_{0.45};
  double curve_turn_consistency_ratio_{0.70};
  double curve_slowdown_min_factor_{0.35};
  double reverse_lookahead_ratio_{1.00};
  double reverse_check_distance_{0.30};
  double goal_tolerance_{0.30};
  double yaw_goal_tolerance_{0.60};
  double lateral_error_threshold_{0.15};

  double current_velocity_{0.0};
  double filtered_linear_speed_{0.0};
  bool filtered_speed_initialized_{false};
  bool reverse_mode_{false};
  bool last_goal_reached_{false};
  bool last_command_goal_reached_{false};
};

}  // namespace origincar_nav_standalone

#endif  // ORIGINCAR_NAV_STANDALONE__ORIGINCAR_ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_
