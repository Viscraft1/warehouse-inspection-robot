#include "origincar_nav_standalone/origincar_ackermann_pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "angles/angles.h"
#include "origincar_nav_standalone/goal_reached_utils.hpp"
#include "origincar_nav_standalone/param_utils.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace origincar_nav_standalone
{
namespace
{

// 下面这些常量刻意保留 ROS1 参考实现中的数值写法，而不是换成更“现代”的
// M_PI 换算。参考文件里转向角先乘 57.3 变成度，输出 /cmd_vel 时再乘
// 0.0174533 转回弧度；这里照搬这个单位往返，避免出现细小但难追的行为差异。
constexpr double kReferenceRadiansToDegrees = 57.3;
constexpr double kReferenceDegreesToRadians = 0.0174533;
constexpr double kReferencePoseAdjustDistance = 0.25;
constexpr double kReferenceOrientationKp = 1.5;
constexpr double kReferenceGoalDecelDistance = 0.3;
constexpr double kReferenceMinApproachSpeed = 0.05;
constexpr double kReferenceYawSlowdownThreshold = 0.2;
constexpr double kReferenceMinTurnSpeedFactor = 0.2;
constexpr double kMinCurveSegmentLength = 1.0e-3;
constexpr double kCurveStartTurnDelta = 0.03;

// 由 yaw 角生成路径点朝向。控制器在终点延长虚拟前视点时会用到，
// 这样虚拟点既有位置，也有和路径末端一致的朝向信息。
geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

double poseDistance(
  const geometry_msgs::msg::PoseStamped & lhs,
  const geometry_msgs::msg::PoseStamped & rhs)
{
  const double dx = lhs.pose.position.x - rhs.pose.position.x;
  const double dy = lhs.pose.position.y - rhs.pose.position.y;
  return std::hypot(dx, dy);
}

double segmentHeading(
  const geometry_msgs::msg::PoseStamped & from,
  const geometry_msgs::msg::PoseStamped & to)
{
  return std::atan2(
    to.pose.position.y - from.pose.position.y,
    to.pose.position.x - from.pose.position.x);
}

}  // namespace

void OrigincarAckermannPurePursuitController::configure(
  rclcpp::Node * node,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf)
{
  // 独立版纯追踪控制器由 pure_pursuit_node 持有，configure 阶段只做资源申请和参数读取。
  node_ = node;
  if (!node_) {
    throw std::runtime_error("Null node in OrigincarAckermannPurePursuitController");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("global_frame"), rclcpp::ParameterValue(std::string("map")));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("robot_base_frame"), rclcpp::ParameterValue(std::string("base_footprint")));
  node_->get_parameter(scopedParam("global_frame"), global_frame_);
  node_->get_parameter(scopedParam("robot_base_frame"), robot_base_frame_);

  // 控制算法参数挂在 pure_pursuit 命名空间下，例如 pure_pursuit.wheelbase。
  // 跟踪路径由 pure_pursuit_node 直接订阅 /tracking_path 后传入 setPlan()。
  loadParameters();

  // 这些话题用于 RViz 调试：local_plan 看当前被跟踪的路径，
  // target_pose 看纯追踪前视点，goal_reached 看控制器内部到达判断。
  local_plan_pub_ = node_->create_publisher<nav_msgs::msg::Path>(name_ + "/local_plan", 1);
  target_pose_pub_ =
    node_->create_publisher<geometry_msgs::msg::PoseStamped>(name_ + "/target_pose", 1);
  goal_reached_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/goal_reached", 1);

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured %s pure pursuit controller: wheelbase=%.3f, max_steering_angle=%.3f deg",
    name_.c_str(), wheelbase_, max_steering_angle_degrees_);
}

void OrigincarAckermannPurePursuitController::cleanup()
{
  // 生命周期 cleanup 阶段释放 publisher 和路径缓存，避免重新 configure 时保留旧状态。
  local_plan_pub_.reset();
  target_pose_pub_.reset();
  goal_reached_pub_.reset();
  base_plan_ = nav_msgs::msg::Path();
  RCLCPP_INFO(node_->get_logger(), "Cleaned up %s", name_.c_str());
}

void OrigincarAckermannPurePursuitController::activate()
{
  RCLCPP_INFO(node_->get_logger(), "Activated %s", name_.c_str());
}

void OrigincarAckermannPurePursuitController::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Deactivated %s", name_.c_str());
}

void OrigincarAckermannPurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  // pure_pursuit_node 收到 /tracking_path 后调用 setPlan。这里保存当前应跟踪的局部路径。
  base_plan_ = path;
  last_goal_reached_ = false;
  last_command_goal_reached_ = false;
  filtered_speed_initialized_ = false;
  filtered_linear_speed_ = 0.0;
}

geometry_msgs::msg::TwistStamped OrigincarAckermannPurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = node_->now();
  cmd_vel.header.frame_id = robot_base_frame_;

  if (base_plan_.poses.empty()) {
    throw std::runtime_error("Origincar pure pursuit received an empty global plan");
  }
  last_command_goal_reached_ = false;

  geometry_msgs::msg::PoseStamped robot_pose = pose;
  if (robot_pose.header.frame_id.empty()) {
    robot_pose.header.frame_id = base_plan_.header.frame_id;
  }
  if (robot_pose.header.frame_id != global_frame_) {
    geometry_msgs::msg::PoseStamped robot_pose_in_costmap_frame;
    if (!transformPose(robot_pose, global_frame_, robot_pose_in_costmap_frame)) {
      throw std::runtime_error("Failed to transform robot pose to local costmap frame");
    }
    robot_pose = robot_pose_in_costmap_frame;
  }

  // 复用 controller_server 传入的 GoalChecker，保持 action success 条件与
  // 控制器立即停车条件完全一致，同时仍保留“到点立刻输出 0 速度”的保护。
  geometry_msgs::msg::PoseStamped goal_pose = base_plan_.poses.back();
  if (!transformPose(goal_pose, robot_pose.header.frame_id, goal_pose)) {
    throw std::runtime_error("Failed to transform goal pose for goal checking");
  }
  if (origincar_navigation::isGoalReached(
      robot_pose.pose, goal_pose.pose, goal_tolerance_, yaw_goal_tolerance_))
  {
    current_velocity_ = 0.0;
    filtered_linear_speed_ = 0.0;
    filtered_speed_initialized_ = false;
    reverse_mode_ = false;
    last_command_goal_reached_ = true;
    publishDebug({}, base_plan_.poses.back(), true);
    return cmd_vel;
  }

  const auto plan = transformedPlan(base_plan_, global_frame_);
  if (plan.empty()) {
    throw std::runtime_error("Failed to transform tracking path for pure pursuit");
  }

  // ROS1 参考文件在 computeVelocityCommands() 中先用成员变量 global_plan_ 作为跟踪路径。
  // 独立版上游已经把全局路径/局部避障结果整理成 /tracking_path，这里只做纯追踪控制。
  const auto & tracking_plan = plan;

  // 对应参考文件：current_velocity_ 保存当前线速度，然后 checkNeedReverse(robot_pose)。
  // Nav2 会把当前速度作为 computeVelocityCommands() 的入参传进来，因此这里直接取
  // velocity.linear.x，而不是像 ROS1 节点那样额外订阅里程计。
  current_velocity_ = velocity.linear.x;
  reverse_mode_ = shouldReverse(tracking_plan, robot_pose);

  // 对应参考文件：getAdaptiveLookaheadDistance(current_velocity_)。
  // 倒车时仍沿用动态前视距离，但不再允许前视距离短到 0.1m 量级；
  // 否则直线倒车时一点点横向误差都会被曲率公式放大成满角。
  const double lookahead_distance = adaptiveLookaheadDistance(current_velocity_);
  const size_t closest_idx = closestPoseIndex(tracking_plan, robot_pose);
  const auto window = lookaheadWindow(tracking_plan, robot_pose, closest_idx, lookahead_distance);
  const auto curve_preview = previewCurveAhead(tracking_plan, window);

  // 对应参考文件：getLookaheadPoint(robot_pose, lookahead_dist, true)。
  // 这里会先找最近路径点，再向后找第一个满足前视距离的点；如果路径末端不够长，
  // 则按终点 yaw 创建虚拟延长点，用于终点附近的姿态校正。
  const auto target_pose =
    getLookaheadPoint(tracking_plan, robot_pose, window, lookahead_distance, true);

  // 对应参考文件：calculateSteering(target_pose, robot_pose)。
  // 这个返回值是“度制前轮等效转角”，不是最终发给下位机的角速度。
  // 保持度制是为了完整复刻参考实现中 angular_z 的语义；最终输出时再乘
  // 0.0174533 转回弧度，并按自行车模型换算成标准 /cmd_vel.angular.z。
  const double steering_degrees = steeringAngle(tracking_plan, target_pose, robot_pose);

  // 对应参考文件：acalculateVel(target_pose, angular_z)。
  // 返回值始终是正的速度幅值；倒车符号在下面输出 cmd_vel 时再统一处理。
  const double commanded_linear_speed =
    targetLinearVelocity(robot_pose, tracking_plan.back(), steering_degrees, curve_preview);
  cmd_vel.twist.linear.x = reverse_mode_ ? -commanded_linear_speed : commanded_linear_speed;
  const double steering_radians = steering_degrees * kReferenceDegreesToRadians;
  // 下位机当前直接接收 /cmd_vel.angular.z 作为角速度，不再经过
  // cmd_vel_to_ackermann_drive.py 转换。这里按自行车模型输出标准 yaw rate：
  //   omega = signed_v * tan(delta) / wheelbase
  // 倒车时 signed_v 为负，因此角速度方向会自然随倒车运动学翻转。
  cmd_vel.twist.angular.x=steering_degrees/100.0;
  cmd_vel.twist.angular.z =
    wheelbase_ > 1e-6 ?
    (cmd_vel.twist.linear.x * std::tan(steering_radians)) / wheelbase_ : 0.0;
  // if (cmd_vel.twist.linear.x>0) {
  //   cmd_vel.twist.angular.z = cmd_vel.twist.angular.z * 0.9;
  // }
  current_velocity_ = cmd_vel.twist.linear.x;
  publishDebug(tracking_plan, target_pose, false);
  return cmd_vel;
}

bool OrigincarAckermannPurePursuitController::isGoalReached() const
{
  return last_command_goal_reached_;
}

void OrigincarAckermannPurePursuitController::setSpeedLimit(
  const double & /*speed_limit*/,
  const bool & /*percentage*/)
{
  // 本项目不使用 Nav2 speed filter 动态限速。接口由 nav2_core::Controller 要求保留。
}

std::string OrigincarAckermannPurePursuitController::scopedParam(
  const std::string & param_name) const
{
  return name_ + "." + param_name;
}

void OrigincarAckermannPurePursuitController::loadParameters()
{
  // declare_parameter_if_not_declared 允许参数文件覆盖默认值，同时避免重复声明导致异常。
  // 参数名保持与现有 standalone_params.yaml 兼容；控制器内部的 steering angle 均为
  // “前轮等效转角，单位度”，/cmd_vel.angular.z 在输出前才由阿克曼模型换算为 yaw rate。
  // 分组顺序：前瞻点 -> 速度 -> 转向/弯道 -> 倒车 -> 到达判定 -> 兼容旧参数。
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("min_lookahead_distance"), rclcpp::ParameterValue(0.50));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("max_lookahead_distance"), rclcpp::ParameterValue(2.00));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("lookahead_ratio"), rclcpp::ParameterValue(0.60));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("transform_tolerance"), rclcpp::ParameterValue(0.20));

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("max_linear_velocity"), rclcpp::ParameterValue(1.00));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("max_reverse_velocity"), rclcpp::ParameterValue(0.90));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("accel_limit_per_cycle"), rclcpp::ParameterValue(0.30));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("decel_limit_per_cycle"), rclcpp::ParameterValue(0.40));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("speed_filter_alpha"), rclcpp::ParameterValue(0.80));

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("max_angular_velocity"), rclcpp::ParameterValue(30.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("decel_angle_threshold"), rclcpp::ParameterValue(15.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("decel_ratio"), rclcpp::ParameterValue(0.40));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("max_angular_vel"), rclcpp::ParameterValue(0.50));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("decel_velocity_threshold"), rclcpp::ParameterValue(0.20));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("wheelbase"), rclcpp::ParameterValue(0.143));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("curve_detection_window_distance"), rclcpp::ParameterValue(0.35));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("curve_curvature_threshold"), rclcpp::ParameterValue(0.90));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("curve_min_turn_angle"), rclcpp::ParameterValue(0.45));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("curve_turn_consistency_ratio"), rclcpp::ParameterValue(0.70));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("curve_slowdown_min_factor"), rclcpp::ParameterValue(0.35));

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("reverse_lookahead_ratio"), rclcpp::ParameterValue(1.00));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("reverse_check_distance"), rclcpp::ParameterValue(0.30));

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("goal_tolerance"), rclcpp::ParameterValue(0.30));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("goal_checker.yaw_goal_tolerance"), rclcpp::ParameterValue(0.60));

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("lateral_error_threshold"), rclcpp::ParameterValue(0.15));

  node_->get_parameter(scopedParam("min_lookahead_distance"), min_lookahead_distance_);
  node_->get_parameter(scopedParam("max_lookahead_distance"), max_lookahead_distance_);
  node_->get_parameter(scopedParam("lookahead_ratio"), lookahead_ratio_);
  node_->get_parameter(scopedParam("transform_tolerance"), transform_tolerance_);
  node_->get_parameter(scopedParam("max_linear_velocity"), max_linear_velocity_);
  node_->get_parameter(scopedParam("max_reverse_velocity"), max_reverse_velocity_);
  node_->get_parameter(scopedParam("accel_limit_per_cycle"), accel_limit_per_cycle_);
  node_->get_parameter(scopedParam("decel_limit_per_cycle"), decel_limit_per_cycle_);
  node_->get_parameter(scopedParam("speed_filter_alpha"), speed_filter_alpha_);
  node_->get_parameter(scopedParam("max_angular_velocity"), max_steering_angle_degrees_);
  node_->get_parameter(scopedParam("decel_angle_threshold"), decel_angle_threshold_);
  node_->get_parameter(scopedParam("decel_ratio"), decel_ratio_);
  node_->get_parameter(scopedParam("max_angular_vel"), max_angular_vel_);
  node_->get_parameter(scopedParam("decel_velocity_threshold"), decel_velocity_threshold_);
  node_->get_parameter(scopedParam("wheelbase"), wheelbase_);
  node_->get_parameter(scopedParam("curve_detection_window_distance"), curve_detection_window_distance_);
  node_->get_parameter(scopedParam("curve_curvature_threshold"), curve_curvature_threshold_);
  node_->get_parameter(scopedParam("curve_min_turn_angle"), curve_min_turn_angle_);
  node_->get_parameter(scopedParam("curve_turn_consistency_ratio"), curve_turn_consistency_ratio_);
  node_->get_parameter(scopedParam("curve_slowdown_min_factor"), curve_slowdown_min_factor_);
  node_->get_parameter(scopedParam("reverse_lookahead_ratio"), reverse_lookahead_ratio_);
  node_->get_parameter(scopedParam("reverse_check_distance"), reverse_check_distance_);
  node_->get_parameter(scopedParam("goal_tolerance"), goal_tolerance_);
  node_->get_parameter(scopedParam("goal_checker.yaw_goal_tolerance"), yaw_goal_tolerance_);
  node_->get_parameter(scopedParam("lateral_error_threshold"), lateral_error_threshold_);

  // 参考 ROS1 代码本身没有完整的参数合法性检查。这里仅保留避免除零和负速度的底线保护。
  // 倒车前视距离会在 adaptiveLookaheadDistance() 中保证不低于 min_lookahead_distance_，
  // 避免倒车直线跟踪时因前视距离过短而角速度打满。
  max_lookahead_distance_ = std::max(max_lookahead_distance_, min_lookahead_distance_);
  wheelbase_ = std::max(wheelbase_, 1e-3);
  max_steering_angle_degrees_ = std::max(max_steering_angle_degrees_, 1e-3);
  max_linear_velocity_ = std::max(max_linear_velocity_, 0.0);
  max_reverse_velocity_ = std::max(max_reverse_velocity_, 0.0);
  max_angular_vel_ = std::max(max_angular_vel_, 0.0);
  decel_velocity_threshold_ = std::max(decel_velocity_threshold_, 0.0);
  curve_detection_window_distance_ = std::max(curve_detection_window_distance_, 0.0);
  curve_curvature_threshold_ = std::max(curve_curvature_threshold_, 0.0);
  curve_min_turn_angle_ = std::max(curve_min_turn_angle_, 0.0);
  curve_turn_consistency_ratio_ = std::clamp(curve_turn_consistency_ratio_, 0.0, 1.0);
  curve_slowdown_min_factor_ = std::clamp(curve_slowdown_min_factor_, 0.0, 1.0);
  if (accel_limit_per_cycle_ <= 0.0) {
    accel_limit_per_cycle_ = decel_velocity_threshold_;
  }
  accel_limit_per_cycle_ = std::max(accel_limit_per_cycle_, 0.0);
  decel_limit_per_cycle_ = std::max(decel_limit_per_cycle_, 0.0);
  speed_filter_alpha_ = std::clamp(speed_filter_alpha_, 0.0, 1.0);
}

bool OrigincarAckermannPurePursuitController::transformPose(
  const geometry_msgs::msg::PoseStamped & in_pose,
  const std::string & target_frame,
  geometry_msgs::msg::PoseStamped & out_pose) const
{
  if (in_pose.header.frame_id == target_frame) {
    out_pose = in_pose;
    return true;
  }

  try {
    auto pose = in_pose;
    // 全局路径点可能带有规划时刻的旧 stamp。控制器运行一段时间后，
    // 如果按旧时间查 map->odom，容易出现 extrapolation into the past。
    // stamp=0 表示使用最新可用 TF，更适合静态全局路径跟踪。
    pose.header.stamp.sec = 0;
    pose.header.stamp.nanosec = 0;
    out_pose = tf_->transform(
      pose, target_frame, tf2::durationFromSec(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Failed to transform pose from %s to %s: %s",
      in_pose.header.frame_id.c_str(), target_frame.c_str(), ex.what());
    return false;
  }
}

std::vector<geometry_msgs::msg::PoseStamped>
OrigincarAckermannPurePursuitController::transformedPlan(
  const nav_msgs::msg::Path & path,
  const std::string & target_frame) const
{
  // 返回一份转换后的路径副本，避免修改 provider 维护的 map 路径。
  std::vector<geometry_msgs::msg::PoseStamped> plan;
  plan.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    geometry_msgs::msg::PoseStamped transformed_pose;
    if (!transformPose(pose, target_frame, transformed_pose)) {
      return {};
    }
    plan.push_back(transformed_pose);
  }
  return plan;
}

size_t OrigincarAckermannPurePursuitController::closestPoseIndex(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & pose) const
{
  // 对应参考文件 getLookaheadPoint() 的第一段：
  //   size_t closest_idx = 0;
  //   double min_dist = std::numeric_limits<double>::max();
  //   for (...) {
  //     double dist = hypot(dx, dy);
  //     if (dist < min_dist) { ... }
  //   }
  //
  // 这里故意使用 hypot 计算真实欧氏距离，而不是当前 ROS2 旧版曾用过的距离平方。
  // 两者在排序上通常等价，但用户要求尽量复刻参考算法，所以连这个细节也按参考写法恢复。
  size_t closest_idx = 0;
  double min_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < plan.size(); ++i) {
    const double dx = plan[i].pose.position.x - pose.pose.position.x;
    const double dy = plan[i].pose.position.y - pose.pose.position.y;
    const double dist = std::hypot(dx, dy);
    if (dist < min_dist) {
      min_dist = dist;
      closest_idx = i;
    }
  }
  return closest_idx;
}

OrigincarAckermannPurePursuitController::LookaheadWindow
OrigincarAckermannPurePursuitController::lookaheadWindow(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & robot_pose,
  size_t closest_idx,
  double lookahead_distance) const
{
  LookaheadWindow window;
  const size_t invalid_idx = plan.size();
  window.closest_idx = closest_idx;
  window.min_lookahead_idx = invalid_idx;
  window.nominal_lookahead_idx = invalid_idx;
  window.scan_end_idx = invalid_idx;

  if (plan.empty() || closest_idx >= plan.size()) {
    return window;
  }

  for (size_t i = closest_idx; i < plan.size(); ++i) {
    const double dist = poseDistance(plan[i], robot_pose);

    if (window.min_lookahead_idx == invalid_idx && dist > min_lookahead_distance_) {
      window.min_lookahead_idx = i;
    }

    if (dist >= lookahead_distance) {
      window.nominal_lookahead_idx = i;
      break;
    }
  }

  window.scan_end_idx =
    window.nominal_lookahead_idx < invalid_idx ? window.nominal_lookahead_idx : plan.size() - 1;

  if (window.min_lookahead_idx < invalid_idx) {
    for (size_t i = window.min_lookahead_idx; i < window.scan_end_idx; ++i) {
      window.scan_distance += poseDistance(plan[i], plan[i + 1]);
    }
  }

  return window;
}

geometry_msgs::msg::PoseStamped OrigincarAckermannPurePursuitController::getLookaheadPoint(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const LookaheadWindow & window,
  double lookahead_distance,
  bool allow_goal_extension) const
{
  // const size_t closest_idx = 0;

  // 对应参考文件 getLookaheadPoint() 的第二段：
  // 从“距离机器人最近的路径点”开始向路径末端搜索，找到第一个与机器人当前位置
  // 欧氏距离 >= lookahead_dist 的路径点后立刻返回。注意这里不是沿路径弧长累计，
  // 参考实现就是直接拿每个候选点到机器人当前位置的直线距离做判断。
  const size_t invalid_idx = plan.size();

  // 正常前瞻点用于保持高速直线稳定。曲率检测必须从 closest_idx 开始，
  // 否则车辆进入弯道后，弯道起点落在 closest_idx 与 min_lookahead_idx 之间时，
  // 目标点会直接跳到 nominal 直道点。返回目标点时再夹紧到 min_lookahead_idx，
  // 避免 target_pose 小于 min_lookahead_distance_。
  // shouldReverse() 调用本函数时 allow_goal_extension=false，不启用该增强逻辑。
  if (
    allow_goal_extension &&
    window.min_lookahead_idx < invalid_idx &&
    window.scan_end_idx < invalid_idx)
  {
    for (size_t i = window.closest_idx; i <= window.scan_end_idx; ++i) {
      const auto curve = analyzeCurveAhead(plan, i);
      if (curve.detected) {
        const size_t target_idx = std::max(curve.curve_index, window.min_lookahead_idx);
        return plan[std::min(target_idx, invalid_idx - 1)];
      }
    }
  }

  if (window.nominal_lookahead_idx < invalid_idx) {
    return plan[window.nominal_lookahead_idx];
  }

  if (!allow_goal_extension) {
    // 对应参考文件 need_extend == false 的分支：短前视点查找失败时直接返回终点。
    // shouldReverse() 会用这个分支判断 0.2m 前视点是否落在车体后方。
    return plan.back();
  }

  // 对应参考文件 need_extend == true 的分支：如果真实路径点都不满足前视距离，
  // 复制路径终点，后续必要时沿终点朝向创建虚拟延长点。该虚拟点不是写回路径，
  // 只作为本周期纯追踪目标点使用。
  auto virtual_point = plan.back();
  double goal_yaw = terminalExtensionYaw(plan);
  if (reverse_mode_) {
    // 参考实现倒车模式下把终点 yaw 翻转 180 度，然后用 while 手动归一化到 [-pi, pi]。
    // 这里不换成 angles::normalize_angle，是为了让边界行为尽量和 ROS1 文件一致。
    goal_yaw += M_PI;
    while (goal_yaw > M_PI) {
      goal_yaw -= 2.0 * M_PI;
    }
    while (goal_yaw < -M_PI) {
      goal_yaw += 2.0 * M_PI;
    }
  }

  // 参考实现计算机器人到终点的直线距离，并额外加 0.1m 校准空间：
  //   extend_distance = lookahead_dist - dist_to_goal + 0.1
  // 只有 extend_distance > 0 时才真正移动虚拟点；否则返回原终点副本。
  const double dist_to_goal = poseDistance(virtual_point, robot_pose);
  const double extend_distance = lookahead_distance - dist_to_goal + 0.10;
  if (extend_distance > 0.0) {
    // 参考实现沿 goal_yaw 方向平移虚拟点，并把虚拟点朝向也设置为 goal_yaw。
    // ROS2 适配点：四元数生成函数换成 tf2::toMsg，但 yaw 数值来源和参考一致。
    virtual_point.pose.position.x += extend_distance * std::cos(goal_yaw);
    virtual_point.pose.position.y += extend_distance * std::sin(goal_yaw);
    virtual_point.pose.orientation = quaternionFromYaw(goal_yaw);
  }

  return virtual_point;
}

double OrigincarAckermannPurePursuitController::terminalExtensionYaw(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan) const
{
  if (plan.empty()) {
    return 0.0;
  }

  const auto & terminal = plan.back();
  const auto & q = terminal.pose.orientation;
  const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (std::isfinite(norm_sq) && norm_sq > 1.0e-6) {
    return tf2::getYaw(q);
  }

  for (size_t i = plan.size() - 1; i > 0; --i) {
    const double length = poseDistance(plan[i], plan[i - 1]);
    if (length > kMinCurveSegmentLength) {
      return segmentHeading(plan[i - 1], plan[i]);
    }
  }

  return 0.0;
}

OrigincarAckermannPurePursuitController::CurvePreview
OrigincarAckermannPurePursuitController::analyzeCurveAhead(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  size_t start_idx) const
{
  CurvePreview preview;
  preview.curve_index = start_idx;

  if (
    curve_detection_window_distance_ <= 0.0 ||
    curve_curvature_threshold_ <= 0.0 ||
    start_idx + 2 >= plan.size())
  {
    return preview;
  }

  double arc_length = 0.0;
  double signed_turn = 0.0;
  double absolute_turn = 0.0;
  double previous_heading = 0.0;
  bool has_previous_heading = false;
  std::vector<std::pair<size_t, double>> turn_samples;

  for (size_t i = start_idx; i + 1 < plan.size(); ++i) {
    const double segment_length = poseDistance(plan[i], plan[i + 1]);
    if (segment_length < kMinCurveSegmentLength) {
      continue;
    }

    const double heading = segmentHeading(plan[i], plan[i + 1]);
    if (has_previous_heading) {
      const double delta = angles::shortest_angular_distance(previous_heading, heading);
      signed_turn += delta;
      absolute_turn += std::abs(delta);
      turn_samples.emplace_back(i, delta);
    }
    previous_heading = heading;
    has_previous_heading = true;
    arc_length += segment_length;

    if (arc_length >= curve_detection_window_distance_) {
      break;
    }
  }

  if (
    arc_length < curve_detection_window_distance_ * 0.8 ||
    absolute_turn < 1.0e-6)
  {
    return preview;
  }

  const double abs_signed_turn = std::abs(signed_turn);
  const double curvature = abs_signed_turn / arc_length;
  const double consistency = abs_signed_turn / absolute_turn;
  preview.curvature = curvature;
  preview.turn_angle = abs_signed_turn;
  preview.detected =
    curvature >= curve_curvature_threshold_ &&
    abs_signed_turn >= curve_min_turn_angle_ &&
    consistency >= curve_turn_consistency_ratio_;
  if (preview.detected) {
    const double dominant_turn_direction = signed_turn >= 0.0 ? 1.0 : -1.0;
    double dominant_turn = 0.0;
    for (const auto & [index, delta] : turn_samples) {
      const double aligned_delta = delta * dominant_turn_direction;
      if (aligned_delta <= 0.0) {
        continue;
      }

      dominant_turn += aligned_delta;
      if (dominant_turn >= kCurveStartTurnDelta) {
        preview.curve_index = index;
        break;
      }
    }
    preview.speed_factor = previewSpeedFactor(preview.turn_angle, 0.0, 0.0);
  }
  return preview;
}

OrigincarAckermannPurePursuitController::CurvePreview
OrigincarAckermannPurePursuitController::previewCurveAhead(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const LookaheadWindow & window) const
{
  CurvePreview preview;
  const size_t invalid_idx = plan.size();
  if (plan.empty() || window.scan_end_idx >= invalid_idx) {
    return preview;
  }

  const auto arcDistance = [&plan](size_t from_idx, size_t to_idx) {
    if (from_idx >= to_idx || from_idx >= plan.size()) {
      return 0.0;
    }

    double distance = 0.0;
    const size_t end_idx = std::min(to_idx, plan.size() - 1);
    for (size_t i = from_idx; i < end_idx; ++i) {
      distance += poseDistance(plan[i], plan[i + 1]);
    }
    return distance;
  };

  for (size_t i = window.closest_idx; i <= window.scan_end_idx; ++i) {
    auto candidate = analyzeCurveAhead(plan, i);
    if (candidate.detected) {
      candidate.distance_to_curve =
        candidate.curve_index <= window.min_lookahead_idx || window.min_lookahead_idx >= invalid_idx ?
        0.0 :
        arcDistance(window.min_lookahead_idx, candidate.curve_index);
      candidate.preview_distance = window.scan_distance;
      candidate.speed_factor =
        previewSpeedFactor(
          candidate.turn_angle, candidate.distance_to_curve, window.scan_distance);
      return candidate;
    }

    if (i + 1 > window.scan_end_idx) {
      break;
    }
  }

  return preview;
}

bool OrigincarAckermannPurePursuitController::hasSustainedCurveAhead(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  size_t start_idx) const
{
  return analyzeCurveAhead(plan, start_idx).detected;
}

double OrigincarAckermannPurePursuitController::turnSpeedFactor(
  double steering_angle_degrees,
  bool require_threshold) const
{
  const double abs_steering = std::fabs(steering_angle_degrees);
  if (require_threshold && abs_steering <= decel_angle_threshold_) {
    return 1.0;
  }

  const double angle_ratio = std::min(abs_steering / max_steering_angle_degrees_, 1.0);
  double turn_speed_factor = 1.0 - (angle_ratio * angle_ratio * decel_ratio_);
  turn_speed_factor = std::max(turn_speed_factor, kReferenceMinTurnSpeedFactor);
  return std::clamp(turn_speed_factor, 0.0, 1.0);
}

double OrigincarAckermannPurePursuitController::previewSpeedFactor(
  double turn_angle,
  double distance_to_curve,
  double preview_distance) const
{
  const double turn_degrees =
    std::min(std::abs(turn_angle) * kReferenceRadiansToDegrees, max_steering_angle_degrees_);
  const double curve_factor =
    std::max(turnSpeedFactor(turn_degrees, false), curve_slowdown_min_factor_);
  const double normalized_distance = preview_distance > 1.0e-6 ?
    std::clamp(distance_to_curve / preview_distance, 0.0, 1.0) :
    0.0;
  const double approach_ratio = 1.0 - normalized_distance;
  return std::clamp(1.0 - (1.0 - curve_factor) * approach_ratio, curve_slowdown_min_factor_, 1.0);
}

double OrigincarAckermannPurePursuitController::adaptiveLookaheadDistance(
  double current_speed) const
{
  // 基本对应参考文件 getAdaptiveLookaheadDistance(current_speed)：
  //   distance = min_lookahead_distance_ + lookahead_ratio_ * fabs(current_speed)
  //   if (is_reverse_mode_) distance *= reverse_lookahead_ratio_
  //   return std::min(distance, max_lookahead_distance_)
  //
  // 实车倒车时如果把 0.30m 前视距离乘到 0.12m，纯追踪曲率会对几厘米横向误差
  // 极其敏感，表现为“应该直着倒却角速度打满”。因此倒车分支保留 ratio 参数，
  // 但最终不允许小于 min_lookahead_distance_。
  double distance = min_lookahead_distance_ + lookahead_ratio_ * std::fabs(current_speed);
  if (reverse_mode_) {
    distance *= reverse_lookahead_ratio_;
    distance = std::max(distance, min_lookahead_distance_);
  }
  return std::min(distance, max_lookahead_distance_);
}

bool OrigincarAckermannPurePursuitController::shouldReverse(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & robot_pose) const
{
  // 对应参考文件 checkNeedReverse(robot_pose)：
  // 1. getLookaheadPoint(robot_pose, 0.2, false) 取一个很短的检查点。
  // 2. 把检查点转换到 robot_base_frame_。
  // 3. 如果检查点在车体坐标系 x < 0，说明目标点落在车体后方，本周期进入倒车模式。
  //
  // ROS2 适配点：参考文件把 0.2 写死；这里仍然读 reverse_check_distance_，但
  // nav2_params.yaml 默认会直接写成 0.20，从行为上等价于参考实现。
  const size_t closest_idx = closestPoseIndex(plan, robot_pose);
  const auto window = lookaheadWindow(plan, robot_pose, closest_idx, reverse_check_distance_);
  const auto check_pose =
    getLookaheadPoint(plan, robot_pose, window, reverse_check_distance_, false);
  geometry_msgs::msg::PoseStamped check_in_base;
  if (!transformPose(check_pose, robot_base_frame_, check_in_base)) {
    return false;
  }
  return check_in_base.pose.position.x < 0.0;
}

double OrigincarAckermannPurePursuitController::steeringAngle(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & target,
  const geometry_msgs::msg::PoseStamped & robot_pose) const
{
  // 对应参考文件 calculateSteering(target, robot_pose) 的 TF 变换段。
  // 纯追踪几何必须在车体坐标系下计算：x 是车头前方，y 是车体左侧。
  // ROS2 适配点：参考文件用 tf_->transform(target, ..., robot_base_frame_, ros::Time(0), ...)
  // 这里通过 transformPose() 统一做 stamp=0 的最新 TF 查询，目标帧仍是 robot_base_frame_。
  geometry_msgs::msg::PoseStamped target_in_robot;
  if (!transformPose(target, robot_base_frame_, target_in_robot)) {
    throw std::runtime_error("Failed to transform pure pursuit target to robot frame");
  }

  // 对应参考文件中的:
  //   double y = target_in_robot.pose.position.y;
  //   double x = target_in_robot.pose.position.x;
  //   double L_sq = x*x + y*y;
  const double x = target_in_robot.pose.position.x;
  const double y = target_in_robot.pose.position.y;
  const double distance_sq = x * x + y * y;

  // 对应参考文件 MIN_DIST_SQ = 0.0001。目标点和车体几乎重合时直接不转向，
  // 避免除零，也避免目标点抖动导致方向盘在原地来回打。
  if (distance_sq < 1e-4) {
    return 0.0;
  }

  // 对应参考文件纯追踪公式：
  //   alpha = atan2(y, x)
  //   angular_z = atan(2.0 * CARL_ * sin(alpha) / sqrt(L_sq)) * 57.3
  //
  // 这里的 angular_z 变量名沿用参考文件语义：它实际表示“前轮等效转角，单位度”，
  // 并不是 ROS /cmd_vel.angular.z。真正的 cmd_vel.angular.z 在 computeVelocityCommands()
  // 末尾按阿克曼模型从这个度制转角换算出来。
  const double alpha = std::atan2(y, x);
  double angular_z =
    std::atan(2.0 * wheelbase_ * std::sin(alpha) / std::sqrt(distance_sq)) *
    kReferenceRadiansToDegrees;

  // 对应参考文件“接近终点时的位姿校正增强（仅在前进模式下）”。
  // 参考 ROS1 版本会重新从 costmap 取 robot_pose；ROS2 Nav2 已经把当前位姿作为入参
  // 传给 computeVelocityCommands()，所以这里直接使用同一个 robot_pose，避免二次查询。
  if (!reverse_mode_ && !plan.empty()) {
    const double dist_to_goal = poseDistance(plan.back(), robot_pose);
    if (dist_to_goal < kReferencePoseAdjustDistance) {
      const double goal_yaw = tf2::getYaw(plan.back().pose.orientation);
      const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
      const double angle_error = angles::shortest_angular_distance(robot_yaw, goal_yaw);

      // 参考文件常量 kp_orientation = 1.5，并把弧度误差乘 57.3 转成度制校正量。
      const double orientation_correction =
        kReferenceOrientationKp * angle_error * kReferenceRadiansToDegrees;

      // 参考文件使用 max(0.3, 1.0 - dist_to_goal / 0.25) 作为融合权重。
      // 旧 ROS2 版本用可配置参数和 clamp，这里恢复为参考常量和 std::max。
      const double correction_weight =
        std::max(0.3, 1.0 - dist_to_goal / kReferencePoseAdjustDistance);
      angular_z =
        angular_z * (1.0 - correction_weight) + orientation_correction * correction_weight;
    }
  }

  // 对应参考文件最后的角度限幅。这里限制的是前轮等效转角，单位是度，
  // 参数名沿用 YAML 中的 max_angular_velocity，但它不是 /cmd_vel.angular.z。
  //
  return (angular_z < -max_steering_angle_degrees_) ? -max_steering_angle_degrees_ :
         (angular_z > max_steering_angle_degrees_) ? max_steering_angle_degrees_ :
         angular_z;
}

double OrigincarAckermannPurePursuitController::targetLinearVelocity(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::PoseStamped & goal_pose,
  double steering_angle_degrees,
  const CurvePreview & curve_preview)
{
  // 速度规划按固定流水线执行：基础速度 -> 弯道预减速 -> 当前转角限速 ->
  // 终点减速 -> 加减速限幅 -> 低通滤波。这里始终返回非负速度幅值，
  // 前进/倒车符号在 computeVelocityCommands() 输出 TwistStamped 时统一加上。
  const double max_velocity = reverse_mode_ ? max_reverse_velocity_ : max_linear_velocity_;
  const double current_velocity = std::fabs(current_velocity_);
  double target_velocity = max_velocity;

  if (curve_preview.detected) {
    target_velocity = std::min(target_velocity, max_velocity * curve_preview.speed_factor);
  }

  const double turn_factor = turnSpeedFactor(steering_angle_degrees, true);
  if (turn_factor < 1.0) {
    target_velocity = std::min(target_velocity, max_velocity * turn_factor);
    // 历史参数名 max_angular_vel_ 保持不变；这里它实际表示急转弯线速度上限。
    if (max_angular_vel_ > 0.0) {
      target_velocity = std::min(target_velocity, max_angular_vel_);
    }
  }

  if (!reverse_mode_) {
    geometry_msgs::msg::PoseStamped goal;
    if (transformPose(goal_pose, robot_pose.header.frame_id, goal)) {
      const double dist_to_goal = poseDistance(goal, robot_pose);

      if (dist_to_goal < kReferenceGoalDecelDistance) {
        const double speed_ratio =
          std::clamp(dist_to_goal / kReferenceGoalDecelDistance, 0.0, 1.0);
        double approach_velocity =
          kReferenceMinApproachSpeed +
          (max_velocity - kReferenceMinApproachSpeed) * speed_ratio;

        const double goal_yaw = tf2::getYaw(goal.pose.orientation);
        const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
        const double angle_diff =
          std::fabs(angles::shortest_angular_distance(robot_yaw, goal_yaw));

        if (angle_diff > kReferenceYawSlowdownThreshold) {
          const double angle_factor = std::max(
            0.3,
            1.0 - (angle_diff - kReferenceYawSlowdownThreshold) /
            (M_PI - kReferenceYawSlowdownThreshold));
          approach_velocity *= angle_factor;
        }

        target_velocity = std::min(target_velocity, approach_velocity);
        target_velocity = std::max(target_velocity, kReferenceMinApproachSpeed);
      }
    }
  }

  target_velocity = std::clamp(target_velocity, 0.0, max_velocity);

  if (accel_limit_per_cycle_ > 0.0 && target_velocity > current_velocity + accel_limit_per_cycle_) {
    target_velocity = current_velocity + accel_limit_per_cycle_;
  } else if (
    decel_limit_per_cycle_ > 0.0 &&
    target_velocity < current_velocity - decel_limit_per_cycle_)
  {
    target_velocity = current_velocity - decel_limit_per_cycle_;
  }
  target_velocity = std::clamp(target_velocity, 0.0, max_velocity);

  if (!filtered_speed_initialized_) {
    filtered_linear_speed_ = current_velocity;
    filtered_speed_initialized_ = true;
  }
  if (speed_filter_alpha_ >= 1.0) {
    filtered_linear_speed_ = target_velocity;
  } else {
    filtered_linear_speed_ =
      speed_filter_alpha_ * target_velocity +
      (1.0 - speed_filter_alpha_) * filtered_linear_speed_;
  }

  return std::clamp(filtered_linear_speed_, 0.0, max_velocity);
}

void OrigincarAckermannPurePursuitController::publishDebug(
  const std::vector<geometry_msgs::msg::PoseStamped> & plan,
  const geometry_msgs::msg::PoseStamped & target_pose,
  bool goal_reached)
{
  // publisher 存在时直接发布；独立版不再使用 lifecycle publisher。
  if (local_plan_pub_) {
    nav_msgs::msg::Path local_plan;
    local_plan.header.stamp = node_->now();
    local_plan.header.frame_id = plan.empty() ? target_pose.header.frame_id : plan.front().header.frame_id;
    local_plan.poses = plan;
    local_plan_pub_->publish(local_plan);
  }

  if (target_pose_pub_) {
    auto target = target_pose;
    target.header.stamp = node_->now();
    target_pose_pub_->publish(target);
  }

  if (goal_reached_pub_ && goal_reached != last_goal_reached_) {
    std_msgs::msg::Bool msg;
    msg.data = goal_reached;
    goal_reached_pub_->publish(msg);
    last_goal_reached_ = goal_reached;
  }
}

}  // namespace origincar_nav_standalone
