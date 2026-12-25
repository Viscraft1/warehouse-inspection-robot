#include "origincar_nav_standalone/origincar_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

#include "angles/angles.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "origincar_nav_standalone/param_utils.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace origincar_nav_standalone
{
namespace
{

// RViz/目标点的 z 值被用作路线编号或特殊规划模式时允许一点浮点误差。
// z 不是实际高度，只是本项目为了选择 route_N 或动态过渡规划做的编码。
constexpr double kGoalRouteTolerance = 0.01;
constexpr double kDynamicReverseGoalCode = -1.0;
constexpr double kDegreesToRadians = M_PI / 180.0;
constexpr unsigned char kTransitionBlockedCost = 253;

size_t flattenHybridState(
  unsigned int x,
  unsigned int y,
  unsigned int yaw,
  unsigned int direction,
  unsigned int width,
  unsigned int height,
  unsigned int yaw_bins)
{
  return (((static_cast<size_t>(direction) * yaw_bins + yaw) * height + y) * width) + x;
}

double angleDistance(double lhs, double rhs)
{
  return std::fabs(angles::normalize_angle(lhs - rhs));
}

// 简单二维向量工具，供路径平滑时计算方向、切线和插值导数。
struct Vector2
{
  double x{0.0};
  double y{0.0};
};

Vector2 operator+(const Vector2 & lhs, const Vector2 & rhs)
{
  return {lhs.x + rhs.x, lhs.y + rhs.y};
}

Vector2 operator-(const Vector2 & lhs, const Vector2 & rhs)
{
  return {lhs.x - rhs.x, lhs.y - rhs.y};
}

Vector2 operator*(const Vector2 & lhs, double scale)
{
  return {lhs.x * scale, lhs.y * scale};
}

double dot(const Vector2 & lhs, const Vector2 & rhs)
{
  return lhs.x * rhs.x + lhs.y * rhs.y;
}

double norm(const Vector2 & value)
{
  return std::hypot(value.x, value.y);
}

double distance(const Vector2 & lhs, const Vector2 & rhs)
{
  return norm(lhs - rhs);
}

Vector2 normalized(const Vector2 & value, const Vector2 & fallback = {1.0, 0.0})
{
  // 遇到重合点时无法归一化，返回调用方给定的备用方向，避免产生 NaN。
  const double length = norm(value);
  if (length <= std::numeric_limits<double>::epsilon()) {
    return fallback;
  }

  return {value.x / length, value.y / length};
}

double clampedAcos(double value)
{
  // 浮点误差可能让点积略微超过 [-1, 1]，先夹紧再 acos。
  return std::acos(std::clamp(value, -1.0, 1.0));
}

// 从 yaw 生成四元数。路线配置支持 yaw/yaw_deg，也支持直接给 quaternion。
geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

double readRequiredDouble(
  const YAML::Node & node,
  const std::string & field_name,
  const std::string & route_name,
  size_t point_index)
{
  // YAML 路线点缺字段时立即抛错，避免生成一条“看似存在但坐标错误”的路径。
  if (!node[field_name]) {
    throw std::runtime_error(
            "Missing '" + field_name + "' in " + route_name +
            " point " + std::to_string(point_index));
  }

  return node[field_name].as<double>();
}

}  // namespace

void OrigincarGlobalPlanner::configure(
  rclcpp::Node * node,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  nav2_costmap_2d::Costmap2D * costmap)
{
  // planner_server 加载插件时调用 configure。这里读取参数、加载路线，
  // 普通 2D Goal 会由内置 Hybrid A* 作为 fallback 规划。
  node_ = node;
  if (!node_) {
    throw std::runtime_error("Null node in OrigincarGlobalPlanner");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ = costmap;
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("global_frame"), rclcpp::ParameterValue(std::string("map")));
  node_->get_parameter(scopedParam("global_frame"), global_frame_);

  loadParameters();

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured %s with %zu configured routes and Hybrid A* fallback",
    name_.c_str(), routes_.size());
}

void OrigincarGlobalPlanner::cleanup()
{
  routes_.clear();
  RCLCPP_INFO(node_->get_logger(), "Cleaned up %s", name_.c_str());
}

void OrigincarGlobalPlanner::activate()
{
  // 本插件本身没有 publisher/timer，activate 主要转发生命周期给 fallback planner。
  RCLCPP_INFO(node_->get_logger(), "Activated %s", name_.c_str());
}

void OrigincarGlobalPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Deactivated %s", name_.c_str());
}

nav_msgs::msg::Path OrigincarGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  // 目标点 z=-1 时使用动态倒车过渡路径；z=1/2/3/4 时选择预设路线；
  // z=0 或非法值时走 Hybrid A* fallback。
  if (isDynamicReverseGoal(goal)) {
    return createDynamicReversePlan(start, goal);
  }

  const int route_id = routeIdFromGoal(goal);
  if (route_id == 0) {
    return createFallbackPlan(start, goal);
  }

  const auto route_it = routes_.find(route_id);
  if (route_it == routes_.end()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Route id %d is not configured, using fallback Hybrid A* planner", route_id);
    return createFallbackPlan(start, goal);
  }

  if (route_it->second.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Route id %d has no points", route_id);
    return nav_msgs::msg::Path();
  }

  std::vector<geometry_msgs::msg::PoseStamped> waypoints;
  const size_t first_route_point_index =
    firstConfiguredPointIndex(start, route_it->second, route_id);
  waypoints.reserve(route_it->second.size() - first_route_point_index + 1);
  // 把当前 start 插到预设路线最前面，保证路径从机器人当前位置开始，
  // 而不是强行从 YAML 的第一个固定点开始。
  waypoints.push_back(start);
  waypoints.front().header.frame_id = global_frame_;
  waypoints.front().header.stamp = node_->now();

  for (size_t i = first_route_point_index; i < route_it->second.size(); ++i) {
    auto waypoint = route_it->second[i];
    waypoint.header.frame_id = global_frame_;
    waypoint.header.stamp = node_->now();
    waypoints.push_back(waypoint);
  }

  // YAML 只保存少量关键点；这里生成带朝向的连续平滑路径，供局部控制器跟踪。
  auto path = generateSmoothPath(waypoints);
  // 去掉起点附近已经在车身后方/重叠的点，减少控制器刚启动时选错最近点。
  path = trimPathFromStart(path, start);
  if (path.poses.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Route id %d produced an empty path", route_id);
    return nav_msgs::msg::Path();
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Created route %d global path with %zu poses", route_id, path.poses.size());
  return path;
}

void OrigincarGlobalPlanner::loadParameters()
{
  // 默认路线文件从包安装目录读取；参数 routes_file 为空时也回退到该默认文件。
  const std::string default_routes_file =
    ament_index_cpp::get_package_share_directory("origincar_nav_standalone") + "/config/global_routes.yaml";

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("route_ids"),
    rclcpp::ParameterValue(std::vector<std::string>{"1", "2", "3", "4"}));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("routes_file"), rclcpp::ParameterValue(default_routes_file));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("tension"), rclcpp::ParameterValue(1.5));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("min_interpolation_steps"), rclcpp::ParameterValue(10));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("path_resolution_factor"), rclcpp::ParameterValue(10.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("trim_distance"), rclcpp::ParameterValue(0.15));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("route_start_skip_distance"), rclcpp::ParameterValue(0.3));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("transition_turn_radii"),
    rclcpp::ParameterValue(std::vector<double>{0.40, 0.55}));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("transition_reverse_prep_distances"),
    rclcpp::ParameterValue(std::vector<double>{0.0, 0.40, 0.70}));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, scopedParam("transition_sample_interval"), rclcpp::ParameterValue(0.03));

  node_->get_parameter(scopedParam("tension"), tension_);
  node_->get_parameter(scopedParam("routes_file"), routes_file_);
  node_->get_parameter(scopedParam("min_interpolation_steps"), min_interpolation_steps_);
  node_->get_parameter(scopedParam("path_resolution_factor"), path_resolution_factor_);
  node_->get_parameter(scopedParam("trim_distance"), trim_distance_);
  node_->get_parameter(scopedParam("route_start_skip_distance"), route_start_skip_distance_);
  node_->get_parameter(scopedParam("transition_turn_radii"), transition_turn_radii_);
  node_->get_parameter(
    scopedParam("transition_reverse_prep_distances"), transition_reverse_prep_distances_);
  node_->get_parameter(scopedParam("transition_sample_interval"), transition_sample_interval_);
  loadFallbackHybridParameters();
  if (routes_file_.empty()) {
    routes_file_ = default_routes_file;
  }
  if (tension_ <= 0.0) {
    // 以下参数保护是为了避免插值步数为 0、张力为负等导致路径生成异常。
    RCLCPP_WARN(node_->get_logger(), "tension must be positive, reset to 1.5");
    tension_ = 1.5;
  }
  if (min_interpolation_steps_ < 2) {
    RCLCPP_WARN(node_->get_logger(), "min_interpolation_steps must be at least 2, reset to 10");
    min_interpolation_steps_ = 10;
  }
  if (path_resolution_factor_ <= 0.0) {
    RCLCPP_WARN(node_->get_logger(), "path_resolution_factor must be positive, reset to 10.0");
    path_resolution_factor_ = 10.0;
  }
  if (trim_distance_ < 0.0) {
    RCLCPP_WARN(node_->get_logger(), "trim_distance cannot be negative, reset to 0.15");
    trim_distance_ = 0.15;
  }
  if (route_start_skip_distance_ < 0.0) {
    RCLCPP_WARN(
      node_->get_logger(),
      "route_start_skip_distance cannot be negative, reset to 0.3");
    route_start_skip_distance_ = 0.3;
  }
  transition_turn_radii_.erase(
    std::remove_if(
      transition_turn_radii_.begin(), transition_turn_radii_.end(),
      [](double radius) {return radius <= 0.05;}),
    transition_turn_radii_.end());
  if (transition_turn_radii_.empty()) {
    RCLCPP_WARN(node_->get_logger(), "transition_turn_radii is empty, reset to [0.40, 0.55]");
    transition_turn_radii_ = {0.40, 0.55};
  }
  transition_reverse_prep_distances_.erase(
    std::remove_if(
      transition_reverse_prep_distances_.begin(), transition_reverse_prep_distances_.end(),
      [](double distance) {return distance < 0.0;}),
    transition_reverse_prep_distances_.end());
  if (transition_reverse_prep_distances_.empty()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "transition_reverse_prep_distances is empty, reset to [0.0, 0.40, 0.70]");
    transition_reverse_prep_distances_ = {0.0, 0.40, 0.70};
  }
  if (transition_sample_interval_ <= 0.005) {
    RCLCPP_WARN(node_->get_logger(), "transition_sample_interval too small, reset to 0.03");
    transition_sample_interval_ = 0.03;
  }

  if (!loadRoutes()) {
    RCLCPP_WARN(node_->get_logger(), "No valid configured routes were loaded");
  }
}

void OrigincarGlobalPlanner::loadFallbackHybridParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("fallback_hybrid." + suffix);
    };

  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("allow_reverse"), rclcpp::ParameterValue(false));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("allow_unknown"), rclcpp::ParameterValue(true));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("lethal_cost"), rclcpp::ParameterValue(253));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("cost_weight"), rclcpp::ParameterValue(0.02));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("grid_downsample_factor"), rclcpp::ParameterValue(1));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("wheelbase"), rclcpp::ParameterValue(0.143));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("max_steering_angle"), rclcpp::ParameterValue(0.628318));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("yaw_bins"), rclcpp::ParameterValue(36));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("steering_samples"), rclcpp::ParameterValue(7));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("step_distance"), rclcpp::ParameterValue(0.12));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("goal_tolerance"), rclcpp::ParameterValue(0.12));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("yaw_tolerance"), rclcpp::ParameterValue(0.70));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("max_iterations"), rclcpp::ParameterValue(20000));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("steering_cost_weight"), rclcpp::ParameterValue(0.10));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("goal_yaw_weight"), rclcpp::ParameterValue(0.05));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("reverse_cost_weight"), rclcpp::ParameterValue(1.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("direction_change_cost_weight"), rclcpp::ParameterValue(2.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("max_path_length_ratio"), rclcpp::ParameterValue(8.0));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("sample_interval"), rclcpp::ParameterValue(0.05));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("adjust_blocked_endpoints"), rclcpp::ParameterValue(true));
  origincar_nav_standalone::declareParameterIfNotDeclared(
    node_, param("blocked_endpoint_search_radius"), rclcpp::ParameterValue(0.40));

  int lethal_cost = fallback_hybrid_.lethal_cost;
  node_->get_parameter(param("allow_reverse"), fallback_hybrid_.allow_reverse);
  node_->get_parameter(param("allow_unknown"), fallback_hybrid_.allow_unknown);
  node_->get_parameter(param("lethal_cost"), lethal_cost);
  node_->get_parameter(param("cost_weight"), fallback_hybrid_.cost_weight);
  node_->get_parameter(param("grid_downsample_factor"), fallback_hybrid_.grid_downsample_factor);
  node_->get_parameter(param("wheelbase"), fallback_hybrid_.wheelbase);
  node_->get_parameter(param("max_steering_angle"), fallback_hybrid_.max_steering_angle);
  node_->get_parameter(param("yaw_bins"), fallback_hybrid_.yaw_bins);
  node_->get_parameter(param("steering_samples"), fallback_hybrid_.steering_samples);
  node_->get_parameter(param("step_distance"), fallback_hybrid_.step_distance);
  node_->get_parameter(param("goal_tolerance"), fallback_hybrid_.goal_tolerance);
  node_->get_parameter(param("yaw_tolerance"), fallback_hybrid_.yaw_tolerance);
  node_->get_parameter(param("max_iterations"), fallback_hybrid_.max_iterations);
  node_->get_parameter(param("steering_cost_weight"), fallback_hybrid_.steering_cost_weight);
  node_->get_parameter(param("goal_yaw_weight"), fallback_hybrid_.goal_yaw_weight);
  node_->get_parameter(param("reverse_cost_weight"), fallback_hybrid_.reverse_cost_weight);
  node_->get_parameter(
    param("direction_change_cost_weight"), fallback_hybrid_.direction_change_cost_weight);
  node_->get_parameter(param("max_path_length_ratio"), fallback_hybrid_.max_path_length_ratio);
  node_->get_parameter(param("sample_interval"), fallback_hybrid_.sample_interval);
  node_->get_parameter(
    param("adjust_blocked_endpoints"), fallback_hybrid_.adjust_blocked_endpoints);
  node_->get_parameter(
    param("blocked_endpoint_search_radius"), fallback_hybrid_.blocked_endpoint_search_radius);

  lethal_cost = std::clamp(lethal_cost, 1, static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE));
  fallback_hybrid_.lethal_cost = static_cast<unsigned char>(lethal_cost);
  fallback_hybrid_.cost_weight = std::max(fallback_hybrid_.cost_weight, 0.0);
  fallback_hybrid_.grid_downsample_factor = std::max(fallback_hybrid_.grid_downsample_factor, 1);
  fallback_hybrid_.wheelbase = std::max(fallback_hybrid_.wheelbase, 1.0e-3);
  fallback_hybrid_.max_steering_angle = std::max(fallback_hybrid_.max_steering_angle, 1.0e-3);
  fallback_hybrid_.yaw_bins = std::max(fallback_hybrid_.yaw_bins, 8);
  fallback_hybrid_.steering_samples = std::max(fallback_hybrid_.steering_samples, 3);
  fallback_hybrid_.step_distance = std::max(fallback_hybrid_.step_distance, 0.03);
  fallback_hybrid_.goal_tolerance = std::max(fallback_hybrid_.goal_tolerance, 0.01);
  fallback_hybrid_.yaw_tolerance = std::max(fallback_hybrid_.yaw_tolerance, 0.01);
  fallback_hybrid_.max_iterations = std::max(fallback_hybrid_.max_iterations, 1);
  fallback_hybrid_.steering_cost_weight = std::max(fallback_hybrid_.steering_cost_weight, 0.0);
  fallback_hybrid_.goal_yaw_weight = std::max(fallback_hybrid_.goal_yaw_weight, 0.0);
  fallback_hybrid_.reverse_cost_weight = std::max(fallback_hybrid_.reverse_cost_weight, 0.0);
  fallback_hybrid_.direction_change_cost_weight =
    std::max(fallback_hybrid_.direction_change_cost_weight, 0.0);
  fallback_hybrid_.max_path_length_ratio = std::max(fallback_hybrid_.max_path_length_ratio, 1.0);
  fallback_hybrid_.sample_interval = std::max(fallback_hybrid_.sample_interval, 0.01);
  fallback_hybrid_.blocked_endpoint_search_radius =
    std::max(fallback_hybrid_.blocked_endpoint_search_radius, 0.0);
}

bool OrigincarGlobalPlanner::loadRoutes()
{
  // route_ids 控制从 YAML 中加载哪些 route_N，便于临时只启用部分路线。
  std::vector<std::string> route_ids;
  node_->get_parameter(scopedParam("route_ids"), route_ids);

  routes_.clear();
  if (routes_file_.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Route config file path is empty");
    return false;
  }

  YAML::Node config;
  try {
    // YAML::LoadFile 会在文件不存在或格式错误时抛异常。
    config = YAML::LoadFile(routes_file_);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      node_->get_logger(), "Failed to load route config file '%s': %s",
      routes_file_.c_str(), ex.what());
    return false;
  }

  for (const auto & id_text : route_ids) {
    int route_id = 0;
    try {
      route_id = std::stoi(id_text);
    } catch (const std::exception &) {
      RCLCPP_WARN(node_->get_logger(), "Invalid route id '%s'", id_text.c_str());
      continue;
    }

    const auto route_name = "route_" + std::to_string(route_id);
    if (parseRoute(route_id, route_name, config)) {
      RCLCPP_INFO(
        node_->get_logger(), "Loaded route %d with %zu configured points",
        route_id, routes_[route_id].size());
    }
  }

  return !routes_.empty();
}

bool OrigincarGlobalPlanner::parseRoute(
  int route_id,
  const std::string & route_name,
  const YAML::Node & config)
{
  // 每条路线至少要有一个关键点；单点路线会退化成 start -> 该点。
  const YAML::Node route_node = config["routes"][route_name];
  if (!route_node || !route_node["points"] || !route_node["points"].IsSequence()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Route %d is missing '%s.points' sequence in %s",
      route_id, route_name.c_str(), routes_file_.c_str());
    return false;
  }

  const YAML::Node points_node = route_node["points"];
  if (points_node.size() < 1) {
    RCLCPP_WARN(node_->get_logger(), "Route %d must contain at least 1 point", route_id);
    return false;
  }

  std::vector<geometry_msgs::msg::PoseStamped> points;
  points.reserve(points_node.size());
  try {
    for (size_t i = 0; i < points_node.size(); ++i) {
      points.push_back(parseRoutePoint(points_node[i], route_name, i));
    }
  } catch (const std::exception & ex) {
    RCLCPP_WARN(
      node_->get_logger(), "Failed to parse route %d from %s: %s",
      route_id, routes_file_.c_str(), ex.what());
    return false;
  }

  routes_[route_id] = std::move(points);
  return true;
}

size_t OrigincarGlobalPlanner::firstConfiguredPointIndex(
  const geometry_msgs::msg::PoseStamped & start,
  const std::vector<geometry_msgs::msg::PoseStamped> & route_points,
  int route_id) const
{
  if (route_points.size() < 2 || route_start_skip_distance_ <= 0.0) {
    return 0;
  }

  const Vector2 start_xy{start.pose.position.x, start.pose.position.y};
  const Vector2 first_route_point_xy{
    route_points.front().pose.position.x, route_points.front().pose.position.y};
  const double start_to_first_point_distance = distance(start_xy, first_route_point_xy);
  if (start_to_first_point_distance > route_start_skip_distance_) {
    return 0;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Route %d skips first configured point: start distance %.3f m <= %.3f m and %zu points remain",
    route_id, start_to_first_point_distance, route_start_skip_distance_, route_points.size() - 1);
  return 1;
}

geometry_msgs::msg::PoseStamped OrigincarGlobalPlanner::parseRoutePoint(
  const YAML::Node & point_node,
  const std::string & route_name,
  size_t point_index) const
{
  // 路线点统一转换成 PoseStamped，frame 在后续 createPlan 中会刷新为当前 global_frame。
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = global_frame_;
  pose.header.stamp = node_->now();
  pose.pose.position.x = readRequiredDouble(point_node, "x", route_name, point_index);
  pose.pose.position.y = readRequiredDouble(point_node, "y", route_name, point_index);
  pose.pose.position.z = 0.0;

  if (point_node["orientation"]) {
    // 支持直接粘贴 RViz 输出的 quaternion。
    const auto orientation = point_node["orientation"];
    pose.pose.orientation.x = readRequiredDouble(orientation, "x", route_name, point_index);
    pose.pose.orientation.y = readRequiredDouble(orientation, "y", route_name, point_index);
    pose.pose.orientation.z = readRequiredDouble(orientation, "z", route_name, point_index);
    pose.pose.orientation.w = readRequiredDouble(orientation, "w", route_name, point_index);
  } else if (point_node["yaw_deg"]) {
    // 支持更易读的角度制 yaw。
    pose.pose.orientation = quaternionFromYaw(point_node["yaw_deg"].as<double>() * kDegreesToRadians);
  } else if (point_node["yaw"]) {
    // 也支持弧度制 yaw，方便程序生成配置。
    pose.pose.orientation = quaternionFromYaw(point_node["yaw"].as<double>());
  } else {
    throw std::runtime_error(
            "Point " + std::to_string(point_index) + " in " + route_name +
            " must define orientation quaternion, yaw_deg, or yaw");
  }

  return pose;
}

nav_msgs::msg::Path OrigincarGlobalPlanner::generateSmoothPath(
  const std::vector<geometry_msgs::msg::PoseStamped> & waypoints) const
{
  // 用 Hermite 曲线连接关键点。相比直线折线，Hermite 能利用每个点的朝向生成更平顺的路径，
  // 对阿克曼车更友好，减少局部控制器面对尖角时的大幅转向。
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (waypoints.size() < 2) {
    return path;
  }

  std::vector<geometry_msgs::msg::PoseStamped> extended_points;
  extended_points.reserve(waypoints.size() + 2);

  // 在首尾各添加一个虚拟点，让首段和尾段也能根据端点朝向计算出稳定切线。
  auto virtual_start = waypoints.front();
  double yaw = tf2::getYaw(virtual_start.pose.orientation);
  virtual_start.pose.position.x -= std::cos(yaw);
  virtual_start.pose.position.y -= std::sin(yaw);
  extended_points.push_back(virtual_start);

  extended_points.insert(extended_points.end(), waypoints.begin(), waypoints.end());

  auto virtual_end = waypoints.back();
  yaw = tf2::getYaw(virtual_end.pose.orientation);
  virtual_end.pose.position.x += std::cos(yaw);
  virtual_end.pose.position.y += std::sin(yaw);
  extended_points.push_back(virtual_end);

  for (size_t i = 1; i + 2 < extended_points.size(); ++i) {
    // 每次用 prev/start/end/next 四个点计算 start->end 这一段的受控切线。
    appendSmoothSegment(
      extended_points[i - 1], extended_points[i], extended_points[i + 1],
      extended_points[i + 2], path.poses);
  }

  for (auto & pose : path.poses) {
    // 统一刷新 header，避免局部控制器在 TF 查询时碰到旧时间戳。
    pose.header.frame_id = global_frame_;
    pose.header.stamp = path.header.stamp;
    pose.pose.position.z = 0.0;
  }

  return path;
}

void OrigincarGlobalPlanner::appendSmoothSegment(
  const geometry_msgs::msg::PoseStamped & prev,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & end,
  const geometry_msgs::msg::PoseStamped & next,
  std::vector<geometry_msgs::msg::PoseStamped> & poses) const
{
  // 取四个邻近点的位置和 start/end 的显式朝向，生成一段三次 Hermite 曲线。
  const Vector2 p_prev{prev.pose.position.x, prev.pose.position.y};
  const Vector2 p_start{start.pose.position.x, start.pose.position.y};
  const Vector2 p_end{end.pose.position.x, end.pose.position.y};
  const Vector2 p_next{next.pose.position.x, next.pose.position.y};

  const double yaw_start = tf2::getYaw(start.pose.orientation);
  const double yaw_end = tf2::getYaw(end.pose.orientation);
  const Vector2 tangent_start{std::cos(yaw_start), std::sin(yaw_start)};
  const Vector2 tangent_end{std::cos(yaw_end), std::sin(yaw_end)};

  const auto controlled_tangent = [this](
      const Vector2 & point_prev,
      const Vector2 & point_current,
      const Vector2 & point_next,
      const Vector2 & current_tangent) {
      const Vector2 in_vec = normalized(point_current - point_prev, current_tangent);
      const Vector2 out_vec = normalized(point_next - point_current, current_tangent);

      // 默认切线取入射方向和出射方向的角平分方向；如果出现折返，则优先尊重配置点朝向。
      Vector2 base_tangent = normalized(in_vec + out_vec, current_tangent);
      if (dot(in_vec, out_vec) < 0.0) {
        base_tangent = current_tangent;
      }

      const double turn_angle = clampedAcos(dot(in_vec, out_vec));
      double boost_factor = 1.0;
      if (turn_angle > M_PI / 6.0) {
        // 大转角处增强配置朝向的影响，避免曲线为了追求平滑而切到路线外侧太多。
        const double ratio = (turn_angle - M_PI / 6.0) / (M_PI / 2.0);
        boost_factor = 1.0 + ratio * 2.0;
      }

      return normalized(base_tangent + current_tangent * (tension_ * boost_factor), current_tangent);
    };

  Vector2 m1 = controlled_tangent(p_prev, p_start, p_end, tangent_start);
  Vector2 m2 = controlled_tangent(p_start, p_end, p_next, tangent_end);

  const double segment_length = norm(p_end - p_start);
  if (segment_length <= std::numeric_limits<double>::epsilon()) {
    return;
  }

  m1 = m1 * (segment_length * tension_);
  m2 = m2 * (segment_length * tension_);

  const Vector2 segment_dir = normalized(p_end - p_start);
  if (dot(segment_dir, tangent_start) < 0.0) {
    // 如果配置朝向与实际段方向相反，缩短该端切线，避免生成回头弯。
    m1 = tangent_start * (segment_length * 0.5);
  }
  if (dot(segment_dir, tangent_end) < 0.0) {
    m2 = tangent_end * (segment_length * 0.5);
  }

  const int steps = std::max(
    min_interpolation_steps_,
    static_cast<int>(std::ceil(segment_length * path_resolution_factor_)));

  for (int i = 0; i <= steps; ++i) {
    if (!poses.empty() && i == 0) {
      // 相邻段共享端点，跳过重复点，避免控制器看到零长度段。
      continue;
    }

    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const double t_sq = t * t;
    const double t_cu = t_sq * t;

    const double h00 = 2.0 * t_cu - 3.0 * t_sq + 1.0;
    const double h10 = t_cu - 2.0 * t_sq + t;
    const double h01 = -2.0 * t_cu + 3.0 * t_sq;
    const double h11 = t_cu - t_sq;

    geometry_msgs::msg::PoseStamped pose;
    pose.header = start.header;
    pose.pose.position.x = h00 * p_start.x + h10 * m1.x + h01 * p_end.x + h11 * m2.x;
    pose.pose.position.y = h00 * p_start.y + h10 * m1.y + h01 * p_end.y + h11 * m2.y;
    pose.pose.position.z = 0.0;

    const Vector2 derivative{
      (6.0 * t_sq - 6.0 * t) * p_start.x + (3.0 * t_sq - 4.0 * t + 1.0) * m1.x +
        (-6.0 * t_sq + 6.0 * t) * p_end.x + (3.0 * t_sq - 2.0 * t) * m2.x,
      (6.0 * t_sq - 6.0 * t) * p_start.y + (3.0 * t_sq - 4.0 * t + 1.0) * m1.y +
        (-6.0 * t_sq + 6.0 * t) * p_end.y + (3.0 * t_sq - 2.0 * t) * m2.y};

    // 用曲线导数作为路径点朝向，使控制器接近终点或调试显示时方向连续。
    pose.pose.orientation = quaternionFromYaw(std::atan2(derivative.y, derivative.x));
    poses.push_back(pose);
  }
}

nav_msgs::msg::Path OrigincarGlobalPlanner::trimPathFromStart(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & start) const
{
  // 从路径尾部向前找离 start 最近的一段，保留它之后的路径。
  // 这样可以删除机器人身后或与当前位置重叠的插值点。
  if (path.poses.empty() || trim_distance_ <= 0.0) {
    return path;
  }

  const double trim_distance_sq = trim_distance_ * trim_distance_;
  auto found = path.poses.rend();
  for (auto it = path.poses.rbegin(); it != path.poses.rend(); ++it) {
    const double dx = it->pose.position.x - start.pose.position.x;
    const double dy = it->pose.position.y - start.pose.position.y;
    if (dx * dx + dy * dy < trim_distance_sq) {
      found = it;
      break;
    }
  }

  if (found == path.poses.rend()) {
    return path;
  }

  auto keep_begin = (found + 1).base();
  nav_msgs::msg::Path trimmed;
  trimmed.header = path.header;
  trimmed.poses.assign(keep_begin, path.poses.end());
  return trimmed;
}

nav_msgs::msg::Path OrigincarGlobalPlanner::createFallbackPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  struct SearchNode
  {
    unsigned int x{0};
    unsigned int y{0};
    unsigned int yaw_bin{0};
    unsigned int direction{0};
    double f{0.0};
    double g{0.0};
  };

  struct CompareNode
  {
    bool operator()(const SearchNode & lhs, const SearchNode & rhs) const
    {
      return lhs.f > rhs.f;
    }
  };

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (!costmap_) {
    RCLCPP_ERROR(node_->get_logger(), "Fallback Hybrid A* planner has no costmap");
    return path;
  }

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  unsigned int goal_mx = 0;
  unsigned int goal_my = 0;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_ERROR(node_->get_logger(), "Fallback Hybrid A* start or goal is outside costmap");
    return path;
  }

  geometry_msgs::msg::PoseStamped planning_start = start;
  geometry_msgs::msg::PoseStamped planning_goal = goal;
  const auto is_cell_traversable = [this](
      const nav2_costmap_2d::Costmap2D & costmap, unsigned int x, unsigned int y) {
      const unsigned char cost = costmap.getCost(x, y);
      if (cost == nav2_costmap_2d::NO_INFORMATION) {
        return fallback_hybrid_.allow_unknown;
      }
      return cost < fallback_hybrid_.lethal_cost;
    };

  const auto is_downsampled_cell_traversable = [&](
      const nav2_costmap_2d::Costmap2D & costmap,
      unsigned int cell_x,
      unsigned int cell_y,
      unsigned int downsample_factor) {
      const unsigned int start_x = cell_x * downsample_factor;
      const unsigned int start_y = cell_y * downsample_factor;
      const unsigned int end_x = std::min(start_x + downsample_factor, costmap.getSizeInCellsX());
      const unsigned int end_y = std::min(start_y + downsample_factor, costmap.getSizeInCellsY());
      if (start_x >= costmap.getSizeInCellsX() || start_y >= costmap.getSizeInCellsY()) {
        return false;
      }
      for (unsigned int y = start_y; y < end_y; ++y) {
        for (unsigned int x = start_x; x < end_x; ++x) {
          if (!is_cell_traversable(costmap, x, y)) {
            return false;
          }
        }
      }
      return true;
    };

  const auto start_cost = costmap_->getCost(start_mx, start_my);
  const auto goal_cost = costmap_->getCost(goal_mx, goal_my);
  const auto find_nearest_lateral_traversable = [&](
      const geometry_msgs::msg::PoseStamped & seed,
      geometry_msgs::msg::PoseStamped & adjusted,
      unsigned int & adjusted_mx,
      unsigned int & adjusted_my,
      unsigned char & adjusted_cost) {
      unsigned int seed_mx = 0;
      unsigned int seed_my = 0;
      if (!costmap_->worldToMap(seed.pose.position.x, seed.pose.position.y, seed_mx, seed_my)) {
        return false;
      }
      adjusted_cost = costmap_->getCost(seed_mx, seed_my);
      if (is_cell_traversable(*costmap_, seed_mx, seed_my)) {
        adjusted = seed;
        adjusted_mx = seed_mx;
        adjusted_my = seed_my;
        return true;
      }
      if (!fallback_hybrid_.adjust_blocked_endpoints) {
        return false;
      }

      const double max_radius = fallback_hybrid_.blocked_endpoint_search_radius;
      if (max_radius <= 0.0) {
        return false;
      }
      const double step = std::max(costmap_->getResolution(), 0.01);
      const double yaw = tf2::getYaw(seed.pose.orientation);
      const double left_x = -std::sin(yaw);
      const double left_y = std::cos(yaw);
      const int max_steps = std::max(1, static_cast<int>(std::ceil(max_radius / step)));

      for (int i = 1; i <= max_steps; ++i) {
        const double distance = std::min(max_radius, step * static_cast<double>(i));
        for (const double side : {1.0, -1.0}) {
          geometry_msgs::msg::PoseStamped candidate = seed;
          candidate.pose.position.x = seed.pose.position.x + side * distance * left_x;
          candidate.pose.position.y = seed.pose.position.y + side * distance * left_y;
          unsigned int mx = 0;
          unsigned int my = 0;
          if (!costmap_->worldToMap(candidate.pose.position.x, candidate.pose.position.y, mx, my) ||
            !is_cell_traversable(*costmap_, mx, my))
          {
            continue;
          }
          adjusted = candidate;
          adjusted_mx = mx;
          adjusted_my = my;
          adjusted_cost = costmap_->getCost(mx, my);
          return true;
        }
      }
      return false;
    };

  unsigned char planning_start_cost = start_cost;
  unsigned char planning_goal_cost = goal_cost;
  if (!find_nearest_lateral_traversable(
      start, planning_start, start_mx, start_my, planning_start_cost) ||
    !find_nearest_lateral_traversable(goal, planning_goal, goal_mx, goal_my, planning_goal_cost))
  {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Fallback Hybrid A* start or goal is blocked and no lateral traversable endpoint was found: "
      "start=(%u,%u) cost=%u, goal=(%u,%u) cost=%u",
      start_mx, start_my, start_cost, goal_mx, goal_my, goal_cost);
    return path;
  }

  if (planning_start.pose.position.x != start.pose.position.x ||
    planning_start.pose.position.y != start.pose.position.y)
  {
    RCLCPP_WARN(
      node_->get_logger(),
      "Fallback Hybrid A* adjusted blocked start laterally from (%.3f, %.3f) to (%.3f, %.3f), cost=%u",
      start.pose.position.x, start.pose.position.y,
      planning_start.pose.position.x, planning_start.pose.position.y, planning_start_cost);
  }
  if (planning_goal.pose.position.x != goal.pose.position.x ||
    planning_goal.pose.position.y != goal.pose.position.y)
  {
    RCLCPP_WARN(
      node_->get_logger(),
      "Fallback Hybrid A* adjusted blocked goal laterally from (%.3f, %.3f) to (%.3f, %.3f), cost=%u",
      goal.pose.position.x, goal.pose.position.y,
      planning_goal.pose.position.x, planning_goal.pose.position.y, planning_goal_cost);
  }

  const unsigned int width = costmap_->getSizeInCellsX();
  const unsigned int height = costmap_->getSizeInCellsY();
  const unsigned int downsample_factor =
    static_cast<unsigned int>(std::max(fallback_hybrid_.grid_downsample_factor, 1));
  const unsigned int grid_width = (width + downsample_factor - 1) / downsample_factor;
  const unsigned int grid_height = (height + downsample_factor - 1) / downsample_factor;
  const unsigned int yaw_bins = static_cast<unsigned int>(std::max(fallback_hybrid_.yaw_bins, 8));
  const unsigned int direction_count = fallback_hybrid_.allow_reverse ? 2U : 1U;
  const size_t cell_count =
    static_cast<size_t>(grid_width) * static_cast<size_t>(grid_height) *
    static_cast<size_t>(yaw_bins) * static_cast<size_t>(direction_count);

  const auto yaw_to_bin = [yaw_bins](double yaw) {
      const double wrapped = angles::normalize_angle(yaw);
      const double shifted = wrapped + M_PI;
      unsigned int bin = static_cast<unsigned int>(
        std::floor(shifted / (2.0 * M_PI) * static_cast<double>(yaw_bins)));
      return std::min(bin, yaw_bins - 1);
    };

  const auto simulate_pose = [wheelbase = fallback_hybrid_.wheelbase](
      double wx,
      double wy,
      double yaw,
      double steer,
      double distance,
      double & out_x,
      double & out_y,
      double & out_yaw) {
      const double curvature = std::tan(steer) / wheelbase;
      if (std::abs(curvature) < 1.0e-6) {
        out_x = wx + distance * std::cos(yaw);
        out_y = wy + distance * std::sin(yaw);
        out_yaw = yaw;
        return;
      }
      out_yaw = angles::normalize_angle(yaw + curvature * distance);
      out_x = wx + (std::sin(out_yaw) - std::sin(yaw)) / curvature;
      out_y = wy - (std::cos(out_yaw) - std::cos(yaw)) / curvature;
    };

  const double start_yaw = tf2::getYaw(planning_start.pose.orientation);
  const double goal_yaw = tf2::getYaw(planning_goal.pose.orientation);
  const double start_wx = planning_start.pose.position.x;
  const double start_wy = planning_start.pose.position.y;
  const double goal_wx = planning_goal.pose.position.x;
  const double goal_wy = planning_goal.pose.position.y;
  const unsigned int search_start_x = start_mx / downsample_factor;
  const unsigned int search_start_y = start_my / downsample_factor;
  const unsigned int search_goal_x = goal_mx / downsample_factor;
  const unsigned int search_goal_y = goal_my / downsample_factor;
  const unsigned int start_yaw_bin = yaw_to_bin(start_yaw);
  const size_t start_id =
    flattenHybridState(search_start_x, search_start_y, start_yaw_bin, 0, grid_width, grid_height, yaw_bins);

  std::vector<double> g_score(cell_count, std::numeric_limits<double>::infinity());
  std::vector<double> travel_distance(cell_count, std::numeric_limits<double>::infinity());
  std::vector<size_t> came_from(cell_count, std::numeric_limits<size_t>::max());
  std::vector<bool> closed(cell_count, false);
  std::vector<double> state_x(cell_count, 0.0);
  std::vector<double> state_y(cell_count, 0.0);
  std::vector<double> state_yaw(cell_count, 0.0);
  std::priority_queue<SearchNode, std::vector<SearchNode>, CompareNode> open;

  const double yaw_soft_tolerance = std::max(fallback_hybrid_.yaw_tolerance, 0.01);
  const auto heuristic = [&](double wx, double wy, double yaw) {
      const double dist = std::hypot(wx - goal_wx, wy - goal_wy);
      const double yaw_error = std::max(angleDistance(yaw, goal_yaw) - yaw_soft_tolerance, 0.0);
      return dist + fallback_hybrid_.goal_yaw_weight * yaw_error;
    };

  g_score[start_id] = 0.0;
  travel_distance[start_id] = 0.0;
  state_x[start_id] = start_wx;
  state_y[start_id] = start_wy;
  state_yaw[start_id] = angles::normalize_angle(start_yaw);
  open.push({
      search_start_x, search_start_y, start_yaw_bin, 0,
      heuristic(start_wx, start_wy, start_yaw), 0.0});

  const double max_steer = fallback_hybrid_.max_steering_angle;
  const int steering_samples = std::max(fallback_hybrid_.steering_samples, 3);
  const double step_distance = std::max(
    fallback_hybrid_.step_distance,
    std::max(costmap_->getResolution() * static_cast<double>(downsample_factor), 0.03));
  const double goal_tolerance = std::max(fallback_hybrid_.goal_tolerance, costmap_->getResolution());
  const double collision_step = std::max(costmap_->getResolution() * 0.5, 0.01);
  const double direct_distance = std::hypot(goal_wx - start_wx, goal_wy - start_wy);
  const double max_travel_distance = std::max(
    direct_distance * fallback_hybrid_.max_path_length_ratio,
    direct_distance + std::max(1.0, step_distance * 10.0));

  std::vector<double> steering_set;
  steering_set.reserve(static_cast<size_t>(steering_samples));
  for (int i = 0; i < steering_samples; ++i) {
    const double ratio =
      -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(steering_samples - 1);
    steering_set.push_back(ratio * max_steer);
  }

  const auto arc_traversable = [&](double wx, double wy, double yaw, double steer, double distance) {
      const int steps =
        std::max(1, static_cast<int>(std::ceil(std::abs(distance) / collision_step)));
      for (int i = 1; i <= steps; ++i) {
        const double sample_distance = distance * static_cast<double>(i) / static_cast<double>(steps);
        double sample_x = 0.0;
        double sample_y = 0.0;
        double sample_yaw = 0.0;
        simulate_pose(wx, wy, yaw, steer, sample_distance, sample_x, sample_y, sample_yaw);
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!costmap_->worldToMap(sample_x, sample_y, mx, my) ||
          !is_cell_traversable(*costmap_, mx, my))
        {
          return false;
        }
      }
      return true;
    };

  size_t goal_id = std::numeric_limits<size_t>::max();
  int iterations = 0;
  while (!open.empty()) {
    if (++iterations > fallback_hybrid_.max_iterations) {
      break;
    }

    const auto current = open.top();
    open.pop();
    const size_t current_id = flattenHybridState(
      current.x, current.y, current.yaw_bin, current.direction, grid_width, grid_height, yaw_bins);
    if (closed[current_id]) {
      continue;
    }
    closed[current_id] = true;

    const double current_x = state_x[current_id];
    const double current_y = state_y[current_id];
    const double current_yaw = state_yaw[current_id];
    const bool reached_position =
      std::hypot(current_x - goal_wx, current_y - goal_wy) <= goal_tolerance ||
      (current.x == search_goal_x && current.y == search_goal_y);
    if (reached_position && angleDistance(current_yaw, goal_yaw) <= fallback_hybrid_.yaw_tolerance) {
      goal_id = current_id;
      break;
    }

    for (unsigned int next_direction = 0; next_direction < direction_count; ++next_direction) {
      const double direction_sign = next_direction == 0 ? 1.0 : -1.0;
      const double signed_step = direction_sign * step_distance;
      for (const double steer : steering_set) {
        if (!arc_traversable(current_x, current_y, current_yaw, steer, signed_step)) {
          continue;
        }

        double next_x = 0.0;
        double next_y = 0.0;
        double next_yaw = 0.0;
        simulate_pose(current_x, current_y, current_yaw, steer, signed_step, next_x, next_y, next_yaw);
        const double next_travel_distance = travel_distance[current_id] + step_distance;
        if (next_travel_distance > max_travel_distance) {
          continue;
        }

        unsigned int full_x = 0;
        unsigned int full_y = 0;
        if (!costmap_->worldToMap(next_x, next_y, full_x, full_y)) {
          continue;
        }
        const unsigned int ux = full_x / downsample_factor;
        const unsigned int uy = full_y / downsample_factor;
        const bool is_adjusted_endpoint_cell =
          (full_x == start_mx && full_y == start_my) ||
          (full_x == goal_mx && full_y == goal_my);
        if (ux >= grid_width || uy >= grid_height ||
          (!is_adjusted_endpoint_cell &&
          !is_downsampled_cell_traversable(*costmap_, ux, uy, downsample_factor)))
        {
          continue;
        }

        const unsigned int yaw_bin = yaw_to_bin(next_yaw);
        const size_t neighbor_id =
          flattenHybridState(ux, uy, yaw_bin, next_direction, grid_width, grid_height, yaw_bins);
        if (closed[neighbor_id]) {
          continue;
        }

        const double normalized_cost =
          static_cast<double>(costmap_->getCost(full_x, full_y)) /
          static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
        const double reverse_cost =
          next_direction == 0 ? 0.0 : fallback_hybrid_.reverse_cost_weight;
        const double direction_change_cost =
          next_direction == current.direction ? 0.0 : fallback_hybrid_.direction_change_cost_weight;
        const double tentative_g =
          g_score[current_id] + step_distance +
          fallback_hybrid_.cost_weight * normalized_cost +
          fallback_hybrid_.steering_cost_weight * std::abs(steer) / max_steer +
          reverse_cost + direction_change_cost;

        if (tentative_g < g_score[neighbor_id]) {
          came_from[neighbor_id] = current_id;
          g_score[neighbor_id] = tentative_g;
          travel_distance[neighbor_id] = next_travel_distance;
          state_x[neighbor_id] = next_x;
          state_y[neighbor_id] = next_y;
          state_yaw[neighbor_id] = next_yaw;
          open.push({
              ux, uy, yaw_bin, next_direction,
              tentative_g + heuristic(next_x, next_y, next_yaw), tentative_g});
        }
      }
    }
  }

  if (goal_id == std::numeric_limits<size_t>::max()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Fallback Hybrid A* planner failed after %d iterations: start=(%u,%u) cost=%u, goal=(%u,%u) cost=%u",
      iterations, start_mx, start_my, start_cost,
      goal_mx, goal_my, goal_cost);
    return path;
  }

  std::vector<size_t> ids;
  for (size_t current = goal_id; current != std::numeric_limits<size_t>::max();
    current = came_from[current])
  {
    ids.push_back(current);
    if (current == start_id) {
      break;
    }
  }
  if (ids.empty() || ids.back() != start_id) {
    RCLCPP_ERROR(node_->get_logger(), "Fallback Hybrid A* failed to reconstruct path");
    return nav_msgs::msg::Path();
  }
  std::reverse(ids.begin(), ids.end());

  path.poses.reserve(ids.size());
  for (const auto id : ids) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = state_x[id];
    pose.pose.position.y = state_y[id];
    pose.pose.position.z = 0.0;
    pose.pose.orientation = quaternionFromYaw(state_yaw[id]);
    path.poses.push_back(pose);
  }

  if (!path.poses.empty()) {
    path.poses.front().pose.orientation = planning_start.pose.orientation;
    path.poses.front().pose.position.x = planning_start.pose.position.x;
    path.poses.front().pose.position.y = planning_start.pose.position.y;
    path.poses.back().pose.position.x = planning_goal.pose.position.x;
    path.poses.back().pose.position.y = planning_goal.pose.position.y;
    path.poses.back().pose.orientation = planning_goal.pose.orientation;
  }

  if (fallback_hybrid_.sample_interval < step_distance && path.poses.size() >= 2) {
    nav_msgs::msg::Path resampled;
    resampled.header = path.header;
    for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
      const auto & a = path.poses[i];
      const auto & b = path.poses[i + 1];
      if (i == 0) {
        resampled.poses.push_back(a);
      }
      const double dx = b.pose.position.x - a.pose.position.x;
      const double dy = b.pose.position.y - a.pose.position.y;
      const double segment_length = std::hypot(dx, dy);
      const int steps =
        std::max(1, static_cast<int>(std::ceil(segment_length / fallback_hybrid_.sample_interval)));
      const double yaw_a = tf2::getYaw(a.pose.orientation);
      const double yaw_delta = angles::shortest_angular_distance(yaw_a, tf2::getYaw(b.pose.orientation));
      for (int step = 1; step <= steps; ++step) {
        const double ratio = static_cast<double>(step) / static_cast<double>(steps);
        auto pose = a;
        pose.pose.position.x = a.pose.position.x + ratio * dx;
        pose.pose.position.y = a.pose.position.y + ratio * dy;
        pose.pose.position.z = 0.0;
        pose.pose.orientation = quaternionFromYaw(angles::normalize_angle(yaw_a + ratio * yaw_delta));
        resampled.poses.push_back(pose);
      }
    }
    path = resampled;
    path.poses.front().pose.orientation = planning_start.pose.orientation;
    path.poses.back().pose.orientation = planning_goal.pose.orientation;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Created fallback Hybrid A* path with %zu poses in %d iterations%s",
    path.poses.size(), iterations, fallback_hybrid_.allow_reverse ? " (reverse enabled)" : "");
  return path;
}

nav_msgs::msg::Path OrigincarGlobalPlanner::createDynamicReversePlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  const Vector2 start_xy{start.pose.position.x, start.pose.position.y};
  const Vector2 goal_xy{goal.pose.position.x, goal.pose.position.y};
  (void)start_xy;
  (void)goal_xy;

  for (const double prep_distance : transition_reverse_prep_distances_) {
    for (const double turn_radius : transition_turn_radii_) {
      auto candidate = createReverseTurnCandidate(start, goal, prep_distance, turn_radius);
      if (candidate.poses.empty()) {
        continue;
      }
      if (!isPathCollisionFree(candidate)) {
        continue;
      }

      markDynamicTransitionPath(candidate);
      RCLCPP_INFO(
        node_->get_logger(),
        "Created reverse-turn transition path with %zu poses, prep=%.2f m, radius=%.2f m",
        candidate.poses.size(), prep_distance, turn_radius);
      return candidate;
    }
  }

  RCLCPP_WARN(
    node_->get_logger(),
    "No collision-free dynamic transition candidate found, using fallback smooth transition");

  std::vector<geometry_msgs::msg::PoseStamped> waypoints;
  waypoints.reserve(2);

  auto start_pose = start;
  start_pose.header.frame_id = global_frame_;
  start_pose.header.stamp = node_->now();
  start_pose.pose.position.z = 0.0;
  start_pose.pose.orientation =
    quaternionFromYaw(angles::normalize_angle(tf2::getYaw(start.pose.orientation) + M_PI));
  waypoints.push_back(start_pose);

  auto goal_pose = goal;
  goal_pose.header.frame_id = global_frame_;
  goal_pose.header.stamp = node_->now();
  goal_pose.pose.position.z = 0.0;
  const auto parking_orientation = goal_pose.pose.orientation;
  goal_pose.pose.orientation =
    quaternionFromYaw(angles::normalize_angle(tf2::getYaw(goal.pose.orientation) + M_PI));
  waypoints.push_back(goal_pose);

  auto path = generateSmoothPath(waypoints);
  path = trimPathFromStart(path, start);
  if (path.poses.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Dynamic reverse transition produced an empty path");
    return nav_msgs::msg::Path();
  }
  path.poses.back().pose.orientation = parking_orientation;
  markDynamicTransitionPath(path);

  RCLCPP_INFO(
    node_->get_logger(),
    "Created dynamic reverse transition path with %zu poses", path.poses.size());
  return path;
}

nav_msgs::msg::Path OrigincarGlobalPlanner::createForwardTransitionPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  double target_yaw) const
{
  auto start_pose = start;
  start_pose.header.frame_id = global_frame_;
  start_pose.header.stamp = node_->now();
  start_pose.pose.position.z = 0.0;

  auto goal_pose = goal;
  goal_pose.header.frame_id = global_frame_;
  goal_pose.header.stamp = node_->now();
  goal_pose.pose.position.z = 0.0;
  goal_pose.pose.orientation = quaternionFromYaw(target_yaw);

  auto path = generateSmoothPath({start_pose, goal_pose});
  if (!path.poses.empty()) {
    path.poses.back().pose.orientation = goal_pose.pose.orientation;
  }
  return path;
}

nav_msgs::msg::Path OrigincarGlobalPlanner::createReverseTurnCandidate(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  double prep_distance,
  double turn_radius) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  auto current = start;
  current.header = path.header;
  current.pose.position.z = 0.0;
  path.poses.push_back(current);

  appendReverseStraight(path, current, prep_distance);
  current = path.poses.back();

  const double target_yaw = tf2::getYaw(goal.pose.orientation);
  current = appendReverseArc(path, current, target_yaw, turn_radius);

  if (!path.poses.empty()) {
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return path;
}

void OrigincarGlobalPlanner::appendReverseStraight(
  nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & start,
  double distance) const
{
  if (distance <= 0.0) {
    return;
  }

  const double yaw = tf2::getYaw(start.pose.orientation);
  const int steps = std::max(1, static_cast<int>(std::ceil(distance / transition_sample_interval_)));
  for (int i = 1; i <= steps; ++i) {
    const double s = distance * static_cast<double>(i) / static_cast<double>(steps);
    auto pose = start;
    pose.header = path.header;
    pose.pose.position.x = start.pose.position.x - s * std::cos(yaw);
    pose.pose.position.y = start.pose.position.y - s * std::sin(yaw);
    pose.pose.position.z = 0.0;
    path.poses.push_back(pose);
  }
}

geometry_msgs::msg::PoseStamped OrigincarGlobalPlanner::appendReverseArc(
  nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & start,
  double target_yaw,
  double turn_radius) const
{
  const double start_yaw = tf2::getYaw(start.pose.orientation);
  const double yaw_delta = angles::shortest_angular_distance(start_yaw, target_yaw);
  if (std::fabs(yaw_delta) < 1.0e-3 || turn_radius <= 0.0) {
    return start;
  }

  // 倒车时，路径曲率符号与车头 yaw 变化方向相反。
  const double curvature = yaw_delta > 0.0 ? -1.0 / turn_radius : 1.0 / turn_radius;
  const double arc_length = std::fabs(yaw_delta) * turn_radius;
  const int steps = std::max(2, static_cast<int>(std::ceil(arc_length / transition_sample_interval_)));

  geometry_msgs::msg::PoseStamped last = start;
  for (int i = 1; i <= steps; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(steps);
    const double yaw = angles::normalize_angle(start_yaw + yaw_delta * ratio);

    auto pose = start;
    pose.header = path.header;
    pose.pose.position.x =
      start.pose.position.x + (std::sin(yaw) - std::sin(start_yaw)) / curvature;
    pose.pose.position.y =
      start.pose.position.y - (std::cos(yaw) - std::cos(start_yaw)) / curvature;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = quaternionFromYaw(yaw);
    path.poses.push_back(pose);
    last = pose;
  }

  return last;
}

void OrigincarGlobalPlanner::appendPathSkippingFirst(
  nav_msgs::msg::Path & path,
  const nav_msgs::msg::Path & suffix) const
{
  if (suffix.poses.empty()) {
    return;
  }

  for (size_t i = 1; i < suffix.poses.size(); ++i) {
    auto pose = suffix.poses[i];
    pose.header = path.header;
    path.poses.push_back(pose);
  }
}

void OrigincarGlobalPlanner::markDynamicTransitionPath(nav_msgs::msg::Path & path) const
{
  for (auto & pose : path.poses) {
    pose.header.frame_id = global_frame_;
    pose.header.stamp = path.header.stamp;
    pose.pose.position.z = kDynamicReverseGoalCode;
  }
}

bool OrigincarGlobalPlanner::isPathCollisionFree(const nav_msgs::msg::Path & path) const
{
  if (!costmap_) {
    return true;
  }

  for (const auto & pose : path.poses) {
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap_->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
      return false;
    }
    if (costmap_->getCost(mx, my) >= kTransitionBlockedCost) {
      return false;
    }
  }
  return true;
}

bool OrigincarGlobalPlanner::isDynamicReverseGoal(
  const geometry_msgs::msg::PoseStamped & goal) const
{
  // z 编码来自 action goal，经过 YAML/CLI/RViz/消息序列化后可能出现 -0.999999 这类误差。
  // 因此这里按项目约定使用 0.01 容差，而不是直接做浮点 == 比较。
  return std::fabs(goal.pose.position.z - kDynamicReverseGoalCode) <= kGoalRouteTolerance;
}

int OrigincarGlobalPlanner::routeIdFromGoal(const geometry_msgs::msg::PoseStamped & goal) const
{
  // 约定：goal.pose.position.z = N 表示选择 route_N。
  // RViz 普通目标 z 通常为 0，因此会自然走 fallback。
  const double encoded_id = goal.pose.position.z;
  const auto rounded_id = static_cast<int>(std::lround(encoded_id));
  if (std::fabs(encoded_id - static_cast<double>(rounded_id)) > kGoalRouteTolerance) {
    return 0;
  }

  return rounded_id >= 1 ? rounded_id : 0;
}

std::string OrigincarGlobalPlanner::scopedParam(const std::string & param_name) const
{
  return name_ + "." + param_name;
}

}  // namespace origincar_nav_standalone
