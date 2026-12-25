#include "origincar_nav_standalone/costmap_route_global_planner.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

#include "angles/angles.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/constants.hpp"
#include "nav2_smac_planner/node_hybrid.hpp"
#include "origincar_nav_standalone/param_utils.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace origincar_nav_standalone
{
namespace
{

using Clock = std::chrono::steady_clock;

constexpr double kGoalRouteTolerance = 0.01;
constexpr double kDynamicReverseGoalCode = -1.0;
constexpr double kDegreesToRadians = M_PI / 180.0;
constexpr double kDuplicatePointDistance = 0.02;

struct Vector2
{
  double x{0.0};
  double y{0.0};
};

double distance2d(double ax, double ay, double bx, double by)
{
  return std::hypot(ax - bx, ay - by);
}

double angleDistance(double lhs, double rhs)
{
  return std::fabs(angles::normalize_angle(lhs - rhs));
}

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
  if (!node[field_name]) {
    throw std::runtime_error(
            "Missing '" + field_name + "' in " + route_name +
            " point " + std::to_string(point_index));
  }

  return node[field_name].as<double>();
}

size_t flatten2d(unsigned int x, unsigned int y, unsigned int width)
{
  return static_cast<size_t>(y) * width + x;
}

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

double distancePointToSegment(double px, double py, double ax, double ay, double bx, double by)
{
  const double vx = bx - ax;
  const double vy = by - ay;
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= std::numeric_limits<double>::epsilon()) {
    return distance2d(px, py, ax, ay);
  }

  const double t = std::clamp(((px - ax) * vx + (py - ay) * vy) / length_sq, 0.0, 1.0);
  return distance2d(px, py, ax + t * vx, ay + t * vy);
}

std::vector<double> makeSteeringSet(int steering_samples, double max_steer)
{
  std::vector<double> steering_set;
  steering_samples = std::max(steering_samples, 3);
  steering_set.reserve(static_cast<size_t>(steering_samples));
  for (int i = 0; i < steering_samples; ++i) {
    const double ratio =
      -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(steering_samples - 1);
    steering_set.push_back(ratio * max_steer);
  }
  return steering_set;
}

}  // namespace

void CostmapRouteGlobalPlanner::configure(
  rclcpp::Node * node,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  nav2_costmap_2d::Costmap2D * costmap)
{
  node_ = node;
  if (!node_) {
    throw std::runtime_error("Null node in CostmapRouteGlobalPlanner");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ = costmap;
  rclcpp::NodeOptions smac_node_options;
  smac_node_options.use_global_arguments(false);
  smac_lifecycle_node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    node_->get_name() + std::string("_smac_adapter"), "", smac_node_options);

  declareParameterIfNotDeclared(
    node_, scopedParam("global_frame"), rclcpp::ParameterValue(std::string("map")));
  node_->get_parameter(scopedParam("global_frame"), global_frame_);

  loadParameters();
  RCLCPP_INFO(
    node_->get_logger(), "Configured %s costmap route planner with %zu routes",
    name_.c_str(), routes_.size());
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path empty;
  empty.header.frame_id = global_frame_;
  empty.header.stamp = node_->now();

  if (!costmap_) {
    RCLCPP_WARN(node_->get_logger(), "Costmap route planner cannot plan before /costmap is received");
    return empty;
  }

  auto planning_start = start;
  planning_start.header.frame_id = global_frame_;
  planning_start.header.stamp = node_->now();
  planning_start.pose.position.z = 0.0;
  if (!adjustEndpointIfNeeded(planning_start, planning_start, "start")) {
    return empty;
  }

  auto planning_goal = goal;
  if (planning_goal.header.frame_id.empty()) {
    planning_goal.header.frame_id = global_frame_;
  }
  planning_goal.header.stamp = node_->now();

  if (isDynamicReverseGoal(planning_goal)) {
    return createDynamicReversePlan(planning_start, planning_goal);
  }

  const int route_id = routeIdFromGoal(planning_goal);
  if (route_id == 0) {
    planning_goal.pose.position.z = 0.0;
    if (!adjustEndpointIfNeeded(planning_goal, planning_goal, "goal")) {
      return empty;
    }
    return createSegmentPlan(planning_start, planning_goal);
  }

  const auto route_it = routes_.find(route_id);
  if (route_it == routes_.end()) {
    RCLCPP_ERROR(node_->get_logger(), "Route id %d is not configured", route_id);
    return empty;
  }
  if (route_it->second.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Route id %d has no points", route_id);
    return empty;
  }

  return createRoutePlan(planning_start, route_id, route_it->second);
}

void CostmapRouteGlobalPlanner::loadParameters()
{
  const std::string default_routes_file =
    ament_index_cpp::get_package_share_directory("origincar_nav_standalone") +
    "/config/global_routes.yaml";

  declareParameterIfNotDeclared(
    node_, scopedParam("route_ids"),
    rclcpp::ParameterValue(std::vector<std::string>{"1", "2", "3", "4", "5"}));
  declareParameterIfNotDeclared(
    node_, scopedParam("routes_file"), rclcpp::ParameterValue(default_routes_file));
  declareParameterIfNotDeclared(
    node_, scopedParam("costmap_routes_file"), rclcpp::ParameterValue(std::string("")));
  declareParameterIfNotDeclared(
    node_, scopedParam("planner_type"), rclcpp::ParameterValue(std::string("hybrid_astar")));
  declareParameterIfNotDeclared(
    node_, scopedParam("route_start_skip_distance"), rclcpp::ParameterValue(0.4));
  declareParameterIfNotDeclared(
    node_, scopedParam("adjust_blocked_endpoints"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node_, scopedParam("blocked_endpoint_search_radius"), rclcpp::ParameterValue(0.4));
  declareParameterIfNotDeclared(
    node_, scopedParam("transition_turn_radii"),
    rclcpp::ParameterValue(std::vector<double>{0.40, 0.55}));
  declareParameterIfNotDeclared(
    node_, scopedParam("transition_reverse_prep_distances"),
    rclcpp::ParameterValue(std::vector<double>{0.0, 0.40, 0.70}));
  declareParameterIfNotDeclared(
    node_, scopedParam("transition_sample_interval"), rclcpp::ParameterValue(0.03));

  std::string planner_type;
  node_->get_parameter(scopedParam("costmap_routes_file"), routes_file_);
  if (routes_file_.empty()) {
    node_->get_parameter(scopedParam("routes_file"), routes_file_);
  }
  node_->get_parameter(scopedParam("planner_type"), planner_type);
  node_->get_parameter(scopedParam("route_start_skip_distance"), route_start_skip_distance_);
  node_->get_parameter(scopedParam("adjust_blocked_endpoints"), adjust_blocked_endpoints_);
  node_->get_parameter(scopedParam("blocked_endpoint_search_radius"), blocked_endpoint_search_radius_);
  node_->get_parameter(scopedParam("transition_turn_radii"), transition_turn_radii_);
  node_->get_parameter(
    scopedParam("transition_reverse_prep_distances"), transition_reverse_prep_distances_);
  node_->get_parameter(scopedParam("transition_sample_interval"), transition_sample_interval_);

  std::transform(planner_type.begin(), planner_type.end(), planner_type.begin(), ::tolower);
  if (planner_type == "astar" || planner_type == "a_star" || planner_type == "grid_astar") {
    planner_type_ = PlannerType::Astar;
  } else if (planner_type == "astar_bspline" || planner_type == "a_star_bspline" ||
    planner_type == "grid_astar_bspline")
  {
    planner_type_ = PlannerType::AstarBspline;
  } else if (planner_type == "smac_hybrid" || planner_type == "nav2_smac_hybrid" ||
    planner_type == "smac_hybrid_astar")
  {
    planner_type_ = PlannerType::SmacHybrid;
  } else if (planner_type == "corridor_minimum_snap" ||
    planner_type == "corridor_min_snap" ||
    planner_type == "minimum_snap" ||
    planner_type == "corridor_inflation_minimumsnap")
  {
    planner_type_ = PlannerType::CorridorMinimumSnap;
  } else {
    if (planner_type != "hybrid_astar" && planner_type != "hybrid_a_star") {
      RCLCPP_WARN(
        node_->get_logger(), "Unknown planner_type '%s', using hybrid_astar",
        planner_type.c_str());
    }
    planner_type_ = PlannerType::HybridAstar;
  }

  route_start_skip_distance_ = std::max(route_start_skip_distance_, 0.0);
  blocked_endpoint_search_radius_ = std::max(blocked_endpoint_search_radius_, 0.0);
  transition_sample_interval_ = std::max(transition_sample_interval_, 0.01);
  transition_turn_radii_.erase(
    std::remove_if(
      transition_turn_radii_.begin(), transition_turn_radii_.end(),
      [](double radius) {return radius <= 0.05;}),
    transition_turn_radii_.end());
  if (transition_turn_radii_.empty()) {
    transition_turn_radii_ = {0.40, 0.55};
  }
  transition_reverse_prep_distances_.erase(
    std::remove_if(
      transition_reverse_prep_distances_.begin(), transition_reverse_prep_distances_.end(),
      [](double distance) {return distance < 0.0;}),
    transition_reverse_prep_distances_.end());
  if (transition_reverse_prep_distances_.empty()) {
    transition_reverse_prep_distances_ = {0.0, 0.40, 0.70};
  }

  loadHybridParameters();
  loadAstarParameters();
  loadAstarBsplineParameters();
  loadSmacHybridParameters();
  loadCorridorMinimumSnapParameters();
  if (!loadRoutes()) {
    RCLCPP_WARN(node_->get_logger(), "No valid costmap global routes were loaded");
  }
}

void CostmapRouteGlobalPlanner::loadHybridParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("fallback_hybrid." + suffix);
    };

  declareParameterIfNotDeclared(node_, param("allow_reverse"), rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(node_, param("allow_unknown"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(node_, param("lethal_cost"), rclcpp::ParameterValue(253));
  declareParameterIfNotDeclared(node_, param("cost_weight"), rclcpp::ParameterValue(0.02));
  declareParameterIfNotDeclared(node_, param("grid_downsample_factor"), rclcpp::ParameterValue(1));
  declareParameterIfNotDeclared(node_, param("wheelbase"), rclcpp::ParameterValue(0.143));
  declareParameterIfNotDeclared(node_, param("max_steering_angle"), rclcpp::ParameterValue(0.628318));
  declareParameterIfNotDeclared(node_, param("yaw_bins"), rclcpp::ParameterValue(36));
  declareParameterIfNotDeclared(node_, param("steering_samples"), rclcpp::ParameterValue(7));
  declareParameterIfNotDeclared(node_, param("step_distance"), rclcpp::ParameterValue(0.12));
  declareParameterIfNotDeclared(node_, param("goal_tolerance"), rclcpp::ParameterValue(0.12));
  declareParameterIfNotDeclared(node_, param("yaw_tolerance"), rclcpp::ParameterValue(0.70));
  declareParameterIfNotDeclared(node_, param("max_iterations"), rclcpp::ParameterValue(20000));
  declareParameterIfNotDeclared(node_, param("steering_cost_weight"), rclcpp::ParameterValue(0.10));
  declareParameterIfNotDeclared(node_, param("goal_yaw_weight"), rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node_, param("reverse_cost_weight"), rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(
    node_, param("direction_change_cost_weight"), rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(node_, param("max_path_length_ratio"), rclcpp::ParameterValue(8.0));
  declareParameterIfNotDeclared(node_, param("sample_interval"), rclcpp::ParameterValue(0.05));

  int lethal_cost = hybrid_.lethal_cost;
  node_->get_parameter(param("allow_reverse"), hybrid_.allow_reverse);
  node_->get_parameter(param("allow_unknown"), hybrid_.allow_unknown);
  node_->get_parameter(param("lethal_cost"), lethal_cost);
  node_->get_parameter(param("cost_weight"), hybrid_.cost_weight);
  node_->get_parameter(param("grid_downsample_factor"), hybrid_.grid_downsample_factor);
  node_->get_parameter(param("wheelbase"), hybrid_.wheelbase);
  node_->get_parameter(param("max_steering_angle"), hybrid_.max_steering_angle);
  node_->get_parameter(param("yaw_bins"), hybrid_.yaw_bins);
  node_->get_parameter(param("steering_samples"), hybrid_.steering_samples);
  node_->get_parameter(param("step_distance"), hybrid_.step_distance);
  node_->get_parameter(param("goal_tolerance"), hybrid_.goal_tolerance);
  node_->get_parameter(param("yaw_tolerance"), hybrid_.yaw_tolerance);
  node_->get_parameter(param("max_iterations"), hybrid_.max_iterations);
  node_->get_parameter(param("steering_cost_weight"), hybrid_.steering_cost_weight);
  node_->get_parameter(param("goal_yaw_weight"), hybrid_.goal_yaw_weight);
  node_->get_parameter(param("reverse_cost_weight"), hybrid_.reverse_cost_weight);
  node_->get_parameter(param("direction_change_cost_weight"), hybrid_.direction_change_cost_weight);
  node_->get_parameter(param("max_path_length_ratio"), hybrid_.max_path_length_ratio);
  node_->get_parameter(param("sample_interval"), hybrid_.sample_interval);

  lethal_cost = std::clamp(lethal_cost, 1, static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE));
  hybrid_.lethal_cost = static_cast<unsigned char>(lethal_cost);
  hybrid_.cost_weight = std::max(hybrid_.cost_weight, 0.0);
  hybrid_.grid_downsample_factor = std::max(hybrid_.grid_downsample_factor, 1);
  hybrid_.wheelbase = std::max(hybrid_.wheelbase, 1.0e-3);
  hybrid_.max_steering_angle = std::max(hybrid_.max_steering_angle, 1.0e-3);
  hybrid_.yaw_bins = std::max(hybrid_.yaw_bins, 8);
  hybrid_.steering_samples = std::max(hybrid_.steering_samples, 3);
  hybrid_.step_distance = std::max(hybrid_.step_distance, 0.03);
  hybrid_.goal_tolerance = std::max(hybrid_.goal_tolerance, 0.01);
  hybrid_.yaw_tolerance = std::max(hybrid_.yaw_tolerance, 0.01);
  hybrid_.max_iterations = std::max(hybrid_.max_iterations, 1);
  hybrid_.steering_cost_weight = std::max(hybrid_.steering_cost_weight, 0.0);
  hybrid_.goal_yaw_weight = std::max(hybrid_.goal_yaw_weight, 0.0);
  hybrid_.reverse_cost_weight = std::max(hybrid_.reverse_cost_weight, 0.0);
  hybrid_.direction_change_cost_weight = std::max(hybrid_.direction_change_cost_weight, 0.0);
  hybrid_.max_path_length_ratio = std::max(hybrid_.max_path_length_ratio, 1.0);
  hybrid_.sample_interval = std::max(hybrid_.sample_interval, 0.01);
}

void CostmapRouteGlobalPlanner::loadAstarParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("astar." + suffix);
    };

  declareParameterIfNotDeclared(node_, param("allow_unknown"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(node_, param("lethal_cost"), rclcpp::ParameterValue(253));
  declareParameterIfNotDeclared(node_, param("cost_weight"), rclcpp::ParameterValue(0.02));
  declareParameterIfNotDeclared(node_, param("grid_downsample_factor"), rclcpp::ParameterValue(1));
  declareParameterIfNotDeclared(node_, param("max_iterations"), rclcpp::ParameterValue(200000));
  declareParameterIfNotDeclared(node_, param("sample_interval"), rclcpp::ParameterValue(0.05));

  int lethal_cost = astar_.lethal_cost;
  node_->get_parameter(param("allow_unknown"), astar_.allow_unknown);
  node_->get_parameter(param("lethal_cost"), lethal_cost);
  node_->get_parameter(param("cost_weight"), astar_.cost_weight);
  node_->get_parameter(param("grid_downsample_factor"), astar_.grid_downsample_factor);
  node_->get_parameter(param("max_iterations"), astar_.max_iterations);
  node_->get_parameter(param("sample_interval"), astar_.sample_interval);

  lethal_cost = std::clamp(lethal_cost, 1, static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE));
  astar_.lethal_cost = static_cast<unsigned char>(lethal_cost);
  astar_.cost_weight = std::max(astar_.cost_weight, 0.0);
  astar_.grid_downsample_factor = std::max(astar_.grid_downsample_factor, 1);
  astar_.max_iterations = std::max(astar_.max_iterations, 1);
  astar_.sample_interval = std::max(astar_.sample_interval, 0.01);
}

void CostmapRouteGlobalPlanner::loadAstarBsplineParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("astar_bspline." + suffix);
    };

  declareParameterIfNotDeclared(node_, param("min_turning_radius"), rclcpp::ParameterValue(0.35));
  declareParameterIfNotDeclared(node_, param("control_point_spacing"), rclcpp::ParameterValue(0.25));
  declareParameterIfNotDeclared(node_, param("sample_interval"), rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node_, param("iterations"), rclcpp::ParameterValue(80));
  declareParameterIfNotDeclared(node_, param("data_weight"), rclcpp::ParameterValue(0.15));
  declareParameterIfNotDeclared(node_, param("smooth_weight"), rclcpp::ParameterValue(0.35));
  declareParameterIfNotDeclared(node_, param("curvature_weight"), rclcpp::ParameterValue(0.80));
  declareParameterIfNotDeclared(node_, param("collision_weight"), rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(node_, param("max_point_shift"), rclcpp::ParameterValue(0.35));
  declareParameterIfNotDeclared(node_, param("shortcut_enabled"), rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(
    node_, param("collision_sample_interval"), rclcpp::ParameterValue(0.03));
  declareParameterIfNotDeclared(node_, param("clearance_weight"), rclcpp::ParameterValue(0.6));
  declareParameterIfNotDeclared(
    node_, param("clearance_cost_threshold"), rclcpp::ParameterValue(5.0));
  declareParameterIfNotDeclared(
    node_, param("clearance_search_radius"), rclcpp::ParameterValue(0.8));
  declareParameterIfNotDeclared(node_, param("clearance_max_step"), rclcpp::ParameterValue(0.04));

  node_->get_parameter(param("min_turning_radius"), astar_bspline_.min_turning_radius);
  node_->get_parameter(param("control_point_spacing"), astar_bspline_.control_point_spacing);
  node_->get_parameter(param("sample_interval"), astar_bspline_.sample_interval);
  node_->get_parameter(param("iterations"), astar_bspline_.iterations);
  node_->get_parameter(param("data_weight"), astar_bspline_.data_weight);
  node_->get_parameter(param("smooth_weight"), astar_bspline_.smooth_weight);
  node_->get_parameter(param("curvature_weight"), astar_bspline_.curvature_weight);
  node_->get_parameter(param("collision_weight"), astar_bspline_.collision_weight);
  node_->get_parameter(param("max_point_shift"), astar_bspline_.max_point_shift);
  node_->get_parameter(param("shortcut_enabled"), astar_bspline_.shortcut_enabled);
  node_->get_parameter(
    param("collision_sample_interval"), astar_bspline_.collision_sample_interval);
  node_->get_parameter(param("clearance_weight"), astar_bspline_.clearance_weight);
  node_->get_parameter(
    param("clearance_cost_threshold"), astar_bspline_.clearance_cost_threshold);
  node_->get_parameter(param("clearance_search_radius"), astar_bspline_.clearance_search_radius);
  node_->get_parameter(param("clearance_max_step"), astar_bspline_.clearance_max_step);

  astar_bspline_.min_turning_radius = std::max(astar_bspline_.min_turning_radius, 0.05);
  astar_bspline_.control_point_spacing = std::max(astar_bspline_.control_point_spacing, 0.03);
  astar_bspline_.sample_interval = std::max(astar_bspline_.sample_interval, 0.01);
  astar_bspline_.iterations = std::max(astar_bspline_.iterations, 0);
  astar_bspline_.data_weight = std::max(astar_bspline_.data_weight, 0.0);
  astar_bspline_.smooth_weight = std::max(astar_bspline_.smooth_weight, 0.0);
  astar_bspline_.curvature_weight = std::max(astar_bspline_.curvature_weight, 0.0);
  astar_bspline_.collision_weight = std::max(astar_bspline_.collision_weight, 0.0);
  astar_bspline_.max_point_shift = std::max(astar_bspline_.max_point_shift, 0.0);
  astar_bspline_.collision_sample_interval =
    std::max(astar_bspline_.collision_sample_interval, 0.01);
  astar_bspline_.clearance_weight = std::max(astar_bspline_.clearance_weight, 0.0);
  astar_bspline_.clearance_cost_threshold =
    std::clamp(astar_bspline_.clearance_cost_threshold, 0.0, 252.0);
  astar_bspline_.clearance_search_radius =
    std::max(astar_bspline_.clearance_search_radius, 0.0);
  astar_bspline_.clearance_max_step = std::max(astar_bspline_.clearance_max_step, 0.0);
}

void CostmapRouteGlobalPlanner::loadSmacHybridParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("smac_hybrid." + suffix);
    };

  declareParameterIfNotDeclared(
    node_, param("motion_model"), rclcpp::ParameterValue(std::string("REEDS_SHEPP")));
  declareParameterIfNotDeclared(node_, param("allow_unknown"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(node_, param("tolerance"), rclcpp::ParameterValue(0.20));
  declareParameterIfNotDeclared(node_, param("max_iterations"), rclcpp::ParameterValue(1000000));
  declareParameterIfNotDeclared(
    node_, param("max_on_approach_iterations"), rclcpp::ParameterValue(1000));
  declareParameterIfNotDeclared(node_, param("max_planning_time"), rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(
    node_, param("angle_quantization_bins"), rclcpp::ParameterValue(72));
  declareParameterIfNotDeclared(
    node_, param("minimum_turning_radius"), rclcpp::ParameterValue(0.35));
  declareParameterIfNotDeclared(node_, param("lookup_table_size"), rclcpp::ParameterValue(20.0));
  declareParameterIfNotDeclared(
    node_, param("cache_obstacle_heuristic"), rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(
    node_, param("allow_reverse_expansion"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node_, param("non_straight_penalty"), rclcpp::ParameterValue(1.20));
  declareParameterIfNotDeclared(node_, param("change_penalty"), rclcpp::ParameterValue(0.20));
  declareParameterIfNotDeclared(node_, param("reverse_penalty"), rclcpp::ParameterValue(2.10));
  declareParameterIfNotDeclared(node_, param("cost_penalty"), rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(
    node_, param("retrospective_penalty"), rclcpp::ParameterValue(0.015));
  declareParameterIfNotDeclared(
    node_, param("analytic_expansion_ratio"), rclcpp::ParameterValue(3.5));
  declareParameterIfNotDeclared(
    node_, param("analytic_expansion_max_length"), rclcpp::ParameterValue(3.0));
  declareParameterIfNotDeclared(node_, param("sample_interval"), rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node_, param("footprint_radius"), rclcpp::ParameterValue(0.12));
  declareParameterIfNotDeclared(
    node_, param("possible_inscribed_cost"), rclcpp::ParameterValue(253.0));

  node_->get_parameter(param("motion_model"), smac_hybrid_.motion_model);
  node_->get_parameter(param("allow_unknown"), smac_hybrid_.allow_unknown);
  node_->get_parameter(param("tolerance"), smac_hybrid_.tolerance);
  node_->get_parameter(param("max_iterations"), smac_hybrid_.max_iterations);
  node_->get_parameter(
    param("max_on_approach_iterations"), smac_hybrid_.max_on_approach_iterations);
  node_->get_parameter(param("max_planning_time"), smac_hybrid_.max_planning_time);
  node_->get_parameter(param("angle_quantization_bins"), smac_hybrid_.angle_quantization_bins);
  node_->get_parameter(param("minimum_turning_radius"), smac_hybrid_.minimum_turning_radius);
  node_->get_parameter(param("lookup_table_size"), smac_hybrid_.lookup_table_size);
  node_->get_parameter(param("cache_obstacle_heuristic"), smac_hybrid_.cache_obstacle_heuristic);
  node_->get_parameter(param("allow_reverse_expansion"), smac_hybrid_.allow_reverse_expansion);
  node_->get_parameter(param("non_straight_penalty"), smac_hybrid_.non_straight_penalty);
  node_->get_parameter(param("change_penalty"), smac_hybrid_.change_penalty);
  node_->get_parameter(param("reverse_penalty"), smac_hybrid_.reverse_penalty);
  node_->get_parameter(param("cost_penalty"), smac_hybrid_.cost_penalty);
  node_->get_parameter(param("retrospective_penalty"), smac_hybrid_.retrospective_penalty);
  node_->get_parameter(param("analytic_expansion_ratio"), smac_hybrid_.analytic_expansion_ratio);
  node_->get_parameter(
    param("analytic_expansion_max_length"), smac_hybrid_.analytic_expansion_max_length);
  node_->get_parameter(param("sample_interval"), smac_hybrid_.sample_interval);
  node_->get_parameter(param("footprint_radius"), smac_hybrid_.footprint_radius);
  node_->get_parameter(param("possible_inscribed_cost"), smac_hybrid_.possible_inscribed_cost);

  std::transform(
    smac_hybrid_.motion_model.begin(), smac_hybrid_.motion_model.end(),
    smac_hybrid_.motion_model.begin(), ::toupper);
  if (smac_hybrid_.motion_model != "DUBIN" && smac_hybrid_.motion_model != "REEDS_SHEPP") {
    RCLCPP_WARN(
      node_->get_logger(), "Unknown smac_hybrid.motion_model '%s', using REEDS_SHEPP",
      smac_hybrid_.motion_model.c_str());
    smac_hybrid_.motion_model = "REEDS_SHEPP";
  }

  smac_hybrid_.tolerance = std::max(smac_hybrid_.tolerance, 0.0);
  smac_hybrid_.max_iterations = std::max(smac_hybrid_.max_iterations, 1);
  smac_hybrid_.max_on_approach_iterations =
    std::max(smac_hybrid_.max_on_approach_iterations, 0);
  smac_hybrid_.max_planning_time = std::max(smac_hybrid_.max_planning_time, 0.01);
  smac_hybrid_.angle_quantization_bins = std::max(smac_hybrid_.angle_quantization_bins, 8);
  smac_hybrid_.minimum_turning_radius = std::max(smac_hybrid_.minimum_turning_radius, 0.05);
  smac_hybrid_.lookup_table_size = std::max(smac_hybrid_.lookup_table_size, 1.0);
  smac_hybrid_.non_straight_penalty = std::max(smac_hybrid_.non_straight_penalty, 1.0);
  smac_hybrid_.change_penalty = std::max(smac_hybrid_.change_penalty, 0.0);
  smac_hybrid_.reverse_penalty = std::max(smac_hybrid_.reverse_penalty, 1.0);
  smac_hybrid_.cost_penalty = std::max(smac_hybrid_.cost_penalty, 1.0);
  smac_hybrid_.retrospective_penalty = std::max(smac_hybrid_.retrospective_penalty, 0.0);
  smac_hybrid_.analytic_expansion_ratio = std::max(smac_hybrid_.analytic_expansion_ratio, 0.0);
  smac_hybrid_.analytic_expansion_max_length =
    std::max(smac_hybrid_.analytic_expansion_max_length, 0.0);
  smac_hybrid_.sample_interval = std::max(smac_hybrid_.sample_interval, 0.01);
  smac_hybrid_.footprint_radius = std::max(smac_hybrid_.footprint_radius, 0.0);
  smac_hybrid_.possible_inscribed_cost =
    std::max(smac_hybrid_.possible_inscribed_cost, 0.0);
}

void CostmapRouteGlobalPlanner::loadCorridorMinimumSnapParameters()
{
  const auto param = [this](const std::string & suffix) {
      return scopedParam("corridor_minimum_snap." + suffix);
    };

  declareParameterIfNotDeclared(node_, param("allow_unknown"), rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(node_, param("lethal_cost"), rclcpp::ParameterValue(253));
  declareParameterIfNotDeclared(node_, param("corridor_half_width"), rclcpp::ParameterValue(0.70));
  declareParameterIfNotDeclared(node_, param("corridor_extend"), rclcpp::ParameterValue(0.80));
  declareParameterIfNotDeclared(
    node_, param("corner_angle_threshold_deg"), rclcpp::ParameterValue(30.0));
  declareParameterIfNotDeclared(node_, param("corner_dilate_points"), rclcpp::ParameterValue(1));
  declareParameterIfNotDeclared(node_, param("min_keypoint_spacing"), rclcpp::ParameterValue(0.10));
  declareParameterIfNotDeclared(node_, param("iterations"), rclcpp::ParameterValue(120));
  declareParameterIfNotDeclared(node_, param("step_size"), rclcpp::ParameterValue(0.04));
  declareParameterIfNotDeclared(node_, param("snap_weight"), rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(node_, param("center_weight"), rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(
    node_, param("collision_sample_interval"), rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node_, param("max_collision_samples"), rclcpp::ParameterValue(0));
  declareParameterIfNotDeclared(
    node_, param("max_collision_sample_ratio"), rclcpp::ParameterValue(0.0));
  declareParameterIfNotDeclared(node_, param("sample_interval"), rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node_, param("fallback_to_astar"), rclcpp::ParameterValue(true));

  int lethal_cost = corridor_minimum_snap_.lethal_cost;
  node_->get_parameter(param("allow_unknown"), corridor_minimum_snap_.allow_unknown);
  node_->get_parameter(param("lethal_cost"), lethal_cost);
  node_->get_parameter(param("corridor_half_width"), corridor_minimum_snap_.corridor_half_width);
  node_->get_parameter(param("corridor_extend"), corridor_minimum_snap_.corridor_extend);
  node_->get_parameter(
    param("corner_angle_threshold_deg"), corridor_minimum_snap_.corner_angle_threshold_deg);
  node_->get_parameter(param("corner_dilate_points"), corridor_minimum_snap_.corner_dilate_points);
  node_->get_parameter(param("min_keypoint_spacing"), corridor_minimum_snap_.min_keypoint_spacing);
  node_->get_parameter(param("iterations"), corridor_minimum_snap_.iterations);
  node_->get_parameter(param("step_size"), corridor_minimum_snap_.step_size);
  node_->get_parameter(param("snap_weight"), corridor_minimum_snap_.snap_weight);
  node_->get_parameter(param("center_weight"), corridor_minimum_snap_.center_weight);
  node_->get_parameter(
    param("collision_sample_interval"), corridor_minimum_snap_.collision_sample_interval);
  node_->get_parameter(
    param("max_collision_samples"), corridor_minimum_snap_.max_collision_samples);
  node_->get_parameter(
    param("max_collision_sample_ratio"), corridor_minimum_snap_.max_collision_sample_ratio);
  node_->get_parameter(param("sample_interval"), corridor_minimum_snap_.sample_interval);
  node_->get_parameter(param("fallback_to_astar"), corridor_minimum_snap_.fallback_to_astar);

  lethal_cost = std::clamp(lethal_cost, 1, static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE));
  corridor_minimum_snap_.lethal_cost = static_cast<unsigned char>(lethal_cost);
  corridor_minimum_snap_.corridor_half_width =
    std::max(corridor_minimum_snap_.corridor_half_width, 0.02);
  corridor_minimum_snap_.corridor_extend =
    std::max(corridor_minimum_snap_.corridor_extend, 0.0);
  corridor_minimum_snap_.corner_angle_threshold_deg =
    std::clamp(corridor_minimum_snap_.corner_angle_threshold_deg, 0.0, 180.0);
  corridor_minimum_snap_.corner_dilate_points =
    std::max(corridor_minimum_snap_.corner_dilate_points, 0);
  corridor_minimum_snap_.min_keypoint_spacing =
    std::max(corridor_minimum_snap_.min_keypoint_spacing, 0.0);
  corridor_minimum_snap_.iterations = std::max(corridor_minimum_snap_.iterations, 0);
  corridor_minimum_snap_.step_size = std::max(corridor_minimum_snap_.step_size, 0.0);
  corridor_minimum_snap_.snap_weight = std::max(corridor_minimum_snap_.snap_weight, 0.0);
  corridor_minimum_snap_.center_weight = std::max(corridor_minimum_snap_.center_weight, 0.0);
  corridor_minimum_snap_.collision_sample_interval =
    std::max(corridor_minimum_snap_.collision_sample_interval, 0.01);
  corridor_minimum_snap_.max_collision_samples =
    std::max(corridor_minimum_snap_.max_collision_samples, 0);
  corridor_minimum_snap_.max_collision_sample_ratio =
    std::clamp(corridor_minimum_snap_.max_collision_sample_ratio, 0.0, 1.0);
  corridor_minimum_snap_.sample_interval =
    std::max(corridor_minimum_snap_.sample_interval, 0.01);
}

bool CostmapRouteGlobalPlanner::loadRoutes()
{
  std::vector<std::string> route_ids;
  node_->get_parameter(scopedParam("route_ids"), route_ids);

  routes_.clear();
  if (routes_file_.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Costmap route config file path is empty");
    return false;
  }

  YAML::Node config;
  try {
    config = YAML::LoadFile(routes_file_);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      node_->get_logger(), "Failed to load costmap route config file '%s': %s",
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
        node_->get_logger(), "Loaded costmap route %d with %zu configured points",
        route_id, routes_[route_id].size());
    }
  }

  return !routes_.empty();
}

bool CostmapRouteGlobalPlanner::parseRoute(
  int route_id,
  const std::string & route_name,
  const YAML::Node & config)
{
  const YAML::Node route_node = config["routes"][route_name];
  if (!route_node || !route_node["points"] || !route_node["points"].IsSequence()) {
    RCLCPP_WARN(
      node_->get_logger(), "Route %d is missing '%s.points' sequence in %s",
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

geometry_msgs::msg::PoseStamped CostmapRouteGlobalPlanner::parseRoutePoint(
  const YAML::Node & point_node,
  const std::string & route_name,
  size_t point_index) const
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = global_frame_;
  pose.header.stamp = node_->now();
  pose.pose.position.x = readRequiredDouble(point_node, "x", route_name, point_index);
  pose.pose.position.y = readRequiredDouble(point_node, "y", route_name, point_index);
  pose.pose.position.z = 0.0;

  if (point_node["orientation"]) {
    const auto orientation = point_node["orientation"];
    pose.pose.orientation.x = readRequiredDouble(orientation, "x", route_name, point_index);
    pose.pose.orientation.y = readRequiredDouble(orientation, "y", route_name, point_index);
    pose.pose.orientation.z = readRequiredDouble(orientation, "z", route_name, point_index);
    pose.pose.orientation.w = readRequiredDouble(orientation, "w", route_name, point_index);
  } else if (point_node["yaw_deg"]) {
    pose.pose.orientation = quaternionFromYaw(point_node["yaw_deg"].as<double>() * kDegreesToRadians);
  } else if (point_node["yaw"]) {
    pose.pose.orientation = quaternionFromYaw(point_node["yaw"].as<double>());
  } else {
    throw std::runtime_error(
            "Point " + std::to_string(point_index) + " in " + route_name +
            " must define orientation quaternion, yaw_deg, or yaw");
  }

  return pose;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createRoutePlan(
  const geometry_msgs::msg::PoseStamped & start,
  int route_id,
  const std::vector<geometry_msgs::msg::PoseStamped> & route_points) const
{
  nav_msgs::msg::Path output;
  output.header.frame_id = global_frame_;
  output.header.stamp = node_->now();

  const size_t first_index = firstConfiguredPointIndex(start, route_points, route_id);
  std::vector<geometry_msgs::msg::PoseStamped> waypoints;
  waypoints.reserve(route_points.size() - first_index + 1);
  waypoints.push_back(start);
  for (size_t i = first_index; i < route_points.size(); ++i) {
    auto waypoint = route_points[i];
    waypoint.header = output.header;
    waypoint.pose.position.z = 0.0;
    if (!adjustEndpointIfNeeded(waypoint, waypoint, "route waypoint")) {
      RCLCPP_ERROR(node_->get_logger(), "Route %d waypoint %zu cannot be adjusted", route_id, i);
      return nav_msgs::msg::Path();
    }
    waypoints.push_back(waypoint);
  }

  if (waypoints.size() < 2) {
    RCLCPP_ERROR(node_->get_logger(), "Route %d has no target waypoint after first-point skip", route_id);
    return nav_msgs::msg::Path();
  }

  if (planner_type_ == PlannerType::AstarBspline) {
    const auto route_plan_start_time = Clock::now();
    const auto astar_start_time = Clock::now();
    nav_msgs::msg::Path astar_polyline;
    astar_polyline.header = output.header;
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
      auto segment = createAstarPlan(waypoints[i], waypoints[i + 1]);
      if (segment.poses.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "Route %d A* segment %zu planning failed", route_id, i);
        return nav_msgs::msg::Path();
      }
      if (astar_polyline.poses.empty()) {
        astar_polyline = segment;
        astar_polyline.header = output.header;
      } else {
        appendPathSkippingFirst(astar_polyline, segment);
      }
    }

    const auto astar_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - astar_start_time).count();
    const auto bspline_start_time = Clock::now();
    output = smoothAstarBsplinePath(astar_polyline, waypoints.front(), waypoints.back());
    const auto bspline_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - bspline_start_time).count();
    const auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - route_plan_start_time).count();
    updatePathHeaders(output);
    if (!output.poses.empty()) {
      output.poses.front().pose.orientation = waypoints.front().pose.orientation;
      output.poses.back().pose.orientation = waypoints.back().pose.orientation;
    }
    RCLCPP_INFO(
      node_->get_logger(),
      "Created costmap route %d path with %zu poses from globally smoothed A* polyline "
      "(astar=%ld ms, bspline=%ld ms, total=%ld ms)",
      route_id, output.poses.size(), astar_ms, bspline_ms, total_ms);
    return output;
  }

  for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
    auto segment = createSegmentPlan(waypoints[i], waypoints[i + 1]);
    if (segment.poses.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "Route %d segment %zu planning failed", route_id, i);
      return nav_msgs::msg::Path();
    }
    if (output.poses.empty()) {
      output = segment;
      output.header.frame_id = global_frame_;
      output.header.stamp = node_->now();
    } else {
      appendPathSkippingFirst(output, segment);
    }
  }

  updatePathHeaders(output);
  if (!output.poses.empty()) {
    output.poses.back().pose.orientation = waypoints.back().pose.orientation;
  }
  RCLCPP_INFO(
    node_->get_logger(), "Created costmap route %d path with %zu poses",
    route_id, output.poses.size());
  return output;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createSegmentPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  if (planner_type_ == PlannerType::Astar) {
    return createAstarPlan(start, goal);
  }
  if (planner_type_ == PlannerType::AstarBspline) {
    return createAstarBsplinePlan(start, goal);
  }
  if (planner_type_ == PlannerType::SmacHybrid) {
    return createSmacHybridPlan(start, goal);
  }
  if (planner_type_ == PlannerType::CorridorMinimumSnap) {
    return createCorridorMinimumSnapPlan(start, goal);
  }
  return createHybridAstarPlan(start, goal);
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createAstarPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  struct Node
  {
    unsigned int x{0};
    unsigned int y{0};
    double f{0.0};
    double g{0.0};
  };
  struct CompareNode
  {
    bool operator()(const Node & lhs, const Node & rhs) const {return lhs.f > rhs.f;}
  };

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  unsigned int goal_mx = 0;
  unsigned int goal_my = 0;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_ERROR(node_->get_logger(), "A* segment start or goal is outside costmap");
    return path;
  }

  const unsigned int downsample_factor =
    static_cast<unsigned int>(std::max(astar_.grid_downsample_factor, 1));
  const unsigned int grid_width = (costmap_->getSizeInCellsX() + downsample_factor - 1) / downsample_factor;
  const unsigned int grid_height = (costmap_->getSizeInCellsY() + downsample_factor - 1) / downsample_factor;
  const size_t cell_count = static_cast<size_t>(grid_width) * grid_height;
  const auto traversable_grid = buildDownsampledTraversableGrid(
    *costmap_, grid_width, grid_height, downsample_factor,
    astar_.allow_unknown, astar_.lethal_cost);
  const GridCell search_start{start_mx / downsample_factor, start_my / downsample_factor};
  const GridCell search_goal{goal_mx / downsample_factor, goal_my / downsample_factor};
  const size_t start_id = flatten2d(search_start.x, search_start.y, grid_width);

  std::vector<double> g_score(cell_count, std::numeric_limits<double>::infinity());
  std::vector<size_t> came_from(cell_count, std::numeric_limits<size_t>::max());
  std::vector<bool> closed(cell_count, false);
  std::priority_queue<Node, std::vector<Node>, CompareNode> open;

  const auto heuristic = [&](unsigned int x, unsigned int y) {
      return std::hypot(
        static_cast<double>(x) - static_cast<double>(search_goal.x),
        static_cast<double>(y) - static_cast<double>(search_goal.y));
    };

  g_score[start_id] = 0.0;
  open.push({search_start.x, search_start.y, heuristic(search_start.x, search_start.y), 0.0});

  size_t goal_id = std::numeric_limits<size_t>::max();
  int iterations = 0;
  const std::array<std::pair<int, int>, 8> neighbors{{
      {1, 0}, {-1, 0}, {0, 1}, {0, -1},
      {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};

  while (!open.empty()) {
    if (++iterations > astar_.max_iterations) {
      break;
    }
    const auto current = open.top();
    open.pop();
    const size_t current_id = flatten2d(current.x, current.y, grid_width);
    if (closed[current_id]) {
      continue;
    }
    closed[current_id] = true;
    if (current.x == search_goal.x && current.y == search_goal.y) {
      goal_id = current_id;
      break;
    }

    for (const auto & [dx, dy] : neighbors) {
      const int nx_i = static_cast<int>(current.x) + dx;
      const int ny_i = static_cast<int>(current.y) + dy;
      if (nx_i < 0 || ny_i < 0) {
        continue;
      }
      const auto nx = static_cast<unsigned int>(nx_i);
      const auto ny = static_cast<unsigned int>(ny_i);
      if (nx >= grid_width || ny >= grid_height) {
        continue;
      }
      const size_t neighbor_id = flatten2d(nx, ny, grid_width);
      if (!traversable_grid[neighbor_id]) {
        continue;
      }
      if (closed[neighbor_id]) {
        continue;
      }
      const unsigned int full_x = std::min(nx * downsample_factor, costmap_->getSizeInCellsX() - 1);
      const unsigned int full_y = std::min(ny * downsample_factor, costmap_->getSizeInCellsY() - 1);
      const double normalized_cost =
        static_cast<double>(costmap_->getCost(full_x, full_y)) /
        static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
      const double step_cost = (dx != 0 && dy != 0) ? std::sqrt(2.0) : 1.0;
      const double tentative_g = current.g + step_cost + astar_.cost_weight * normalized_cost;
      if (tentative_g < g_score[neighbor_id]) {
        came_from[neighbor_id] = current_id;
        g_score[neighbor_id] = tentative_g;
        open.push({nx, ny, tentative_g + heuristic(nx, ny), tentative_g});
      }
    }
  }

  if (goal_id == std::numeric_limits<size_t>::max()) {
    RCLCPP_ERROR(node_->get_logger(), "A* segment failed after %d iterations", iterations);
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
    RCLCPP_ERROR(node_->get_logger(), "A* segment failed to reconstruct path");
    return nav_msgs::msg::Path();
  }
  std::reverse(ids.begin(), ids.end());

  path.poses.reserve(ids.size());
  for (const auto id : ids) {
    const unsigned int gx = static_cast<unsigned int>(id % grid_width);
    const unsigned int gy = static_cast<unsigned int>(id / grid_width);
    const unsigned int full_x = std::min(gx * downsample_factor, costmap_->getSizeInCellsX() - 1);
    const unsigned int full_y = std::min(gy * downsample_factor, costmap_->getSizeInCellsY() - 1);
    double wx = 0.0;
    double wy = 0.0;
    costmap_->mapToWorld(full_x, full_y, wx, wy);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  if (!path.poses.empty()) {
    path.poses.front().pose.position.x = start.pose.position.x;
    path.poses.front().pose.position.y = start.pose.position.y;
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.position.x = goal.pose.position.x;
    path.poses.back().pose.position.y = goal.pose.position.y;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  updatePathYaws(path);
  if (!path.poses.empty()) {
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return resamplePath(path, astar_.sample_interval);
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createAstarBsplinePlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  const auto plan_start_time = Clock::now();
  const auto astar_start_time = Clock::now();
  const auto astar_path = createAstarPlan(start, goal);
  const auto astar_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    Clock::now() - astar_start_time).count();
  const auto bspline_start_time = Clock::now();
  auto path = smoothAstarBsplinePath(astar_path, start, goal);
  const auto bspline_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    Clock::now() - bspline_start_time).count();
  const auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    Clock::now() - plan_start_time).count();
  RCLCPP_INFO(
    node_->get_logger(),
    "A* B-spline segment timing: astar=%ld ms, bspline=%ld ms, total=%ld ms",
    astar_ms, bspline_ms, total_ms);
  return path;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::smoothAstarBsplinePath(
  const nav_msgs::msg::Path & astar_path,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  if (astar_path.poses.empty()) {
    return astar_path;
  }
  const auto reference_points = pathToPoints(astar_path);
  auto control_points = sparsifyPoints(reference_points, astar_bspline_.control_point_spacing);
  if (astar_bspline_.shortcut_enabled) {
    control_points = shortcutPoints(control_points);
  }
  if (control_points.size() < 4) {
    control_points = reference_points;
  }

  if (control_points.size() < 2) {
    return astar_path;
  }
  if (control_points.size() == 2) {
    nav_msgs::msg::Path straight = pointsToPath(control_points, global_frame_);
    straight = resamplePath(straight, astar_bspline_.sample_interval);
    if (!straight.poses.empty()) {
      straight.poses.front().pose.orientation = start.pose.orientation;
      straight.poses.back().pose.orientation = goal.pose.orientation;
    }
    return straight;
  }

  const std::vector<Point2> anchor_points = control_points;
  BsplineClearanceCache clearance_cache;
  auto best_control_points = control_points;
  auto best_sampled = sampleCubicBspline(best_control_points, astar_bspline_.sample_interval);
  auto best_score =
    scoreBsplinePath(
    best_sampled, reference_points, best_control_points, anchor_points, &clearance_cache);

  const double max_step = std::max(astar_bspline_.control_point_spacing * 0.25, 0.01);
  for (int iter = 0; iter < astar_bspline_.iterations; ++iter) {
    auto next = control_points;
    for (size_t i = 1; i + 1 < control_points.size(); ++i) {
      const auto & prev = control_points[i - 1];
      const auto & curr = control_points[i];
      const auto & next_pt = control_points[i + 1];
      const auto & anchor = anchor_points[i];

      Point2 gradient;
      gradient.x += astar_bspline_.data_weight * (anchor.x - curr.x);
      gradient.y += astar_bspline_.data_weight * (anchor.y - curr.y);
      gradient.x += astar_bspline_.smooth_weight * (prev.x + next_pt.x - 2.0 * curr.x);
      gradient.y += astar_bspline_.smooth_weight * (prev.y + next_pt.y - 2.0 * curr.y);
      const auto clearance_step = clearanceRepulsionStep(curr, &clearance_cache);
      gradient.x += clearance_step.x;
      gradient.y += clearance_step.y;

      const double raw_dx = gradient.x;
      const double raw_dy = gradient.y;
      const double raw_step = std::hypot(raw_dx, raw_dy);
      if (raw_step > max_step) {
        gradient.x *= max_step / raw_step;
        gradient.y *= max_step / raw_step;
      }

      next[i].x = curr.x + gradient.x;
      next[i].y = curr.y + gradient.y;

      const double shift = distance2d(next[i].x, next[i].y, anchor.x, anchor.y);
      if (shift > astar_bspline_.max_point_shift && shift > 1.0e-6) {
        const double scale = astar_bspline_.max_point_shift / shift;
        next[i].x = anchor.x + (next[i].x - anchor.x) * scale;
        next[i].y = anchor.y + (next[i].y - anchor.y) * scale;
      }
    }

    const auto sampled = sampleCubicBspline(next, astar_bspline_.sample_interval);
    const auto score =
      scoreBsplinePath(sampled, reference_points, next, anchor_points, &clearance_cache);
    if (score.total < best_score.total) {
      best_score = score;
      best_control_points = next;
      best_sampled = sampled;
    }
    control_points = std::move(next);
  }

  auto path = pointsToPath(best_sampled, global_frame_);
  if (!path.poses.empty()) {
    path.poses.front().pose.position.x = start.pose.position.x;
    path.poses.front().pose.position.y = start.pose.position.y;
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.position.x = goal.pose.position.x;
    path.poses.back().pose.position.y = goal.pose.position.y;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  if (best_score.collision_free && best_score.curvature_ok) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Created A* B-spline path with %zu poses, max_curvature=%.3f, clearance=%.3f, "
      "score=%.3f, clearance_cache=%zu",
      path.poses.size(), best_score.max_curvature, best_score.clearance_cost, best_score.total,
      clearance_cache.size());
  } else {
    RCLCPP_WARN(
      node_->get_logger(),
      "A* B-spline best path still violates constraints: collision_samples=%d, "
      "max_curvature=%.3f, min_turning_radius=%.3f, clearance=%.3f, score=%.3f, "
      "clearance_cache=%zu",
      best_score.collision_samples, best_score.max_curvature,
      astar_bspline_.min_turning_radius, best_score.clearance_cost, best_score.total,
      clearance_cache.size());
  }
  (void)best_control_points;
  return path;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createCorridorMinimumSnapPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  nav_msgs::msg::Path empty;
  empty.header.frame_id = global_frame_;
  empty.header.stamp = node_->now();

  const auto astar_path = createAstarPlan(start, goal);
  if (astar_path.poses.empty()) {
    return astar_path;
  }

  const auto raw_points = pathToPoints(astar_path);
  auto keypoints = simplifyByAngle(raw_points);
  if (keypoints.size() < 2) {
    return astar_path;
  }

  auto corridors = buildCorridors(keypoints);
  if (corridors.size() + 1 != keypoints.size()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Corridor minimum-snap failed to build corridors: keypoints=%zu corridors=%zu",
      keypoints.size(), corridors.size());
    return corridor_minimum_snap_.fallback_to_astar ? astar_path : empty;
  }

  for (const auto & corridor : corridors) {
    if (corridor.size() < 3) {
      RCLCPP_WARN(node_->get_logger(), "Corridor minimum-snap built a degenerate corridor");
      return corridor_minimum_snap_.fallback_to_astar ? astar_path : empty;
    }
  }

  auto optimized = optimizeMinimumSnap(keypoints, corridors);
  if (optimized.size() < 2) {
    RCLCPP_WARN(node_->get_logger(), "Corridor minimum-snap optimization produced too few points");
    return corridor_minimum_snap_.fallback_to_astar ? astar_path : empty;
  }

  auto curve_points =
    sampleMinimumSnapCurve(optimized, corridor_minimum_snap_.sample_interval);
  if (curve_points.size() < 2) {
    RCLCPP_WARN(node_->get_logger(), "Corridor minimum-snap curve sampling produced too few points");
    return corridor_minimum_snap_.fallback_to_astar ? astar_path : empty;
  }

  auto path = pointsToPath(curve_points, global_frame_);
  if (!path.poses.empty()) {
    path.poses.front().pose.position.x = start.pose.position.x;
    path.poses.front().pose.position.y = start.pose.position.y;
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.position.x = goal.pose.position.x;
    path.poses.back().pose.position.y = goal.pose.position.y;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  const auto sampled_points = pathToPoints(path);
  int total_collision_samples = 0;
  const int collision_samples =
    countCollisionSamples(
    sampled_points,
    corridor_minimum_snap_.collision_sample_interval,
    corridor_minimum_snap_.allow_unknown,
    corridor_minimum_snap_.lethal_cost,
    &total_collision_samples);
  if (!collisionSamplesWithinTolerance(collision_samples, total_collision_samples)) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Corridor minimum-snap path has %d/%d blocked samples "
      "(allowed_samples=%d, allowed_ratio=%.3f, lethal_cost=%u, keypoints=%zu, corridors=%zu); %s",
      collision_samples,
      total_collision_samples,
      corridor_minimum_snap_.max_collision_samples,
      corridor_minimum_snap_.max_collision_sample_ratio,
      static_cast<unsigned int>(corridor_minimum_snap_.lethal_cost),
      keypoints.size(),
      corridors.size(),
      corridor_minimum_snap_.fallback_to_astar ? "falling back to A*" : "returning empty path");
    return corridor_minimum_snap_.fallback_to_astar ? astar_path : empty;
  }

  RCLCPP_INFO(
    node_->get_logger(),
      "Created corridor minimum-snap path with %zu poses from %zu keypoints",
    path.poses.size(), keypoints.size());
  return path;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createSmacHybridPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (!costmap_) {
    RCLCPP_ERROR(node_->get_logger(), "Smac Hybrid segment cannot plan without costmap");
    return path;
  }
  if (!smac_lifecycle_node_) {
    RCLCPP_ERROR(node_->get_logger(), "Smac Hybrid lifecycle adapter is not configured");
    return path;
  }

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  unsigned int goal_mx = 0;
  unsigned int goal_my = 0;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_ERROR(node_->get_logger(), "Smac Hybrid segment start or goal is outside costmap");
    return path;
  }

  const unsigned int angle_bins =
    static_cast<unsigned int>(std::max(smac_hybrid_.angle_quantization_bins, 8));
  const double angle_bin_size = 2.0 * M_PI / static_cast<double>(angle_bins);
  const double resolution = std::max(costmap_->getResolution(), 1.0e-6);
  auto motion_model = nav2_smac_planner::fromString(smac_hybrid_.motion_model);
  if (motion_model == nav2_smac_planner::MotionModel::UNKNOWN) {
    motion_model = nav2_smac_planner::MotionModel::REEDS_SHEPP;
  }

  nav2_smac_planner::SearchInfo search_info;
  search_info.minimum_turning_radius =
    static_cast<float>(smac_hybrid_.minimum_turning_radius / resolution);
  search_info.non_straight_penalty = static_cast<float>(smac_hybrid_.non_straight_penalty);
  search_info.change_penalty = static_cast<float>(smac_hybrid_.change_penalty);
  search_info.reverse_penalty = static_cast<float>(smac_hybrid_.reverse_penalty);
  search_info.cost_penalty = static_cast<float>(smac_hybrid_.cost_penalty);
  search_info.retrospective_penalty = static_cast<float>(smac_hybrid_.retrospective_penalty);
  search_info.rotation_penalty = 1.0f;
  search_info.analytic_expansion_ratio =
    static_cast<float>(smac_hybrid_.analytic_expansion_ratio);
  search_info.analytic_expansion_max_length =
    static_cast<float>(smac_hybrid_.analytic_expansion_max_length / resolution);
  search_info.lattice_filepath.clear();
  search_info.cache_obstacle_heuristic = smac_hybrid_.cache_obstacle_heuristic;
  search_info.allow_reverse_expansion = smac_hybrid_.allow_reverse_expansion;

  unsigned int size_x = costmap_->getSizeInCellsX();
  unsigned int size_y = costmap_->getSizeInCellsY();
  unsigned int dim_3 = angle_bins;

  float lookup_table_dim =
    static_cast<float>(smac_hybrid_.lookup_table_size / resolution);
  lookup_table_dim = static_cast<float>(std::max(1, static_cast<int>(lookup_table_dim)));
  if (static_cast<int>(lookup_table_dim) % 2 == 0) {
    lookup_table_dim += 1.0f;
  }

  const bool smac_init_cache_hit =
    smac_hybrid_init_cache_.initialized &&
    smac_hybrid_init_cache_.size_x == size_x &&
    smac_hybrid_init_cache_.size_y == size_y &&
    smac_hybrid_init_cache_.angle_bins == dim_3 &&
    smac_hybrid_init_cache_.motion_model == smac_hybrid_.motion_model &&
    std::abs(smac_hybrid_init_cache_.resolution - resolution) < 1.0e-9 &&
    std::abs(
      smac_hybrid_init_cache_.minimum_turning_radius -
      smac_hybrid_.minimum_turning_radius) < 1.0e-9 &&
    std::abs(smac_hybrid_init_cache_.lookup_table_dim - lookup_table_dim) < 1.0e-6 &&
    std::abs(
      smac_hybrid_init_cache_.non_straight_penalty -
      smac_hybrid_.non_straight_penalty) < 1.0e-9 &&
    std::abs(smac_hybrid_init_cache_.change_penalty - smac_hybrid_.change_penalty) < 1.0e-9 &&
    std::abs(smac_hybrid_init_cache_.reverse_penalty - smac_hybrid_.reverse_penalty) < 1.0e-9 &&
    std::abs(smac_hybrid_init_cache_.cost_penalty - smac_hybrid_.cost_penalty) < 1.0e-9 &&
    std::abs(
      smac_hybrid_init_cache_.retrospective_penalty -
      smac_hybrid_.retrospective_penalty) < 1.0e-9 &&
    std::abs(
      smac_hybrid_init_cache_.analytic_expansion_ratio -
      smac_hybrid_.analytic_expansion_ratio) < 1.0e-9 &&
    std::abs(
      smac_hybrid_init_cache_.analytic_expansion_max_length -
      smac_hybrid_.analytic_expansion_max_length) < 1.0e-9 &&
    smac_hybrid_init_cache_.cache_obstacle_heuristic ==
    smac_hybrid_.cache_obstacle_heuristic &&
    smac_hybrid_init_cache_.allow_reverse_expansion ==
    smac_hybrid_.allow_reverse_expansion;

  if (!smac_init_cache_hit) {
    const auto init_start_time = Clock::now();
    nav2_smac_planner::NodeHybrid::initMotionModel(
      motion_model, size_x, size_y, dim_3, search_info);
    nav2_smac_planner::NodeHybrid::precomputeDistanceHeuristic(
      lookup_table_dim, motion_model, dim_3, search_info);
    smac_hybrid_init_cache_.initialized = true;
    smac_hybrid_init_cache_.size_x = size_x;
    smac_hybrid_init_cache_.size_y = size_y;
    smac_hybrid_init_cache_.angle_bins = dim_3;
    smac_hybrid_init_cache_.motion_model = smac_hybrid_.motion_model;
    smac_hybrid_init_cache_.resolution = resolution;
    smac_hybrid_init_cache_.minimum_turning_radius = smac_hybrid_.minimum_turning_radius;
    smac_hybrid_init_cache_.lookup_table_dim = lookup_table_dim;
    smac_hybrid_init_cache_.non_straight_penalty = smac_hybrid_.non_straight_penalty;
    smac_hybrid_init_cache_.change_penalty = smac_hybrid_.change_penalty;
    smac_hybrid_init_cache_.reverse_penalty = smac_hybrid_.reverse_penalty;
    smac_hybrid_init_cache_.cost_penalty = smac_hybrid_.cost_penalty;
    smac_hybrid_init_cache_.retrospective_penalty = smac_hybrid_.retrospective_penalty;
    smac_hybrid_init_cache_.analytic_expansion_ratio = smac_hybrid_.analytic_expansion_ratio;
    smac_hybrid_init_cache_.analytic_expansion_max_length =
      smac_hybrid_.analytic_expansion_max_length;
    smac_hybrid_init_cache_.cache_obstacle_heuristic = smac_hybrid_.cache_obstacle_heuristic;
    smac_hybrid_init_cache_.allow_reverse_expansion = smac_hybrid_.allow_reverse_expansion;

    const auto init_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - init_start_time).count();
    RCLCPP_INFO(
      node_->get_logger(),
      "Smac Hybrid initialized motion/distance heuristic in %ld ms "
      "(lookup_table_dim=%.0f, angle_bins=%u)",
      init_ms, lookup_table_dim, dim_3);
  }

  nav2_smac_planner::GridCollisionChecker collision_checker(
    costmap_, dim_3, smac_lifecycle_node_);
  nav2_costmap_2d::Footprint footprint;
  geometry_msgs::msg::Point radius_point;
  radius_point.x = smac_hybrid_.footprint_radius;
  radius_point.y = 0.0;
  radius_point.z = 0.0;
  footprint.push_back(radius_point);
  collision_checker.setFootprint(
    footprint, true, smac_hybrid_.possible_inscribed_cost);

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeHybrid> astar(
    motion_model, search_info);
  int max_iterations = smac_hybrid_.max_iterations;
  astar.initialize(
    smac_hybrid_.allow_unknown,
    max_iterations,
    smac_hybrid_.max_on_approach_iterations,
    smac_hybrid_.max_planning_time,
    lookup_table_dim,
    dim_3);
  astar.setCollisionChecker(&collision_checker);

  const auto yaw_to_bin = [angle_bins, angle_bin_size](double yaw) {
      double bin = std::round(angles::normalize_angle_positive(yaw) / angle_bin_size);
      if (bin >= static_cast<double>(angle_bins)) {
        bin -= static_cast<double>(angle_bins);
      }
      return static_cast<unsigned int>(std::max(0.0, bin));
    };

  const unsigned int start_bin = yaw_to_bin(tf2::getYaw(start.pose.orientation));
  const unsigned int goal_bin = yaw_to_bin(tf2::getYaw(goal.pose.orientation));
  astar.setStart(start_mx, start_my, start_bin);
  astar.setGoal(goal_mx, goal_my, goal_bin);

  if (start_mx == goal_mx && start_my == goal_my && start_bin == goal_bin) {
    path.poses.push_back(start);
    path.poses.back().header = path.header;
    path.poses.back().pose.position.z = 0.0;
    path.poses.back().pose.orientation = goal.pose.orientation;
    return path;
  }

  nav2_smac_planner::NodeHybrid::CoordinateVector smac_path;
  int num_iterations = 0;
  std::string error;
  try {
    const float tolerance_cells =
      static_cast<float>(smac_hybrid_.tolerance / resolution);
    if (!astar.createPath(smac_path, num_iterations, tolerance_cells)) {
      error = num_iterations < astar.getMaxIterations() ?
        "no valid path found" : "exceeded maximum iterations";
    }
  } catch (const std::runtime_error & ex) {
    error = ex.what();
  }

  if (!error.empty() || smac_path.empty()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Smac Hybrid segment failed: %s (iterations=%d, motion_model=%s, tolerance=%.3f, "
      "max_planning_time=%.3f)",
      error.empty() ? "empty path" : error.c_str(),
      num_iterations,
      nav2_smac_planner::toString(motion_model).c_str(),
      smac_hybrid_.tolerance,
      smac_hybrid_.max_planning_time);
    return path;
  }

  path.poses.reserve(smac_path.size());
  for (int i = static_cast<int>(smac_path.size()) - 1; i >= 0; --i) {
    const auto & coord = smac_path[static_cast<size_t>(i)];
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = costmap_->getOriginX() + (coord.x + 0.5f) * resolution;
    pose.pose.position.y = costmap_->getOriginY() + (coord.y + 0.5f) * resolution;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = quaternionFromYaw(coord.theta);
    path.poses.push_back(pose);
  }

  if (!path.poses.empty()) {
    path.poses.front().pose.position.x = start.pose.position.x;
    path.poses.front().pose.position.y = start.pose.position.y;
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.position.x = goal.pose.position.x;
    path.poses.back().pose.position.y = goal.pose.position.y;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  path = resamplePath(path, smac_hybrid_.sample_interval);
  if (!path.poses.empty()) {
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Smac Hybrid segment created %zu poses in %d iterations",
    path.poses.size(), num_iterations);
  return path;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createHybridAstarPlan(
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
    bool operator()(const SearchNode & lhs, const SearchNode & rhs) const {return lhs.f > rhs.f;}
  };

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  unsigned int goal_mx = 0;
  unsigned int goal_my = 0;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_ERROR(node_->get_logger(), "Hybrid A* segment start or goal is outside costmap");
    return path;
  }

  const unsigned int width = costmap_->getSizeInCellsX();
  const unsigned int height = costmap_->getSizeInCellsY();
  const unsigned int downsample_factor =
    static_cast<unsigned int>(std::max(hybrid_.grid_downsample_factor, 1));
  const unsigned int grid_width = (width + downsample_factor - 1) / downsample_factor;
  const unsigned int grid_height = (height + downsample_factor - 1) / downsample_factor;
  const unsigned int yaw_bins = static_cast<unsigned int>(std::max(hybrid_.yaw_bins, 8));
  const unsigned int direction_count = hybrid_.allow_reverse ? 2U : 1U;
  const size_t cell_count =
    static_cast<size_t>(grid_width) * grid_height * yaw_bins * direction_count;
  const auto traversable_grid = buildDownsampledTraversableGrid(
    *costmap_, grid_width, grid_height, downsample_factor,
    hybrid_.allow_unknown, hybrid_.lethal_cost);

  const auto yaw_to_bin = [yaw_bins](double yaw) {
      const double wrapped = angles::normalize_angle(yaw);
      const double shifted = wrapped + M_PI;
      unsigned int bin = static_cast<unsigned int>(
        std::floor(shifted / (2.0 * M_PI) * static_cast<double>(yaw_bins)));
      return std::min(bin, yaw_bins - 1);
    };

  const auto simulate_pose = [wheelbase = hybrid_.wheelbase](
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

  const double start_yaw = tf2::getYaw(start.pose.orientation);
  const double goal_yaw = tf2::getYaw(goal.pose.orientation);
  const double start_wx = start.pose.position.x;
  const double start_wy = start.pose.position.y;
  const double goal_wx = goal.pose.position.x;
  const double goal_wy = goal.pose.position.y;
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

  const double yaw_soft_tolerance = std::max(hybrid_.yaw_tolerance, 0.01);
  const auto heuristic = [&](double wx, double wy, double yaw) {
      const double dist = std::hypot(wx - goal_wx, wy - goal_wy);
      const double yaw_error = std::max(angleDistance(yaw, goal_yaw) - yaw_soft_tolerance, 0.0);
      return dist + hybrid_.goal_yaw_weight * yaw_error;
    };

  g_score[start_id] = 0.0;
  travel_distance[start_id] = 0.0;
  state_x[start_id] = start_wx;
  state_y[start_id] = start_wy;
  state_yaw[start_id] = angles::normalize_angle(start_yaw);
  open.push({
      search_start_x, search_start_y, start_yaw_bin, 0,
      heuristic(start_wx, start_wy, start_yaw), 0.0});

  const double max_steer = hybrid_.max_steering_angle;
  const double step_distance = std::max(
    hybrid_.step_distance,
    std::max(costmap_->getResolution() * static_cast<double>(downsample_factor), 0.03));
  const double goal_tolerance = std::max(hybrid_.goal_tolerance, costmap_->getResolution());
  const double collision_step = std::max(costmap_->getResolution() * 0.5, 0.01);
  const double direct_distance = std::hypot(goal_wx - start_wx, goal_wy - start_wy);
  const double max_travel_distance = std::max(
    direct_distance * hybrid_.max_path_length_ratio,
    direct_distance + std::max(1.0, step_distance * 10.0));
  const auto steering_set = makeSteeringSet(hybrid_.steering_samples, max_steer);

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
          !isCellTraversable(*costmap_, mx, my, hybrid_.allow_unknown, hybrid_.lethal_cost))
        {
          return false;
        }
      }
      return true;
    };

  size_t goal_id = std::numeric_limits<size_t>::max();
  int iterations = 0;
  while (!open.empty()) {
    if (++iterations > hybrid_.max_iterations) {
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
    if (reached_position && angleDistance(current_yaw, goal_yaw) <= hybrid_.yaw_tolerance) {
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
        if (ux >= grid_width || uy >= grid_height) {
          continue;
        }
        const unsigned int yaw_bin = yaw_to_bin(next_yaw);
        const size_t neighbor_id =
          flattenHybridState(ux, uy, yaw_bin, next_direction, grid_width, grid_height, yaw_bins);
        const size_t grid_id = flatten2d(ux, uy, grid_width);
        if (!traversable_grid[grid_id]) {
          continue;
        }
        if (closed[neighbor_id]) {
          continue;
        }

        const double normalized_cost =
          static_cast<double>(costmap_->getCost(full_x, full_y)) /
          static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
        const double reverse_cost = next_direction == 0 ? 0.0 : hybrid_.reverse_cost_weight;
        const double direction_change_cost =
          next_direction == current.direction ? 0.0 : hybrid_.direction_change_cost_weight;
        const double tentative_g =
          g_score[current_id] + step_distance +
          hybrid_.cost_weight * normalized_cost +
          hybrid_.steering_cost_weight * std::abs(steer) / max_steer +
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
      node_->get_logger(), "Hybrid A* segment failed after %d iterations", iterations);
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
    RCLCPP_ERROR(node_->get_logger(), "Hybrid A* segment failed to reconstruct path");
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
    path.poses.front().pose.position.x = start.pose.position.x;
    path.poses.front().pose.position.y = start.pose.position.y;
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.position.x = goal.pose.position.x;
    path.poses.back().pose.position.y = goal.pose.position.y;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  path = resamplePath(path, hybrid_.sample_interval);
  if (!path.poses.empty()) {
    path.poses.front().pose.orientation = start.pose.orientation;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return path;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createDynamicReversePlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  nav_msgs::msg::Path least_collision_candidate;
  size_t least_collision_samples = std::numeric_limits<size_t>::max();
  size_t least_collision_cost = std::numeric_limits<size_t>::max();
  double least_collision_prep_distance = 0.0;
  double least_collision_turn_radius = 0.0;

  for (const double prep_distance : transition_reverse_prep_distances_) {
    for (const double turn_radius : transition_turn_radii_) {
      auto candidate = createReverseTurnCandidate(start, goal, prep_distance, turn_radius);
      if (candidate.poses.empty()) {
        continue;
      }
      if (isPathCollisionFree(candidate)) {
        markDynamicTransitionPath(candidate);
        RCLCPP_INFO(
          node_->get_logger(),
          "Created costmap dynamic reverse path with %zu poses, prep=%.2f m, radius=%.2f m",
          candidate.poses.size(), prep_distance, turn_radius);
        return candidate;
      }

      size_t collision_samples = 0;
      size_t collision_cost = 0;
      for (const auto & pose : candidate.poses) {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!costmap_->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
          ++collision_samples;
          collision_cost += static_cast<size_t>(nav2_costmap_2d::NO_INFORMATION);
          continue;
        }
        if (!isCellTraversable(mx, my)) {
          ++collision_samples;
          collision_cost += static_cast<size_t>(costmap_->getCost(mx, my));
        }
      }

      if (collision_samples < least_collision_samples ||
        (collision_samples == least_collision_samples &&
        collision_cost < least_collision_cost))
      {
        least_collision_candidate = std::move(candidate);
        least_collision_samples = collision_samples;
        least_collision_cost = collision_cost;
        least_collision_prep_distance = prep_distance;
        least_collision_turn_radius = turn_radius;
      }
    }
  }

  if (!least_collision_candidate.poses.empty()) {
    markDynamicTransitionPath(least_collision_candidate);
    RCLCPP_WARN(
      node_->get_logger(),
      "All dynamic reverse candidates collide; publishing least-collision path with %zu poses, "
      "collision_samples=%zu, collision_cost=%zu, prep=%.2f m, radius=%.2f m",
      least_collision_candidate.poses.size(), least_collision_samples, least_collision_cost,
      least_collision_prep_distance, least_collision_turn_radius);
    return least_collision_candidate;
  }

  RCLCPP_ERROR(node_->get_logger(), "No dynamic reverse candidate could be generated");
  nav_msgs::msg::Path empty;
  empty.header.frame_id = global_frame_;
  empty.header.stamp = node_->now();
  return empty;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::createReverseTurnCandidate(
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
  appendReverseArc(path, current, target_yaw, turn_radius);

  if (!path.poses.empty()) {
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return path;
}

void CostmapRouteGlobalPlanner::appendReverseStraight(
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

geometry_msgs::msg::PoseStamped CostmapRouteGlobalPlanner::appendReverseArc(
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

void CostmapRouteGlobalPlanner::markDynamicTransitionPath(nav_msgs::msg::Path & path) const
{
  for (auto & pose : path.poses) {
    pose.header.frame_id = global_frame_;
    pose.header.stamp = path.header.stamp;
    pose.pose.position.z = kDynamicReverseGoalCode;
  }
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::pathToPoints(
  const nav_msgs::msg::Path & path) const
{
  std::vector<Point2> points;
  points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    points.push_back({pose.pose.position.x, pose.pose.position.y});
  }
  return points;
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::pointsToPath(
  const std::vector<Point2> & points,
  const std::string & frame_id) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  path.header.stamp = node_->now();
  path.poses.reserve(points.size());
  for (const auto & point : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  updatePathYaws(path);
  return path;
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::sparsifyPoints(
  const std::vector<Point2> & points,
  double spacing) const
{
  if (points.size() <= 2) {
    return points;
  }
  std::vector<Point2> sparse;
  sparse.reserve(points.size());
  sparse.push_back(points.front());
  Point2 last = points.front();
  for (size_t i = 1; i + 1 < points.size(); ++i) {
    if (distance2d(points[i].x, points[i].y, last.x, last.y) >= spacing) {
      sparse.push_back(points[i]);
      last = points[i];
    }
  }
  if (distance2d(sparse.back().x, sparse.back().y, points.back().x, points.back().y) >
    kDuplicatePointDistance)
  {
    sparse.push_back(points.back());
  } else {
    sparse.back() = points.back();
  }
  return sparse;
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::shortcutPoints(
  const std::vector<Point2> & points) const
{
  if (points.size() <= 2) {
    return points;
  }
  std::vector<Point2> shortcut;
  shortcut.reserve(points.size());
  size_t i = 0;
  shortcut.push_back(points.front());
  while (i + 1 < points.size()) {
    size_t best = i + 1;
    for (size_t j = points.size() - 1; j > i + 1; --j) {
      if (lineCollisionFree(points[i], points[j], astar_bspline_.collision_sample_interval)) {
        best = j;
        break;
      }
    }
    shortcut.push_back(points[best]);
    i = best;
  }
  return shortcut;
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::sampleCubicBspline(
  const std::vector<Point2> & control_points,
  double sample_interval) const
{
  if (control_points.size() < 4) {
    return control_points;
  }

  std::vector<Point2> padded;
  padded.reserve(control_points.size() + 4);
  padded.push_back(control_points.front());
  padded.push_back(control_points.front());
  padded.insert(padded.end(), control_points.begin(), control_points.end());
  padded.push_back(control_points.back());
  padded.push_back(control_points.back());

  std::vector<Point2> sampled;
  sampled.push_back(control_points.front());
  sample_interval = std::max(sample_interval, 0.01);
  for (size_t i = 0; i + 3 < padded.size(); ++i) {
    const auto & p0 = padded[i];
    const auto & p1 = padded[i + 1];
    const auto & p2 = padded[i + 2];
    const auto & p3 = padded[i + 3];
    const double chord =
      distance2d(p1.x, p1.y, p2.x, p2.y) +
      0.5 * (distance2d(p0.x, p0.y, p1.x, p1.y) + distance2d(p2.x, p2.y, p3.x, p3.y));
    const int steps = std::max(2, static_cast<int>(std::ceil(chord / sample_interval)));
    for (int step = 1; step <= steps; ++step) {
      const double t = static_cast<double>(step) / static_cast<double>(steps);
      const double t2 = t * t;
      const double t3 = t2 * t;
      const double b0 = (1.0 - 3.0 * t + 3.0 * t2 - t3) / 6.0;
      const double b1 = (4.0 - 6.0 * t2 + 3.0 * t3) / 6.0;
      const double b2 = (1.0 + 3.0 * t + 3.0 * t2 - 3.0 * t3) / 6.0;
      const double b3 = t3 / 6.0;
      Point2 point{
        b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
        b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y};
      if (sampled.empty() ||
        distance2d(sampled.back().x, sampled.back().y, point.x, point.y) > kDuplicatePointDistance)
      {
        sampled.push_back(point);
      }
    }
  }
  sampled.front() = control_points.front();
  sampled.back() = control_points.back();
  return sampled;
}

CostmapRouteGlobalPlanner::BsplineScore CostmapRouteGlobalPlanner::scoreBsplinePath(
  const std::vector<Point2> & sampled_points,
  const std::vector<Point2> & reference_points,
  const std::vector<Point2> & control_points,
  const std::vector<Point2> & anchor_points,
  BsplineClearanceCache * clearance_cache) const
{
  BsplineScore score;
  if (sampled_points.size() < 2) {
    return score;
  }

  double length = 0.0;
  double smooth_cost = 0.0;
  for (size_t i = 1; i < sampled_points.size(); ++i) {
    length += distance2d(
      sampled_points[i - 1].x, sampled_points[i - 1].y,
      sampled_points[i].x, sampled_points[i].y);
  }
  for (size_t i = 1; i + 1 < sampled_points.size(); ++i) {
    const double ddx = sampled_points[i - 1].x - 2.0 * sampled_points[i].x + sampled_points[i + 1].x;
    const double ddy = sampled_points[i - 1].y - 2.0 * sampled_points[i].y + sampled_points[i + 1].y;
    smooth_cost += ddx * ddx + ddy * ddy;
  }

  double data_cost = 0.0;
  size_t reference_hint = 1;
  const size_t reference_window =
    std::max<size_t>(
    4,
    static_cast<size_t>(
      std::ceil(
        (astar_bspline_.max_point_shift + astar_bspline_.control_point_spacing) /
        std::max(astar_.sample_interval, 0.01))) + 2);
  for (const auto & point : sampled_points) {
    double best = std::numeric_limits<double>::infinity();
    size_t best_index = reference_hint;
    const size_t start_index =
      reference_hint > reference_window ? reference_hint - reference_window : 1;
    const size_t end_index =
      std::min(reference_points.size() - 1, reference_hint + reference_window);
    for (size_t i = start_index; i <= end_index; ++i) {
      const double distance = distancePointToSegment(
        point.x, point.y,
        reference_points[i - 1].x, reference_points[i - 1].y,
        reference_points[i].x, reference_points[i].y);
      if (distance < best) {
        best = distance;
        best_index = i;
      }
    }
    reference_hint = std::max(reference_hint, best_index);
    data_cost += best * best;
  }

  double shift_cost = 0.0;
  for (size_t i = 0; i < control_points.size() && i < anchor_points.size(); ++i) {
    const double shift = distance2d(
      control_points[i].x, control_points[i].y, anchor_points[i].x, anchor_points[i].y);
    shift_cost += shift * shift;
  }

  double clearance_cost = 0.0;
  for (const auto & point : sampled_points) {
    clearance_cost += clearancePenaltyAtPoint(point, clearance_cache);
  }
  score.clearance_cost = clearance_cost;

  const double max_allowed_curvature = 1.0 / astar_bspline_.min_turning_radius;
  score.max_curvature = maxAbsCurvature(sampled_points);
  const double curvature_excess = std::max(score.max_curvature - max_allowed_curvature, 0.0);
  score.curvature_ok = curvature_excess <= 1.0e-3;
  score.collision_samples =
    countCollisionSamples(sampled_points, astar_bspline_.collision_sample_interval);
  score.collision_free = score.collision_samples == 0;
  score.total =
    length +
    astar_bspline_.data_weight * data_cost +
    astar_bspline_.smooth_weight * smooth_cost +
    astar_bspline_.curvature_weight * curvature_excess * curvature_excess +
    astar_bspline_.collision_weight * static_cast<double>(score.collision_samples) +
    astar_bspline_.clearance_weight * clearance_cost +
    shift_cost;
  return score;
}

CostmapRouteGlobalPlanner::Point2 CostmapRouteGlobalPlanner::clearanceRepulsionStep(
  const Point2 & point,
  BsplineClearanceCache * clearance_cache) const
{
  Point2 step;
  if (!costmap_ || astar_bspline_.clearance_weight <= 0.0 ||
    astar_bspline_.clearance_max_step <= 0.0)
  {
    return step;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(point.x, point.y, mx, my)) {
    return step;
  }

  const double resolution = std::max(costmap_->getResolution(), 1.0e-6);
  const unsigned int size_x = costmap_->getSizeInCellsX();
  const unsigned int size_y = costmap_->getSizeInCellsY();
  const size_t cache_key = flatten2d(mx, my, size_x);
  if (clearance_cache) {
    auto & entry = (*clearance_cache)[cache_key];
    if (entry.has_step) {
      return entry.step;
    }
  }
  double gx = 0.0;
  double gy = 0.0;

  if (mx > 0 && mx + 1 < size_x && my > 0 && my + 1 < size_y) {
    const double left = rawClearanceCost(mx - 1, my);
    const double right = rawClearanceCost(mx + 1, my);
    const double down = rawClearanceCost(mx, my - 1);
    const double up = rawClearanceCost(mx, my + 1);
    gx += (left - right) / (2.0 * resolution * 252.0);
    gy += (down - up) / (2.0 * resolution * 252.0);
  }

  if (astar_bspline_.clearance_search_radius > 0.0) {
    const int radius_cells =
      std::max(1, static_cast<int>(std::ceil(astar_bspline_.clearance_search_radius / resolution)));
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      const int cy = static_cast<int>(my) + dy;
      if (cy < 0 || cy >= static_cast<int>(size_y)) {
        continue;
      }
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const int cx = static_cast<int>(mx) + dx;
        if (cx < 0 || cx >= static_cast<int>(size_x)) {
          continue;
        }
        const double dist_cells = std::hypot(static_cast<double>(dx), static_cast<double>(dy));
        if (dist_cells <= 1.0e-6 || dist_cells > static_cast<double>(radius_cells)) {
          continue;
        }

        const double raw_cost = rawClearanceCost(
          static_cast<unsigned int>(cx), static_cast<unsigned int>(cy));
        const double excess = normalizedClearanceExcess(raw_cost);
        if (excess <= 0.0) {
          continue;
        }

        const double distance = dist_cells * resolution;
        const double influence =
          excess *
          std::pow(
          std::max(astar_bspline_.clearance_search_radius - distance, 0.0) /
          astar_bspline_.clearance_search_radius,
          2.0) /
          std::max(distance, resolution);
        gx -= static_cast<double>(dx) / dist_cells * influence;
        gy -= static_cast<double>(dy) / dist_cells * influence;
      }
    }
  }

  step.x = astar_bspline_.clearance_weight * gx;
  step.y = astar_bspline_.clearance_weight * gy;
  const double norm = std::hypot(step.x, step.y);
  if (norm > astar_bspline_.clearance_max_step && norm > 1.0e-9) {
    const double scale = astar_bspline_.clearance_max_step / norm;
    step.x *= scale;
    step.y *= scale;
  }
  if (clearance_cache) {
    auto & entry = (*clearance_cache)[cache_key];
    entry.has_step = true;
    entry.step = step;
  }
  return step;
}

double CostmapRouteGlobalPlanner::clearancePenaltyAtPoint(
  const Point2 & point,
  BsplineClearanceCache * clearance_cache) const
{
  if (!costmap_ || astar_bspline_.clearance_weight <= 0.0) {
    return 0.0;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(point.x, point.y, mx, my)) {
    return 1.0;
  }

  const double resolution = std::max(costmap_->getResolution(), 1.0e-6);
  const unsigned int size_x = costmap_->getSizeInCellsX();
  const unsigned int size_y = costmap_->getSizeInCellsY();
  const size_t cache_key = flatten2d(mx, my, size_x);
  if (clearance_cache) {
    auto & entry = (*clearance_cache)[cache_key];
    if (entry.has_penalty) {
      return entry.penalty;
    }
  }
  double penalty = normalizedClearanceExcess(rawClearanceCost(mx, my));
  if (astar_bspline_.clearance_search_radius <= 0.0) {
    const double result = penalty * penalty;
    if (clearance_cache) {
      auto & entry = (*clearance_cache)[cache_key];
      entry.has_penalty = true;
      entry.penalty = result;
    }
    return result;
  }

  const int radius_cells =
    std::max(1, static_cast<int>(std::ceil(astar_bspline_.clearance_search_radius / resolution)));
  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    const int cy = static_cast<int>(my) + dy;
    if (cy < 0 || cy >= static_cast<int>(size_y)) {
      continue;
    }
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      const int cx = static_cast<int>(mx) + dx;
      if (cx < 0 || cx >= static_cast<int>(size_x)) {
        continue;
      }
      const double distance = std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * resolution;
      if (distance > astar_bspline_.clearance_search_radius) {
        continue;
      }

      const double excess = normalizedClearanceExcess(
        rawClearanceCost(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy)));
      if (excess <= 0.0) {
        continue;
      }
      const double influence =
        std::max(astar_bspline_.clearance_search_radius - distance, 0.0) /
        astar_bspline_.clearance_search_radius;
      penalty = std::max(penalty, excess * influence * influence);
    }
  }
  const double result = penalty * penalty;
  if (clearance_cache) {
    auto & entry = (*clearance_cache)[cache_key];
    entry.has_penalty = true;
    entry.penalty = result;
  }
  return result;
}

double CostmapRouteGlobalPlanner::rawClearanceCost(unsigned int x, unsigned int y) const
{
  if (!costmap_) {
    return static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  const unsigned char cost = costmap_->getCost(x, y);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return astar_.allow_unknown ? 0.0 : static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  return static_cast<double>(cost);
}

double CostmapRouteGlobalPlanner::normalizedClearanceExcess(double raw_cost) const
{
  const double excess = std::max(raw_cost - astar_bspline_.clearance_cost_threshold, 0.0);
  const double denom =
    std::max(252.0 - astar_bspline_.clearance_cost_threshold, 1.0);
  return std::clamp(excess / denom, 0.0, 1.0);
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::simplifyByAngle(
  const std::vector<Point2> & points) const
{
  if (points.size() <= 2) {
    return points;
  }

  std::vector<bool> keep(points.size(), false);
  keep.front() = true;
  keep.back() = true;
  const double threshold = corridor_minimum_snap_.corner_angle_threshold_deg * kDegreesToRadians;
  const int dilate = corridor_minimum_snap_.corner_dilate_points;

  for (size_t i = 1; i + 1 < points.size(); ++i) {
    const double v1x = points[i].x - points[i - 1].x;
    const double v1y = points[i].y - points[i - 1].y;
    const double v2x = points[i + 1].x - points[i].x;
    const double v2y = points[i + 1].y - points[i].y;
    const double n1 = std::hypot(v1x, v1y);
    const double n2 = std::hypot(v2x, v2y);
    if (n1 <= 1.0e-9 || n2 <= 1.0e-9) {
      continue;
    }
    const double cos_angle = std::clamp((v1x * v2x + v1y * v2y) / (n1 * n2), -1.0, 1.0);
    const double angle = std::acos(cos_angle);
    if (angle < threshold) {
      continue;
    }
    const int center = static_cast<int>(i);
    for (int j = center - dilate; j <= center + dilate; ++j) {
      if (j >= 0 && j < static_cast<int>(points.size())) {
        keep[static_cast<size_t>(j)] = true;
      }
    }
  }

  std::vector<Point2> simplified;
  simplified.reserve(points.size());
  simplified.push_back(points.front());
  for (size_t i = 1; i + 1 < points.size(); ++i) {
    if (!keep[i]) {
      continue;
    }
    if (distance2d(
        simplified.back().x, simplified.back().y, points[i].x, points[i].y) >=
      corridor_minimum_snap_.min_keypoint_spacing)
    {
      simplified.push_back(points[i]);
    }
  }
  if (distance2d(
      simplified.back().x, simplified.back().y, points.back().x, points.back().y) >
    kDuplicatePointDistance)
  {
    simplified.push_back(points.back());
  } else {
    simplified.back() = points.back();
  }
  return simplified;
}

std::vector<CostmapRouteGlobalPlanner::Polygon2> CostmapRouteGlobalPlanner::buildCorridors(
  const std::vector<Point2> & keypoints) const
{
  std::vector<Polygon2> corridors;
  if (keypoints.size() < 2) {
    return corridors;
  }
  corridors.reserve(keypoints.size() - 1);
  for (size_t i = 0; i + 1 < keypoints.size(); ++i) {
    auto corridor = makeCorridorRectangle(keypoints[i], keypoints[i + 1]);
    corridor = refineCorridorWithObstacles(corridor, keypoints[i], keypoints[i + 1]);
    corridors.push_back(std::move(corridor));
  }
  return corridors;
}

CostmapRouteGlobalPlanner::Polygon2 CostmapRouteGlobalPlanner::makeCorridorRectangle(
  const Point2 & a,
  const Point2 & b) const
{
  Polygon2 polygon;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length = std::hypot(dx, dy);
  const double half_width = corridor_minimum_snap_.corridor_half_width;
  const double extend = corridor_minimum_snap_.corridor_extend;

  if (length <= 1.0e-9) {
    polygon = {
      {a.x - half_width, a.y - half_width},
      {a.x + half_width, a.y - half_width},
      {a.x + half_width, a.y + half_width},
      {a.x - half_width, a.y + half_width}};
  } else {
    const double ux = dx / length;
    const double uy = dy / length;
    const double ox = -uy;
    const double oy = ux;
    const Point2 p0{a.x - ux * extend, a.y - uy * extend};
    const Point2 p1{b.x + ux * extend, b.y + uy * extend};
    polygon = {
      {p0.x + ox * half_width, p0.y + oy * half_width},
      {p0.x - ox * half_width, p0.y - oy * half_width},
      {p1.x - ox * half_width, p1.y - oy * half_width},
      {p1.x + ox * half_width, p1.y + oy * half_width}};
  }

  if (!costmap_) {
    return polygon;
  }
  const double min_x = costmap_->getOriginX();
  const double min_y = costmap_->getOriginY();
  const double max_x =
    min_x + static_cast<double>(costmap_->getSizeInCellsX()) * costmap_->getResolution();
  const double max_y =
    min_y + static_cast<double>(costmap_->getSizeInCellsY()) * costmap_->getResolution();
  polygon = clipPolygonToHalfPlane(polygon, 1.0, 0.0, max_x);
  polygon = clipPolygonToHalfPlane(polygon, -1.0, 0.0, -min_x);
  polygon = clipPolygonToHalfPlane(polygon, 0.0, 1.0, max_y);
  polygon = clipPolygonToHalfPlane(polygon, 0.0, -1.0, -min_y);
  return polygon;
}

CostmapRouteGlobalPlanner::Polygon2 CostmapRouteGlobalPlanner::refineCorridorWithObstacles(
  const Polygon2 & initial,
  const Point2 & a,
  const Point2 & b) const
{
  if (!costmap_ || initial.size() < 3) {
    return initial;
  }

  Polygon2 current = initial;
  const Point2 segment_mid{0.5 * (a.x + b.x), 0.5 * (a.y + b.y)};
  const double resolution = std::max(costmap_->getResolution(), 1.0e-6);
  const unsigned int size_x = costmap_->getSizeInCellsX();
  const unsigned int size_y = costmap_->getSizeInCellsY();
  const int max_cuts = static_cast<int>(size_x * size_y);

  for (int cut = 0; cut < max_cuts; ++cut) {
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto & point : current) {
      min_x = std::min(min_x, point.x);
      min_y = std::min(min_y, point.y);
      max_x = std::max(max_x, point.x);
      max_y = std::max(max_y, point.y);
    }

    const int ix0 = std::clamp(
      static_cast<int>(std::floor((min_x - costmap_->getOriginX()) / resolution)), 0,
      static_cast<int>(size_x) - 1);
    const int iy0 = std::clamp(
      static_cast<int>(std::floor((min_y - costmap_->getOriginY()) / resolution)), 0,
      static_cast<int>(size_y) - 1);
    const int ix1 = std::clamp(
      static_cast<int>(std::ceil((max_x - costmap_->getOriginX()) / resolution)), 0,
      static_cast<int>(size_x) - 1);
    const int iy1 = std::clamp(
      static_cast<int>(std::ceil((max_y - costmap_->getOriginY()) / resolution)), 0,
      static_cast<int>(size_y) - 1);

    bool found_obstacle = false;
    Point2 obstacle;
    for (int y = iy0; y <= iy1 && !found_obstacle; ++y) {
      for (int x = ix0; x <= ix1; ++x) {
        if (isCellTraversable(
            *costmap_, static_cast<unsigned int>(x), static_cast<unsigned int>(y),
            corridor_minimum_snap_.allow_unknown, corridor_minimum_snap_.lethal_cost))
        {
          continue;
        }
        double wx = 0.0;
        double wy = 0.0;
        costmap_->mapToWorld(static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);
        Point2 candidate{wx, wy};
        if (pointInConvexPolygon(candidate, current)) {
          obstacle = candidate;
          found_obstacle = true;
          break;
        }
      }
    }
    if (!found_obstacle) {
      break;
    }

    const double vx = obstacle.x - segment_mid.x;
    const double vy = obstacle.y - segment_mid.y;
    const double len = std::hypot(vx, vy);
    if (len <= resolution) {
      break;
    }
    const double nx = vx / len;
    const double ny = vy / len;
    const double margin = std::min(resolution * 0.5, len * 0.5);
    const double limit = nx * obstacle.x + ny * obstacle.y - margin;
    auto clipped = clipPolygonToHalfPlane(current, nx, ny, limit);
    if (clipped.size() < 3 || !pointInConvexPolygon(segment_mid, clipped)) {
      break;
    }
    current = std::move(clipped);
  }

  return current;
}

CostmapRouteGlobalPlanner::Polygon2 CostmapRouteGlobalPlanner::clipPolygonToHalfPlane(
  const Polygon2 & polygon,
  double nx,
  double ny,
  double limit) const
{
  Polygon2 output;
  if (polygon.empty()) {
    return output;
  }

  const auto inside = [nx, ny, limit](const Point2 & p) {
      return nx * p.x + ny * p.y <= limit + 1.0e-9;
    };
  const auto intersect = [nx, ny, limit](const Point2 & a, const Point2 & b) {
      const double da = nx * a.x + ny * a.y - limit;
      const double db = nx * b.x + ny * b.y - limit;
      const double denom = da - db;
      if (std::abs(denom) <= 1.0e-12) {
        return a;
      }
      const double t = std::clamp(da / denom, 0.0, 1.0);
      return Point2{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    };

  Point2 prev = polygon.back();
  bool prev_inside = inside(prev);
  for (const auto & current : polygon) {
    const bool current_inside = inside(current);
    if (current_inside) {
      if (!prev_inside) {
        output.push_back(intersect(prev, current));
      }
      output.push_back(current);
    } else if (prev_inside) {
      output.push_back(intersect(prev, current));
    }
    prev = current;
    prev_inside = current_inside;
  }

  output.erase(
    std::unique(
      output.begin(), output.end(),
      [](const Point2 & lhs, const Point2 & rhs) {
        return distance2d(lhs.x, lhs.y, rhs.x, rhs.y) <= 1.0e-6;
      }),
    output.end());
  if (output.size() >= 2 &&
    distance2d(output.front().x, output.front().y, output.back().x, output.back().y) <= 1.0e-6)
  {
    output.pop_back();
  }
  return output;
}

bool CostmapRouteGlobalPlanner::pointInConvexPolygon(
  const Point2 & point,
  const Polygon2 & polygon) const
{
  if (polygon.size() < 3) {
    return false;
  }
  const auto center = polygonCentroid(polygon);
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    double nx = b.y - a.y;
    double ny = -(b.x - a.x);
    if (nx * (center.x - a.x) + ny * (center.y - a.y) > 0.0) {
      nx = -nx;
      ny = -ny;
    }
    if (nx * point.x + ny * point.y > nx * a.x + ny * a.y + 1.0e-7) {
      return false;
    }
  }
  return true;
}

CostmapRouteGlobalPlanner::Point2 CostmapRouteGlobalPlanner::polygonCentroid(
  const Polygon2 & polygon) const
{
  Point2 centroid;
  if (polygon.empty()) {
    return centroid;
  }

  double signed_area = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    const double cross = a.x * b.y - b.x * a.y;
    signed_area += cross;
    cx += (a.x + b.x) * cross;
    cy += (a.y + b.y) * cross;
  }
  signed_area *= 0.5;
  if (std::abs(signed_area) > 1.0e-9) {
    centroid.x = cx / (6.0 * signed_area);
    centroid.y = cy / (6.0 * signed_area);
    return centroid;
  }

  for (const auto & point : polygon) {
    centroid.x += point.x;
    centroid.y += point.y;
  }
  centroid.x /= static_cast<double>(polygon.size());
  centroid.y /= static_cast<double>(polygon.size());
  return centroid;
}

CostmapRouteGlobalPlanner::Point2 CostmapRouteGlobalPlanner::projectPointToConvexPolygon(
  const Point2 & point,
  const Polygon2 & polygon) const
{
  if (polygon.size() < 3) {
    return point;
  }
  Point2 projected = point;
  const auto center = polygonCentroid(polygon);
  for (int pass = 0; pass < 3; ++pass) {
    for (size_t i = 0; i < polygon.size(); ++i) {
      const auto & a = polygon[i];
      const auto & b = polygon[(i + 1) % polygon.size()];
      double nx = b.y - a.y;
      double ny = -(b.x - a.x);
      if (nx * (center.x - a.x) + ny * (center.y - a.y) > 0.0) {
        nx = -nx;
        ny = -ny;
      }
      const double norm = std::hypot(nx, ny);
      if (norm <= 1.0e-12) {
        continue;
      }
      nx /= norm;
      ny /= norm;
      const double limit = nx * a.x + ny * a.y;
      const double value = nx * projected.x + ny * projected.y;
      if (value > limit) {
        projected.x -= nx * (value - limit);
        projected.y -= ny * (value - limit);
      }
    }
  }
  return projected;
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::optimizeMinimumSnap(
  const std::vector<Point2> & keypoints,
  const std::vector<Polygon2> & corridors) const
{
  if (keypoints.size() < 3 || corridors.empty()) {
    return keypoints;
  }

  std::vector<Point2> trajectory = keypoints;
  std::vector<Point2> centers(keypoints.size(), keypoints.front());
  centers.front() = keypoints.front();
  centers.back() = keypoints.back();
  for (size_t i = 1; i + 1 < keypoints.size(); ++i) {
    const auto prev_center = polygonCentroid(corridors[i - 1]);
    const auto next_center = polygonCentroid(corridors[i]);
    centers[i].x = 0.5 * (prev_center.x + next_center.x);
    centers[i].y = 0.5 * (prev_center.y + next_center.y);
  }

  std::vector<double> coeff;
  if (keypoints.size() >= 5) {
    coeff = {1.0, -4.0, 6.0, -4.0, 1.0};
  } else if (keypoints.size() >= 3) {
    coeff = {1.0, -2.0, 1.0};
  } else {
    coeff = {1.0, -1.0};
  }

  for (int iter = 0; iter < corridor_minimum_snap_.iterations; ++iter) {
    std::vector<Point2> gradient(trajectory.size());
    const size_t order = coeff.size();
    if (trajectory.size() >= order) {
      for (size_t i = 0; i + order <= trajectory.size(); ++i) {
        Point2 residual;
        for (size_t j = 0; j < order; ++j) {
          residual.x += coeff[j] * trajectory[i + j].x;
          residual.y += coeff[j] * trajectory[i + j].y;
        }
        for (size_t j = 0; j < order; ++j) {
          gradient[i + j].x += 2.0 * corridor_minimum_snap_.snap_weight * coeff[j] * residual.x;
          gradient[i + j].y += 2.0 * corridor_minimum_snap_.snap_weight * coeff[j] * residual.y;
        }
      }
    }

    auto next = trajectory;
    for (size_t i = 1; i + 1 < trajectory.size(); ++i) {
      gradient[i].x +=
        2.0 * corridor_minimum_snap_.center_weight * (trajectory[i].x - centers[i].x);
      gradient[i].y +=
        2.0 * corridor_minimum_snap_.center_weight * (trajectory[i].y - centers[i].y);
      next[i].x = trajectory[i].x - corridor_minimum_snap_.step_size * gradient[i].x;
      next[i].y = trajectory[i].y - corridor_minimum_snap_.step_size * gradient[i].y;

      for (int pass = 0; pass < 2; ++pass) {
        next[i] = projectPointToConvexPolygon(next[i], corridors[i - 1]);
        if (i < corridors.size()) {
          next[i] = projectPointToConvexPolygon(next[i], corridors[i]);
        }
      }
    }
    next.front() = keypoints.front();
    next.back() = keypoints.back();
    trajectory = std::move(next);
  }

  return trajectory;
}

std::vector<CostmapRouteGlobalPlanner::Point2> CostmapRouteGlobalPlanner::sampleMinimumSnapCurve(
  const std::vector<Point2> & support_points,
  double sample_interval) const
{
  if (support_points.size() <= 2) {
    return support_points;
  }

  sample_interval = std::max(sample_interval, 0.01);
  std::vector<Point2> tangents(support_points.size());
  for (size_t i = 0; i < support_points.size(); ++i) {
    if (i == 0) {
      tangents[i].x = support_points[1].x - support_points[0].x;
      tangents[i].y = support_points[1].y - support_points[0].y;
    } else if (i + 1 == support_points.size()) {
      tangents[i].x = support_points[i].x - support_points[i - 1].x;
      tangents[i].y = support_points[i].y - support_points[i - 1].y;
    } else {
      tangents[i].x = 0.5 * (support_points[i + 1].x - support_points[i - 1].x);
      tangents[i].y = 0.5 * (support_points[i + 1].y - support_points[i - 1].y);
    }
  }

  std::vector<Point2> sampled;
  sampled.reserve(support_points.size() * 4);
  sampled.push_back(support_points.front());
  for (size_t i = 0; i + 1 < support_points.size(); ++i) {
    const auto & p0 = support_points[i];
    const auto & p1 = support_points[i + 1];
    const auto & m0 = tangents[i];
    const auto & m1 = tangents[i + 1];
    const double chord = distance2d(p0.x, p0.y, p1.x, p1.y);
    const int steps = std::max(2, static_cast<int>(std::ceil(chord / sample_interval)));

    for (int step = 1; step <= steps; ++step) {
      const double t = static_cast<double>(step) / static_cast<double>(steps);
      const double t2 = t * t;
      const double t3 = t2 * t;
      const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
      const double h10 = t3 - 2.0 * t2 + t;
      const double h01 = -2.0 * t3 + 3.0 * t2;
      const double h11 = t3 - t2;
      Point2 point{
        h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x,
        h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y};
      if (distance2d(sampled.back().x, sampled.back().y, point.x, point.y) >
        kDuplicatePointDistance)
      {
        sampled.push_back(point);
      }
    }
  }
  sampled.front() = support_points.front();
  sampled.back() = support_points.back();
  return sampled;
}

bool CostmapRouteGlobalPlanner::lineCollisionFree(
  const Point2 & a,
  const Point2 & b,
  double sample_interval) const
{
  if (!costmap_) {
    return false;
  }
  const double length = distance2d(a.x, a.y, b.x, b.y);
  const int steps = std::max(1, static_cast<int>(std::ceil(length / std::max(sample_interval, 0.01))));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const double wx = a.x + t * (b.x - a.x);
    const double wy = a.y + t * (b.y - a.y);
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap_->worldToMap(wx, wy, mx, my) || !isCellTraversable(mx, my)) {
      return false;
    }
  }
  return true;
}

int CostmapRouteGlobalPlanner::countCollisionSamples(
  const std::vector<Point2> & points,
  double sample_interval) const
{
  return countCollisionSamples(
    points, sample_interval,
    planner_type_ == PlannerType::HybridAstar ? hybrid_.allow_unknown : astar_.allow_unknown,
    planner_type_ == PlannerType::HybridAstar ? hybrid_.lethal_cost : astar_.lethal_cost,
    nullptr);
}

bool CostmapRouteGlobalPlanner::collisionSamplesWithinTolerance(
  int blocked_samples,
  int total_samples) const
{
  if (blocked_samples <= corridor_minimum_snap_.max_collision_samples) {
    return true;
  }
  if (total_samples <= 0) {
    return blocked_samples <= 0;
  }
  const double ratio =
    static_cast<double>(blocked_samples) / static_cast<double>(total_samples);
  return ratio <= corridor_minimum_snap_.max_collision_sample_ratio;
}

int CostmapRouteGlobalPlanner::countCollisionSamples(
  const std::vector<Point2> & points,
  double sample_interval,
  bool allow_unknown,
  unsigned char lethal_cost,
  int * total_samples) const
{
  if (!costmap_ || points.empty()) {
    if (total_samples) {
      *total_samples = 0;
    }
    return 1;
  }
  int blocked = 0;
  int total = 0;
  for (size_t i = 1; i < points.size(); ++i) {
    const auto & a = points[i - 1];
    const auto & b = points[i];
    const double length = distance2d(a.x, a.y, b.x, b.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / std::max(sample_interval, 0.01))));
    for (int step = 0; step <= steps; ++step) {
      ++total;
      const double t = static_cast<double>(step) / static_cast<double>(steps);
      const double wx = a.x + t * (b.x - a.x);
      const double wy = a.y + t * (b.y - a.y);
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap_->worldToMap(wx, wy, mx, my) ||
        !isCellTraversable(*costmap_, mx, my, allow_unknown, lethal_cost))
      {
        ++blocked;
      }
    }
  }
  if (total_samples) {
    *total_samples = total;
  }
  return blocked;
}

double CostmapRouteGlobalPlanner::maxAbsCurvature(const std::vector<Point2> & points) const
{
  double max_curvature = 0.0;
  for (size_t i = 1; i + 1 < points.size(); ++i) {
    const auto & a = points[i - 1];
    const auto & b = points[i];
    const auto & c = points[i + 1];
    const double ab = distance2d(a.x, a.y, b.x, b.y);
    const double bc = distance2d(b.x, b.y, c.x, c.y);
    const double ca = distance2d(c.x, c.y, a.x, a.y);
    const double denom = ab * bc * ca;
    if (denom <= 1.0e-9) {
      continue;
    }
    const double cross =
      std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
    const double curvature = 2.0 * cross / denom;
    max_curvature = std::max(max_curvature, curvature);
  }
  return max_curvature;
}

bool CostmapRouteGlobalPlanner::adjustEndpointIfNeeded(
  const geometry_msgs::msg::PoseStamped & seed,
  geometry_msgs::msg::PoseStamped & adjusted,
  const char * label) const
{
  unsigned int seed_mx = 0;
  unsigned int seed_my = 0;
  if (!costmap_->worldToMap(seed.pose.position.x, seed.pose.position.y, seed_mx, seed_my)) {
    RCLCPP_ERROR(
      node_->get_logger(), "%s endpoint (%.3f, %.3f) is outside costmap",
      label, seed.pose.position.x, seed.pose.position.y);
    return false;
  }
  const unsigned char seed_cost = costmap_->getCost(seed_mx, seed_my);
  const bool seed_traversable = isCellTraversable(seed_mx, seed_my);
  if (seed_cost == nav2_costmap_2d::FREE_SPACE) {
    adjusted = seed;
    adjusted.pose.position.z = 0.0;
    return true;
  }
  if (!adjust_blocked_endpoints_ || blocked_endpoint_search_radius_ <= 0.0) {
    if (seed_traversable) {
      adjusted = seed;
      adjusted.pose.position.z = 0.0;
      RCLCPP_INFO(
        node_->get_logger(),
        "Keeping %s endpoint at (%.3f, %.3f), cost=%u; lateral cost search disabled",
        label, seed.pose.position.x, seed.pose.position.y, static_cast<unsigned int>(seed_cost));
      return true;
    }
    RCLCPP_ERROR(
      node_->get_logger(), "%s endpoint is blocked and endpoint adjustment is disabled", label);
    return false;
  }

  const double step = std::max(costmap_->getResolution(), 0.01);
  const double yaw = tf2::getYaw(seed.pose.orientation);
  const double left_x = -std::sin(yaw);
  const double left_y = std::cos(yaw);
  const int max_steps =
    std::max(1, static_cast<int>(std::ceil(blocked_endpoint_search_radius_ / step)));

  bool has_best = false;
  geometry_msgs::msg::PoseStamped best_candidate = seed;
  unsigned char best_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
  double best_distance = 0.0;

  for (int i = 1; i <= max_steps; ++i) {
    const double distance = std::min(blocked_endpoint_search_radius_, step * static_cast<double>(i));
    for (const double side : {1.0, -1.0}) {
      auto candidate = seed;
      candidate.pose.position.x = seed.pose.position.x + side * distance * left_x;
      candidate.pose.position.y = seed.pose.position.y + side * distance * left_y;
      candidate.pose.position.z = 0.0;
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap_->worldToMap(candidate.pose.position.x, candidate.pose.position.y, mx, my) ||
        !isCellTraversable(mx, my))
      {
        continue;
      }
      const unsigned char candidate_cost = costmap_->getCost(mx, my);
      if (candidate_cost == nav2_costmap_2d::NO_INFORMATION) {
        continue;
      }
      if (candidate_cost == nav2_costmap_2d::FREE_SPACE) {
        adjusted = candidate;
        RCLCPP_WARN(
          node_->get_logger(),
          "Adjusted %s endpoint from (%.3f, %.3f) cost=%u to (%.3f, %.3f) cost=%u, "
          "distance=%.3f m",
          label, seed.pose.position.x, seed.pose.position.y,
          static_cast<unsigned int>(seed_cost),
          adjusted.pose.position.x, adjusted.pose.position.y,
          static_cast<unsigned int>(candidate_cost), distance);
        return true;
      }
      if (!has_best || candidate_cost < best_cost) {
        has_best = true;
        best_candidate = candidate;
        best_cost = candidate_cost;
        best_distance = distance;
      }
    }
  }

  if (has_best) {
    adjusted = best_candidate;
    RCLCPP_WARN(
      node_->get_logger(),
      "Adjusted %s endpoint from (%.3f, %.3f) cost=%u to lowest-cost lateral point "
      "(%.3f, %.3f) cost=%u, distance=%.3f m",
      label, seed.pose.position.x, seed.pose.position.y,
      static_cast<unsigned int>(seed_cost),
      adjusted.pose.position.x, adjusted.pose.position.y,
      static_cast<unsigned int>(best_cost), best_distance);
    return true;
  }

  if (seed_traversable) {
    adjusted = seed;
    adjusted.pose.position.z = 0.0;
    RCLCPP_INFO(
      node_->get_logger(),
      "Keeping %s endpoint at (%.3f, %.3f), cost=%u; no lower-cost lateral point found within %.3f m",
      label, seed.pose.position.x, seed.pose.position.y,
      static_cast<unsigned int>(seed_cost), blocked_endpoint_search_radius_);
    return true;
  }

  RCLCPP_ERROR(
    node_->get_logger(),
    "%s endpoint is blocked and no lateral cost candidate was found within %.3f m",
    label, blocked_endpoint_search_radius_);
  return false;
}

bool CostmapRouteGlobalPlanner::isCellTraversable(unsigned int x, unsigned int y) const
{
  const bool allow_unknown =
    planner_type_ == PlannerType::HybridAstar ? hybrid_.allow_unknown : astar_.allow_unknown;
  const unsigned char lethal_cost =
    planner_type_ == PlannerType::HybridAstar ? hybrid_.lethal_cost : astar_.lethal_cost;
  return isCellTraversable(*costmap_, x, y, allow_unknown, lethal_cost);
}

bool CostmapRouteGlobalPlanner::isCellTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  unsigned int x,
  unsigned int y,
  bool allow_unknown,
  unsigned char lethal_cost) const
{
  const unsigned char cost = costmap.getCost(x, y);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown;
  }
  return cost < lethal_cost;
}

bool CostmapRouteGlobalPlanner::isDownsampledCellTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  unsigned int cell_x,
  unsigned int cell_y,
  unsigned int downsample_factor,
  bool allow_unknown,
  unsigned char lethal_cost) const
{
  const unsigned int start_x = cell_x * downsample_factor;
  const unsigned int start_y = cell_y * downsample_factor;
  const unsigned int end_x = std::min(start_x + downsample_factor, costmap.getSizeInCellsX());
  const unsigned int end_y = std::min(start_y + downsample_factor, costmap.getSizeInCellsY());
  if (start_x >= costmap.getSizeInCellsX() || start_y >= costmap.getSizeInCellsY()) {
    return false;
  }
  for (unsigned int y = start_y; y < end_y; ++y) {
    for (unsigned int x = start_x; x < end_x; ++x) {
      if (!isCellTraversable(costmap, x, y, allow_unknown, lethal_cost)) {
        return false;
      }
    }
  }
  return true;
}

std::vector<bool> CostmapRouteGlobalPlanner::buildDownsampledTraversableGrid(
  const nav2_costmap_2d::Costmap2D & costmap,
  unsigned int grid_width,
  unsigned int grid_height,
  unsigned int downsample_factor,
  bool allow_unknown,
  unsigned char lethal_cost) const
{
  std::vector<bool> traversable(static_cast<size_t>(grid_width) * grid_height, false);
  for (unsigned int y = 0; y < grid_height; ++y) {
    for (unsigned int x = 0; x < grid_width; ++x) {
      traversable[flatten2d(x, y, grid_width)] =
        isDownsampledCellTraversable(
        costmap, x, y, downsample_factor, allow_unknown, lethal_cost);
    }
  }
  return traversable;
}

bool CostmapRouteGlobalPlanner::isPathCollisionFree(const nav_msgs::msg::Path & path) const
{
  if (!costmap_) {
    return false;
  }
  for (const auto & pose : path.poses) {
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap_->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my) ||
      !isCellTraversable(mx, my))
    {
      return false;
    }
  }
  return true;
}

void CostmapRouteGlobalPlanner::appendPathSkippingFirst(
  nav_msgs::msg::Path & path,
  const nav_msgs::msg::Path & suffix) const
{
  if (suffix.poses.empty()) {
    return;
  }
  for (size_t i = 1; i < suffix.poses.size(); ++i) {
    auto pose = suffix.poses[i];
    pose.header = path.header;
    if (path.poses.empty() ||
      distance2d(
        path.poses.back().pose.position.x, path.poses.back().pose.position.y,
        pose.pose.position.x, pose.pose.position.y) > kDuplicatePointDistance)
    {
      path.poses.push_back(pose);
    } else {
      path.poses.back() = pose;
    }
  }
}

void CostmapRouteGlobalPlanner::updatePathHeaders(nav_msgs::msg::Path & path) const
{
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();
  for (auto & pose : path.poses) {
    pose.header = path.header;
    pose.pose.position.z = 0.0;
  }
}

void CostmapRouteGlobalPlanner::updatePathYaws(nav_msgs::msg::Path & path) const
{
  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & current = path.poses[i].pose.position;
    const auto & next = path.poses[i + 1].pose.position;
    const double yaw = std::atan2(next.y - current.y, next.x - current.x);
    path.poses[i].pose.orientation = quaternionFromYaw(yaw);
  }
  if (path.poses.size() >= 2) {
    path.poses.back().pose.orientation = path.poses[path.poses.size() - 2].pose.orientation;
  }
}

nav_msgs::msg::Path CostmapRouteGlobalPlanner::resamplePath(
  const nav_msgs::msg::Path & path,
  double sample_interval) const
{
  if (path.poses.size() < 2) {
    return path;
  }

  nav_msgs::msg::Path resampled;
  resampled.header = path.header;
  sample_interval = std::max(sample_interval, 0.01);
  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & a = path.poses[i];
    const auto & b = path.poses[i + 1];
    if (i == 0) {
      resampled.poses.push_back(a);
    }
    const double dx = b.pose.position.x - a.pose.position.x;
    const double dy = b.pose.position.y - a.pose.position.y;
    const double segment_length = std::hypot(dx, dy);
    const int steps = std::max(1, static_cast<int>(std::ceil(segment_length / sample_interval)));
    const double yaw_a = tf2::getYaw(a.pose.orientation);
    const double yaw_delta = angles::shortest_angular_distance(yaw_a, tf2::getYaw(b.pose.orientation));
    for (int step = 1; step <= steps; ++step) {
      const double ratio = static_cast<double>(step) / static_cast<double>(steps);
      auto pose = a;
      pose.header = resampled.header;
      pose.pose.position.x = a.pose.position.x + ratio * dx;
      pose.pose.position.y = a.pose.position.y + ratio * dy;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = quaternionFromYaw(angles::normalize_angle(yaw_a + ratio * yaw_delta));
      resampled.poses.push_back(pose);
    }
  }
  return resampled;
}

size_t CostmapRouteGlobalPlanner::firstConfiguredPointIndex(
  const geometry_msgs::msg::PoseStamped & start,
  const std::vector<geometry_msgs::msg::PoseStamped> & route_points,
  int route_id) const
{
  if (route_points.size() < 2 || route_start_skip_distance_ <= 0.0) {
    return 0;
  }

  const auto & start_position = start.pose.position;
  const auto & first_position = route_points.front().pose.position;
  const double distance = distance2d(start_position.x, start_position.y, first_position.x, first_position.y);
  if (distance > route_start_skip_distance_) {
    return 0;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Route %d skips first configured point: start distance %.3f m <= %.3f m",
    route_id, distance, route_start_skip_distance_);
  return 1;
}

int CostmapRouteGlobalPlanner::routeIdFromGoal(const geometry_msgs::msg::PoseStamped & goal) const
{
  const double encoded_id = goal.pose.position.z;
  const auto rounded_id = static_cast<int>(std::lround(encoded_id));
  if (std::fabs(encoded_id - static_cast<double>(rounded_id)) > kGoalRouteTolerance) {
    return 0;
  }
  return rounded_id >= 1 ? rounded_id : 0;
}

bool CostmapRouteGlobalPlanner::isDynamicReverseGoal(
  const geometry_msgs::msg::PoseStamped & goal) const
{
  return std::fabs(goal.pose.position.z - kDynamicReverseGoalCode) <= kGoalRouteTolerance;
}

std::string CostmapRouteGlobalPlanner::scopedParam(const std::string & param_name) const
{
  return name_ + "." + param_name;
}

}  // namespace origincar_nav_standalone
