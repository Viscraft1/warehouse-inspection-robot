#ifndef ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GLOBAL_PLANNER_HPP_
#define ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "yaml-cpp/yaml.h"

namespace origincar_nav_standalone
{

class OrigincarGlobalPlanner
{
public:
  OrigincarGlobalPlanner() = default;
  ~OrigincarGlobalPlanner() = default;

  void configure(
    rclcpp::Node * node,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    nav2_costmap_2d::Costmap2D * costmap);

  void cleanup();
  void activate();
  void deactivate();

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  void setCostmap(nav2_costmap_2d::Costmap2D * costmap) {costmap_ = costmap;}

private:
  using RouteMap = std::unordered_map<int, std::vector<geometry_msgs::msg::PoseStamped>>;

  struct FallbackHybridOptions
  {
    bool allow_reverse{false};
    bool allow_unknown{true};
    unsigned char lethal_cost{253};
    double cost_weight{0.02};
    int grid_downsample_factor{1};
    double wheelbase{0.143};
    double max_steering_angle{0.628318};
    int yaw_bins{36};
    int steering_samples{7};
    double step_distance{0.12};
    double goal_tolerance{0.12};
    double yaw_tolerance{0.70};
    int max_iterations{20000};
    double steering_cost_weight{0.10};
    double goal_yaw_weight{0.05};
    double reverse_cost_weight{1.0};
    double direction_change_cost_weight{2.0};
    double max_path_length_ratio{8.0};
    double sample_interval{0.05};
    bool adjust_blocked_endpoints{true};
    double blocked_endpoint_search_radius{0.40};
  };

  void loadParameters();
  void loadFallbackHybridParameters();
  bool loadRoutes();
  bool parseRoute(int route_id, const std::string & route_name, const YAML::Node & config);
  size_t firstConfiguredPointIndex(
    const geometry_msgs::msg::PoseStamped & start,
    const std::vector<geometry_msgs::msg::PoseStamped> & route_points,
    int route_id) const;
  geometry_msgs::msg::PoseStamped parseRoutePoint(
    const YAML::Node & point_node,
    const std::string & route_name,
    size_t point_index) const;
  nav_msgs::msg::Path generateSmoothPath(
    const std::vector<geometry_msgs::msg::PoseStamped> & waypoints) const;
  void appendSmoothSegment(
    const geometry_msgs::msg::PoseStamped & prev,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & end,
    const geometry_msgs::msg::PoseStamped & next,
    std::vector<geometry_msgs::msg::PoseStamped> & poses) const;
  nav_msgs::msg::Path trimPathFromStart(
    const nav_msgs::msg::Path & path,
    const geometry_msgs::msg::PoseStamped & start) const;
  nav_msgs::msg::Path createDynamicReversePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createForwardTransitionPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    double target_yaw) const;
  nav_msgs::msg::Path createReverseTurnCandidate(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    double prep_distance,
    double turn_radius) const;
  void appendReverseStraight(
    nav_msgs::msg::Path & path,
    const geometry_msgs::msg::PoseStamped & start,
    double distance) const;
  geometry_msgs::msg::PoseStamped appendReverseArc(
    nav_msgs::msg::Path & path,
    const geometry_msgs::msg::PoseStamped & start,
    double target_yaw,
    double turn_radius) const;
  void appendPathSkippingFirst(
    nav_msgs::msg::Path & path,
    const nav_msgs::msg::Path & suffix) const;
  void markDynamicTransitionPath(nav_msgs::msg::Path & path) const;
  bool isPathCollisionFree(const nav_msgs::msg::Path & path) const;
  nav_msgs::msg::Path createFallbackPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  bool isDynamicReverseGoal(const geometry_msgs::msg::PoseStamped & goal) const;
  int routeIdFromGoal(const geometry_msgs::msg::PoseStamped & goal) const;
  std::string scopedParam(const std::string & param_name) const;

  rclcpp::Node * node_{nullptr};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};

  std::string name_;
  std::string global_frame_;
  RouteMap routes_;

  double tension_{1.5};
  int min_interpolation_steps_{10};
  double path_resolution_factor_{10.0};
  double trim_distance_{0.15};
  double route_start_skip_distance_{0.3};
  double transition_sample_interval_{0.03};
  std::vector<double> transition_turn_radii_{0.40, 0.55};
  std::vector<double> transition_reverse_prep_distances_{0.0, 0.40, 0.70};
  FallbackHybridOptions fallback_hybrid_;
  std::string routes_file_;
};

}  // namespace origincar_nav_standalone

#endif  // ORIGINCAR_NAV_STANDALONE__ORIGINCAR_GLOBAL_PLANNER_HPP_
