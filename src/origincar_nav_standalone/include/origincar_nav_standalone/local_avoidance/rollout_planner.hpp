#pragma once

#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/path.hpp"

namespace origincar_nav_standalone::local_avoidance
{

struct RolloutOptions
{
  // Node-level switch. Disabled mode bypasses rollout planning and republishes the base route.
  bool enabled{true};
  // Planner timer frequency in Hz.
  double replan_frequency{10.0};
  // Number of shifted candidates on each side of the center path.
  int rollouts_per_side{3};
  // Lateral spacing in meters between adjacent candidate paths.
  double rollout_density{0.20};
  // Forward planning length in meters after tip_margin + rollin_margin.
  double horizon_distance{1.0};
  // Distance to skip along the global route before selecting the rollout segment.
  double tip_margin{0.10};
  // Additional distance to skip before the shifted rollout starts; the robot is connected
  // to that shifted start point by a smooth roll-in curve.
  double rollin_margin{0.25};
  // Internal path sampling spacing in meters used for center-line and candidate generation.
  double path_density{0.02};
  // Reserved for future hard curvature rejection.
  double max_curvature{5.0};
  // First rollout point abs y_base at or below this value has zero curvature/change-in penalty.
  double curvature_y_base_threshold{0.1};
  // Costmap cells with cost >= lethal_cost are treated as blocked.
  unsigned char lethal_cost{50};
  // Weight for normalized route-id distance from the center route.
  double weight_lateral{1.0};
  // Weight applied when robot-frame first-point abs y_base exceeds curvature_y_base_threshold.
  double weight_curvature{0.5};
  // Weight for normalized route-id distance from the previously selected route.
  double weight_change{0.15};
  // Weight for blocked sample ratio when no fully collision-free path is available.
  double weight_blocked{0.5};
  // Final published selected path spacing in meters.
  double sample_interval{0.02};
  // Stop generating new rollouts near the goal when remaining usable horizon is below this.
  double terminal_min_horizon{0.30};
  std::string global_frame{"map"};
};

struct RolloutResult
{
  struct ScoreBreakdown
  {
    int route_id{0};
    int offset_index{0};
    int blocked_count{0};
    int sample_count{0};
    double lateral_cost{0.0};
    double curvature_cost{0.0};
    double curvature_raw_mean_abs_y{0.0};
    double change_cost{0.0};
    double blocked_ratio{0.0};
    double weighted_total{0.0};
  };

  bool success{true};
  std::string message;
  nav_msgs::msg::Path selected;
  std::vector<nav_msgs::msg::Path> candidates;
  int selected_index{0};
  int selected_route_id{0};
  int last_route_id{0};
  std::vector<bool> blocked_flags;
  std::vector<double> costs;
  std::vector<ScoreBreakdown> score_breakdowns;
};

class RolloutPlanner
{
public:
  // Internal 2D path point. yaw is inherited from the global route and preserved through
  // lateral shifting so the avoidance path keeps the same point orientation semantics.
  struct Point2
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };

  explicit RolloutPlanner(RolloutOptions options);

  void setOptions(const RolloutOptions & options);
  void resetState();

  RolloutResult plan(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const nav_msgs::msg::Path & global_route,
    const nav2_costmap_2d::Costmap2D & costmap);

  nav_msgs::msg::Path pruneFromRobot(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const nav_msgs::msg::Path & route) const;

  nav_msgs::msg::Path resampleRouteOnce(const nav_msgs::msg::Path & route) const;

private:
  RolloutOptions options_;
  int last_selected_index_{0};
  size_t last_projection_segment_{0};
  std::vector<Point2> last_selected_points_;
};

}  // namespace origincar_nav_standalone::local_avoidance
