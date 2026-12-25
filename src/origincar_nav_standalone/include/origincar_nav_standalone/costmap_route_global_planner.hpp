#ifndef ORIGINCAR_NAV_STANDALONE__COSTMAP_ROUTE_GLOBAL_PLANNER_HPP_
#define ORIGINCAR_NAV_STANDALONE__COSTMAP_ROUTE_GLOBAL_PLANNER_HPP_

#include <memory>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "yaml-cpp/yaml.h"

namespace origincar_nav_standalone
{

class CostmapRouteGlobalPlanner
{
public:
  CostmapRouteGlobalPlanner() = default;
  ~CostmapRouteGlobalPlanner() = default;

  void configure(
    rclcpp::Node * node,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    nav2_costmap_2d::Costmap2D * costmap);

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  void setCostmap(nav2_costmap_2d::Costmap2D * costmap) {costmap_ = costmap;}

private:
  using RouteMap = std::unordered_map<int, std::vector<geometry_msgs::msg::PoseStamped>>;

  enum class PlannerType
  {
    Astar,
    AstarBspline,
    HybridAstar,
    SmacHybrid,
    CorridorMinimumSnap
  };

  struct GridCell
  {
    unsigned int x{0};
    unsigned int y{0};
  };

  struct Point2
  {
    double x{0.0};
    double y{0.0};
  };

  using Polygon2 = std::vector<Point2>;

  struct HybridOptions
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
  };

  struct AstarOptions
  {
    bool allow_unknown{true};
    unsigned char lethal_cost{253};
    double cost_weight{0.02};
    int grid_downsample_factor{1};
    int max_iterations{200000};
    double sample_interval{0.05};
  };

  struct AstarBsplineOptions
  {
    double min_turning_radius{0.35};
    double control_point_spacing{0.25};
    double sample_interval{0.05};
    int iterations{80};
    double data_weight{0.15};
    double smooth_weight{0.35};
    double curvature_weight{0.80};
    double collision_weight{1.0};
    double max_point_shift{0.35};
    bool shortcut_enabled{false};
    double collision_sample_interval{0.03};
    double clearance_weight{0.6};
    double clearance_cost_threshold{5.0};
    double clearance_search_radius{0.8};
    double clearance_max_step{0.04};
  };

  struct SmacHybridOptions
  {
    std::string motion_model{"REEDS_SHEPP"};
    bool allow_unknown{true};
    double tolerance{0.20};
    int max_iterations{1000000};
    int max_on_approach_iterations{1000};
    double max_planning_time{2.0};
    int angle_quantization_bins{72};
    double minimum_turning_radius{0.35};
    double lookup_table_size{20.0};
    bool cache_obstacle_heuristic{false};
    bool allow_reverse_expansion{true};
    double non_straight_penalty{1.20};
    double change_penalty{0.20};
    double reverse_penalty{2.10};
    double cost_penalty{2.0};
    double retrospective_penalty{0.015};
    double analytic_expansion_ratio{3.5};
    double analytic_expansion_max_length{3.0};
    double sample_interval{0.05};
    double footprint_radius{0.12};
    double possible_inscribed_cost{253.0};
  };

  struct SmacHybridInitCache
  {
    bool initialized{false};
    unsigned int size_x{0};
    unsigned int size_y{0};
    unsigned int angle_bins{0};
    std::string motion_model;
    double resolution{0.0};
    double minimum_turning_radius{0.0};
    double lookup_table_dim{0.0};
    double non_straight_penalty{0.0};
    double change_penalty{0.0};
    double reverse_penalty{0.0};
    double cost_penalty{0.0};
    double retrospective_penalty{0.0};
    double analytic_expansion_ratio{0.0};
    double analytic_expansion_max_length{0.0};
    bool cache_obstacle_heuristic{false};
    bool allow_reverse_expansion{false};
  };

  struct CorridorMinimumSnapOptions
  {
    bool allow_unknown{true};
    unsigned char lethal_cost{253};
    double corridor_half_width{0.70};
    double corridor_extend{0.80};
    double corner_angle_threshold_deg{30.0};
    int corner_dilate_points{1};
    double min_keypoint_spacing{0.10};
    int iterations{120};
    double step_size{0.04};
    double snap_weight{1.0};
    double center_weight{1.0};
    double collision_sample_interval{0.05};
    int max_collision_samples{0};
    double max_collision_sample_ratio{0.0};
    double sample_interval{0.05};
    bool fallback_to_astar{true};
  };

  struct BsplineScore
  {
    double total{std::numeric_limits<double>::infinity()};
    double max_curvature{0.0};
    double clearance_cost{0.0};
    int collision_samples{0};
    bool curvature_ok{false};
    bool collision_free{false};
  };

  struct BsplineClearanceCacheEntry
  {
    bool has_penalty{false};
    double penalty{0.0};
    bool has_step{false};
    Point2 step;
  };

  using BsplineClearanceCache = std::unordered_map<size_t, BsplineClearanceCacheEntry>;

  void loadParameters();
  void loadHybridParameters();
  void loadAstarParameters();
  void loadAstarBsplineParameters();
  void loadSmacHybridParameters();
  void loadCorridorMinimumSnapParameters();
  bool loadRoutes();
  bool parseRoute(int route_id, const std::string & route_name, const YAML::Node & config);
  geometry_msgs::msg::PoseStamped parseRoutePoint(
    const YAML::Node & point_node,
    const std::string & route_name,
    size_t point_index) const;

  nav_msgs::msg::Path createRoutePlan(
    const geometry_msgs::msg::PoseStamped & start,
    int route_id,
    const std::vector<geometry_msgs::msg::PoseStamped> & route_points) const;
  nav_msgs::msg::Path createSegmentPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createAstarPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createAstarBsplinePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path smoothAstarBsplinePath(
    const nav_msgs::msg::Path & astar_path,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createHybridAstarPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createSmacHybridPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  nav_msgs::msg::Path createCorridorMinimumSnapPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;

  nav_msgs::msg::Path createDynamicReversePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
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
  void markDynamicTransitionPath(nav_msgs::msg::Path & path) const;

  std::vector<Point2> pathToPoints(const nav_msgs::msg::Path & path) const;
  nav_msgs::msg::Path pointsToPath(
    const std::vector<Point2> & points,
    const std::string & frame_id) const;
  std::vector<Point2> sparsifyPoints(
    const std::vector<Point2> & points,
    double spacing) const;
  std::vector<Point2> shortcutPoints(const std::vector<Point2> & points) const;
  std::vector<Point2> sampleCubicBspline(
    const std::vector<Point2> & control_points,
    double sample_interval) const;
  BsplineScore scoreBsplinePath(
    const std::vector<Point2> & sampled_points,
    const std::vector<Point2> & reference_points,
    const std::vector<Point2> & control_points,
    const std::vector<Point2> & anchor_points,
    BsplineClearanceCache * clearance_cache) const;
  bool lineCollisionFree(const Point2 & a, const Point2 & b, double sample_interval) const;
  int countCollisionSamples(
    const std::vector<Point2> & points,
    double sample_interval) const;
  bool collisionSamplesWithinTolerance(int blocked_samples, int total_samples) const;
  int countCollisionSamples(
    const std::vector<Point2> & points,
    double sample_interval,
    bool allow_unknown,
    unsigned char lethal_cost,
    int * total_samples) const;
  double maxAbsCurvature(const std::vector<Point2> & points) const;
  Point2 clearanceRepulsionStep(
    const Point2 & point,
    BsplineClearanceCache * clearance_cache) const;
  double clearancePenaltyAtPoint(
    const Point2 & point,
    BsplineClearanceCache * clearance_cache) const;
  double rawClearanceCost(unsigned int x, unsigned int y) const;
  double normalizedClearanceExcess(double raw_cost) const;
  std::vector<Point2> simplifyByAngle(const std::vector<Point2> & points) const;
  std::vector<Polygon2> buildCorridors(const std::vector<Point2> & keypoints) const;
  Polygon2 makeCorridorRectangle(const Point2 & a, const Point2 & b) const;
  Polygon2 refineCorridorWithObstacles(
    const Polygon2 & initial,
    const Point2 & a,
    const Point2 & b) const;
  Polygon2 clipPolygonToHalfPlane(
    const Polygon2 & polygon,
    double nx,
    double ny,
    double limit) const;
  bool pointInConvexPolygon(const Point2 & point, const Polygon2 & polygon) const;
  Point2 polygonCentroid(const Polygon2 & polygon) const;
  Point2 projectPointToConvexPolygon(const Point2 & point, const Polygon2 & polygon) const;
  std::vector<Point2> optimizeMinimumSnap(
    const std::vector<Point2> & keypoints,
    const std::vector<Polygon2> & corridors) const;
  std::vector<Point2> sampleMinimumSnapCurve(
    const std::vector<Point2> & support_points,
    double sample_interval) const;

  bool adjustEndpointIfNeeded(
    const geometry_msgs::msg::PoseStamped & seed,
    geometry_msgs::msg::PoseStamped & adjusted,
    const char * label) const;
  bool isCellTraversable(unsigned int x, unsigned int y) const;
  bool isCellTraversable(
    const nav2_costmap_2d::Costmap2D & costmap,
    unsigned int x,
    unsigned int y,
    bool allow_unknown,
    unsigned char lethal_cost) const;
  bool isDownsampledCellTraversable(
    const nav2_costmap_2d::Costmap2D & costmap,
    unsigned int cell_x,
    unsigned int cell_y,
    unsigned int downsample_factor,
    bool allow_unknown,
    unsigned char lethal_cost) const;
  std::vector<bool> buildDownsampledTraversableGrid(
    const nav2_costmap_2d::Costmap2D & costmap,
    unsigned int grid_width,
    unsigned int grid_height,
    unsigned int downsample_factor,
    bool allow_unknown,
    unsigned char lethal_cost) const;
  bool isPathCollisionFree(const nav_msgs::msg::Path & path) const;
  void appendPathSkippingFirst(nav_msgs::msg::Path & path, const nav_msgs::msg::Path & suffix) const;
  void updatePathHeaders(nav_msgs::msg::Path & path) const;
  void updatePathYaws(nav_msgs::msg::Path & path) const;
  nav_msgs::msg::Path resamplePath(
    const nav_msgs::msg::Path & path,
    double sample_interval) const;
  size_t firstConfiguredPointIndex(
    const geometry_msgs::msg::PoseStamped & start,
    const std::vector<geometry_msgs::msg::PoseStamped> & route_points,
    int route_id) const;
  int routeIdFromGoal(const geometry_msgs::msg::PoseStamped & goal) const;
  bool isDynamicReverseGoal(const geometry_msgs::msg::PoseStamped & goal) const;
  std::string scopedParam(const std::string & param_name) const;

  rclcpp::Node * node_{nullptr};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  std::string global_frame_{"map"};
  std::string routes_file_;
  RouteMap routes_;
  PlannerType planner_type_{PlannerType::HybridAstar};
  HybridOptions hybrid_;
  AstarOptions astar_;
  AstarBsplineOptions astar_bspline_;
  SmacHybridOptions smac_hybrid_;
  CorridorMinimumSnapOptions corridor_minimum_snap_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr smac_lifecycle_node_;
  mutable SmacHybridInitCache smac_hybrid_init_cache_;
  double route_start_skip_distance_{0.4};
  bool adjust_blocked_endpoints_{true};
  double blocked_endpoint_search_radius_{0.4};
  double transition_sample_interval_{0.03};
  std::vector<double> transition_turn_radii_{0.40, 0.55};
  std::vector<double> transition_reverse_prep_distances_{0.0, 0.40, 0.70};
};

}  // namespace origincar_nav_standalone

#endif  // ORIGINCAR_NAV_STANDALONE__COSTMAP_ROUTE_GLOBAL_PLANNER_HPP_
