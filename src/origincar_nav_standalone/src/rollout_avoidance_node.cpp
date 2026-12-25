#include <algorithm>
#include <chrono>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "origincar_nav_standalone/costmap_converter.hpp"
#include "origincar_nav_standalone/local_avoidance/rollout_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

namespace origincar_nav_standalone
{

class RolloutAvoidanceNode : public rclcpp::Node
{
public:
  RolloutAvoidanceNode()
  : Node("rollout_avoidance_node")
  {
    declare_parameter("global_frame", "map");
    declare_parameter("robot_base_frame", "base_footprint");
    declare_parameter("transform_tolerance", 0.10);
    get_parameter("global_frame", global_frame_);
    get_parameter("robot_base_frame", robot_base_frame_);
    get_parameter("transform_tolerance", transform_tolerance_);

    loadOptions();
    planner_ = std::make_unique<local_avoidance::RolloutPlanner>(options_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto goal_id_qos = rclcpp::QoS(1).reliable().transient_local();
    nav_goal_id_sub_ = create_subscription<std_msgs::msg::UInt64>(
      "/nav_goal_id", goal_id_qos,
      [this](const std_msgs::msg::UInt64::SharedPtr msg) {
        latest_goal_id_ = msg->data;
      });

    auto global_path_qos = rclcpp::QoS(1).reliable().transient_local();
    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/global_path", global_path_qos,
      [this](const nav_msgs::msg::Path::SharedPtr path) {onGlobalPath(path);});

    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 1,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {updateCostmap(msg);});

    nav_cancel_sub_ = create_subscription<std_msgs::msg::UInt64>(
      "/nav_cancel", 1,
      [this](const std_msgs::msg::UInt64::SharedPtr msg) {
        if (msg->data != active_goal_id_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "Ignoring nav_cancel for stale goal id %llu, active path id is %llu",
            static_cast<unsigned long long>(msg->data),
            static_cast<unsigned long long>(active_goal_id_));
          return;
        }
        base_route_.poses.clear();
        selected_.poses.clear();
        planner_->resetState();
        publishEmptyPath(tracking_path_pub_);
        publishEmptyPath(rollout_selected_pub_);
        publishStatus("navigation canceled");
      });

    tracking_path_pub_ = create_publisher<nav_msgs::msg::Path>("/tracking_path", 1);
    rollout_candidates_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("/rollout_candidates", 1);
    rollout_selected_pub_ = create_publisher<nav_msgs::msg::Path>("/rollout_selected", 1);
    status_pub_ = create_publisher<std_msgs::msg::String>("/rollout_status", 1);
    score_debug_pub_ = create_publisher<std_msgs::msg::String>("/rollout_score_debug", 1);

    const auto period = std::chrono::milliseconds(
      static_cast<int>(1000.0 / std::max(options_.replan_frequency, 0.1)));
    timer_ = create_wall_timer(period, [this]() {update();});
  }

private:
  void loadOptions()
  {
    declare_parameter("enabled", true);
    declare_parameter("replan_frequency", 10.0);
    declare_parameter("rollout.rollouts_per_side", 3);
    declare_parameter("rollout.rollout_density", 0.20);
    declare_parameter("rollout.horizon_distance", 1.0);
    declare_parameter("rollout.tip_margin", 0.10);
    declare_parameter("rollout.rollin_margin", 0.25);
    declare_parameter("rollout.path_density", 0.02);
    declare_parameter("rollout.max_curvature", 5.0);
    declare_parameter("rollout.curvature_y_base_threshold", 0.1);
    declare_parameter("rollout.lethal_cost", 50);
    declare_parameter("rollout.weight_lateral", 1.0);
    declare_parameter("rollout.weight_curvature", 0.5);
    declare_parameter("rollout.weight_change", 0.15);
    declare_parameter("rollout.weight_blocked", 0.5);
    declare_parameter("rollout.sample_interval", 0.02);
    declare_parameter("rollout.terminal_min_horizon", 0.30);

    int lethal_cost = options_.lethal_cost;
    get_parameter("enabled", options_.enabled);
    get_parameter("replan_frequency", options_.replan_frequency);
    get_parameter("rollout.rollouts_per_side", options_.rollouts_per_side);
    get_parameter("rollout.rollout_density", options_.rollout_density);
    get_parameter("rollout.horizon_distance", options_.horizon_distance);
    get_parameter("rollout.tip_margin", options_.tip_margin);
    get_parameter("rollout.rollin_margin", options_.rollin_margin);
    get_parameter("rollout.path_density", options_.path_density);
    get_parameter("rollout.max_curvature", options_.max_curvature);
    get_parameter("rollout.curvature_y_base_threshold", options_.curvature_y_base_threshold);
    get_parameter("rollout.lethal_cost", lethal_cost);
    get_parameter("rollout.weight_lateral", options_.weight_lateral);
    get_parameter("rollout.weight_curvature", options_.weight_curvature);
    get_parameter("rollout.weight_change", options_.weight_change);
    get_parameter("rollout.weight_blocked", options_.weight_blocked);
    get_parameter("rollout.sample_interval", options_.sample_interval);
    get_parameter("rollout.terminal_min_horizon", options_.terminal_min_horizon);

    options_.global_frame = global_frame_;
    options_.rollouts_per_side = std::max(options_.rollouts_per_side, 0);
    options_.replan_frequency = std::max(options_.replan_frequency, 0.1);
    options_.path_density = std::max(options_.path_density, 0.01);
    options_.curvature_y_base_threshold = std::max(options_.curvature_y_base_threshold, 0.0);
    options_.sample_interval = std::max(options_.sample_interval, 0.01);
    options_.terminal_min_horizon = std::max(options_.terminal_min_horizon, 0.0);
    options_.lethal_cost = static_cast<unsigned char>(std::clamp(lethal_cost, 0, 255));
  }

  void onGlobalPath(const nav_msgs::msg::Path::SharedPtr path)
  {
    // A new global path starts a new avoidance sequence. Resetting planner state here
    // prevents the previous route's selected index/projection from biasing the new route.
    active_goal_id_ = latest_goal_id_;
    base_route_ = planner_->resampleRouteOnce(*path);
    selected_ = base_route_;
    planner_->resetState();
    publishStatus("global path received");
  }

  void updateCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    costmap_ = occupancyGridToCostmap(msg);
    latest_costmap_stamp_ = msg->header.stamp;
  }

  void update()
  {
    if (base_route_.poses.empty()) {
      return;
    }

    geometry_msgs::msg::PoseStamped robot_pose;
    if (!options_.enabled) {
      // Disabled mode is a runtime bypass: keep publishing the latest selected/base path
      // so the downstream pure-pursuit node does not lose /tracking_path.
      publishTrackingPath(selected_);
      publishStatus("rollout planner disabled");
      return;
    }
    if (!costmap_) {
      publishTrackingPath(selected_);
      publishStatus("costmap unavailable");
      return;
    }
    if (!lookupRobotPose(robot_pose)) {
      publishTrackingPath(selected_);
      publishStatus("pose unavailable");
      return;
    }

    local_avoidance::RolloutResult result;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      result = planner_->plan(robot_pose, base_route_, *costmap_);
    }

    if (!result.selected.poses.empty()) {
      selected_ = result.selected;
    }

    // Publish the pruned tracking path to the controller, and publish the unpruned
    // selected rollout separately for RViz/debug inspection.
    publishTrackingPath(selected_, robot_pose);
    publishCandidates(result);
    rollout_selected_pub_->publish(selected_);
    publishStatus(toStatusJson(result));
    publishScoreDebug(result);
  }

  bool lookupRobotPose(geometry_msgs::msg::PoseStamped & pose)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        global_frame_, robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(transform_tolerance_));
      pose.header.stamp = tf.header.stamp;
      pose.header.frame_id = global_frame_;
      pose.pose.position.x = tf.transform.translation.x;
      pose.pose.position.y = tf.transform.translation.y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", ex.what());
      return false;
    }
  }

  void publishTrackingPath(const nav_msgs::msg::Path & route)
  {
    geometry_msgs::msg::PoseStamped robot_pose;
    if (lookupRobotPose(robot_pose)) {
      publishTrackingPath(route, robot_pose);
      return;
    }
    tracking_path_pub_->publish(route);
  }

  void publishTrackingPath(
    const nav_msgs::msg::Path & route,
    const geometry_msgs::msg::PoseStamped & robot_pose)
  {
    // The planner stores a short local rollout. Pruning still matters because the robot
    // can move between planning cycles; the controller should start from the nearest
    // point to the current pose rather than chase an already-passed point.
    auto tracking_path = planner_->pruneFromRobot(robot_pose, route);
    if (tracking_path.poses.empty()) {
      tracking_path = route;
    }
    tracking_path_pub_->publish(tracking_path);
  }

  void publishEmptyPath(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher)
  {
    if (!publisher) {
      return;
    }
    nav_msgs::msg::Path empty_path;
    empty_path.header.frame_id = global_frame_;
    empty_path.header.stamp = now();
    publisher->publish(empty_path);
  }

  void publishCandidates(const local_avoidance::RolloutResult & result)
  {
    visualization_msgs::msg::MarkerArray markers;
    const auto stamp = now();
    // Candidate markers are LINE_STRIP only; the full Path with orientation is available
    // on /rollout_selected and /tracking_path.
    for (size_t i = 0; i < result.candidates.size(); ++i) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = global_frame_;
      marker.header.stamp = stamp;
      marker.ns = "rollout_candidates";
      marker.id = static_cast<int>(i);
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = 0.01;
      marker.color.r = 0.7F;
      marker.color.g = 0.7F;
      marker.color.b = 0.7F;
      marker.color.a = 0.5F;

      if (i < result.blocked_flags.size() && result.blocked_flags[i]) {
        marker.color.r = 1.0F;
        marker.color.g = 0.0F;
        marker.color.b = 0.0F;
        marker.color.a = 0.6F;
      }
      const int side_count = std::max(options_.rollouts_per_side, 0);
      if (static_cast<int>(i) == result.selected_index + side_count) {
        marker.scale.x = 0.02;
        marker.color.r = 0.0F;
        marker.color.g = 1.0F;
        marker.color.b = 0.0F;
        marker.color.a = 1.0F;
      }

      for (const auto & pose : result.candidates[i].poses) {
        geometry_msgs::msg::Point point;
        point.x = pose.pose.position.x;
        point.y = pose.pose.position.y;
        point.z = 0.0;
        marker.points.push_back(point);
      }
      markers.markers.push_back(marker);
    }
    rollout_candidates_pub_->publish(markers);
  }

  std::string toStatusJson(const local_avoidance::RolloutResult & result) const
  {
    // Compact machine-readable status for live tuning. The costs are already weighted
    // totals; use /rollout_candidates to inspect which physical path each index means.
    std::ostringstream out;
    out << "{\"selected\":" << result.selected_index << ",\"blocked_flags\":[";
    for (size_t i = 0; i < result.blocked_flags.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << (result.blocked_flags[i] ? "true" : "false");
    }
    out << "],\"costs\":[";
    out << std::fixed << std::setprecision(3);
    for (size_t i = 0; i < result.costs.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << result.costs[i];
    }
    out << "],\"message\":\"" << result.message << "\"}";
    return out.str();
  }

  void publishScoreDebug(const local_avoidance::RolloutResult & result)
  {
    std_msgs::msg::String msg;
    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "{\"selected_index\":" << result.selected_index <<
      ",\"selected_route_id\":" << result.selected_route_id <<
      ",\"last_route_id\":" << result.last_route_id <<
      ",\"curvature_y_base_threshold\":" << options_.curvature_y_base_threshold <<
      ",\"weights\":{\"lateral\":" << options_.weight_lateral <<
      ",\"curvature\":" << options_.weight_curvature <<
      ",\"change\":" << options_.weight_change <<
      ",\"blocked\":" << options_.weight_blocked << "},\"candidates\":[";
    for (size_t i = 0; i < result.score_breakdowns.size(); ++i) {
      const auto & score = result.score_breakdowns[i];
      if (i > 0) {
        out << ",";
      }
      out << "{\"route_id\":" << score.route_id <<
        ",\"offset_index\":" << score.offset_index <<
        ",\"lateral_cost\":" << score.lateral_cost <<
        ",\"curvature_cost\":" << score.curvature_cost <<
        ",\"curvature_raw_mean_abs_y\":" << score.curvature_raw_mean_abs_y <<
        ",\"change_cost\":" << score.change_cost <<
        ",\"blocked_ratio\":" << score.blocked_ratio <<
        ",\"weighted_total\":" << score.weighted_total <<
        ",\"blocked_count\":" << score.blocked_count <<
        ",\"sample_count\":" << score.sample_count << "}";
    }
    out << "],\"message\":\"" << result.message << "\"}";
    msg.data = out.str();
    score_debug_pub_->publish(msg);
  }

  void publishStatus(const std::string & status)
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", status.c_str());
  }

  local_avoidance::RolloutOptions options_;
  std::unique_ptr<local_avoidance::RolloutPlanner> planner_;
  nav_msgs::msg::Path base_route_;
  nav_msgs::msg::Path selected_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  rclcpp::Time latest_costmap_stamp_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_goal_id_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_cancel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr tracking_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr rollout_candidates_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rollout_selected_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr score_debug_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_footprint"};
  double transform_tolerance_{0.10};
  uint64_t latest_goal_id_{0};
  uint64_t active_goal_id_{0};
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<origincar_nav_standalone::RolloutAvoidanceNode>());
  rclcpp::shutdown();
  return 0;
}
