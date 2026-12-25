#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "origincar_nav_standalone/costmap_converter.hpp"
#include "origincar_nav_standalone/local_avoidance/segment_bypass_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace origincar_nav_standalone {

class LocalAvoidanceNode : public rclcpp::Node {
public:
  LocalAvoidanceNode()
  : Node("local_avoidance_node")
  {
    declare_parameter("global_frame", "map");
    declare_parameter("robot_base_frame", "base_footprint");
    declare_parameter("transform_tolerance", 0.20);
    get_parameter("global_frame", global_frame_);
    get_parameter("robot_base_frame", robot_base_frame_);
    get_parameter("transform_tolerance", transform_tolerance_);

    loadOptions();
    segment_bypass_planner_ =
      std::make_unique<local_avoidance::SegmentBypassPlanner>(options_);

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
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Ignoring nav_cancel for stale goal id %llu, active path id is %llu",
            static_cast<unsigned long long>(msg->data),
            static_cast<unsigned long long>(active_goal_id_));
          return;
        }
        base_route_.poses.clear();
        active_route_.poses.clear();
        publishEmptyPath(tracking_path_pub_);
        publishEmptyPath(blocked_segment_pub_);
        publishEmptyPath(bypass_path_pub_);
        publishEmptyPath(smoothed_bypass_pub_);
        publishStatus("navigation canceled");
      });

    auto tracking_path_qos = rclcpp::QoS(1).reliable().transient_local();
    tracking_path_pub_ = create_publisher<nav_msgs::msg::Path>("/tracking_path", tracking_path_qos);
    blocked_segment_pub_ = create_publisher<nav_msgs::msg::Path>("/blocked_segment", 1);
    bypass_path_pub_ = create_publisher<nav_msgs::msg::Path>("/bypass_path", 1);
    smoothed_bypass_pub_ = create_publisher<nav_msgs::msg::Path>("/smoothed_bypass", 1);
    status_pub_ = create_publisher<std_msgs::msg::String>("/bypass_status", 1);

    const auto period = std::chrono::milliseconds(
      static_cast<int>(1000.0 / std::max(options_.replan_frequency, 0.1)));
    timer_ = create_wall_timer(period, [this]() {update();});
  }

private:
  void loadOptions()
  {
    declare_parameter("enabled", true);
    declare_parameter("replan_frequency", 10.0);
    declare_parameter("segment_bypass.scan_distance", 3.0);
    declare_parameter("segment_bypass.pre_margin", 0.30);
    declare_parameter("segment_bypass.post_margin", 0.50);
    declare_parameter("segment_bypass.pre_point_margin", 3);
    declare_parameter("segment_bypass.post_point_margin", 5);
    declare_parameter("segment_bypass.min_blocked_length", 0.10);
    declare_parameter("segment_bypass.min_replace_length", 0.05);
    declare_parameter("segment_bypass.prune_search_distance", 2.0);
    declare_parameter("segment_bypass.start_projection_max_distance", 0.80);
    declare_parameter("segment_bypass.smoothing_enabled", true);
    declare_parameter("segment_bypass.smoothing_collision_check", true);
    declare_parameter("segment_bypass.astar_allow_unknown", false);
    declare_parameter("segment_bypass.astar_lethal_cost", 50);
    declare_parameter("segment_bypass.astar_cost_weight", 0.10);
    declare_parameter("segment_bypass.astar_grid_downsample_factor", 1);
    declare_parameter("segment_bypass.hybrid_wheelbase", 0.143);
    declare_parameter("segment_bypass.hybrid_max_steering_angle", 0.628318);
    declare_parameter("segment_bypass.hybrid_yaw_bins", 36);
    declare_parameter("segment_bypass.hybrid_steering_samples", 7);
    declare_parameter("segment_bypass.hybrid_step_distance", 0.12);
    declare_parameter("segment_bypass.hybrid_goal_tolerance", 0.1);
    declare_parameter("segment_bypass.hybrid_yaw_tolerance", 0.70);
    declare_parameter("segment_bypass.hybrid_max_iterations", 20000);
    declare_parameter("segment_bypass.hybrid_steering_cost_weight", 0.10);
    declare_parameter("segment_bypass.hybrid_goal_yaw_weight", 0.05);
    declare_parameter("segment_bypass.hybrid_max_path_length_ratio", 5.0);
    declare_parameter("segment_bypass.hybrid_search_lateral_margin", 0.8);
    declare_parameter("segment_bypass.sample_interval", 0.05);
    declare_parameter("segment_bypass.route_sample_interval", 0.05);

    int lethal_cost = options_.astar_lethal_cost;
    get_parameter("enabled", options_.enabled);
    get_parameter("replan_frequency", options_.replan_frequency);
    get_parameter("segment_bypass.scan_distance", options_.scan_distance);
    get_parameter("segment_bypass.pre_margin", options_.pre_margin);
    get_parameter("segment_bypass.post_margin", options_.post_margin);
    get_parameter("segment_bypass.pre_point_margin", options_.pre_point_margin);
    get_parameter("segment_bypass.post_point_margin", options_.post_point_margin);
    get_parameter("segment_bypass.min_blocked_length", options_.min_blocked_length);
    get_parameter("segment_bypass.min_replace_length", options_.min_replace_length);
    get_parameter("segment_bypass.prune_search_distance", options_.prune_search_distance);
    get_parameter(
      "segment_bypass.start_projection_max_distance", options_.start_projection_max_distance);
    get_parameter("segment_bypass.smoothing_enabled", options_.smoothing_enabled);
    get_parameter("segment_bypass.smoothing_collision_check", options_.smoothing_collision_check);
    get_parameter("segment_bypass.astar_allow_unknown", options_.astar_allow_unknown);
    get_parameter("segment_bypass.astar_lethal_cost", lethal_cost);
    get_parameter("segment_bypass.astar_cost_weight", options_.astar_cost_weight);
    get_parameter(
      "segment_bypass.astar_grid_downsample_factor", options_.astar_grid_downsample_factor);
    get_parameter("segment_bypass.hybrid_wheelbase", options_.hybrid_wheelbase);
    get_parameter("segment_bypass.hybrid_max_steering_angle", options_.hybrid_max_steering_angle);
    get_parameter("segment_bypass.hybrid_yaw_bins", options_.hybrid_yaw_bins);
    get_parameter("segment_bypass.hybrid_steering_samples", options_.hybrid_steering_samples);
    get_parameter("segment_bypass.hybrid_step_distance", options_.hybrid_step_distance);
    get_parameter("segment_bypass.hybrid_goal_tolerance", options_.hybrid_goal_tolerance);
    get_parameter("segment_bypass.hybrid_yaw_tolerance", options_.hybrid_yaw_tolerance);
    get_parameter("segment_bypass.hybrid_max_iterations", options_.hybrid_max_iterations);
    get_parameter(
      "segment_bypass.hybrid_steering_cost_weight", options_.hybrid_steering_cost_weight);
    get_parameter("segment_bypass.hybrid_goal_yaw_weight", options_.hybrid_goal_yaw_weight);
    get_parameter(
      "segment_bypass.hybrid_max_path_length_ratio", options_.hybrid_max_path_length_ratio);
    get_parameter(
      "segment_bypass.hybrid_search_lateral_margin", options_.hybrid_search_lateral_margin);
    get_parameter("segment_bypass.sample_interval", options_.sample_interval);
    get_parameter("segment_bypass.route_sample_interval", options_.route_sample_interval);

    options_.astar_lethal_cost =
      static_cast<unsigned char>(std::clamp(lethal_cost, 0, 255));
    options_.replan_frequency = std::max(options_.replan_frequency, 0.1);
  }

  void onGlobalPath(const nav_msgs::msg::Path::SharedPtr path)
  {
    active_goal_id_ = latest_goal_id_;
    base_route_ = segment_bypass_planner_->resampleRouteOnce(*path);
    active_route_ = base_route_;
    publishStatus("global path received");
  }

  void updateCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    costmap_ = occupancyGridToCostmap(msg);
    latest_costmap_stamp_ = msg->header.stamp;
  }

  void update()
  {
    if (active_route_.poses.empty()) {
      return;
    }

    if (!options_.enabled) {
      publishTrackingPath(active_route_);
      return;
    }

    if (!costmap_) {
      publishTrackingPath(active_route_);
      publishStatus("costmap is not available");
      return;
    }

    geometry_msgs::msg::PoseStamped robot_pose;
    if (!lookupRobotPose(robot_pose)) {
      publishTrackingPath(active_route_);
      publishStatus("robot pose is not available");
      return;
    }

    local_avoidance::SegmentBypassResult result;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      result = segment_bypass_planner_->updateRoute(
        robot_pose, active_route_, base_route_, *costmap_);
    }

    if (result.success && !result.active_route.poses.empty()) {
      active_route_ = result.active_route;
    }

    publishTrackingPath(active_route_, robot_pose);
    publishBypassDebug(result);
    publishStatus(result.message.empty() ? "segment bypass updated" : result.message);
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

  void publishBypassDebug(const local_avoidance::SegmentBypassResult & result)
  {
    blocked_segment_pub_->publish(result.blocked_segment);
    bypass_path_pub_->publish(result.bypass_path);
    smoothed_bypass_pub_->publish(result.smoothed_bypass);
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
    auto tracking_path = segment_bypass_planner_->pruneRouteFromRobot(robot_pose, route);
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

  void publishStatus(const std::string & status)
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", status.c_str());
  }

  local_avoidance::SegmentBypassOptions options_;
  std::unique_ptr<local_avoidance::SegmentBypassPlanner> segment_bypass_planner_;
  nav_msgs::msg::Path base_route_;
  nav_msgs::msg::Path active_route_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  rclcpp::Time latest_costmap_stamp_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_goal_id_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_cancel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr tracking_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr blocked_segment_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr bypass_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr smoothed_bypass_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_footprint"};
  double transform_tolerance_{0.20};
  uint64_t latest_goal_id_{0};
  uint64_t active_goal_id_{0};
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<origincar_nav_standalone::LocalAvoidanceNode>());
  rclcpp::shutdown();
  return 0;
}
