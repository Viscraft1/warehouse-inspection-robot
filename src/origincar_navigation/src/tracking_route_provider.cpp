#include "origincar_navigation/tracking_route_provider.hpp"

#include <algorithm>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "nav2_util/node_utils.hpp"
#include "origincar_navigation/local_avoidance/segment_bypass_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace origincar_navigation
{
namespace
{

using local_avoidance::SegmentBypassOptions;
using local_avoidance::SegmentBypassPlanner;
using local_avoidance::SegmentBypassResult;

template<typename MessageT>
void activatePublisher(const typename rclcpp_lifecycle::LifecyclePublisher<MessageT>::SharedPtr & pub)
{
  if (pub) {
    pub->on_activate();
  }
}

template<typename MessageT>
void deactivatePublisher(const typename rclcpp_lifecycle::LifecyclePublisher<MessageT>::SharedPtr & pub)
{
  if (pub) {
    pub->on_deactivate();
  }
}

class TrackingRouteProviderBase : public TrackingRouteProvider
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & param_namespace,
    const std::string & topic_prefix,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros,
    double transform_tolerance) override
  {
    node_ = node;
    param_namespace_ = param_namespace;
    topic_prefix_ = topic_prefix;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    transform_tolerance_ = transform_tolerance;

    base_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(topic_prefix_ + "/base_path", 1);
    tracking_path_pub_ =
      node_->create_publisher<nav_msgs::msg::Path>(topic_prefix_ + "/tracking_path", 1);
    blocked_segment_pub_ =
      node_->create_publisher<nav_msgs::msg::Path>(topic_prefix_ + "/blocked_segment", 1);
    bypass_path_pub_ =
      node_->create_publisher<nav_msgs::msg::Path>(topic_prefix_ + "/bypass_path", 1);
    smoothed_bypass_pub_ =
      node_->create_publisher<nav_msgs::msg::Path>(topic_prefix_ + "/smoothed_bypass", 1);
    status_pub_ =
      node_->create_publisher<std_msgs::msg::String>(topic_prefix_ + "/bypass_status", 1);
  }

  void cleanup() override
  {
    base_path_pub_.reset();
    tracking_path_pub_.reset();
    blocked_segment_pub_.reset();
    bypass_path_pub_.reset();
    smoothed_bypass_pub_.reset();
    status_pub_.reset();
  }

  void activate() override
  {
    activatePublisher<nav_msgs::msg::Path>(base_path_pub_);
    activatePublisher<nav_msgs::msg::Path>(tracking_path_pub_);
    activatePublisher<nav_msgs::msg::Path>(blocked_segment_pub_);
    activatePublisher<nav_msgs::msg::Path>(bypass_path_pub_);
    activatePublisher<nav_msgs::msg::Path>(smoothed_bypass_pub_);
    activatePublisher<std_msgs::msg::String>(status_pub_);
  }

  void deactivate() override
  {
    deactivatePublisher<nav_msgs::msg::Path>(base_path_pub_);
    deactivatePublisher<nav_msgs::msg::Path>(tracking_path_pub_);
    deactivatePublisher<nav_msgs::msg::Path>(blocked_segment_pub_);
    deactivatePublisher<nav_msgs::msg::Path>(bypass_path_pub_);
    deactivatePublisher<nav_msgs::msg::Path>(smoothed_bypass_pub_);
    deactivatePublisher<std_msgs::msg::String>(status_pub_);
  }

protected:
  std::string scopedParam(const std::string & param_name) const
  {
    return param_namespace_ + "." + param_name;
  }

  bool transformPose(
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
      pose.header.stamp.sec = 0;
      pose.header.stamp.nanosec = 0;
      out_pose = tf_->transform(
        pose, target_frame, tf2::durationFromSec(transform_tolerance_));
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Failed to transform tracking route pose from %s to %s: %s",
        in_pose.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  void publishPath(
    const rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr & pub,
    const nav_msgs::msg::Path & path) const
  {
    if (!pub || !pub->is_activated()) {
      return;
    }
    auto msg = path;
    msg.header.stamp = node_->now();
    pub->publish(msg);
  }

  void publishStatus(const std::string & status) const
  {
    if (!status_pub_ || !status_pub_->is_activated()) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string param_namespace_;
  std::string topic_prefix_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  double transform_tolerance_{0.20};

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr base_path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr tracking_path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr blocked_segment_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr bypass_path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr smoothed_bypass_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub_;
};

class FixedTrackingRouteProvider : public TrackingRouteProviderBase
{
public:
  void resetBasePlan(const nav_msgs::msg::Path & path) override
  {
    base_path_ = path;
    publishPath(base_path_pub_, base_path_);
    publishPath(tracking_path_pub_, base_path_);
    publishStatus("fixed tracking route reset");
  }

  nav_msgs::msg::Path getTrackingPath(
    const geometry_msgs::msg::PoseStamped & /*robot_pose*/) override
  {
    publishPath(tracking_path_pub_, base_path_);
    return base_path_;
  }

private:
  nav_msgs::msg::Path base_path_;
};

class SegmentBypassTrackingRouteProvider : public TrackingRouteProviderBase
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & param_namespace,
    const std::string & topic_prefix,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros,
    double transform_tolerance) override
  {
    TrackingRouteProviderBase::configure(
      node, param_namespace, topic_prefix, tf, costmap_ros, transform_tolerance);
    loadOptions();
    segment_bypass_planner_ = std::make_unique<SegmentBypassPlanner>(options_);
  }

  void resetBasePlan(const nav_msgs::msg::Path & path) override
  {
    base_path_map_ = path;
    active_route_map_ = path;
    has_last_update_time_ = false;
    last_result_ = SegmentBypassResult();
    publishPath(base_path_pub_, base_path_map_);
    publishPath(tracking_path_pub_, active_route_map_);
    publishStatus("segment bypass route reset");
  }

  nav_msgs::msg::Path getTrackingPath(
    const geometry_msgs::msg::PoseStamped & robot_pose) override
  {
    if (active_route_map_.poses.empty()) {
      active_route_map_ = base_path_map_;
    }
    if (active_route_map_.poses.empty()) {
      return active_route_map_;
    }

    maybeUpdateRoute(robot_pose);
    publishPath(tracking_path_pub_, active_route_map_);
    return active_route_map_;
  }

private:
  void loadOptions()
  {
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("enabled"), rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("replan_frequency"), rclcpp::ParameterValue(3.0));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.scan_distance"), rclcpp::ParameterValue(2.0));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.pre_margin"), rclcpp::ParameterValue(0.30));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.post_margin"), rclcpp::ParameterValue(0.50));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.pre_point_margin"), rclcpp::ParameterValue(3));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.post_point_margin"), rclcpp::ParameterValue(5));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.min_blocked_length"), rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.min_replace_length"), rclcpp::ParameterValue(0.40));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.prune_search_distance"), rclcpp::ParameterValue(1.0));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.smoothing_enabled"), rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.smoothing_collision_check"), rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.astar_allow_unknown"), rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.astar_lethal_cost"), rclcpp::ParameterValue(253));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.astar_cost_weight"), rclcpp::ParameterValue(0.02));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.astar_grid_downsample_factor"), rclcpp::ParameterValue(1));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_wheelbase"), rclcpp::ParameterValue(0.189));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_max_steering_angle"), rclcpp::ParameterValue(0.65));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_yaw_bins"), rclcpp::ParameterValue(72));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_steering_samples"), rclcpp::ParameterValue(5));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_step_distance"), rclcpp::ParameterValue(0.12));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_goal_tolerance"), rclcpp::ParameterValue(0.12));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_yaw_tolerance"), rclcpp::ParameterValue(0.70));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_max_iterations"), rclcpp::ParameterValue(20000));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_steering_cost_weight"),
      rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_goal_yaw_weight"),
      rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_max_path_length_ratio"),
      rclcpp::ParameterValue(3.0));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.hybrid_search_lateral_margin"),
      rclcpp::ParameterValue(0.80));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.sample_interval"), rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
      node_, scopedParam("segment_bypass.route_sample_interval"), rclcpp::ParameterValue(0.05));

    int lethal_cost = options_.astar_lethal_cost;
    node_->get_parameter(scopedParam("enabled"), options_.enabled);
    node_->get_parameter(scopedParam("replan_frequency"), options_.replan_frequency);
    node_->get_parameter(scopedParam("segment_bypass.scan_distance"), options_.scan_distance);
    node_->get_parameter(scopedParam("segment_bypass.pre_margin"), options_.pre_margin);
    node_->get_parameter(scopedParam("segment_bypass.post_margin"), options_.post_margin);
    node_->get_parameter(scopedParam("segment_bypass.pre_point_margin"), options_.pre_point_margin);
    node_->get_parameter(scopedParam("segment_bypass.post_point_margin"), options_.post_point_margin);
    node_->get_parameter(scopedParam("segment_bypass.min_blocked_length"), options_.min_blocked_length);
    node_->get_parameter(scopedParam("segment_bypass.min_replace_length"), options_.min_replace_length);
    node_->get_parameter(
      scopedParam("segment_bypass.prune_search_distance"), options_.prune_search_distance);
    node_->get_parameter(scopedParam("segment_bypass.smoothing_enabled"), options_.smoothing_enabled);
    node_->get_parameter(
      scopedParam("segment_bypass.smoothing_collision_check"), options_.smoothing_collision_check);
    node_->get_parameter(scopedParam("segment_bypass.astar_allow_unknown"), options_.astar_allow_unknown);
    node_->get_parameter(scopedParam("segment_bypass.astar_lethal_cost"), lethal_cost);
    node_->get_parameter(scopedParam("segment_bypass.astar_cost_weight"), options_.astar_cost_weight);
    node_->get_parameter(
      scopedParam("segment_bypass.astar_grid_downsample_factor"),
      options_.astar_grid_downsample_factor);
    node_->get_parameter(scopedParam("segment_bypass.hybrid_wheelbase"), options_.hybrid_wheelbase);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_max_steering_angle"),
      options_.hybrid_max_steering_angle);
    node_->get_parameter(scopedParam("segment_bypass.hybrid_yaw_bins"), options_.hybrid_yaw_bins);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_steering_samples"), options_.hybrid_steering_samples);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_step_distance"), options_.hybrid_step_distance);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_goal_tolerance"), options_.hybrid_goal_tolerance);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_yaw_tolerance"), options_.hybrid_yaw_tolerance);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_max_iterations"), options_.hybrid_max_iterations);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_steering_cost_weight"),
      options_.hybrid_steering_cost_weight);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_goal_yaw_weight"), options_.hybrid_goal_yaw_weight);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_max_path_length_ratio"),
      options_.hybrid_max_path_length_ratio);
    node_->get_parameter(
      scopedParam("segment_bypass.hybrid_search_lateral_margin"),
      options_.hybrid_search_lateral_margin);
    node_->get_parameter(scopedParam("segment_bypass.sample_interval"), options_.sample_interval);
    node_->get_parameter(
      scopedParam("segment_bypass.route_sample_interval"), options_.route_sample_interval);

    options_.astar_lethal_cost =
      static_cast<unsigned char>(std::clamp(lethal_cost, 0, 255));
    options_.replan_frequency = std::max(options_.replan_frequency, 0.1);
  }

  bool shouldUpdate() const
  {
    if (!has_last_update_time_) {
      return true;
    }
    const double elapsed = (node_->now() - last_update_time_).seconds();
    return elapsed >= 1.0 / options_.replan_frequency;
  }

  void maybeUpdateRoute(const geometry_msgs::msg::PoseStamped & robot_pose)
  {
    if (!shouldUpdate()) {
      return;
    }
    last_update_time_ = node_->now();
    has_last_update_time_ = true;

    const std::string route_frame = active_route_map_.header.frame_id;
    const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
    if (route_frame.empty()) {
      publishStatus("tracking route has empty frame");
      return;
    }
    if (route_frame != costmap_frame) {
      publishStatus(
        "tracking route frame " + route_frame + " does not match local costmap frame " +
        costmap_frame);
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Skipping segment bypass: tracking route frame %s != local costmap frame %s",
        route_frame.c_str(), costmap_frame.c_str());
      return;
    }

    geometry_msgs::msg::PoseStamped robot_pose_route_frame = robot_pose;
    if (robot_pose_route_frame.header.frame_id.empty()) {
      robot_pose_route_frame.header.frame_id = route_frame;
    }
    if (!transformPose(robot_pose_route_frame, route_frame, robot_pose_route_frame)) {
      publishStatus("failed to transform robot pose for segment bypass");
      return;
    }

    auto * costmap = costmap_ros_->getCostmap();
    if (costmap == nullptr) {
      publishStatus("local costmap is not available");
      return;
    }

    SegmentBypassResult result;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
      result = segment_bypass_planner_->updateRoute(
        robot_pose_route_frame, active_route_map_, *costmap);
    }

    last_result_ = result;
    if (result.success && !result.active_route.poses.empty()) {
      active_route_map_ = result.active_route;
    }

    publishBypassDebug(result);
    publishStatus(result.message.empty() ? "segment bypass updated" : result.message);
  }

  void publishBypassDebug(const SegmentBypassResult & result) const
  {
    publishPath(blocked_segment_pub_, result.blocked_segment);
    publishPath(bypass_path_pub_, result.bypass_path);
    publishPath(smoothed_bypass_pub_, result.smoothed_bypass);
  }

  SegmentBypassOptions options_;
  std::unique_ptr<SegmentBypassPlanner> segment_bypass_planner_;
  nav_msgs::msg::Path base_path_map_;
  nav_msgs::msg::Path active_route_map_;
  SegmentBypassResult last_result_;
  rclcpp::Time last_update_time_;
  bool has_last_update_time_{false};
};

}  // namespace

std::unique_ptr<TrackingRouteProvider> createTrackingRouteProvider(
  const std::string & plugin_name)
{
  if (plugin_name == "origincar_navigation/FixedTrackingRouteProvider" ||
    plugin_name == "FixedTrackingRouteProvider")
  {
    return std::make_unique<FixedTrackingRouteProvider>();
  }
  if (plugin_name == "origincar_navigation/SegmentBypassTrackingRouteProvider" ||
    plugin_name == "SegmentBypassTrackingRouteProvider")
  {
    return std::make_unique<SegmentBypassTrackingRouteProvider>();
  }

  throw std::runtime_error("Unknown tracking route provider plugin: " + plugin_name);
}

}  // namespace origincar_navigation
