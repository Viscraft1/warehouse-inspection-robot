#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "origincar_navigation/local_avoidance/segment_bypass_planner.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"
#include "origincar_sim_bypass/heading_control.hpp"

namespace origincar_sim_bypass
{
using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
using origincar_navigation::local_avoidance::SegmentBypassOptions;
using origincar_navigation::local_avoidance::SegmentBypassPlanner;

class BypassRPP : public Base
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    owner_ = parent.lock();
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    if (!owner_ || !domain || std::string(domain) != "84" ||
      !owner_->get_parameter("use_sim_time").as_bool())
    {
      throw std::runtime_error("Simulation bypass controller requires domain 84 and simulation time");
    }
    Base::configure(parent, name, tf, costmap);
    controller_name_ = name;
    if (!owner_->has_parameter(name + ".align_goal_heading")) {
      owner_->declare_parameter(name + ".align_goal_heading", false);
    }
    normal_speed_ = owner_->get_parameter(name + ".desired_linear_vel").as_double();
    normal_lookahead_ = owner_->get_parameter(name + ".lookahead_dist").as_double();
    normal_scaled_ = owner_->get_parameter(name + ".use_velocity_scaled_lookahead_dist").as_bool();
    local_ = costmap;
    SegmentBypassOptions options;
    options.scan_distance = 2.5;
    options.pre_margin = .30;
    options.post_margin = .60;
    options.prune_search_distance = 2.;
    // Include about 5 cm of the inflation falloff for tracking and raster error.
    options.astar_lethal_cost = 220;
    options.hybrid_search_lateral_margin = 1.2;
    options.hybrid_max_path_length_ratio = 5.;
    options.hybrid_wheelbase = .315;
    options.hybrid_max_steering_angle = 1.;
    options.hybrid_max_iterations = 20000;
    options_ = options;
    planner_ = std::make_unique<SegmentBypassPlanner>(options_);
    path_pub_ = owner_->create_publisher<nav_msgs::msg::Path>(name + "/bypass_tracking_path", 1);
    status_pub_ = owner_->create_publisher<std_msgs::msg::String>(name + "/bypass_status", 10);
  }

  void activate() override
  {
    Base::activate(); path_pub_->on_activate(); status_pub_->on_activate();
  }
  void deactivate() override
  {
    path_pub_->on_deactivate(); status_pub_->on_deactivate(); Base::deactivate();
  }
  void cleanup() override
  {
    path_pub_.reset(); status_pub_.reset(); planner_.reset(); Base::cleanup();
  }
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    avoidanceMode(false);
    active_ = path;
    sent_ = path;
    blocked_ = false;
    updated_ = false;
    check_initial_margin_ = true;
    leaving_margin_ = false;
    final_alignment_ = false;
    Base::setPlan(path);
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    if (active_.header.frame_id != local_->getGlobalFrameID() ||
      pose.header.frame_id != active_.header.frame_id)
    {
      throw std::runtime_error("Bypass path, robot pose and local costmap must share the map frame");
    }
    const auto now = owner_->now();
    if (!updated_ || (now - last_update_).seconds() >= .20) {
      auto * grid = local_->getCostmap();
      origincar_navigation::local_avoidance::SegmentBypassResult result;
      {
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
        unsigned int mx, my;
        const bool inside = grid->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my);
        const auto cost = inside ? grid->getCost(mx, my) : 255;
        if (check_initial_margin_) {
          leaving_margin_ = cost >= 220 && cost < 253;
          initial_position_ = pose.pose.position;
          check_initial_margin_ = false;
        }
        if (cost < 220 || std::hypot(pose.pose.position.x-initial_position_.x,
            pose.pose.position.y-initial_position_.y) > .50) {leaving_margin_ = false;}
        // A new segment may start inside the extra margin; retain the body collision boundary.
        options_.astar_lethal_cost = leaving_margin_ ? 253 : 220;
        planner_->setOptions(options_);
        result = planner_->updateRoute(pose, active_, *grid);
      }
      blocked_ = result.blocked_segment_found && !result.route_changed;
      if (result.success && !result.active_route.poses.empty()) {active_ = result.active_route;}
      if (result.route_changed && !result.bypass_path.poses.empty()) {
        rejoin_ = result.bypass_path.poses.back().pose.position;
        avoidanceMode(true);
      }
      std_msgs::msg::String status;
      status.data = result.message;
      status_pub_->publish(status);
      if (blocked_) {
        RCLCPP_WARN_THROTTLE(owner_->get_logger(), *owner_->get_clock(), 2000,
          "Digua bypass stopped: %s", status.data.c_str());
      }
      if (result.route_changed) {RCLCPP_INFO(owner_->get_logger(), "Digua bypass: %s", status.data.c_str());}
      last_update_ = now;
      updated_ = true;
    }
    if (blocked_) {
      geometry_msgs::msg::TwistStamped stop;
      stop.header.stamp = now;
      stop.header.frame_id = local_->getBaseFrameID();
      return stop;
    }
    if (avoiding_ && std::hypot(pose.pose.position.x-rejoin_.x, pose.pose.position.y-rejoin_.y) < .30) {
      avoidanceMode(false);
    }
    // Do not reset RPP's pruning/history every control tick when the provider path is unchanged.
    if (active_.poses != sent_.poses) {
      Base::setPlan(active_);
      sent_ = active_;
      path_pub_->publish(active_);
    }
    geometry_msgs::msg::Pose tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    const double radius = checker && checker->getTolerances(tolerance, velocity_tolerance) ?
      tolerance.position.x : .10;
    const auto & goal = active_.poses.back().pose;
    const double distance = std::hypot(goal.position.x-pose.pose.position.x,
      goal.position.y-pose.pose.position.y);
    // Raster path endpoints differ from action goals; do not freeze XY approach to align endpoint yaw.
    use_rotate_to_heading_ = pathRotationEnabled(
      owner_->get_parameter(controller_name_ + ".use_rotate_to_heading").as_bool(), distance, radius);
    auto command = Base::computeVelocityCommands(pose, velocity, checker);
    bool command_adjusted = false;
    {
      const auto yaw = [](const auto & q) {
          return std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
        };
      const double target = yaw(goal.orientation);
      const double heading_error = std::atan2(std::sin(target-yaw(pose.pose.orientation)),
        std::cos(target-yaw(pose.pose.orientation)));
      if (final_alignment_ && distance > radius && std::abs(heading_error) < .04) {
        final_alignment_ = false;
      }
      final_alignment_ = goalAlignment(final_alignment_,
        owner_->get_parameter(controller_name_ + ".align_goal_heading").as_bool(), distance, .9*radius);
      const double dt = control_updated_ ? (now-last_control_).seconds() : .033;
      if (final_alignment_) {
        command.twist.linear.x = 0.;
        command.twist.angular.z = headingRate(target-yaw(pose.pose.orientation), velocity.angular.z, dt);
        command_adjusted = true;
      }
    }
    // RPP checked its original command; heading overrides need their own projection.
    if (command_adjusted && use_collision_detection_) {
      auto * grid = local_->getCostmap();
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
      if (isCollisionImminent(pose, command.twist.linear.x, command.twist.angular.z, lookahead_dist_)) {
        command.twist = geometry_msgs::msg::Twist();
        RCLCPP_WARN_THROTTLE(owner_->get_logger(), *owner_->get_clock(), 2000,
          "Adjusted heading command stopped: collision ahead");
      }
    }
    last_control_ = now;
    control_updated_ = true;
    return command;
  }

private:
  void avoidanceMode(bool enabled)
  {
    if (enabled == avoiding_) {return;}
    const auto result = owner_->set_parameters_atomically({
      rclcpp::Parameter(controller_name_ + ".desired_linear_vel", enabled ? .35 : normal_speed_),
      rclcpp::Parameter(controller_name_ + ".lookahead_dist", enabled ? .30 : normal_lookahead_),
      rclcpp::Parameter(controller_name_ + ".use_velocity_scaled_lookahead_dist", enabled ? false : normal_scaled_)});
    if (!result.successful) {throw std::runtime_error("Failed to set safe bypass tracking parameters");}
    avoiding_ = enabled;
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr owner_;
  std::string controller_name_;
  double normal_speed_{.24}, normal_lookahead_{.50};
  bool avoiding_{false};
  bool normal_scaled_{false};
  geometry_msgs::msg::Point rejoin_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> local_;
  std::unique_ptr<SegmentBypassPlanner> planner_;
  SegmentBypassOptions options_;
  bool check_initial_margin_{true}, leaving_margin_{false};
  geometry_msgs::msg::Point initial_position_;
  nav_msgs::msg::Path active_, sent_;
  bool blocked_{false}, updated_{false};
  bool control_updated_{false};
  bool final_alignment_{false};
  rclcpp::Time last_control_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_{0, 0, RCL_ROS_TIME};
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub_;
};
}  // namespace origincar_sim_bypass
PLUGINLIB_EXPORT_CLASS(origincar_sim_bypass::BypassRPP, nav2_core::Controller)
