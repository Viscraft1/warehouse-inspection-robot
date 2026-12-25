#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "origincar_sim_bypass/heading_control.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace origincar_sim_bypass
{
using RPP = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

// Physical tracking only: no simulated localization or simulation bypass assumptions.
class LabRPP : public RPP
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent.lock();
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    if (!node_ || !domain || std::string(domain) != "0" ||
      node_->get_parameter("use_sim_time").as_bool())
    {throw std::runtime_error("LabRPP requires physical domain 0 and wall time");}
    RPP::configure(parent, name, tf, costmap);
    local_ = costmap;
    if (!std::isfinite(desired_linear_vel_) || desired_linear_vel_ <= 0. ||
      desired_linear_vel_ > .24 || allow_reversing_)
    {throw std::runtime_error("LabRPP requires forward-only speed in (0, 0.24] m/s");}
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    bool keep = false;
    if (!path.poses.empty() && !global_plan_.poses.empty() &&
      path.header.frame_id == global_plan_.header.frame_id)
    {
      const auto & old_goal = global_plan_.poses.back().pose;
      const auto & new_goal = path.poses.back().pose;
      keep = preserveAlignment(aligning_, std::hypot(old_goal.position.x-new_goal.position.x,
        old_goal.position.y-new_goal.position.y), yaw(old_goal.orientation)-yaw(new_goal.orientation));
    }
    aligning_ = keep;
    RPP::setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    if (global_plan_.poses.empty()) {throw nav2_core::PlannerException("Empty laboratory path");}
    auto end = global_plan_.poses.back();
    end.header.stamp = pose.header.stamp;
    geometry_msgs::msg::PoseStamped goal;
    if (!transformPose(pose.header.frame_id, end, goal))
    {throw nav2_core::PlannerException("Cannot transform laboratory path endpoint");}
    geometry_msgs::msg::Pose tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    const double radius = checker && checker->getTolerances(tolerance, velocity_tolerance) ?
      tolerance.position.x : .20;
    const double distance = std::hypot(goal.pose.position.x-pose.pose.position.x,
      goal.pose.position.y-pose.pose.position.y);
    use_rotate_to_heading_ = pathRotationEnabled(true, distance, radius);
    auto command = RPP::computeVelocityCommands(pose, velocity, checker);
    const double error = std::atan2(std::sin(yaw(goal.pose.orientation)-yaw(pose.pose.orientation)),
      std::cos(yaw(goal.pose.orientation)-yaw(pose.pose.orientation)));
    if (aligning_ && distance > radius && std::abs(error) < .04) {aligning_ = false;}
    aligning_ = goalAlignment(aligning_, true, distance, .9*radius);
    const auto now = node_->now();
    if (aligning_) {
      command.twist.linear.x = 0.;
      command.twist.angular.z = headingRate(error, velocity.angular.z,
        updated_ ? (now-last_).seconds() : .10, 1.5, .4, .6);
    }
    command.twist.linear.x = std::clamp(command.twist.linear.x, 0., .24);
    command.twist.angular.z = std::clamp(command.twist.angular.z, -.4, .4);
    if (!std::isfinite(command.twist.linear.x) || !std::isfinite(command.twist.angular.z))
    {throw nav2_core::PlannerException("Nonfinite laboratory velocity command");}
    // Heading alignment and output limits change RPP's checked arc; recheck the final command.
    auto * grid = local_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const bool collision = isCollisionImminent(pose, command.twist.linear.x,
      command.twist.angular.z, lookahead_dist_);
    if (collision)
    {command.twist = geometry_msgs::msg::Twist();}
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
      "LabRPP mode=%s dist=%.3f yaw_error=%.3f measured_v=%.3f measured_w=%.3f cmd_v=%.3f cmd_w=%.3f collision=%d",
      aligning_ ? "align" : (std::abs(command.twist.linear.x) < .001 ? "turn/stop" : "track"),
      distance, error, velocity.linear.x, velocity.angular.z,
      command.twist.linear.x, command.twist.angular.z, collision);
    last_ = now;
    updated_ = true;
    return command;
  }

private:
  static double yaw(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> local_;
  bool aligning_{false}, updated_{false};
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
};
}
PLUGINLIB_EXPORT_CLASS(origincar_sim_bypass::LabRPP, nav2_core::Controller)
