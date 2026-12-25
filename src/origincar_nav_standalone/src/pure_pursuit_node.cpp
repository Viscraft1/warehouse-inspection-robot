#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "origincar_nav_standalone/origincar_ackermann_pure_pursuit_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace origincar_nav_standalone {

class PurePursuitNode : public rclcpp::Node {
public:
  PurePursuitNode()
  : Node("pure_pursuit_node")
  {
    declare_parameter("global_frame", "map");
    declare_parameter("robot_base_frame", "base_footprint");
    declare_parameter("transform_tolerance", 0.20);
    get_parameter("global_frame", global_frame_);
    get_parameter("robot_base_frame", robot_base_frame_);
    get_parameter("transform_tolerance", transform_tolerance_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    controller_ = std::make_unique<OrigincarAckermannPurePursuitController>();
    controller_->configure(this, "pure_pursuit", tf_buffer_);

    tracking_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/tracking_path", 1,
      [this](const nav_msgs::msg::Path::SharedPtr path) {
        if (path->poses.empty()) {
          stopTracking();
          return;
        }
        if (goal_latched_) {
          return;
        }
        controller_->setPlan(*path);
        has_plan_ = true;
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 1,
      [this](const nav_msgs::msg::Odometry::SharedPtr odom) {
        current_velocity_ = odom->twist.twist.linear.x;
      });

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
    goal_reached_pub_ = create_publisher<std_msgs::msg::Bool>("/goal_reached", 1);

    auto goal_id_qos = rclcpp::QoS(1).reliable().transient_local();
    nav_goal_id_sub_ = create_subscription<std_msgs::msg::UInt64>(
      "/nav_goal_id", goal_id_qos,
      [this](const std_msgs::msg::UInt64::SharedPtr msg) {
        if (msg->data == active_goal_id_) {
          return;
        }
        active_goal_id_ = msg->data;
        goal_latched_ = false;
        stopTracking();
      });

    nav_cancel_sub_ = create_subscription<std_msgs::msg::UInt64>(
      "/nav_cancel", 1,
      [this](const std_msgs::msg::UInt64::SharedPtr msg) {
        if (msg->data != active_goal_id_) {
          RCLCPP_DEBUG(
            get_logger(), "Ignoring nav_cancel for stale goal id %llu, active id is %llu",
            static_cast<unsigned long long>(msg->data),
            static_cast<unsigned long long>(active_goal_id_));
          return;
        }
        goal_latched_ = true;
        stopTracking();
      });

    timer_ = create_wall_timer(50ms, [this]() {control();});
  }

private:
  void control()
  {
    if (goal_latched_) {
      publishGoalReached();
      return;
    }

    if (!has_plan_) {
      return;
    }

    geometry_msgs::msg::PoseStamped robot_pose;
    if (!lookupRobotPose(robot_pose)) {
      return;
    }

    geometry_msgs::msg::Twist velocity;
    velocity.linear.x = current_velocity_;

    try {
      auto cmd = controller_->computeVelocityCommands(robot_pose, velocity);
      cmd_vel_pub_->publish(cmd.twist);
      if (controller_->isGoalReached()) {
        stopTracking();
        goal_latched_ = true;
        publishGoalReached();
      }
    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", ex.what());
    }
  }

  void stopTracking()
  {
    has_plan_ = false;
    current_velocity_ = 0.0;
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
  }

  void publishGoalReached()
  {
    std_msgs::msg::Bool msg;
    msg.data = true;
    goal_reached_pub_->publish(msg);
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

  std::unique_ptr<OrigincarAckermannPurePursuitController> controller_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr tracking_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_goal_id_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr nav_cancel_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_reached_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_footprint"};
  double transform_tolerance_{0.20};
  double current_velocity_{0.0};
  uint64_t active_goal_id_{0};
  bool has_plan_{false};
  bool goal_latched_{false};
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<origincar_nav_standalone::PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}
