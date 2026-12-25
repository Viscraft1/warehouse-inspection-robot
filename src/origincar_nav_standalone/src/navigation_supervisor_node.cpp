#include <chrono>
#include <functional>
#include <memory>
#include <mutex>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int64.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;

namespace origincar_nav_standalone {

class NavigationSupervisor : public rclcpp::Node {
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  NavigationSupervisor()
  : Node("navigation_supervisor_node")
  {
    declare_parameter("global_frame", "map");
    declare_parameter("goal_timeout", 0.0);
    declare_parameter("goal_reached_grace_period", 0.30);
    get_parameter("global_frame", global_frame_);
    get_parameter("goal_timeout", goal_timeout_);
    get_parameter("goal_reached_grace_period", goal_reached_grace_period_);

    action_server_ = rclcpp_action::create_server<NavigateToPose>(
      this,
      "navigate_to_pose",
      std::bind(&NavigationSupervisor::handleGoal, this, _1, _2),
      std::bind(&NavigationSupervisor::handleCancel, this, _1),
      std::bind(&NavigationSupervisor::handleAccepted, this, _1));

    path_request_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("/global_path_request", 1);
    auto goal_id_qos = rclcpp::QoS(1).reliable().transient_local();
    goal_id_pub_ = create_publisher<std_msgs::msg::UInt64>("/nav_goal_id", goal_id_qos);
    cancel_pub_ = create_publisher<std_msgs::msg::UInt64>("/nav_cancel", 1);

    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 1,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        handleGoalPose(*msg);
      });

    goal_reached_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/goal_reached", 1,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg->data) {
          return;
        }
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (active_goal_handle_ && active_goal_handle_->is_active()) {
          if ((now() - active_goal_start_time_).seconds() < goal_reached_grace_period_) {
            RCLCPP_DEBUG(get_logger(), "Ignored stale /goal_reached during new goal grace period");
            return;
          }
          auto result = std::make_shared<NavigateToPose::Result>();
          const uint64_t completed_goal_id = active_goal_id_;
          finishGoal("succeed", [this, result]() {active_goal_handle_->succeed(result);});
          active_goal_handle_.reset();
          publishNavigationCancel(completed_goal_id);
          RCLCPP_INFO(get_logger(), "NavigateToPose succeeded by /goal_reached");
        }
      });

    timer_ = create_wall_timer(50ms, [this]() {checkState();});
  }

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToPose::Goal>)
  {
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleNav> goal_handle)
  {
    uint64_t canceled_goal_id = 0;
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (active_goal_handle_ && active_goal_handle_ == goal_handle && goal_handle->is_active()) {
      canceled_goal_id = active_goal_id_;
      finishGoal("cancel", [goal_handle]() {
          goal_handle->canceled(std::make_shared<NavigateToPose::Result>());
        });
      active_goal_handle_.reset();
      RCLCPP_INFO(get_logger(), "NavigateToPose canceled");
    }
    if (canceled_goal_id != 0) {
      publishNavigationCancel(canceled_goal_id);
    }
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleNav> goal_handle)
  {
    uint64_t preempted_goal_id = 0;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (active_goal_handle_ && active_goal_handle_->is_active()) {
        preempted_goal_id = active_goal_id_;
        finishGoal("abort", [this]() {
            active_goal_handle_->abort(std::make_shared<NavigateToPose::Result>());
          });
        RCLCPP_INFO(get_logger(), "Previous NavigateToPose aborted by newer goal");
      }
      ++active_goal_id_;
      active_goal_handle_ = goal_handle;
      active_goal_start_time_ = now();
    }

    if (preempted_goal_id != 0) {
      publishNavigationCancel(preempted_goal_id);
    }
    publishGoalId(active_goal_id_);
    const auto request = publishPathRequest(goal_handle->get_goal()->pose);
    RCLCPP_INFO(
      get_logger(), "Forwarded NavigateToPose goal to /global_path_request with z=%.3f",
      request.pose.position.z);
  }

  void handleGoalPose(const geometry_msgs::msg::PoseStamped & goal)
  {
    uint64_t preempted_goal_id = 0;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (active_goal_handle_ && active_goal_handle_->is_active()) {
        preempted_goal_id = active_goal_id_;
        finishGoal("abort", [this]() {
            active_goal_handle_->abort(std::make_shared<NavigateToPose::Result>());
          });
        active_goal_handle_.reset();
        RCLCPP_INFO(get_logger(), "Active NavigateToPose aborted by RViz /goal_pose");
      }
      ++active_goal_id_;
    }

    if (preempted_goal_id != 0) {
      publishNavigationCancel(preempted_goal_id);
    }
    publishGoalId(active_goal_id_);
    const auto request = publishPathRequest(goal);
    RCLCPP_INFO(
      get_logger(), "Forwarded RViz /goal_pose to /global_path_request with z=%.3f",
      request.pose.position.z);
  }

  geometry_msgs::msg::PoseStamped publishPathRequest(
    const geometry_msgs::msg::PoseStamped & goal)
  {
    geometry_msgs::msg::PoseStamped request = goal;
    request.header.stamp = now();
    if (request.header.frame_id.empty()) {
      request.header.frame_id = global_frame_;
    }
    path_request_pub_->publish(request);
    return request;
  }

  void checkState()
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (!active_goal_handle_ || !active_goal_handle_->is_active()) {
      return;
    }

    if (goal_timeout_ > 0.0 && (now() - active_goal_start_time_).seconds() > goal_timeout_) {
      auto result = std::make_shared<NavigateToPose::Result>();
      const uint64_t timed_out_goal_id = active_goal_id_;
      finishGoal("abort", [this, result]() {active_goal_handle_->abort(result);});
      active_goal_handle_.reset();
      publishNavigationCancel(timed_out_goal_id);
      RCLCPP_WARN(get_logger(), "NavigateToPose aborted by timeout");
    }
  }

  void publishGoalId(uint64_t goal_id)
  {
    std_msgs::msg::UInt64 msg;
    msg.data = goal_id;
    goal_id_pub_->publish(msg);
  }

  void publishNavigationCancel(uint64_t goal_id)
  {
    std_msgs::msg::UInt64 cancel_msg;
    cancel_msg.data = goal_id;
    cancel_pub_->publish(cancel_msg);
  }

  void finishGoal(const char * event_name, const std::function<void()> & transition)
  {
    try {
      transition();
    } catch (const rclcpp::exceptions::RCLError & ex) {
      RCLCPP_WARN(
        get_logger(), "Ignored invalid NavigateToPose %s transition: %s",
        event_name, ex.what());
    }
  }

  rclcpp_action::Server<NavigateToPose>::SharedPtr action_server_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr path_request_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr goal_id_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr cancel_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_reached_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<GoalHandleNav> active_goal_handle_;
  rclcpp::Time active_goal_start_time_;
  std::mutex goal_mutex_;
  uint64_t active_goal_id_{0};
  std::string global_frame_{"map"};
  double goal_timeout_{0.0};
  double goal_reached_grace_period_{0.30};
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<origincar_nav_standalone::NavigationSupervisor>());
  rclcpp::shutdown();
  return 0;
}
