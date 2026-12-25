#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "origincar_nav_standalone/costmap_converter.hpp"
#include "origincar_nav_standalone/costmap_route_global_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace origincar_nav_standalone {

class CostmapGlobalPlannerNode : public rclcpp::Node {
public:
  CostmapGlobalPlannerNode()
  : Node("costmap_global_planner_node")
  {
    declare_parameter("global_frame", "map");
    declare_parameter("robot_base_frame", "base_footprint");
    declare_parameter("transform_tolerance", 0.20);
    get_parameter("global_frame", global_frame_);
    get_parameter("robot_base_frame", robot_base_frame_);
    get_parameter("transform_tolerance", transform_tolerance_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    planner_ = std::make_unique<CostmapRouteGlobalPlanner>();
    planner_->configure(this, "global_planner", tf_buffer_, nullptr);

    request_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/global_path_request", 1,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr req) {onRequest(req);});

    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 1,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {updateCostmap(msg);});

    auto path_qos = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/global_path", path_qos);
  }

private:
  void onRequest(const geometry_msgs::msg::PoseStamped::SharedPtr req)
  {
    geometry_msgs::msg::PoseStamped start;
    if (!lookupRobotPose(start)) {
      RCLCPP_WARN(get_logger(), "Cannot create costmap global path: TF %s -> %s unavailable",
        global_frame_.c_str(), robot_base_frame_.c_str());
      publishEmptyPath();
      return;
    }

    if (costmap_) {
      planner_->setCostmap(costmap_.get());
    }

    auto goal = *req;
    if (goal.header.frame_id.empty()) {
      goal.header.frame_id = global_frame_;
    }

    nav_msgs::msg::Path path = planner_->createPlan(start, goal);
    path_pub_->publish(path);
  }

  void updateCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    costmap_ = occupancyGridToCostmap(msg);
    planner_->setCostmap(costmap_.get());
  }

  void publishEmptyPath()
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = now();
    path_pub_->publish(path);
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

  std::unique_ptr<CostmapRouteGlobalPlanner> planner_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr request_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_footprint"};
  double transform_tolerance_{0.20};
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<origincar_nav_standalone::CostmapGlobalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
