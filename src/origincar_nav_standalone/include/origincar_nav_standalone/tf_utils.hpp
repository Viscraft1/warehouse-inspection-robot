#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace origincar_nav_standalone {

class TfHelper {
public:
    TfHelper(rclcpp::Node * node, const std::string & global_frame,
             const std::string & robot_frame, double transform_tolerance = 0.2)
        : global_frame_(global_frame), robot_frame_(robot_frame),
          transform_tolerance_(transform_tolerance) {
        buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    }

    // 查机器人当前位姿(map -> base_footprint), stamp=0 取最新
    // 复刻原 transformPose 的 stamp=0 语义
    bool lookupRobotPose(geometry_msgs::msg::PoseStamped & pose) {
        try {
            auto tf = buffer_->lookupTransform(
                global_frame_, robot_frame_, tf2::TimePointZero,
                tf2::durationFromSec(transform_tolerance_));
            pose.header.stamp = tf.header.stamp;
            pose.header.frame_id = global_frame_;
            pose.pose.position.x = tf.transform.translation.x;
            pose.pose.position.y = tf.transform.translation.y;
            pose.pose.position.z = 0.0;
            pose.pose.orientation = tf.transform.rotation;
            return true;
        } catch (const tf2::TransformException &) {
            return false;
        }
    }

    // 通用 pose 变换(复刻原 transformPose, stamp=0)
    bool transformPose(const geometry_msgs::msg::PoseStamped & in,
                      const std::string & target_frame,
                      geometry_msgs::msg::PoseStamped & out) {
        if (in.header.frame_id == target_frame) { out = in; return true; }
        try {
            auto tmp = in;
            tmp.header.stamp.sec = 0;
            tmp.header.stamp.nanosec = 0;
            out = buffer_->transform(tmp, target_frame,
                                      tf2::durationFromSec(transform_tolerance_));
            return true;
        } catch (const tf2::TransformException &) {
            return false;
        }
    }

    std::shared_ptr<tf2_ros::Buffer> getBuffer() { return buffer_; }

private:
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    std::string global_frame_;
    std::string robot_frame_;
    double transform_tolerance_;
};

}  // namespace origincar_nav_standalone
