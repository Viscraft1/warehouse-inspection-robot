#pragma once

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "origincar_nav_standalone/costmap_types.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace origincar_nav_standalone {

inline std::optional<Point2D> laserOriginToMap(
    const sensor_msgs::msg::LaserScan::SharedPtr scan,
    tf2_ros::Buffer & tf_buffer,
    const std::string & map_frame = "map",
    double transform_tolerance = 0.2)
{
    if (!scan) return std::nullopt;

    try {
        const auto tf_map_laser = tf_buffer.lookupTransform(
            map_frame, scan->header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(transform_tolerance));
        return Point2D{
            tf_map_laser.transform.translation.x,
            tf_map_laser.transform.translation.y};
    } catch (const tf2::TransformException &) {
        return std::nullopt;
    }
}

// 雷达点转到map坐标系
// 不做距离过滤、不做降采样, /scan 所有点直接处理
// 定位直接从TF取最新(TimePointZero), 不订阅定位话题
inline std::vector<Point2D> scanToMap(
    const sensor_msgs::msg::LaserScan::SharedPtr scan,
    tf2_ros::Buffer & tf_buffer,
    const std::string & map_frame = "map",
    double transform_tolerance = 0.2)
{
    std::vector<Point2D> points;
    if (!scan) return points;
    points.reserve(scan->ranges.size());

    // TF: map -> laser_link (取最新, TimePointZero)
    geometry_msgs::msg::TransformStamped tf_map_laser;
    try {
        tf_map_laser = tf_buffer.lookupTransform(
            map_frame, scan->header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(transform_tolerance));
    } catch (const tf2::TransformException &) {
        return points;  // TF不可用, 返回空
    }

    const double tx = tf_map_laser.transform.translation.x;
    const double ty = tf_map_laser.transform.translation.y;
    const double yaw = tf2::getYaw(tf_map_laser.transform.rotation);
    const double cos_yaw = std::cos(yaw);
    const double sin_yaw = std::sin(yaw);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
        double r = scan->ranges[i];
        if (!std::isfinite(r)) continue;  // 只过滤inf/NaN, 不做距离过滤
        double angle = scan->angle_min + i * scan->angle_increment;
        // laser系坐标 (x前, y左)
        double lx = r * std::cos(angle);
        double ly = r * std::sin(angle);
        // map系坐标
        double mx = tx + lx * cos_yaw - ly * sin_yaw;
        double my = ty + lx * sin_yaw + ly * cos_yaw;
        points.push_back({mx, my});
    }
    return points;
}

}  // namespace origincar_nav_standalone
