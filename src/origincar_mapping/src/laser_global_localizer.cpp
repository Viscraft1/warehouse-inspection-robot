#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace origincar_mapping
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double DegToRad(const double degrees)
{
  return degrees * kPi / 180.0;
}

double NormalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

int RoundStepCells(const double step_m, const double resolution)
{
  return std::max(1, static_cast<int>(std::round(step_m / std::max(resolution, 1.0e-6))));
}

}  // namespace

struct ScanPoint
{
  double x;
  double y;
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Candidate
{
  Pose2D pose;
  double score{-std::numeric_limits<double>::infinity()};
};

class LaserGlobalLocalizer : public rclcpp::Node
{
public:
  LaserGlobalLocalizer()
  : Node("laser_localizer"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    global_frame_id_ = declare_parameter<std::string>("global_frame_id", "map");
    odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_footprint");
    laser_frame_id_ = declare_parameter<std::string>("laser_frame_id", "laser_link");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/laser_pose");

    scan_step_ = std::max<int>(1, declare_parameter<int>("scan_step", 10));
    coarse_xy_step_ = declare_parameter<double>("coarse_xy_step", 0.18);
    fine_xy_step_ = declare_parameter<double>("fine_xy_step", 0.06);
    coarse_yaw_step_ = DegToRad(declare_parameter<double>("coarse_yaw_step_deg", 5.0));
    fine_yaw_step_ = DegToRad(declare_parameter<double>("fine_yaw_step_deg", 1.0));
    max_range_ = declare_parameter<double>("max_range", 8.0);
    min_score_ = declare_parameter<double>("min_score", 0.0);
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.2);
    occupied_threshold_ = declare_parameter<int>("occupied_threshold", 50);
    free_threshold_ = declare_parameter<int>("free_threshold", 20);
    score_sigma_ = declare_parameter<double>("score_sigma", 0.08);
    min_scan_points_ = std::max<int>(3, declare_parameter<int>("min_scan_points", 20));
    debug_publish_ = declare_parameter<bool>("debug_publish", false);
    tf_publish_frequency_ = declare_parameter<double>("tf_publish_frequency", 20.0);
    localization_update_frequency_ = declare_parameter<double>("localization_update_frequency", 10.0);
    use_imu_yaw_prior_ = declare_parameter<bool>("use_imu_yaw_prior", true);
    imu_yaw_search_window_ = DegToRad(declare_parameter<double>("imu_yaw_search_window_deg", 30.0));
    imu_timeout_ = declare_parameter<double>("imu_timeout", 1.0);
    use_local_tracking_ = declare_parameter<bool>("use_local_tracking", true);
    local_xy_window_ = declare_parameter<double>("local_xy_window", 0.30);
    local_yaw_window_ = DegToRad(declare_parameter<double>("local_yaw_window_deg", 10.0));
    local_xy_step_ = declare_parameter<double>("local_xy_step", 0.03);
    local_yaw_step_ = DegToRad(declare_parameter<double>("local_yaw_step_deg", 0.5));
    local_tracking_min_score_ = declare_parameter<double>("local_tracking_min_score", min_score_);
    local_tracking_failure_limit_ =
      std::max<int>(1, declare_parameter<int>("local_tracking_failure_limit", 3));

    coarse_xy_step_ = std::max(coarse_xy_step_, resolution_ > 0.0 ? resolution_ : 1.0e-3);
    fine_xy_step_ = std::max(fine_xy_step_, 1.0e-3);
    local_xy_window_ = std::max(local_xy_window_, fine_xy_step_);
    local_yaw_window_ = std::max(local_yaw_window_, fine_yaw_step_);
    local_xy_step_ = std::max(local_xy_step_, 1.0e-3);
    local_yaw_step_ = std::max(local_yaw_step_, DegToRad(0.1));
    local_tracking_min_score_ = std::max(local_tracking_min_score_, min_score_);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic_, 10);
    if (debug_publish_) {
      score_pub_ = create_publisher<std_msgs::msg::Float32>("laser_localizer/score", 10);
    }

    rclcpp::QoS map_qos(1);
    map_qos.transient_local().reliable();
    scan_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tf_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    map_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions map_options;
    map_options.callback_group = map_callback_group_;
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, map_qos, std::bind(&LaserGlobalLocalizer::OnMap, this, std::placeholders::_1),
      map_options);

    rclcpp::SubscriptionOptions scan_options;
    scan_options.callback_group = scan_callback_group_;
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LaserGlobalLocalizer::OnScan, this, std::placeholders::_1),
      scan_options);

    rclcpp::SubscriptionOptions imu_options;
    imu_options.callback_group = imu_callback_group_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LaserGlobalLocalizer::OnImu, this, std::placeholders::_1),
      imu_options);

    const double tf_period = 1.0 / std::max(tf_publish_frequency_, 1.0);
    tf_timer_ = create_wall_timer(
      std::chrono::duration<double>(tf_period),
      std::bind(&LaserGlobalLocalizer::PublishStoredTransform, this),
      tf_callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "laser_localizer waiting for map '%s', scan '%s', imu '%s'",
      map_topic_.c_str(), scan_topic_.c_str(), imu_topic_.c_str());
  }

private:
  void OnMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0) {
      RCLCPP_WARN(get_logger(), "Ignoring invalid map");
      return;
    }

    map_ = *msg;
    width_ = static_cast<int>(map_.info.width);
    height_ = static_cast<int>(map_.info.height);
    resolution_ = map_.info.resolution;
    origin_x_ = map_.info.origin.position.x;
    origin_y_ = map_.info.origin.position.y;
    origin_yaw_ = tf2::getYaw(map_.info.origin.orientation);

    BuildDistanceField();
    BuildFreeCells();
    map_ready_ = true;
    have_last_pose_ = false;
    consecutive_tracking_failures_ = 0;

    RCLCPP_INFO(
      get_logger(), "Loaded map %dx%d at %.3f m/cell with %zu free search cells",
      width_, height_, resolution_, free_cells_.size());
  }

  void BuildDistanceField()
  {
    const int cell_count = width_ * height_;
    distance_cells_.assign(cell_count, std::numeric_limits<double>::infinity());
    distance_scores_.assign(cell_count, 0.0);

    using QueueEntry = std::pair<double, int>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;

    for (int idx = 0; idx < cell_count; ++idx) {
      if (IsObstacleOrUnknown(map_.data[idx])) {
        distance_cells_[idx] = 0.0;
        queue.emplace(0.0, idx);
      }
    }

    const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double cost[8] = {1.0, 1.0, 1.0, 1.0, std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)};

    while (!queue.empty()) {
      const auto [distance, idx] = queue.top();
      queue.pop();
      if (distance > distance_cells_[idx]) {
        continue;
      }

      const int x = idx % width_;
      const int y = idx / width_;
      for (int i = 0; i < 8; ++i) {
        const int nx = x + dx[i];
        const int ny = y + dy[i];
        if (!InBounds(nx, ny)) {
          continue;
        }
        const int next = ToIndex(nx, ny);
        const double next_distance = distance + cost[i];
        if (next_distance < distance_cells_[next]) {
          distance_cells_[next] = next_distance;
          queue.emplace(next_distance, next);
        }
      }
    }

    const double sigma = std::max(score_sigma_, resolution_);
    const double two_sigma_sq = 2.0 * sigma * sigma;
    for (int idx = 0; idx < cell_count; ++idx) {
      const double distance_m = distance_cells_[idx] * resolution_;
      distance_scores_[idx] = std::exp(-(distance_m * distance_m) / two_sigma_sq);
    }
  }

  void BuildFreeCells()
  {
    free_cells_.clear();
    free_cells_.reserve(static_cast<size_t>(width_ * height_));
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (IsFree(map_.data[ToIndex(x, y)])) {
          free_cells_.emplace_back(x, y);
        }
      }
    }
  }

  void OnScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!map_ready_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for /map before localizing");
      return;
    }
    if (!ShouldRunLocalization()) {
      return;
    }

    const auto scan_points = BuildScanPoints(*msg);
    if (static_cast<int>(scan_points.size()) < min_scan_points_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Only %zu valid scan points, localization skipped",
        scan_points.size());
      return;
    }

    Candidate best;
    bool used_global_search = true;
    if (use_local_tracking_ && have_last_pose_) {
      const Candidate local = SearchLocal(scan_points, last_pose_);
      if (local.score >= local_tracking_min_score_) {
        best = local;
        used_global_search = false;
      } else {
        ++consecutive_tracking_failures_;
        if (consecutive_tracking_failures_ >= local_tracking_failure_limit_) {
          have_last_pose_ = false;
        }
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Local laser tracking score %.3f below %.3f; falling back to global search",
          local.score, local_tracking_min_score_);
      }
    }

    if (used_global_search) {
      best = SearchGlobal(scan_points);
    }

    PublishDebugScore(best.score);
    if (best.score < min_score_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Laser localization score %.3f below min_score %.3f; keeping previous transform",
        best.score, min_score_);
      return;
    }

    if (UpdatePoseAndTf(best.pose, best.score, msg->header.stamp)) {
      last_pose_ = best.pose;
      last_score_ = best.score;
      have_last_pose_ = true;
      consecutive_tracking_failures_ = 0;
    }
  }

  void OnImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    latest_imu_yaw_ = NormalizeAngle(tf2::getYaw(msg->orientation));
    last_imu_time_ = msg->header.stamp;
    have_imu_yaw_ = true;
  }

  std::vector<ScanPoint> BuildScanPoints(const sensor_msgs::msg::LaserScan & scan)
  {
    geometry_msgs::msg::TransformStamped base_from_laser;
    const std::string source_frame = scan.header.frame_id.empty() ? laser_frame_id_ : scan.header.frame_id;
    try {
      base_from_laser = tf_buffer_.lookupTransform(base_frame_id_, source_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Cannot transform %s to %s: %s",
        source_frame.c_str(), base_frame_id_.c_str(), ex.what());
      return {};
    }

    const double laser_x = base_from_laser.transform.translation.x;
    const double laser_y = base_from_laser.transform.translation.y;
    const double laser_yaw = tf2::getYaw(base_from_laser.transform.rotation);
    const double laser_cos = std::cos(laser_yaw);
    const double laser_sin = std::sin(laser_yaw);

    std::vector<ScanPoint> points;
    points.reserve(scan.ranges.size() / static_cast<size_t>(scan_step_) + 1);

    const double usable_max_range = std::min<double>(max_range_, scan.range_max);
    for (size_t i = 0; i < scan.ranges.size(); i += static_cast<size_t>(scan_step_)) {
      double range = scan.ranges[i];
      if (std::isinf(range) && range > 0.0) {
        range = usable_max_range;
      }
      if (std::isnan(range) || range < scan.range_min || range > usable_max_range) {
        continue;
      }

      const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double lx = range * std::cos(angle);
      const double ly = range * std::sin(angle);
      points.push_back({laser_x + laser_cos * lx - laser_sin * ly, laser_y + laser_sin * lx + laser_cos * ly});
    }
    return points;
  }

  Candidate SearchGlobal(const std::vector<ScanPoint> & scan_points) const
  {
    const Candidate coarse = SearchCoarse(scan_points);
    if (!std::isfinite(coarse.score)) {
      return coarse;
    }
    return SearchFine(scan_points, coarse.pose);
  }

  Candidate SearchCoarse(const std::vector<ScanPoint> & scan_points) const
  {
    Candidate best;
    const int xy_stride = RoundStepCells(coarse_xy_step_, resolution_);
    const auto yaw_values = BuildCoarseYawSamples();

    for (const auto & cell : free_cells_) {
      if ((cell.first % xy_stride) != 0 || (cell.second % xy_stride) != 0) {
        continue;
      }
      const auto [world_x, world_y] = CellCenterToWorld(cell.first, cell.second);
      for (const double yaw : yaw_values) {
        const double score = ScorePose(scan_points, world_x, world_y, yaw);
        if (score > best.score) {
          best = {{world_x, world_y, yaw}, score};
        }
      }
    }
    return best;
  }

  std::vector<double> BuildCoarseYawSamples() const
  {
    std::vector<double> yaw_values;
    double prior_yaw = 0.0;
    if (GetFreshImuYaw(prior_yaw)) {
      const int radius_steps = std::max(1, static_cast<int>(std::ceil(imu_yaw_search_window_ / std::max(coarse_yaw_step_, 1.0e-6))));
      yaw_values.reserve(static_cast<size_t>(2 * radius_steps + 1));
      for (int i = -radius_steps; i <= radius_steps; ++i) {
        yaw_values.push_back(NormalizeAngle(prior_yaw + static_cast<double>(i) * coarse_yaw_step_));
      }
      return yaw_values;
    }

    const int yaw_steps = std::max(1, static_cast<int>(std::ceil(2.0 * kPi / std::max(coarse_yaw_step_, 1.0e-6))));
    yaw_values.reserve(static_cast<size_t>(yaw_steps));
    for (int yaw_idx = 0; yaw_idx < yaw_steps; ++yaw_idx) {
      yaw_values.push_back(NormalizeAngle(-kPi + static_cast<double>(yaw_idx) * coarse_yaw_step_));
    }
    return yaw_values;
  }

  Candidate SearchFine(const std::vector<ScanPoint> & scan_points, const Pose2D & center) const
  {
    const int xy_radius = std::max(1, static_cast<int>(std::ceil(coarse_xy_step_ / std::max(fine_xy_step_, 1.0e-6))));
    const int yaw_radius = std::max(1, static_cast<int>(std::ceil(coarse_yaw_step_ / std::max(fine_yaw_step_, 1.0e-6))));
    return SearchAround(scan_points, center, xy_radius, fine_xy_step_, yaw_radius, fine_yaw_step_);
  }

  Candidate SearchLocal(const std::vector<ScanPoint> & scan_points, const Pose2D & center) const
  {
    const int xy_radius = std::max(
      1, static_cast<int>(std::ceil(local_xy_window_ / std::max(local_xy_step_, 1.0e-6))));
    const int yaw_radius = std::max(
      1, static_cast<int>(std::ceil(local_yaw_window_ / std::max(local_yaw_step_, 1.0e-6))));
    return SearchAround(scan_points, center, xy_radius, local_xy_step_, yaw_radius, local_yaw_step_);
  }

  Candidate SearchAround(
    const std::vector<ScanPoint> & scan_points,
    const Pose2D & center,
    const int xy_radius,
    const double xy_step,
    const int yaw_radius,
    const double yaw_step) const
  {
    Candidate best{{center.x, center.y, center.yaw}, ScorePose(scan_points, center.x, center.y, center.yaw)};
    for (int ix = -xy_radius; ix <= xy_radius; ++ix) {
      const double x = center.x + static_cast<double>(ix) * xy_step;
      for (int iy = -xy_radius; iy <= xy_radius; ++iy) {
        const double y = center.y + static_cast<double>(iy) * xy_step;
        int cell_x = 0;
        int cell_y = 0;
        if (!WorldToCell(x, y, cell_x, cell_y) || !IsFree(map_.data[ToIndex(cell_x, cell_y)])) {
          continue;
        }
        for (int iyaw = -yaw_radius; iyaw <= yaw_radius; ++iyaw) {
          const double yaw = NormalizeAngle(center.yaw + static_cast<double>(iyaw) * yaw_step);
          const double score = ScorePose(scan_points, x, y, yaw);
          if (score > best.score) {
            best = {{x, y, yaw}, score};
          }
        }
      }
    }
    return best;
  }

  double ScorePose(const std::vector<ScanPoint> & scan_points, const double x, const double y, const double yaw) const
  {
    const double yaw_cos = std::cos(yaw);
    const double yaw_sin = std::sin(yaw);
    double score = 0.0;
    for (const auto & point : scan_points) {
      const double wx = x + yaw_cos * point.x - yaw_sin * point.y;
      const double wy = y + yaw_sin * point.x + yaw_cos * point.y;

      int cell_x = 0;
      int cell_y = 0;
      if (!WorldToCell(wx, wy, cell_x, cell_y)) {
        continue;
      }

      score += distance_scores_[ToIndex(cell_x, cell_y)];
    }

    return scan_points.empty() ? 0.0 : score / static_cast<double>(scan_points.size());
  }

  bool UpdatePoseAndTf(const Pose2D & map_pose, const double score, const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped odom_from_base_msg;
    try {
      odom_from_base_msg = tf_buffer_.lookupTransform(odom_frame_id_, base_frame_id_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Cannot transform %s to %s: %s",
        base_frame_id_.c_str(), odom_frame_id_.c_str(), ex.what());
      return false;
    }

    tf2::Transform map_from_base;
    tf2::Quaternion map_q;
    map_q.setRPY(0.0, 0.0, map_pose.yaw);
    map_from_base.setOrigin(tf2::Vector3(map_pose.x, map_pose.y, 0.0));
    map_from_base.setRotation(map_q);

    tf2::Transform odom_from_base;
    tf2::fromMsg(odom_from_base_msg.transform, odom_from_base);
    const tf2::Transform map_from_odom = map_from_base * odom_from_base.inverse();
    {
      std::lock_guard<std::mutex> lock(transform_mutex_);
      latest_map_from_odom_ = map_from_odom;
      have_transform_ = true;
    }
    PublishStoredTransform();

    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = stamp;
    pose_msg.header.frame_id = global_frame_id_;
    pose_msg.pose.pose.position.x = map_pose.x;
    pose_msg.pose.pose.position.y = map_pose.y;
    pose_msg.pose.pose.position.z = 0.0;
    pose_msg.pose.pose.orientation = tf2::toMsg(map_q);

    const double confidence = std::clamp(score, 0.0, 1.0);
    const double xy_variance = std::max(0.0025, (1.0 - confidence) * 0.25);
    const double yaw_variance = std::max(0.01, (1.0 - confidence) * 0.50);
    pose_msg.pose.covariance[0] = xy_variance;
    pose_msg.pose.covariance[7] = xy_variance;
    pose_msg.pose.covariance[35] = yaw_variance;
    pose_pub_->publish(pose_msg);

    RCLCPP_DEBUG(
      get_logger(), "laser pose x=%.3f y=%.3f yaw=%.3f score=%.3f",
      map_pose.x, map_pose.y, map_pose.yaw, score);
    return true;
  }

  void PublishStoredTransform()
  {
    tf2::Transform map_from_odom;
    {
      std::lock_guard<std::mutex> lock(transform_mutex_);
      if (!have_transform_) {
        return;
      }
      map_from_odom = latest_map_from_odom_;
    }

    geometry_msgs::msg::TransformStamped transform_msg;
    transform_msg.header.stamp = now();
    transform_msg.header.frame_id = global_frame_id_;
    transform_msg.child_frame_id = odom_frame_id_;
    transform_msg.transform = tf2::toMsg(map_from_odom);
    tf_broadcaster_->sendTransform(transform_msg);
  }

  void PublishDebugScore(const double score)
  {
    if (!score_pub_) {
      return;
    }
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(score);
    score_pub_->publish(msg);
  }

  bool WorldToCell(const double wx, const double wy, int & cell_x, int & cell_y) const
  {
    const double dx = wx - origin_x_;
    const double dy = wy - origin_y_;
    const double c = std::cos(origin_yaw_);
    const double s = std::sin(origin_yaw_);
    const double mx = (c * dx + s * dy) / resolution_;
    const double my = (-s * dx + c * dy) / resolution_;
    cell_x = static_cast<int>(std::floor(mx));
    cell_y = static_cast<int>(std::floor(my));
    return InBounds(cell_x, cell_y);
  }

  std::pair<double, double> CellCenterToWorld(const int cell_x, const int cell_y) const
  {
    const double mx = (static_cast<double>(cell_x) + 0.5) * resolution_;
    const double my = (static_cast<double>(cell_y) + 0.5) * resolution_;
    const double c = std::cos(origin_yaw_);
    const double s = std::sin(origin_yaw_);
    return {origin_x_ + c * mx - s * my, origin_y_ + s * mx + c * my};
  }

  bool InBounds(const int x, const int y) const
  {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
  }

  int ToIndex(const int x, const int y) const
  {
    return y * width_ + x;
  }

  bool IsObstacleOrUnknown(const int8_t value) const
  {
    return value < 0 || value >= occupied_threshold_;
  }

  bool IsFree(const int8_t value) const
  {
    return value >= 0 && value <= free_threshold_;
  }

  bool ShouldRunLocalization()
  {
    const auto current_time = now();
    const double period = 1.0 / std::max(localization_update_frequency_, 0.1);
    if (last_localization_time_.nanoseconds() != 0 &&
      (current_time - last_localization_time_).seconds() < period)
    {
      return false;
    }
    last_localization_time_ = current_time;
    return true;
  }

  bool GetFreshImuYaw(double & yaw) const
  {
    if (!use_imu_yaw_prior_) {
      return false;
    }
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (!have_imu_yaw_) {
      return false;
    }
    if (last_imu_time_.nanoseconds() != 0 && (now() - last_imu_time_).seconds() > imu_timeout_) {
      return false;
    }
    yaw = latest_imu_yaw_;
    return true;
  }

  std::string map_topic_;
  std::string scan_topic_;
  std::string imu_topic_;
  std::string global_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string laser_frame_id_;
  std::string pose_topic_;

  int scan_step_{10};
  double coarse_xy_step_{0.18};
  double fine_xy_step_{0.06};
  double coarse_yaw_step_{DegToRad(5.0)};
  double fine_yaw_step_{DegToRad(1.0)};
  double max_range_{8.0};
  double min_score_{0.0};
  double transform_tolerance_{0.2};
  int occupied_threshold_{50};
  int free_threshold_{20};
  double score_sigma_{0.08};
  int min_scan_points_{20};
  bool debug_publish_{false};
  double tf_publish_frequency_{20.0};
  double localization_update_frequency_{10.0};
  bool use_imu_yaw_prior_{true};
  double imu_yaw_search_window_{DegToRad(30.0)};
  double imu_timeout_{1.0};
  bool use_local_tracking_{true};
  double local_xy_window_{0.30};
  double local_yaw_window_{DegToRad(10.0)};
  double local_xy_step_{0.03};
  double local_yaw_step_{DegToRad(0.5)};
  double local_tracking_min_score_{0.0};
  int local_tracking_failure_limit_{3};
  rclcpp::Time last_localization_time_{0, 0, RCL_ROS_TIME};

  bool map_ready_{false};
  nav_msgs::msg::OccupancyGrid map_;
  int width_{0};
  int height_{0};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double origin_yaw_{0.0};
  std::vector<double> distance_cells_;
  std::vector<double> distance_scores_;
  std::vector<std::pair<int, int>> free_cells_;
  Pose2D last_pose_;
  double last_score_{0.0};
  bool have_last_pose_{false};
  int consecutive_tracking_failures_{0};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr score_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  rclcpp::CallbackGroup::SharedPtr map_callback_group_;
  rclcpp::CallbackGroup::SharedPtr imu_callback_group_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex transform_mutex_;
  tf2::Transform latest_map_from_odom_;
  bool have_transform_{false};
  mutable std::mutex imu_mutex_;
  double latest_imu_yaw_{0.0};
  rclcpp::Time last_imu_time_{0, 0, RCL_ROS_TIME};
  bool have_imu_yaw_{false};
};

}  // namespace origincar_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<origincar_mapping::LaserGlobalLocalizer>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
