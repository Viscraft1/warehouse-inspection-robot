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

struct SearchResult
{
  Candidate best;
  double second_score{-std::numeric_limits<double>::infinity()};
};

class LaserPredictiveLocalizer : public rclcpp::Node
{
public:
  LaserPredictiveLocalizer()
  : Node("laser_predictive_localizer"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    initial_pose_topic_ = declare_parameter<std::string>("initial_pose_topic", "/initialpose");
    global_frame_id_ = declare_parameter<std::string>("global_frame_id", "map");
    odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom_combined");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_footprint");
    laser_frame_id_ = declare_parameter<std::string>("laser_frame_id", "laser_link");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/laser_pose");
    score_topic_ = declare_parameter<std::string>(
      "score_topic", "/laser_predictive_localizer/score");

    scan_step_ = std::max<int>(1, declare_parameter<int>("scan_step", 10));
    max_range_ = declare_parameter<double>("max_range", 8.0);
    min_score_ = declare_parameter<double>("min_score", 0.35);
    occupied_threshold_ = declare_parameter<int>("occupied_threshold", 50);
    free_threshold_ = declare_parameter<int>("free_threshold", 20);
    score_sigma_ = declare_parameter<double>("score_sigma", 0.08);
    min_scan_points_ = std::max<int>(3, declare_parameter<int>("min_scan_points", 20));
    tf_publish_frequency_ = declare_parameter<double>("tf_publish_frequency", 20.0);
    localization_update_frequency_ = declare_parameter<double>("localization_update_frequency", 12.0);
    scan_queue_depth_ = std::max<int>(1, declare_parameter<int>("scan_queue_depth", 1));
    use_scan_midpoint_time_ = declare_parameter<bool>("use_scan_midpoint_time", true);
    tf_lookup_timeout_ = std::max(0.0, declare_parameter<double>("tf_lookup_timeout", 0.03));

    local_xy_window_ = declare_parameter<double>("local_xy_window", 0.45);
    local_yaw_window_ = DegToRad(declare_parameter<double>("local_yaw_window_deg", 35.0));
    local_xy_step_ = declare_parameter<double>("local_xy_step", 0.05);
    local_yaw_step_ = DegToRad(declare_parameter<double>("local_yaw_step_deg", 2.0));
    fine_xy_window_ = declare_parameter<double>("fine_xy_window", 0.10);
    fine_yaw_window_ = DegToRad(declare_parameter<double>("fine_yaw_window_deg", 6.0));
    fine_xy_step_ = declare_parameter<double>("fine_xy_step", 0.02);
    fine_yaw_step_ = DegToRad(declare_parameter<double>("fine_yaw_step_deg", 0.5));

    turning_delta_yaw_threshold_ =
      DegToRad(declare_parameter<double>("turning_delta_yaw_threshold_deg", 5.0));
    turning_yaw_rate_threshold_ = declare_parameter<double>("turning_yaw_rate_threshold", 0.35);
    turning_yaw_window_ = DegToRad(declare_parameter<double>("turning_yaw_window_deg", 60.0));

    recovery_xy_window_ = declare_parameter<double>("recovery_xy_window", 1.0);
    recovery_yaw_window_ = DegToRad(declare_parameter<double>("recovery_yaw_window_deg", 120.0));
    recovery_failure_limit_ = std::max<int>(1, declare_parameter<int>("recovery_failure_limit", 3));
    global_search_frequency_ = declare_parameter<double>("global_search_frequency", 1.0);
    global_coarse_xy_step_ = declare_parameter<double>("global_coarse_xy_step", 0.18);
    global_coarse_yaw_step_ =
      DegToRad(declare_parameter<double>("global_coarse_yaw_step_deg", 5.0));
    global_fine_xy_step_ = declare_parameter<double>("global_fine_xy_step", 0.03);
    global_fine_yaw_step_ = DegToRad(declare_parameter<double>("global_fine_yaw_step_deg", 0.5));
    initial_origin_guard_enabled_ =
      declare_parameter<bool>("initial_origin_guard_enabled", true);
    initial_origin_x_ = declare_parameter<double>("initial_origin_x", 0.0);
    initial_origin_y_ = declare_parameter<double>("initial_origin_y", 0.0);
    initial_origin_radius_ = declare_parameter<double>("initial_origin_radius", 0.6);
    initial_origin_yaw_ = DegToRad(declare_parameter<double>("initial_origin_yaw_deg", 0.0));
    initial_origin_yaw_window_ =
      DegToRad(declare_parameter<double>("initial_origin_yaw_window_deg", 180.0));

    ambiguity_score_gap_ = declare_parameter<double>("ambiguity_score_gap", 0.02);
    distinct_xy_distance_ = declare_parameter<double>("distinct_xy_distance", 0.35);
    distinct_yaw_distance_ = DegToRad(declare_parameter<double>("distinct_yaw_distance_deg", 30.0));

    local_xy_window_ = std::max(local_xy_window_, local_xy_step_);
    local_yaw_window_ = std::max(local_yaw_window_, local_yaw_step_);
    fine_xy_window_ = std::max(fine_xy_window_, fine_xy_step_);
    fine_yaw_window_ = std::max(fine_yaw_window_, fine_yaw_step_);
    recovery_xy_window_ = std::max(recovery_xy_window_, local_xy_window_);
    recovery_yaw_window_ = std::max(recovery_yaw_window_, local_yaw_window_);
    local_xy_step_ = std::max(local_xy_step_, 1.0e-3);
    fine_xy_step_ = std::max(fine_xy_step_, 1.0e-3);
    global_coarse_xy_step_ = std::max(global_coarse_xy_step_, 1.0e-3);
    global_fine_xy_step_ = std::max(global_fine_xy_step_, 1.0e-3);
    initial_origin_radius_ = std::max(initial_origin_radius_, global_fine_xy_step_);
    initial_origin_yaw_window_ = std::max(initial_origin_yaw_window_, global_fine_yaw_step_);
    local_yaw_step_ = std::max(local_yaw_step_, DegToRad(0.1));
    fine_yaw_step_ = std::max(fine_yaw_step_, DegToRad(0.1));
    global_coarse_yaw_step_ = std::max(global_coarse_yaw_step_, DegToRad(0.5));
    global_fine_yaw_step_ = std::max(global_fine_yaw_step_, DegToRad(0.1));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic_, 10);
    score_pub_ = create_publisher<std_msgs::msg::Float32>(score_topic_, 10);

    rclcpp::QoS map_qos(1);
    map_qos.transient_local().reliable();
    scan_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tf_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    map_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    initial_pose_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions map_options;
    map_options.callback_group = map_callback_group_;
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, map_qos, std::bind(&LaserPredictiveLocalizer::OnMap, this, std::placeholders::_1),
      map_options);

    rclcpp::SubscriptionOptions scan_options;
    scan_options.callback_group = scan_callback_group_;
    rclcpp::QoS scan_qos(static_cast<size_t>(scan_queue_depth_));
    scan_qos.best_effort().durability_volatile();
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, scan_qos,
      std::bind(&LaserPredictiveLocalizer::OnScan, this, std::placeholders::_1),
      scan_options);

    rclcpp::SubscriptionOptions initial_pose_options;
    initial_pose_options.callback_group = initial_pose_callback_group_;
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, 10,
      std::bind(&LaserPredictiveLocalizer::OnInitialPose, this, std::placeholders::_1),
      initial_pose_options);

    const double tf_period = 1.0 / std::max(tf_publish_frequency_, 1.0);
    tf_timer_ = create_wall_timer(
      std::chrono::duration<double>(tf_period),
      std::bind(&LaserPredictiveLocalizer::PublishStoredTransform, this),
      tf_callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "laser_predictive_localizer waiting for map '%s' and scan '%s'; scan QoS depth=%d, "
      "time-synced odom lookup=%s",
      map_topic_.c_str(), scan_topic_.c_str(), scan_queue_depth_,
      use_scan_midpoint_time_ ? "midpoint" : "header");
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
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      have_last_pose_ = false;
      have_accepted_pose_ = false;
      consecutive_failures_ = 0;
    }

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
    const double cost[8] = {
      1.0, 1.0, 1.0, 1.0,
      std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)};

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

  void OnInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (msg->header.frame_id != global_frame_id_ && !msg->header.frame_id.empty()) {
      RCLCPP_WARN(
        get_logger(), "Ignoring initial pose in frame '%s'; expected '%s'",
        msg->header.frame_id.c_str(), global_frame_id_.c_str());
      return;
    }

    tf2::Transform current_odom_from_base;
    if (!LookupLatestOdomFromBase(current_odom_from_base)) {
      return;
    }

    Pose2D pose;
    pose.x = msg->pose.pose.position.x;
    pose.y = msg->pose.pose.position.y;
    pose.yaw = NormalizeAngle(tf2::getYaw(msg->pose.pose.orientation));

    UpdatePoseAndTf(pose, 1.0, msg->header.stamp, current_odom_from_base);
    RCLCPP_INFO(
      get_logger(), "Seeded predictive localizer from /initialpose: x=%.3f y=%.3f yaw=%.3f",
      pose.x, pose.y, pose.yaw);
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

    const rclcpp::Time scan_reference_time = GetScanReferenceTime(*msg);

    const auto scan_points = BuildScanPoints(*msg);
    if (static_cast<int>(scan_points.size()) < min_scan_points_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Only %zu valid scan points, localization skipped",
        scan_points.size());
      return;
    }

    tf2::Transform current_odom_from_base;
    if (!LookupOdomFromBaseAt(scan_reference_time, current_odom_from_base)) {
      return;
    }

    SearchResult result;
    bool require_unambiguous = false;
    std::string mode = "local";

    if (HasLastPose()) {
      const Pose2D predicted = PredictPose(current_odom_from_base);
      const bool turning = IsTurning(current_odom_from_base, scan_reference_time);
      result = SearchPredictive(scan_points, predicted, turning);

      if (result.best.score < min_score_) {
        mode = "recovery";
        result = SearchRecovery(scan_points, predicted);
        require_unambiguous = true;
      }
    } else if (ShouldRunGlobalSearch()) {
      if (ShouldUseInitialOriginGuard()) {
        mode = "initial_origin";
        result = SearchInitialOrigin(scan_points);
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Initial localization is constrained near map origin: center=(%.3f, %.3f), radius=%.3f",
          initial_origin_x_, initial_origin_y_, initial_origin_radius_);
      } else {
        mode = "global";
        result = SearchGlobal(scan_points);
      }
      require_unambiguous = true;
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "No initial pose yet; waiting for /initialpose or next global search slot");
      return;
    }

    PublishScore(result.best.score);
    if (!std::isfinite(result.best.score) || result.best.score < min_score_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%s laser localization score %.3f below min_score %.3f; keeping previous transform",
        mode.c_str(), result.best.score, min_score_);
      RecordFailureAndMaybeDropTracking();
      return;
    }

    if (require_unambiguous && IsAmbiguous(result)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%s localization ambiguous: best %.3f second %.3f gap %.3f below %.3f",
        mode.c_str(), result.best.score, result.second_score,
        result.best.score - result.second_score, ambiguity_score_gap_);
      RecordFailureAndMaybeDropTracking();
      return;
    }

    UpdatePoseAndTf(result.best.pose, result.best.score, scan_reference_time, current_odom_from_base);
  }

  rclcpp::Time GetScanReferenceTime(const sensor_msgs::msg::LaserScan & scan) const
  {
    rclcpp::Time scan_time(scan.header.stamp, get_clock()->get_clock_type());
    if (scan_time.nanoseconds() == 0) {
      return now();
    }
    if (!use_scan_midpoint_time_) {
      return scan_time;
    }

    double midpoint_offset = 0.0;
    if (std::isfinite(scan.scan_time) && scan.scan_time > 0.0) {
      midpoint_offset = 0.5 * static_cast<double>(scan.scan_time);
    } else if (std::isfinite(scan.time_increment) && scan.time_increment > 0.0 &&
      scan.ranges.size() > 1)
    {
      midpoint_offset = 0.5 * static_cast<double>(scan.time_increment) *
        static_cast<double>(scan.ranges.size() - 1);
    }

    if (midpoint_offset <= 0.0) {
      return scan_time;
    }
    return scan_time + rclcpp::Duration::from_seconds(midpoint_offset);
  }

  bool LookupLatestOdomFromBase(tf2::Transform & odom_from_base)
  {
    geometry_msgs::msg::TransformStamped odom_from_base_msg;
    try {
      odom_from_base_msg = tf_buffer_.lookupTransform(
        odom_frame_id_, base_frame_id_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Cannot transform %s to %s: %s",
        base_frame_id_.c_str(), odom_frame_id_.c_str(), ex.what());
      return false;
    }

    tf2::fromMsg(odom_from_base_msg.transform, odom_from_base);
    return true;
  }

  bool LookupOdomFromBaseAt(
    const rclcpp::Time & stamp,
    tf2::Transform & odom_from_base)
  {
    geometry_msgs::msg::TransformStamped odom_from_base_msg;
    try {
      odom_from_base_msg = tf_buffer_.lookupTransform(
        odom_frame_id_, base_frame_id_, stamp,
        rclcpp::Duration::from_seconds(tf_lookup_timeout_));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Cannot transform %s to %s at scan time %.6f: %s",
        base_frame_id_.c_str(), odom_frame_id_.c_str(), stamp.seconds(), ex.what());
      return false;
    }

    tf2::fromMsg(odom_from_base_msg.transform, odom_from_base);
    return true;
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
      points.push_back(
        {laser_x + laser_cos * lx - laser_sin * ly,
         laser_y + laser_sin * lx + laser_cos * ly});
    }
    return points;
  }

  Pose2D PredictPose(const tf2::Transform & current_odom_from_base) const
  {
    tf2::Transform predicted_map_from_base;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      predicted_map_from_base =
        last_map_from_base_ * last_odom_from_base_.inverse() * current_odom_from_base;
    }
    return TransformToPose(predicted_map_from_base);
  }

  bool IsTurning(
    const tf2::Transform & current_odom_from_base,
    const rclcpp::Time & stamp) const
  {
    tf2::Transform last_odom_from_base;
    rclcpp::Time last_stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_last_pose_) {
        return false;
      }
      last_odom_from_base = last_odom_from_base_;
      last_stamp = last_success_stamp_;
    }

    const tf2::Transform delta = last_odom_from_base.inverse() * current_odom_from_base;
    const double delta_yaw = std::abs(NormalizeAngle(tf2::getYaw(delta.getRotation())));
    if (delta_yaw >= turning_delta_yaw_threshold_) {
      return true;
    }

    if (stamp.nanoseconds() == 0 || last_stamp.nanoseconds() == 0) {
      return false;
    }
    const double dt = (stamp - last_stamp).seconds();
    if (dt <= 1.0e-3) {
      return false;
    }
    return delta_yaw / dt >= turning_yaw_rate_threshold_;
  }

  SearchResult SearchPredictive(
    const std::vector<ScanPoint> & scan_points,
    const Pose2D & predicted,
    const bool turning) const
  {
    const double yaw_window = turning ? turning_yaw_window_ : local_yaw_window_;
    const SearchResult coarse = SearchAround(
      scan_points, predicted, local_xy_window_, local_xy_step_, yaw_window, local_yaw_step_);
    if (!std::isfinite(coarse.best.score)) {
      return coarse;
    }
    return SearchAround(
      scan_points, coarse.best.pose, fine_xy_window_, fine_xy_step_, fine_yaw_window_,
      fine_yaw_step_);
  }

  SearchResult SearchRecovery(
    const std::vector<ScanPoint> & scan_points,
    const Pose2D & predicted) const
  {
    const SearchResult coarse = SearchAround(
      scan_points, predicted, recovery_xy_window_, local_xy_step_, recovery_yaw_window_,
      local_yaw_step_);
    if (!std::isfinite(coarse.best.score)) {
      return coarse;
    }
    SearchResult fine = SearchAround(
      scan_points, coarse.best.pose, fine_xy_window_, fine_xy_step_, fine_yaw_window_,
      fine_yaw_step_);
    fine.second_score = std::max(fine.second_score, coarse.second_score);
    return fine;
  }

  SearchResult SearchGlobal(const std::vector<ScanPoint> & scan_points) const
  {
    const SearchResult coarse = SearchCoarseGlobal(scan_points);
    if (!std::isfinite(coarse.best.score)) {
      return coarse;
    }

    const double xy_window = std::max(global_coarse_xy_step_, global_fine_xy_step_);
    const double yaw_window = std::max(global_coarse_yaw_step_, global_fine_yaw_step_);
    SearchResult fine = SearchAround(
      scan_points, coarse.best.pose, xy_window, global_fine_xy_step_, yaw_window,
      global_fine_yaw_step_);
    fine.second_score = std::max(fine.second_score, coarse.second_score);
    return fine;
  }

  SearchResult SearchInitialOrigin(const std::vector<ScanPoint> & scan_points) const
  {
    const Pose2D origin_seed{
      initial_origin_x_,
      initial_origin_y_,
      NormalizeAngle(initial_origin_yaw_)};
    const SearchResult coarse = SearchAround(
      scan_points, origin_seed, initial_origin_radius_, global_coarse_xy_step_,
      initial_origin_yaw_window_, global_coarse_yaw_step_);
    if (!std::isfinite(coarse.best.score)) {
      return coarse;
    }

    const double xy_window = std::max(global_coarse_xy_step_, global_fine_xy_step_);
    const double yaw_window = std::max(global_coarse_yaw_step_, global_fine_yaw_step_);
    SearchResult fine = SearchAround(
      scan_points, coarse.best.pose, xy_window, global_fine_xy_step_, yaw_window,
      global_fine_yaw_step_);
    fine.second_score = std::max(fine.second_score, coarse.second_score);
    return fine;
  }

  SearchResult SearchCoarseGlobal(const std::vector<ScanPoint> & scan_points) const
  {
    SearchResult result;
    const int xy_stride = RoundStepCells(std::max(global_coarse_xy_step_, resolution_), resolution_);
    const int yaw_steps = std::max(
      1, static_cast<int>(std::ceil(2.0 * kPi / std::max(global_coarse_yaw_step_, 1.0e-6))));

    for (const auto & cell : free_cells_) {
      if ((cell.first % xy_stride) != 0 || (cell.second % xy_stride) != 0) {
        continue;
      }
      const auto [world_x, world_y] = CellCenterToWorld(cell.first, cell.second);
      for (int yaw_idx = 0; yaw_idx < yaw_steps; ++yaw_idx) {
        const double yaw = NormalizeAngle(-kPi + static_cast<double>(yaw_idx) * global_coarse_yaw_step_);
        const Candidate candidate{{world_x, world_y, yaw}, ScorePose(scan_points, world_x, world_y, yaw)};
        ConsiderCandidate(candidate, result);
      }
    }
    return result;
  }

  SearchResult SearchAround(
    const std::vector<ScanPoint> & scan_points,
    const Pose2D & center,
    const double xy_window,
    const double xy_step,
    const double yaw_window,
    const double yaw_step) const
  {
    SearchResult result;
    const int xy_radius = std::max(
      1, static_cast<int>(std::ceil(xy_window / std::max(xy_step, 1.0e-6))));
    const int yaw_radius = std::max(
      1, static_cast<int>(std::ceil(yaw_window / std::max(yaw_step, 1.0e-6))));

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
          const Candidate candidate{{x, y, yaw}, ScorePose(scan_points, x, y, yaw)};
          ConsiderCandidate(candidate, result);
        }
      }
    }
    return result;
  }

  void ConsiderCandidate(const Candidate & candidate, SearchResult & result) const
  {
    if (candidate.score > result.best.score) {
      if (std::isfinite(result.best.score) && IsDistinct(candidate.pose, result.best.pose)) {
        result.second_score = std::max(result.second_score, result.best.score);
      }
      result.best = candidate;
      return;
    }

    if (std::isfinite(result.best.score) && IsDistinct(candidate.pose, result.best.pose)) {
      result.second_score = std::max(result.second_score, candidate.score);
    }
  }

  bool IsDistinct(const Pose2D & a, const Pose2D & b) const
  {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dxy = std::hypot(dx, dy);
    const double dyaw = std::abs(NormalizeAngle(a.yaw - b.yaw));
    return dxy >= distinct_xy_distance_ || dyaw >= distinct_yaw_distance_;
  }

  bool IsAmbiguous(const SearchResult & result) const
  {
    if (!std::isfinite(result.second_score)) {
      return false;
    }
    return result.best.score - result.second_score < ambiguity_score_gap_;
  }

  double ScorePose(
    const std::vector<ScanPoint> & scan_points,
    const double x,
    const double y,
    const double yaw) const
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

  bool UpdatePoseAndTf(
    const Pose2D & map_pose,
    const double score,
    const rclcpp::Time & stamp,
    const tf2::Transform & odom_from_base)
  {
    tf2::Transform map_from_base;
    tf2::Quaternion map_q;
    map_q.setRPY(0.0, 0.0, map_pose.yaw);
    map_from_base.setOrigin(tf2::Vector3(map_pose.x, map_pose.y, 0.0));
    map_from_base.setRotation(map_q);

    const tf2::Transform map_from_odom = map_from_base * odom_from_base.inverse();
    {
      std::lock_guard<std::mutex> lock(transform_mutex_);
      latest_map_from_odom_ = map_from_odom;
      have_transform_ = true;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_map_from_base_ = map_from_base;
      last_odom_from_base_ = odom_from_base;
      last_pose_ = map_pose;
      last_score_ = score;
      last_success_stamp_ = stamp.nanoseconds() == 0 ? now() : stamp;
      have_last_pose_ = true;
      have_accepted_pose_ = true;
      consecutive_failures_ = 0;
    }
    PublishStoredTransform();

    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = stamp.nanoseconds() == 0 ? now() : stamp;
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
      get_logger(), "predictive laser pose x=%.3f y=%.3f yaw=%.3f score=%.3f",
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

  void PublishScore(const double score)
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

  Pose2D TransformToPose(const tf2::Transform & transform) const
  {
    return {
      transform.getOrigin().x(),
      transform.getOrigin().y(),
      NormalizeAngle(tf2::getYaw(transform.getRotation()))};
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

  bool ShouldRunGlobalSearch()
  {
    const auto current_time = now();
    const double period = 1.0 / std::max(global_search_frequency_, 0.05);
    if (last_global_search_time_.nanoseconds() != 0 &&
      (current_time - last_global_search_time_).seconds() < period)
    {
      return false;
    }
    last_global_search_time_ = current_time;
    return true;
  }

  bool HasLastPose() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return have_last_pose_;
  }

  bool ShouldUseInitialOriginGuard() const
  {
    if (!initial_origin_guard_enabled_) {
      return false;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    return !have_accepted_pose_;
  }

  void RecordFailureAndMaybeDropTracking()
  {
    int failure_count = 0;
    bool dropped_tracking = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ++consecutive_failures_;
      failure_count = consecutive_failures_;
      if (consecutive_failures_ >= recovery_failure_limit_) {
        have_last_pose_ = false;
        dropped_tracking = true;
      }
    }

    if (dropped_tracking) {
      RCLCPP_WARN(
        get_logger(),
        "Predictive tracking failed %d times; dropping local seed and allowing global relocalization",
        failure_count);
    }
  }

  std::string map_topic_;
  std::string scan_topic_;
  std::string initial_pose_topic_;
  std::string global_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string laser_frame_id_;
  std::string pose_topic_;
  std::string score_topic_;

  int scan_step_{10};
  double max_range_{8.0};
  double min_score_{0.35};
  int occupied_threshold_{50};
  int free_threshold_{20};
  double score_sigma_{0.08};
  int min_scan_points_{20};
  double tf_publish_frequency_{20.0};
  double localization_update_frequency_{12.0};
  int scan_queue_depth_{1};
  bool use_scan_midpoint_time_{true};
  double tf_lookup_timeout_{0.03};

  double local_xy_window_{0.45};
  double local_yaw_window_{DegToRad(35.0)};
  double local_xy_step_{0.05};
  double local_yaw_step_{DegToRad(2.0)};
  double fine_xy_window_{0.10};
  double fine_yaw_window_{DegToRad(6.0)};
  double fine_xy_step_{0.02};
  double fine_yaw_step_{DegToRad(0.5)};
  double turning_delta_yaw_threshold_{DegToRad(5.0)};
  double turning_yaw_rate_threshold_{0.35};
  double turning_yaw_window_{DegToRad(60.0)};
  double recovery_xy_window_{1.0};
  double recovery_yaw_window_{DegToRad(120.0)};
  int recovery_failure_limit_{3};
  double global_search_frequency_{1.0};
  double global_coarse_xy_step_{0.18};
  double global_coarse_yaw_step_{DegToRad(5.0)};
  double global_fine_xy_step_{0.03};
  double global_fine_yaw_step_{DegToRad(0.5)};
  bool initial_origin_guard_enabled_{true};
  double initial_origin_x_{0.0};
  double initial_origin_y_{0.0};
  double initial_origin_radius_{0.6};
  double initial_origin_yaw_{0.0};
  double initial_origin_yaw_window_{DegToRad(180.0)};
  double ambiguity_score_gap_{0.02};
  double distinct_xy_distance_{0.35};
  double distinct_yaw_distance_{DegToRad(30.0)};

  rclcpp::Time last_localization_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_global_search_time_{0, 0, RCL_ROS_TIME};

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

  mutable std::mutex state_mutex_;
  tf2::Transform last_map_from_base_;
  tf2::Transform last_odom_from_base_;
  Pose2D last_pose_;
  double last_score_{0.0};
  rclcpp::Time last_success_stamp_{0, 0, RCL_ROS_TIME};
  bool have_last_pose_{false};
  bool have_accepted_pose_{false};
  int consecutive_failures_{0};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr score_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  rclcpp::CallbackGroup::SharedPtr map_callback_group_;
  rclcpp::CallbackGroup::SharedPtr initial_pose_callback_group_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex transform_mutex_;
  tf2::Transform latest_map_from_odom_;
  bool have_transform_{false};
};

}  // namespace origincar_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<origincar_mapping::LaserPredictiveLocalizer>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
