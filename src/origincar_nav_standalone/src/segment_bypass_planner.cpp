#include "origincar_nav_standalone/local_avoidance/segment_bypass_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace origincar_nav_standalone
{
namespace local_avoidance
{
namespace
{

constexpr double kEpsilon = 1.0e-6;

double distance2d(double ax, double ay, double bx, double by)
{
  return std::hypot(ax - bx, ay - by);
}

unsigned int flatten(unsigned int x, unsigned int y, unsigned int width)
{
  return y * width + x;
}

unsigned int flatten3d(unsigned int x, unsigned int y, unsigned int yaw, unsigned int width, unsigned int height)
{
  return yaw * width * height + y * width + x;
}

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double angleDistance(double lhs, double rhs)
{
  return std::abs(normalizeAngle(lhs - rhs));
}

double distancePointToSegment(
  double px,
  double py,
  double ax,
  double ay,
  double bx,
  double by)
{
  const double vx = bx - ax;
  const double vy = by - ay;
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= kEpsilon) {
    return distance2d(px, py, ax, ay);
  }

  const double t = std::clamp(((px - ax) * vx + (py - ay) * vy) / length_sq, 0.0, 1.0);
  return distance2d(px, py, ax + t * vx, ay + t * vy);
}

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

}  // namespace

SegmentBypassPlanner::SegmentBypassPlanner(SegmentBypassOptions options)
: options_(std::move(options))
{
}

void SegmentBypassPlanner::setOptions(const SegmentBypassOptions & options)
{
  options_ = options;
}

SegmentBypassResult SegmentBypassPlanner::updateRoute(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::Path & active_route,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  return updateRoute(robot_pose, active_route, active_route, costmap);
}

SegmentBypassResult SegmentBypassPlanner::updateRoute(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::Path & active_route,
  const nav_msgs::msg::Path & goal_reference_route,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  SegmentBypassResult result;
  if (!options_.enabled) {
    result.message = "segment bypass disabled";
    return result;
  }
  if (active_route.poses.size() < 2) {
    result.message = "active route too short";
    return result;
  }

  auto working_route = active_route;
  if (working_route.poses.size() < 2) {
    result.message = "working route too short";
    return result;
  }
  if (!goal_reference_route.poses.empty()) {
    working_route.poses.back() = goal_reference_route.poses.back();
    working_route.poses.back().header = working_route.header;
  }
  const auto & original_goal = working_route.poses.back().pose.position;
  const bool original_goal_blocked =
    isWorldPointBlocked(original_goal.x, original_goal.y, costmap);

  const GoalAdjustment goal_adjustment = adjustBlockedGoal(working_route, costmap);
  if (goal_adjustment.type != GoalAdjustmentType::None) {
    if (goal_adjustment.type == GoalAdjustmentType::Failed) {
      result.active_route = working_route;
      result.success = false;
      result.message = "goal is blocked and no lateral shift is traversable";
      return result;
    }
    working_route.poses.back() = goal_adjustment.pose;
  }

  const auto scan_route = pruneRouteFromRobot(robot_pose, working_route);
  const bool force_goal_bypass =
    original_goal_blocked && goal_adjustment.type == GoalAdjustmentType::ShiftedLaterally;
  if (scan_route.poses.size() < 2 && !force_goal_bypass) {
    result.active_route = working_route;
    result.success = true;
    result.message = "active route is clear";
    return result;
  }

  const auto blocked_segment_in_scan =
    scan_route.poses.size() < 2 ? BlockedSegment() : findFirstBlockedSegment(scan_route, costmap);
  result.active_route = working_route;
  result.success = true;
  if (!blocked_segment_in_scan.valid && !force_goal_bypass) {
    if (goal_adjustment.type == GoalAdjustmentType::ShiftedLaterally) {
      result.message =
        "active route is clear; goal shifted laterally " +
        std::to_string(goal_adjustment.distance) + " m cost=" +
        std::to_string(static_cast<int>(goal_adjustment.cost));
      result.route_changed = true;
    } else {
      result.message = "active route is clear";
    }
    return result;
  }

  size_t scan_start_idx = 0;
  if (!scan_route.poses.empty()) {
    const auto & scan_start = scan_route.poses.front().pose.position;
    double best_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < working_route.poses.size(); ++i) {
      const auto & position = working_route.poses[i].pose.position;
      const double dist = distance2d(scan_start.x, scan_start.y, position.x, position.y);
      if (dist < best_dist) {
        best_dist = dist;
        scan_start_idx = i;
      }
    }
  }

  BlockedSegment blocked_segment;
  blocked_segment.valid = true;
  if (blocked_segment_in_scan.valid) {
    blocked_segment.first_idx =
      std::min(scan_start_idx + blocked_segment_in_scan.first_idx, working_route.poses.size() - 1);
    blocked_segment.last_idx =
      std::min(scan_start_idx + blocked_segment_in_scan.last_idx, working_route.poses.size() - 1);
  } else {
    blocked_segment.first_idx = working_route.poses.size() > 1 ? working_route.poses.size() - 2 : 0;
    blocked_segment.last_idx = working_route.poses.size() - 1;
  }

  result.blocked_segment_found = true;
  const bool blocked_reaches_goal =
    blocked_segment.last_idx + 1 >= working_route.poses.size();
  // 替换区间先按距离扩展，再按路径点数量额外扩展。点数扩展可以补偿全局路径
  // 离散不均匀、障碍只占用少数采样点时的过短替换段，让 Hybrid A* 起终点
  // 离障碍更远，后续平滑也有更自然的过渡空间。
  const size_t distance_start_idx =
    indexBeforeDistance(working_route, blocked_segment.first_idx, options_.pre_margin);
  const size_t distance_end_idx =
    blocked_reaches_goal ?
    working_route.poses.size() - 1 :
    indexAfterDistance(working_route, blocked_segment.last_idx, options_.post_margin);
  size_t replace_start_idx =
    indexBeforePointCount(working_route, distance_start_idx, options_.pre_point_margin);
  size_t replace_end_idx =
    blocked_reaches_goal ?
    working_route.poses.size() - 1 :
    indexAfterPointCount(working_route, distance_end_idx, options_.post_point_margin);

  GridCell start_cell;
  GridCell goal_cell;
  geometry_msgs::msg::PoseStamped projected_start_pose;
  bool used_projected_start = false;
  bool start_endpoint_found = findTraversableRouteCell(
    costmap, working_route, replace_start_idx, -1, replace_start_idx, start_cell);
  if (!start_endpoint_found && replace_start_idx == 0) {
    start_endpoint_found =
      findBackwardProjectedStart(costmap, working_route, projected_start_pose, start_cell);
    used_projected_start = start_endpoint_found;
  }
  if (!start_endpoint_found)
  {
    result.message = "failed to find free segment start on route";
    return result;
  }

  const bool goal_endpoint_found = blocked_reaches_goal ?
    worldPointToTraversableCell(
      working_route.poses.back().pose.position.x,
      working_route.poses.back().pose.position.y,
      costmap,
      goal_cell) :
    findTraversableRouteCell(
      costmap, working_route, replace_end_idx, 1, replace_end_idx, goal_cell);
  if (!goal_endpoint_found) {
    result.message = "failed to find free segment goal on route";
    return result;
  }

  const double reference_replace_length =
    pathLength(working_route, replace_start_idx, replace_end_idx);
  if (replace_end_idx <= replace_start_idx ||
    reference_replace_length < options_.min_replace_length)
  {
    result.message = "blocked segment is too short to replace";
    return result;
  }

  result.blocked_segment.header = working_route.header;
  for (size_t i = replace_start_idx; i <= replace_end_idx && i < working_route.poses.size(); ++i) {
    result.blocked_segment.poses.push_back(working_route.poses[i]);
  }

  const auto start_pose =
    used_projected_start ? projected_start_pose : working_route.poses[replace_start_idx];
  const auto & goal_pose = working_route.poses[replace_end_idx];
  const Point2 start_anchor{start_pose.pose.position.x, start_pose.pose.position.y};
  const Point2 goal_anchor{goal_pose.pose.position.x, goal_pose.pose.position.y};

  // 这里只搜索被障碍挡住的局部片段，而不是重新规划整条路线。
  // 搜索结果会替换回 active_route，形成一条持续维护的当前跟踪路径。
  // runHybridAstar() 只展开前进方向的阿克曼运动原语，不包含倒车动作。
  const double start_yaw = tf2::getYaw(start_pose.pose.orientation);
  const double goal_yaw = tf2::getYaw(goal_pose.pose.orientation);
  result.bypass_path = runHybridAstar(
    start_cell, goal_cell, start_anchor, goal_anchor, start_yaw, goal_yaw,
    reference_replace_length,
    costmap, working_route.header.frame_id);
  if (result.bypass_path.poses.empty()) {
    result.message = "segment Hybrid A* failed";
    return result;
  }
  if (pathLength(result.bypass_path) >
    reference_replace_length * options_.hybrid_max_path_length_ratio)
  {
    result.message = "segment Hybrid A* path is too long";
    return result;
  }

  nav_msgs::msg::Path replacement = result.bypass_path;
  if (options_.smoothing_enabled && result.bypass_path.poses.size() >= 4) {
    result.smoothed_bypass =
      smoothBypassPath(result.bypass_path, working_route, replace_start_idx, replace_end_idx, costmap);
    const bool smoothed_path_is_usable =
      !result.smoothed_bypass.poses.empty() &&
      (!options_.smoothing_collision_check ||
      isPathCollisionFree(result.smoothed_bypass, costmap));
    if (smoothed_path_is_usable) {
      replacement = result.smoothed_bypass;
      result.used_smoothed_bypass = true;
    }
  }
  if (blocked_reaches_goal && !replacement.poses.empty()) {
    replacement.poses.back() = working_route.poses.back();
    replacement.poses.back().header = replacement.header;
  }

  result.active_route =
    replaceRouteSegment(working_route, replace_start_idx, replace_end_idx, replacement);
  if (blocked_reaches_goal && !result.active_route.poses.empty()) {
    result.active_route.poses.back() = working_route.poses.back();
    result.active_route.poses.back().header = result.active_route.header;
  }
  result.route_changed = true;
  std::string suffix;
  if (goal_adjustment.type == GoalAdjustmentType::ShiftedLaterally) {
    suffix =
      "; goal shifted laterally " + std::to_string(goal_adjustment.distance) +
      " m cost=" + std::to_string(static_cast<int>(goal_adjustment.cost));
  }
  result.message =
    (result.used_smoothed_bypass ?
    "segment replaced with smoothed bypass" : "segment replaced with Hybrid A* bypass") + suffix;
  return result;
}

nav_msgs::msg::Path SegmentBypassPlanner::pruneRouteFromRobot(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::Path & route) const
{
  nav_msgs::msg::Path pruned;
  pruned.header = route.header;
  if (route.poses.empty()) {
    return pruned;
  }

  const double rx = robot_pose.pose.position.x;
  const double ry = robot_pose.pose.position.y;

  // 在全路径上搜索离机器人最近的点。路径经过 resample 后点数可控（0.05m 间隔，
  // 50m 路径约 1000 点），10Hz 下全遍历完全可行。
  size_t closest_idx = 0;
  double best_dist = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < route.poses.size(); ++i) {
    const double dist = distance2d(rx, ry,
      route.poses[i].pose.position.x, route.poses[i].pose.position.y);
    if (dist < best_dist) {
      best_dist = dist;
      closest_idx = i;
    }
  }

  for (size_t i = closest_idx; i < route.poses.size(); ++i) {
    auto pose = route.poses[i];
    pose.header = pruned.header;
    if (pruned.poses.empty() || distance2d(
        pose.pose.position.x, pose.pose.position.y,
        pruned.poses.back().pose.position.x, pruned.poses.back().pose.position.y) > 0.02)
    {
      pruned.poses.push_back(pose);
    }
  }
  updatePathYaws(pruned);
  if (!pruned.poses.empty()) {
    pruned.poses.back().pose.orientation = route.poses.back().pose.orientation;
  }
  return pruned;
}

nav_msgs::msg::Path SegmentBypassPlanner::resampleRouteOnce(const nav_msgs::msg::Path & route) const
{
  if (route.poses.size() < 2) {
    return route;
  }

  const auto final_pose = route.poses.back();
  auto resampled = pointsToPath(
    resamplePolyline(pathToPoints(route), std::max(options_.route_sample_interval, 0.02)),
    route.header.frame_id);
  resampled.header = route.header;
  if (!resampled.poses.empty()) {
    resampled.poses.back() = final_pose;
    resampled.poses.back().header = resampled.header;
  }
  return resampled;
}

SegmentBypassPlanner::BlockedSegment SegmentBypassPlanner::findFirstBlockedSegment(
  const nav_msgs::msg::Path & route,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  BlockedSegment segment;
  double scanned_distance = 0.0;
  double blocked_length = 0.0;
  bool in_blocked_run = false;

  for (size_t i = 1; i < route.poses.size(); ++i) {
    const auto & prev = route.poses[i - 1].pose.position;
    const auto & curr = route.poses[i].pose.position;
    const double seg_len = distance2d(prev.x, prev.y, curr.x, curr.y);
    if (seg_len <= kEpsilon) {
      continue;
    }

    const double step = std::max(costmap.getResolution() * 0.5, 0.01);
    const int steps = std::max(1, static_cast<int>(std::ceil(seg_len / step)));
    for (int j = 0; j <= steps; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(steps);
      const double wx = prev.x + t * (curr.x - prev.x);
      const double wy = prev.y + t * (curr.y - prev.y);
      if (isWorldPointBlocked(wx, wy, costmap)) {
        if (!in_blocked_run) {
          segment.first_idx = i - 1;
          in_blocked_run = true;
          blocked_length = 0.0;
        }
        segment.last_idx = i;
        blocked_length += step;
      } else if (in_blocked_run) {
        if (blocked_length >= options_.min_blocked_length) {
          segment.valid = true;
          return segment;
        }
        in_blocked_run = false;
      }
    }

    scanned_distance += seg_len;
    if (scanned_distance >= options_.scan_distance) {
      break;
    }
  }

  if (in_blocked_run && blocked_length >= options_.min_blocked_length) {
    segment.valid = true;
  }
  return segment;
}

bool SegmentBypassPlanner::isWorldPointBlocked(
  double wx,
  double wy,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap.worldToMap(wx, wy, mx, my)) {
    return false;
  }
  const unsigned char cost = costmap.getCost(mx, my);
  return cost != nav2_costmap_2d::NO_INFORMATION && cost >= options_.astar_lethal_cost;
}

bool SegmentBypassPlanner::isCellTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  unsigned int x,
  unsigned int y) const
{
  const unsigned char cost = costmap.getCost(x, y);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return options_.astar_allow_unknown;
  }
  return cost < options_.astar_lethal_cost;
}

bool SegmentBypassPlanner::isDownsampledCellTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  unsigned int cell_x,
  unsigned int cell_y,
  unsigned int downsample_factor) const
{
  const unsigned int start_x = cell_x * downsample_factor;
  const unsigned int start_y = cell_y * downsample_factor;
  const unsigned int end_x = std::min(start_x + downsample_factor, costmap.getSizeInCellsX());
  const unsigned int end_y = std::min(start_y + downsample_factor, costmap.getSizeInCellsY());
  if (start_x >= costmap.getSizeInCellsX() || start_y >= costmap.getSizeInCellsY()) {
    return false;
  }

  for (unsigned int y = start_y; y < end_y; ++y) {
    for (unsigned int x = start_x; x < end_x; ++x) {
      if (!isCellTraversable(costmap, x, y)) {
        return false;
      }
    }
  }
  return true;
}

bool SegmentBypassPlanner::findTraversableRouteCell(
  const nav2_costmap_2d::Costmap2D & costmap,
  const nav_msgs::msg::Path & route,
  size_t seed_idx,
  int direction,
  size_t & route_idx,
  GridCell & cell) const
{
  if (route.poses.empty()) {
    return false;
  }

  size_t idx = std::min(seed_idx, route.poses.size() - 1);
  const bool search_backward = direction < 0;
  while (true) {
    unsigned int mx = 0;
    unsigned int my = 0;
    const auto & position = route.poses[idx].pose.position;
    if (costmap.worldToMap(position.x, position.y, mx, my) &&
      isCellTraversable(costmap, mx, my))
    {
      route_idx = idx;
      cell = {mx, my};
      return true;
    }

    if (search_backward) {
      if (idx == 0) {
        break;
      }
      --idx;
    } else {
      if (idx + 1 >= route.poses.size()) {
        break;
      }
      ++idx;
    }
  }
  return false;
}

bool SegmentBypassPlanner::findBackwardProjectedStart(
  const nav2_costmap_2d::Costmap2D & costmap,
  const nav_msgs::msg::Path & route,
  geometry_msgs::msg::PoseStamped & pose,
  GridCell & cell) const
{
  if (route.poses.empty()) {
    return false;
  }

  const auto & seed = route.poses.front();
  const double yaw = tf2::getYaw(seed.pose.orientation);
  const double step = std::max(costmap.getResolution(), 0.02);
  const double max_distance = std::max(options_.start_projection_max_distance, 0.0);
  const double clearance_distance = std::max(options_.pre_margin, 0.0);
  bool found_first_free = false;
  double first_free_distance = 0.0;
  const int max_steps = static_cast<int>(std::ceil(max_distance / step));
  for (int i = 1; i <= max_steps; ++i) {
    const double distance = std::min(max_distance, step * static_cast<double>(i));
    geometry_msgs::msg::PoseStamped candidate = seed;
    candidate.header = route.header;
    candidate.pose.position.x = seed.pose.position.x - distance * std::cos(yaw);
    candidate.pose.position.y = seed.pose.position.y - distance * std::sin(yaw);
    candidate.pose.orientation = seed.pose.orientation;

    GridCell candidate_cell;
    if (worldPointToTraversableCell(
        candidate.pose.position.x, candidate.pose.position.y, costmap, candidate_cell))
    {
      if (!found_first_free) {
        found_first_free = true;
        first_free_distance = distance;
      }
      if (distance + kEpsilon < first_free_distance + clearance_distance) {
        continue;
      }
      pose = candidate;
      cell = candidate_cell;
      return true;
    }
  }
  return false;
}

SegmentBypassPlanner::GoalAdjustment SegmentBypassPlanner::adjustBlockedGoal(
  const nav_msgs::msg::Path & route,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  GoalAdjustment adjustment;
  if (route.poses.empty()) {
    return adjustment;
  }

  const auto & goal = route.poses.back();
  GridCell goal_cell;
  unsigned char goal_cost = 0;
  if (worldPointToTraversableCell(
      goal.pose.position.x, goal.pose.position.y, costmap, goal_cell, &goal_cost))
  {
    return adjustment;
  }

  constexpr double kMaxGoalShiftDistance = 0.60;
  const double step = std::max(costmap.getResolution(), 0.01);
  const double yaw = tf2::getYaw(goal.pose.orientation);
  const double left_x = -std::sin(yaw);
  const double left_y = std::cos(yaw);

  bool found = false;
  geometry_msgs::msg::PoseStamped best_pose = goal;
  double best_distance = std::numeric_limits<double>::infinity();

  const int max_steps =
    std::max(1, static_cast<int>(std::ceil(kMaxGoalShiftDistance / step)));
  for (int i = 1; i <= max_steps; ++i) {
    const double distance = std::min(kMaxGoalShiftDistance, step * static_cast<double>(i));
    for (const double side : {1.0, -1.0}) {
      geometry_msgs::msg::PoseStamped candidate = goal;
      candidate.pose.position.x = goal.pose.position.x + side * distance * left_x;
      candidate.pose.position.y = goal.pose.position.y + side * distance * left_y;
      GridCell candidate_cell;
      if (!worldPointToTraversableCell(
          candidate.pose.position.x, candidate.pose.position.y, costmap, candidate_cell,
          &goal_cost))
      {
        continue;
      }

      if (!found || distance < best_distance - kEpsilon) {
        found = true;
        best_distance = distance;
        best_pose = candidate;
      }
      break;
    }
    if (found) {
      adjustment.type = GoalAdjustmentType::ShiftedLaterally;
      adjustment.pose = best_pose;
      adjustment.distance = best_distance;
      adjustment.cost = goal_cost;
      return adjustment;
    }
  }

  adjustment.type = GoalAdjustmentType::Failed;
  return adjustment;
}

bool SegmentBypassPlanner::worldPointToTraversableCell(
  double wx,
  double wy,
  const nav2_costmap_2d::Costmap2D & costmap,
  GridCell & cell,
  unsigned char * cost) const
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap.worldToMap(wx, wy, mx, my)) {
    return false;
  }
  if (!isCellTraversable(costmap, mx, my)) {
    return false;
  }
  cell = {mx, my};
  if (cost) {
    *cost = costmap.getCost(mx, my);
  }
  return true;
}

size_t SegmentBypassPlanner::indexBeforeDistance(
  const nav_msgs::msg::Path & route,
  size_t start_idx,
  double distance) const
{
  double accumulated = 0.0;
  size_t idx = std::min(start_idx, route.poses.size() - 1);
  while (idx > 0 && accumulated < distance) {
    accumulated += distance2d(
      route.poses[idx].pose.position.x, route.poses[idx].pose.position.y,
      route.poses[idx - 1].pose.position.x, route.poses[idx - 1].pose.position.y);
    --idx;
  }
  return idx;
}

size_t SegmentBypassPlanner::indexAfterDistance(
  const nav_msgs::msg::Path & route,
  size_t start_idx,
  double distance) const
{
  double accumulated = 0.0;
  size_t idx = std::min(start_idx, route.poses.size() - 1);
  while (idx + 1 < route.poses.size() && accumulated < distance) {
    accumulated += distance2d(
      route.poses[idx].pose.position.x, route.poses[idx].pose.position.y,
      route.poses[idx + 1].pose.position.x, route.poses[idx + 1].pose.position.y);
    ++idx;
  }
  return idx;
}

size_t SegmentBypassPlanner::indexBeforePointCount(
  const nav_msgs::msg::Path & route,
  size_t start_idx,
  int point_count) const
{
  if (route.poses.empty()) {
    return 0;
  }

  size_t idx = std::min(start_idx, route.poses.size() - 1);
  const int steps = std::max(point_count, 0);
  for (int i = 0; i < steps && idx > 0; ++i) {
    --idx;
  }
  return idx;
}

size_t SegmentBypassPlanner::indexAfterPointCount(
  const nav_msgs::msg::Path & route,
  size_t start_idx,
  int point_count) const
{
  if (route.poses.empty()) {
    return 0;
  }

  size_t idx = std::min(start_idx, route.poses.size() - 1);
  const int steps = std::max(point_count, 0);
  for (int i = 0; i < steps && idx + 1 < route.poses.size(); ++i) {
    ++idx;
  }
  return idx;
}

double SegmentBypassPlanner::pathLength(
  const nav_msgs::msg::Path & route,
  size_t start_idx,
  size_t end_idx) const
{
  double length = 0.0;
  if (route.poses.size() < 2 || start_idx >= end_idx) {
    return length;
  }
  for (size_t i = start_idx + 1; i <= end_idx && i < route.poses.size(); ++i) {
    length += distance2d(
      route.poses[i - 1].pose.position.x, route.poses[i - 1].pose.position.y,
      route.poses[i].pose.position.x, route.poses[i].pose.position.y);
  }
  return length;
}

double SegmentBypassPlanner::pathLength(const nav_msgs::msg::Path & route) const
{
  if (route.poses.size() < 2) {
    return 0.0;
  }
  return pathLength(route, 0, route.poses.size() - 1);
}

nav_msgs::msg::Path SegmentBypassPlanner::runHybridAstar(
  const GridCell & start,
  const GridCell & goal,
  const Point2 & start_anchor,
  const Point2 & goal_anchor,
  double start_yaw,
  double goal_yaw,
  double reference_path_length,
  const nav2_costmap_2d::Costmap2D & costmap,
  const std::string & frame_id) const
{
  struct Node
  {
    unsigned int x;
    unsigned int y;
    unsigned int yaw_bin;
    double f;
    double g;
  };
  struct CompareNode
  {
    bool operator()(const Node & lhs, const Node & rhs) const
    {
      return lhs.f > rhs.f;
    }
  };

  const unsigned int width = costmap.getSizeInCellsX();
  const unsigned int height = costmap.getSizeInCellsY();
  const unsigned int downsample_factor =
    static_cast<unsigned int>(std::max(options_.astar_grid_downsample_factor, 1));
  const unsigned int grid_width = (width + downsample_factor - 1) / downsample_factor;
  const unsigned int grid_height = (height + downsample_factor - 1) / downsample_factor;
  const unsigned int yaw_bins =
    static_cast<unsigned int>(std::max(options_.hybrid_yaw_bins, 8));
  const size_t cell_count =
    static_cast<size_t>(grid_width) * static_cast<size_t>(grid_height) *
    static_cast<size_t>(yaw_bins);

  GridCell search_start{start.x / downsample_factor, start.y / downsample_factor};
  GridCell search_goal{goal.x / downsample_factor, goal.y / downsample_factor};

  const double start_wx = start_anchor.x;
  const double start_wy = start_anchor.y;
  const double goal_wx = goal_anchor.x;
  const double goal_wy = goal_anchor.y;

  const auto yawToBin = [yaw_bins](double yaw) {
      const double wrapped = normalizeAngle(yaw);
      const double shifted = wrapped + M_PI;
      unsigned int bin = static_cast<unsigned int>(
        std::floor(shifted / (2.0 * M_PI) * static_cast<double>(yaw_bins)));
      return std::min(bin, yaw_bins - 1);
    };

  const auto start_yaw_bin = yawToBin(start_yaw);
  const auto start_id =
    flatten3d(search_start.x, search_start.y, start_yaw_bin, grid_width, grid_height);

  std::vector<double> g_score(cell_count, std::numeric_limits<double>::infinity());
  std::vector<double> travel_distance(cell_count, std::numeric_limits<double>::infinity());
  std::vector<unsigned int> came_from(cell_count, std::numeric_limits<unsigned int>::max());
  std::vector<bool> closed(cell_count, false);
  std::vector<double> state_x(cell_count, 0.0);
  std::vector<double> state_y(cell_count, 0.0);
  std::vector<double> state_yaw(cell_count, 0.0);
  std::priority_queue<Node, std::vector<Node>, CompareNode> open;
  const double yaw_soft_tolerance = std::max(options_.hybrid_yaw_tolerance, 0.05);

  const auto heuristic = [this, goal_wx, goal_wy, goal_yaw, yaw_soft_tolerance](
      double wx, double wy, double yaw) {
      const double dist = distance2d(wx, wy, goal_wx, goal_wy);
      const double yaw_error =
        std::max(angleDistance(yaw, goal_yaw) - yaw_soft_tolerance, 0.0);
      return dist + options_.hybrid_goal_yaw_weight * yaw_error;
    };

  g_score[start_id] = 0.0;
  travel_distance[start_id] = 0.0;
  state_x[start_id] = start_wx;
  state_y[start_id] = start_wy;
  state_yaw[start_id] = normalizeAngle(start_yaw);
  open.push({
      search_start.x, search_start.y, start_yaw_bin,
      heuristic(start_wx, start_wy, start_yaw), 0.0});

  const double wheelbase = std::max(options_.hybrid_wheelbase, 1.0e-3);
  const double max_steer = std::max(options_.hybrid_max_steering_angle, 1.0e-3);
  const int steering_samples = std::max(options_.hybrid_steering_samples, 3);
  const double step_distance = std::max(
    options_.hybrid_step_distance,
    std::max(costmap.getResolution() * static_cast<double>(downsample_factor), 0.03));
  const double goal_tolerance = std::max(options_.hybrid_goal_tolerance, costmap.getResolution());
  const int max_iterations = std::max(options_.hybrid_max_iterations, 1);
  const double collision_step = std::max(costmap.getResolution() * 0.5, 0.01);
  const double direct_distance = distance2d(start_wx, start_wy, goal_wx, goal_wy);
  const double reference_length = std::max(reference_path_length, direct_distance);
  const double max_travel_distance = std::max(
    reference_length * options_.hybrid_max_path_length_ratio,
    reference_length + options_.hybrid_search_lateral_margin);
  const double corridor_margin = std::max(
    options_.hybrid_search_lateral_margin,
    costmap.getResolution() * static_cast<double>(downsample_factor));

  // 前进-only Hybrid A* 的动作集合：每个动作都是“向前走 step_distance，
  // 同时保持一个固定转角”。这里没有 reverse 标志，也没有换挡惩罚。
  std::vector<double> steering_set;
  steering_set.reserve(static_cast<size_t>(steering_samples));
  if (steering_samples == 1) {
    steering_set.push_back(0.0);
  } else {
    for (int i = 0; i < steering_samples; ++i) {
      const double ratio =
        -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(steering_samples - 1);
      steering_set.push_back(ratio * max_steer);
    }
  }

  const auto simulatePose = [wheelbase](
      double wx, double wy, double yaw, double steer, double distance,
      double & out_x, double & out_y, double & out_yaw) {
      const double curvature = std::tan(steer) / wheelbase;
      if (std::abs(curvature) < 1.0e-6) {
        out_x = wx + distance * std::cos(yaw);
        out_y = wy + distance * std::sin(yaw);
        out_yaw = yaw;
        return;
      }
      out_yaw = normalizeAngle(yaw + curvature * distance);
      out_x = wx + (std::sin(out_yaw) - std::sin(yaw)) / curvature;
      out_y = wy - (std::cos(out_yaw) - std::cos(yaw)) / curvature;
    };

  // 不能只检查动作终点。阿克曼动作是一段圆弧，中间采样点如果碰到障碍，
  // 这条运动原语也必须丢弃。
  const auto arcTraversable = [&](double wx, double wy, double yaw, double steer) {
      const int steps = std::max(1, static_cast<int>(std::ceil(step_distance / collision_step)));
      for (int i = 1; i <= steps; ++i) {
        const double distance =
          step_distance * static_cast<double>(i) / static_cast<double>(steps);
        double sample_x = 0.0;
        double sample_y = 0.0;
        double sample_yaw = 0.0;
        simulatePose(wx, wy, yaw, steer, distance, sample_x, sample_y, sample_yaw);
        if (distancePointToSegment(sample_x, sample_y, start_wx, start_wy, goal_wx, goal_wy) >
          corridor_margin)
        {
          return false;
        }
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!costmap.worldToMap(sample_x, sample_y, mx, my) ||
          !isCellTraversable(costmap, mx, my))
        {
          return false;
        }
      }
      return true;
    };

  unsigned int goal_id = std::numeric_limits<unsigned int>::max();
  int iterations = 0;
  while (!open.empty()) {
    if (++iterations > max_iterations) {
      break;
    }
    const auto current = open.top();
    open.pop();
    const auto current_id =
      flatten3d(current.x, current.y, current.yaw_bin, grid_width, grid_height);
    if (closed[current_id]) {
      continue;
    }
    closed[current_id] = true;
    const double current_x = state_x[current_id];
    const double current_y = state_y[current_id];
    const double current_yaw = state_yaw[current_id];
    const bool reached_position =
      distance2d(current_x, current_y, goal_wx, goal_wy) <= goal_tolerance ||
      (current.x == search_goal.x && current.y == search_goal.y);
    // 受阻片段替换只要求连接到原路径终点附近。终点朝向作为软代价参与排序，
    // 不能作为硬约束；否则车辆为了“调正车头”可能前进绕出大半圆。
    if (reached_position) {
      goal_id = current_id;
      break;
    }

    for (const double steer : steering_set) {
      // 只向前模拟，不生成倒车节点；因此规划出来的 bypass_path 更符合
      // 当前“不需要倒车、不需要换挡惩罚”的局部绕障要求。
      if (!arcTraversable(current_x, current_y, current_yaw, steer)) {
        continue;
      }

      double next_x = 0.0;
      double next_y = 0.0;
      double next_yaw = 0.0;
      simulatePose(current_x, current_y, current_yaw, steer, step_distance, next_x, next_y, next_yaw);
      const double next_travel_distance = travel_distance[current_id] + step_distance;
      if (next_travel_distance > max_travel_distance) {
        continue;
      }
      if (distancePointToSegment(next_x, next_y, start_wx, start_wy, goal_wx, goal_wy) >
        corridor_margin)
      {
        continue;
      }

      unsigned int full_x = 0;
      unsigned int full_y = 0;
      if (!costmap.worldToMap(next_x, next_y, full_x, full_y)) {
        continue;
      }
      const auto ux = full_x / downsample_factor;
      const auto uy = full_y / downsample_factor;
      if (ux >= grid_width || uy >= grid_height ||
        !isDownsampledCellTraversable(costmap, ux, uy, downsample_factor))
      {
        continue;
      }
      const auto yaw_bin = yawToBin(next_yaw);
      const auto neighbor_id = flatten3d(ux, uy, yaw_bin, grid_width, grid_height);
      if (closed[neighbor_id]) {
        continue;
      }

      const double normalized_cost =
        static_cast<double>(costmap.getCost(full_x, full_y)) /
        static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
      const double tentative_g =
        g_score[current_id] + step_distance +
        options_.astar_cost_weight * normalized_cost +
        options_.hybrid_steering_cost_weight * std::abs(steer) / max_steer;

      if (tentative_g < g_score[neighbor_id]) {
        came_from[neighbor_id] = current_id;
        g_score[neighbor_id] = tentative_g;
        travel_distance[neighbor_id] = next_travel_distance;
        state_x[neighbor_id] = next_x;
        state_y[neighbor_id] = next_y;
        state_yaw[neighbor_id] = next_yaw;
        open.push({
            ux, uy, yaw_bin,
            tentative_g + heuristic(next_x, next_y, next_yaw), tentative_g});
      }
    }
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  if (goal_id == std::numeric_limits<unsigned int>::max()) {
    return path;
  }

  std::vector<Point2> points;
  unsigned int current = goal_id;
  points.push_back({state_x[current], state_y[current]});
  while (current != start_id) {
    current = came_from[current];
    if (current == std::numeric_limits<unsigned int>::max()) {
      return nav_msgs::msg::Path();
    }
    points.push_back({state_x[current], state_y[current]});
  }
  std::reverse(points.begin(), points.end());
  if (!points.empty()) {
    points.front() = {start_wx, start_wy};
    points.back() = {goal_wx, goal_wy};
  }

  return pointsToPath(resamplePolyline(points, std::max(options_.sample_interval, 0.03)), frame_id);
}

nav_msgs::msg::Path SegmentBypassPlanner::smoothBypassPath(
  const nav_msgs::msg::Path & bypass_path,
  const nav_msgs::msg::Path & route,
  size_t replace_start_idx,
  size_t replace_end_idx,
  const nav2_costmap_2d::Costmap2D & /*costmap*/) const
{
  // v1 使用轻量三点平滑，固定首尾点，不移动和原 active_route 连接的锚点。
  // 后续如果需要更强避障梯度，可在这里替换为 ESDF 约束优化。
  auto points = pathToPoints(bypass_path);
  if (points.size() < 4) {
    return bypass_path;
  }
  if (replace_start_idx > 0) {
    points.insert(points.begin(), {
        route.poses[replace_start_idx - 1].pose.position.x,
        route.poses[replace_start_idx - 1].pose.position.y});
  }
  if (replace_end_idx + 1 < route.poses.size()) {
    points.push_back({
        route.poses[replace_end_idx + 1].pose.position.x,
        route.poses[replace_end_idx + 1].pose.position.y});
  }

  std::vector<Point2> smoothed = points;
  for (int iter = 0; iter < 4; ++iter) {
    auto next = smoothed;
    for (size_t i = 1; i + 1 < smoothed.size(); ++i) {
      next[i].x = 0.25 * smoothed[i - 1].x + 0.50 * smoothed[i].x + 0.25 * smoothed[i + 1].x;
      next[i].y = 0.25 * smoothed[i - 1].y + 0.50 * smoothed[i].y + 0.25 * smoothed[i + 1].y;
    }
    smoothed = next;
  }

  if (replace_start_idx > 0 && !smoothed.empty()) {
    smoothed.erase(smoothed.begin());
  }
  if (replace_end_idx + 1 < route.poses.size() && !smoothed.empty()) {
    smoothed.pop_back();
  }
  return pointsToPath(resamplePolyline(smoothed, std::max(options_.sample_interval, 0.03)),
    bypass_path.header.frame_id);
}

nav_msgs::msg::Path SegmentBypassPlanner::replaceRouteSegment(
  const nav_msgs::msg::Path & route,
  size_t replace_start_idx,
  size_t replace_end_idx,
  const nav_msgs::msg::Path & replacement) const
{
  nav_msgs::msg::Path output;
  output.header = route.header;

  for (size_t i = 0; i < replace_start_idx && i < route.poses.size(); ++i) {
    output.poses.push_back(route.poses[i]);
  }

  for (size_t i = 0; i < replacement.poses.size(); ++i) {
    auto pose = replacement.poses[i];
    pose.header = output.header;
    const bool is_last_replacement_pose = i + 1 == replacement.poses.size();
    const bool separated_from_previous =
      output.poses.empty() ||
      distance2d(
        output.poses.back().pose.position.x, output.poses.back().pose.position.y,
        pose.pose.position.x, pose.pose.position.y) > 0.02;
    if (separated_from_previous)
    {
      output.poses.push_back(pose);
    } else if (is_last_replacement_pose && i > 0) {
      output.poses.back() = pose;
    }
  }

  for (size_t i = replace_end_idx + 1; i < route.poses.size(); ++i) {
    auto pose = route.poses[i];
    pose.header = output.header;
    if (output.poses.empty() ||
      distance2d(
        output.poses.back().pose.position.x, output.poses.back().pose.position.y,
        pose.pose.position.x, pose.pose.position.y) > 0.02)
    {
      output.poses.push_back(pose);
    }
  }

  updatePathYaws(output);
  if (!output.poses.empty() && !route.poses.empty()) {
    // replaceRouteSegment() 只替换局部受阻段，整条 active_route 的最后一个点仍应继承
    // 原路线终点的车头朝向。否则一旦替换/平滑后再次 updatePathYaws()，终点 yaw 会退化成
    // 最后一小段几何切线，和参考纯追踪末端延长逻辑需要的“goal yaw”不再是同一个语义。
    output.poses.back().pose.orientation = route.poses.back().pose.orientation;
  }
  return output;
}

bool SegmentBypassPlanner::isPathCollisionFree(
  const nav_msgs::msg::Path & path,
  const nav2_costmap_2d::Costmap2D & costmap) const
{
  if (path.poses.size() < 2) {
    return !path.poses.empty();
  }

  const double step = std::max(costmap.getResolution() * 0.5, 0.01);
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & start = path.poses[i - 1].pose.position;
    const auto & end = path.poses[i].pose.position;
    const double length = distance2d(start.x, start.y, end.x, end.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / step)));
    for (int j = 0; j <= steps; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(steps);
      const double wx = start.x + t * (end.x - start.x);
      const double wy = start.y + t * (end.y - start.y);
      if (isWorldPointBlocked(wx, wy, costmap)) {
        return false;
      }
    }
  }
  return true;
}

std::vector<SegmentBypassPlanner::Point2> SegmentBypassPlanner::pathToPoints(
  const nav_msgs::msg::Path & path) const
{
  std::vector<Point2> points;
  points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    points.push_back({pose.pose.position.x, pose.pose.position.y});
  }
  return points;
}

nav_msgs::msg::Path SegmentBypassPlanner::pointsToPath(
  const std::vector<Point2> & points,
  const std::string & frame_id) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  for (const auto & point : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  updatePathYaws(path);
  return path;
}

std::vector<SegmentBypassPlanner::Point2> SegmentBypassPlanner::resamplePolyline(
  const std::vector<Point2> & points,
  double interval) const
{
  if (points.size() < 2 || interval <= kEpsilon) {
    return points;
  }

  std::vector<Point2> output;
  output.push_back(points.front());
  for (size_t i = 1; i < points.size(); ++i) {
    const auto start = points[i - 1];
    const auto end = points[i];
    const double length = distance2d(start.x, start.y, end.x, end.y);
    if (length <= kEpsilon) {
      continue;
    }
    for (double d = interval; d < length; d += interval) {
      const double ratio = d / length;
      output.push_back({
          start.x + ratio * (end.x - start.x),
          start.y + ratio * (end.y - start.y)});
    }
    if (distance2d(output.back().x, output.back().y, end.x, end.y) > interval * 0.5) {
      output.push_back(end);
    }
  }
  if (!output.empty()) {
    if (distance2d(
        output.back().x, output.back().y, points.back().x, points.back().y) > kEpsilon)
    {
      output.push_back(points.back());
    } else {
      output.back() = points.back();
    }
  }
  return output;
}

void SegmentBypassPlanner::updatePathYaws(nav_msgs::msg::Path & path) const
{
  for (size_t i = 0; i < path.poses.size(); ++i) {
    double yaw = 0.0;
    if (i + 1 < path.poses.size()) {
      yaw = std::atan2(
        path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y,
        path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x);
    } else if (i > 0) {
      yaw = std::atan2(
        path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y,
        path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x);
    }
    path.poses[i].pose.orientation = yawToQuaternion(yaw);
    path.poses[i].header = path.header;
  }
}

}  // namespace local_avoidance
}  // namespace origincar_nav_standalone