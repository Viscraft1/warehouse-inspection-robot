#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "origincar_nav_standalone/costmap_types.hpp"

namespace origincar_nav_standalone {

struct ConeCandidate {
    Point2D position;
    unsigned int grid_x = 0;
    unsigned int grid_y = 0;
};

struct WallFilterConfig {
    double clearance_radius = 0.15;  // 原始墙体周围噪点排除半径(m)
};

struct ObstacleRangeOffsetConfig {
    double distance = 0.04;  // 候选障碍物沿激光束远离雷达方向增加距离(m)
};

inline bool isNearRawWall(
    const Point2D & pt,
    const nav2_costmap_2d::Costmap2D & raw_static_map,
    double clearance_radius)
{
    if (clearance_radius <= 0.0) return false;

    unsigned int center_x = 0, center_y = 0;
    if (!raw_static_map.worldToMap(pt.x, pt.y, center_x, center_y)) {
        return true;
    }

    const double resolution = raw_static_map.getResolution();
    const int radius_cells = static_cast<int>(std::ceil(clearance_radius / resolution));
    const int width = static_cast<int>(raw_static_map.getSizeInCellsX());
    const int height = static_cast<int>(raw_static_map.getSizeInCellsY());
    const int min_x = std::max(0, static_cast<int>(center_x) - radius_cells);
    const int max_x = std::min(width - 1, static_cast<int>(center_x) + radius_cells);
    const int min_y = std::max(0, static_cast<int>(center_y) - radius_cells);
    const int max_y = std::min(height - 1, static_cast<int>(center_y) + radius_cells);

    for (int y = min_y; y <= max_y; ++y) {
        for (int x = min_x; x <= max_x; ++x) {
            const auto ux = static_cast<unsigned int>(x);
            const auto uy = static_cast<unsigned int>(y);
            if (raw_static_map.getCost(ux, uy) != nav2_costmap_2d::LETHAL_OBSTACLE) {
                continue;
            }
            double wx = 0.0;
            double wy = 0.0;
            raw_static_map.mapToWorld(ux, uy, wx, wy);
            if (std::hypot(pt.x - wx, pt.y - wy) <= clearance_radius) {
                return true;
            }
        }
    }
    return false;
}

// 墙体过滤: 雷达点落在静态地图 cost > FREE_SPACE 的栅格则丢弃
// (墙体本身或墙体膨胀区, 都视为墙体反射)
inline std::vector<ConeCandidate> filterWallPoints(
    const std::vector<Point2D> & map_points,
    const nav2_costmap_2d::Costmap2D & static_map,
    const nav2_costmap_2d::Costmap2D & raw_static_map,
    const WallFilterConfig & config)
{
    std::vector<ConeCandidate> candidates;
    candidates.reserve(map_points.size());
    for (const auto & pt : map_points) {
        unsigned int mx = 0, my = 0;
        if (!static_map.worldToMap(pt.x, pt.y, mx, my)) continue;
        unsigned char cost = static_map.getCost(mx, my);
        if (cost > nav2_costmap_2d::FREE_SPACE) {
            continue;  // 墙体或膨胀区, 丢弃
        }
        if (isNearRawWall(pt, raw_static_map, config.clearance_radius)) {
            continue;  // 原始墙体附近噪点, 丢弃
        }
        ConeCandidate c;
        c.position = pt;
        c.grid_x = mx;
        c.grid_y = my;
        candidates.push_back(c);
    }
    return candidates;
}

inline std::vector<ConeCandidate> filterWallPoints(
    const std::vector<Point2D> & map_points,
    const nav2_costmap_2d::Costmap2D & static_map)
{
    WallFilterConfig config;
    return filterWallPoints(map_points, static_map, static_map, config);
}

inline std::vector<ConeCandidate> extendCandidatesFromLaser(
    const std::vector<ConeCandidate> & candidates,
    const Point2D & laser_origin,
    const nav2_costmap_2d::Costmap2D & static_map,
    const ObstacleRangeOffsetConfig & config)
{
    if (config.distance <= 0.0) {
        return candidates;
    }

    std::vector<ConeCandidate> shifted;
    shifted.reserve(candidates.size());
    for (const auto & c : candidates) {
        const double dx = c.position.x - laser_origin.x;
        const double dy = c.position.y - laser_origin.y;
        const double length = std::hypot(dx, dy);
        if (length <= 1e-6) {
            shifted.push_back(c);
            continue;
        }

        ConeCandidate moved = c;
        moved.position.x += config.distance * dx / length;
        moved.position.y += config.distance * dy / length;

        unsigned int mx = 0;
        unsigned int my = 0;
        if (!static_map.worldToMap(moved.position.x, moved.position.y, mx, my)) {
            continue;
        }
        moved.grid_x = mx;
        moved.grid_y = my;
        shifted.push_back(moved);
    }
    return shifted;
}

}  // namespace origincar_nav_standalone
