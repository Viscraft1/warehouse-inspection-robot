#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "origincar_nav_standalone/costmap_types.hpp"

namespace origincar_nav_standalone {

class ConeInflationLayer {
public:
    struct Config {
        double inflation_radius = 0.15;    // 锥桶膨胀半径(m)
        double lethal_radius = -1.0;       // 锥桶中心周围保持致命代价的半径(m), <0表示1格
        double cost_scaling_factor = 0.5;  // 衰减系数
        int max_cost = 100;                // lethal_radius内保持的最高代价
        int min_cost = 0;                  // inflation_radius边缘的最低代价
        std::vector<SpecialZone> special_zones;  // 特殊膨胀区域列表
    };

    void configure(const Config & config) { config_ = config; }

    // 对确认锥桶膨胀, 输出到 out (out 已初始化为全FREE_SPACE)
    // 每个锥桶先检查是否落入 special_zones 中的某个区域,
    // 若匹配则使用该区域的膨胀参数, 否则使用全局默认参数
    void inflate(const std::vector<Point2D> & confirmed_cones,
                 nav2_costmap_2d::Costmap2D & out)
    {
        const unsigned int width = out.getSizeInCellsX();
        const unsigned int height = out.getSizeInCellsY();
        const double resolution = out.getResolution();

        // 按欧氏距离膨胀, 避免8邻域步进造成方形/长方形障碍物。
        for (const auto & c : confirmed_cones) {
            unsigned int mx = 0, my = 0;
            if (!out.worldToMap(c.x, c.y, mx, my)) continue;

            // 检查是否落入特殊区域, 选择对应的膨胀参数
            double infl_radius = config_.inflation_radius;
            double leth_radius = config_.lethal_radius;
            int max_c = config_.max_cost;
            int min_c = config_.min_cost;

            for (const auto & zone : config_.special_zones) {
                double dzx = c.x - zone.center_x;
                double dzy = c.y - zone.center_y;
                if (std::hypot(dzx, dzy) <= zone.zone_radius) {
                    infl_radius = zone.inflation_radius;
                    leth_radius = zone.lethal_radius;
                    max_c = zone.max_cost;
                    min_c = zone.min_cost;
                    break;  // 第一个匹配的区域生效
                }
            }

            if (leth_radius < 0.0) leth_radius = resolution;
            const int infl_cells = static_cast<int>(std::ceil(infl_radius / resolution));
            const double decay_span = std::max(infl_radius - leth_radius, 1.0e-9);
            max_c = std::clamp(max_c, 0, 254);
            min_c = std::clamp(min_c, 0, max_c);

            int min_x = std::max(0, static_cast<int>(mx) - infl_cells);
            int max_x = std::min(static_cast<int>(width) - 1, static_cast<int>(mx) + infl_cells);
            int min_y = std::max(0, static_cast<int>(my) - infl_cells);
            int max_y = std::min(static_cast<int>(height) - 1, static_cast<int>(my) + infl_cells);

            for (int y = min_y; y <= max_y; ++y) {
                for (int x = min_x; x <= max_x; ++x) {
                    double ddx = static_cast<double>(x) - static_cast<double>(mx);
                    double ddy = static_cast<double>(y) - static_cast<double>(my);
                    double dist_cells = std::hypot(ddx, ddy);
                    double dist_m = dist_cells * resolution;
                    if (dist_m > infl_radius) continue;

                    double t = std::clamp((dist_m - leth_radius) / decay_span, 0.0, 1.0);
                    unsigned char cost = static_cast<unsigned char>(
                        std::lround(static_cast<double>(max_c) -
                                    t * static_cast<double>(max_c - min_c)));
                    unsigned int ux = static_cast<unsigned int>(x);
                    unsigned int uy = static_cast<unsigned int>(y);
                    if (cost > out.getCost(ux, uy)) {
                        out.setCost(ux, uy, cost);
                    }
                }
            }
        }
    }

private:
    Config config_;
};

}  // namespace origincar_nav_standalone
