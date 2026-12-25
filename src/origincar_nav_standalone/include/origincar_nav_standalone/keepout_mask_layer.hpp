#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "origincar_nav_standalone/static_map_layer.hpp"

namespace origincar_nav_standalone {

class KeepoutMaskLayer {
public:
    struct Config {
        std::string yaml_path;
        double inflation_radius = 0.0;
        int lethal_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
        int max_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
    };

    void load(const Config& config) {
        config_ = config;
        StaticMapLayer::Config static_config;
        static_config.yaml_path = config_.yaml_path;
        static_config.inflation_radius = 0.0;
        layer_.load(static_config);
        applyLinearInflation();
    }

    void fuseWith(nav2_costmap_2d::Costmap2D & base) {
        const auto& mask = layer_.costmap();
        // 要求尺寸一致(同地图同分辨率)
        if (base.getSizeInCellsX() != mask->getSizeInCellsX() ||
            base.getSizeInCellsY() != mask->getSizeInCellsY()) {
            throw std::runtime_error("Keepout mask size mismatch with base costmap");
        }
        for (unsigned int y = 0; y < base.getSizeInCellsY(); ++y) {
            for (unsigned int x = 0; x < base.getSizeInCellsX(); ++x) {
                unsigned char c = mask->getCost(x, y);
                if (c > base.getCost(x, y)) {
                    base.setCost(x, y, c);
                }
            }
        }
    }

private:
    Config config_;
    StaticMapLayer layer_;

    void applyLinearInflation() {
        auto mask = layer_.costmap();
        const unsigned int width = mask->getSizeInCellsX();
        const unsigned int height = mask->getSizeInCellsY();
        const double resolution = mask->getResolution();
        const int lethal_cost = std::clamp(config_.lethal_cost, 0, 254);
        const int max_cost = std::clamp(config_.max_cost, 0, 254);
        const int infl_cells = static_cast<int>(
            std::ceil(std::max(config_.inflation_radius, 0.0) / std::max(resolution, 1.0e-9)));

        std::vector<std::pair<unsigned int, unsigned int>> seeds;
        seeds.reserve(width * height / 16);
        for (unsigned int y = 0; y < height; ++y) {
            for (unsigned int x = 0; x < width; ++x) {
                if (mask->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE) {
                    seeds.emplace_back(x, y);
                }
                mask->setCost(x, y, nav2_costmap_2d::FREE_SPACE);
            }
        }

        for (const auto & seed : seeds) {
            const int sx = static_cast<int>(seed.first);
            const int sy = static_cast<int>(seed.second);
            const int min_x = std::max(0, sx - infl_cells);
            const int max_x = std::min(static_cast<int>(width) - 1, sx + infl_cells);
            const int min_y = std::max(0, sy - infl_cells);
            const int max_y = std::min(static_cast<int>(height) - 1, sy + infl_cells);

            for (int y = min_y; y <= max_y; ++y) {
                for (int x = min_x; x <= max_x; ++x) {
                    const double dist_m = std::hypot(
                        static_cast<double>(x - sx),
                        static_cast<double>(y - sy)) * resolution;
                    if (dist_m > config_.inflation_radius) {
                        continue;
                    }
                    const double t = config_.inflation_radius > 1.0e-9 ?
                        std::clamp(dist_m / config_.inflation_radius, 0.0, 1.0) : 0.0;
                    const unsigned char cost = static_cast<unsigned char>(
                        std::lround(static_cast<double>(max_cost) * (1.0 - t)));
                    const unsigned int ux = static_cast<unsigned int>(x);
                    const unsigned int uy = static_cast<unsigned int>(y);
                    if (cost > mask->getCost(ux, uy)) {
                        mask->setCost(ux, uy, cost);
                    }
                }
            }
            if (lethal_cost > mask->getCost(seed.first, seed.second)) {
                mask->setCost(seed.first, seed.second, static_cast<unsigned char>(lethal_cost));
            }
        }
    }
};

}  // namespace origincar_nav_standalone
