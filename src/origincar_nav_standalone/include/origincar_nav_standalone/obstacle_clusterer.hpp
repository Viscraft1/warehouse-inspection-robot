#pragma once

#include <cmath>
#include <queue>
#include <vector>

#include "origincar_nav_standalone/costmap_types.hpp"

namespace origincar_nav_standalone {

class ObstacleClusterer {
public:
    struct Config {
        bool enabled = true;
        double cluster_radius = 0.20;
    };

    void configure(const Config & config) { config_ = config; }
    const Config & config() const { return config_; }

    std::vector<Point2D> cluster(const std::vector<Point2D> & points) const {
        if (!config_.enabled || points.size() <= 1 || config_.cluster_radius <= 0.0) {
            return points;
        }

        std::vector<Point2D> centers;
        centers.reserve(points.size());
        std::vector<bool> visited(points.size(), false);
        const double radius_sq = config_.cluster_radius * config_.cluster_radius;

        for (size_t i = 0; i < points.size(); ++i) {
            if (visited[i]) continue;

            std::queue<size_t> q;
            q.push(i);
            visited[i] = true;
            double sum_x = 0.0;
            double sum_y = 0.0;
            size_t count = 0;

            while (!q.empty()) {
                const size_t current = q.front();
                q.pop();
                sum_x += points[current].x;
                sum_y += points[current].y;
                ++count;

                for (size_t j = 0; j < points.size(); ++j) {
                    if (visited[j]) continue;
                    const double dx = points[current].x - points[j].x;
                    const double dy = points[current].y - points[j].y;
                    if (dx * dx + dy * dy <= radius_sq) {
                        visited[j] = true;
                        q.push(j);
                    }
                }
            }

            centers.push_back({sum_x / static_cast<double>(count),
                               sum_y / static_cast<double>(count)});
        }

        return centers;
    }

private:
    Config config_;
};

}  // namespace origincar_nav_standalone
