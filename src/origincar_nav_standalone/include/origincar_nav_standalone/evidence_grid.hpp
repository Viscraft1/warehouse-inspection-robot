#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "origincar_nav_standalone/costmap_types.hpp"
#include "origincar_nav_standalone/wall_filter.hpp"

namespace origincar_nav_standalone {

class EvidenceGrid {
public:
    struct Config {
        int decay = 1;               // 每帧衰减量
        int increment = 15;          // 每次观测加分量
        int threshold = 40;          // 确认阈值
        double min_score = 0.35;     // 低于此定位匹配得分时不增加证据
        double score_scale = 1.0;    // 定位匹配得分到证据权重的比例系数
    };

    void initialize(unsigned int width, unsigned int height,
                    double resolution, double origin_x, double origin_y) {
        width_ = width;
        height_ = height;
        resolution_ = resolution;
        origin_x_ = origin_x;
        origin_y_ = origin_y;
        grid_.assign(static_cast<size_t>(width) * height, 0);
    }

    void configure(const Config & config) { config_ = config; }
    const Config & config() const { return config_; }

    // 3a: 全网格衰减
    void decayAll() {
        decayAll(config_.decay);
    }

    void decayAll(int decay) {
        decay = std::max(0, decay);
        if (decay == 0) {
            return;
        }
        for (auto & v : grid_) {
            v = (v > decay) ? (v - decay) : 0;
        }
    }

    // 3c: 候选点加分 (权重 w 已由调用方计算)
    void addEvidence(const std::vector<ConeCandidate> & candidates, double weight) {
        addEvidence(candidates, weight, config_.increment);
    }

    void addEvidence(
        const std::vector<ConeCandidate> & candidates, double weight, int increment)
    {
        if (weight <= 0.0 || increment <= 0) {
            return;
        }
        int inc = static_cast<int>(increment * weight);
        if (inc < 1) inc = 1;
        for (const auto & c : candidates) {
            size_t idx = static_cast<size_t>(c.grid_y) * width_ + c.grid_x;
            if (idx < grid_.size()) {
                grid_[idx] = static_cast<unsigned char>(std::min(255, grid_[idx] + inc));
            }
        }
    }

    // 3d: 阈值判断, 返回确认锥桶的世界坐标集合
    std::vector<Point2D> getConfirmedCones() const {
        return getConfirmedCones(config_.threshold);
    }

    std::vector<Point2D> getConfirmedCones(int threshold) const {
        std::vector<Point2D> cones;
        for (unsigned int y = 0; y < height_; ++y) {
            for (unsigned int x = 0; x < width_; ++x) {
                if (grid_[y * width_ + x] >= threshold) {
                    double wx = origin_x_ + (x + 0.5) * resolution_;
                    double wy = origin_y_ + (y + 0.5) * resolution_;
                    cones.push_back({wx, wy});
                }
            }
        }
        return cones;
    }

    // 调试用
    unsigned char getEvidence(unsigned int x, unsigned int y) const {
        return grid_[y * width_ + x];
    }

    unsigned char getMaxEvidence() const {
        if (grid_.empty()) {
            return 0;
        }
        return *std::max_element(grid_.begin(), grid_.end());
    }

private:
    std::vector<unsigned char> grid_;  // 0~255
    unsigned int width_ = 0;
    unsigned int height_ = 0;
    double resolution_ = 0.03;
    double origin_x_ = 0.0;
    double origin_y_ = 0.0;
    Config config_;
};

inline double scoreToWeight(double match_score, double min_score, double score_scale) {
    if (!std::isfinite(match_score) || !std::isfinite(min_score) ||
        !std::isfinite(score_scale) || score_scale <= 0.0 || match_score < min_score)
    {
        return 0.0;
    }
    return std::clamp(match_score * score_scale, 0.0, 1.0);
}

}  // namespace origincar_nav_standalone
