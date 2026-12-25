#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "origincar_nav_standalone/cone_inflation_layer.hpp"
#include "origincar_nav_standalone/evidence_grid.hpp"
#include "origincar_nav_standalone/keepout_mask_layer.hpp"
#include "origincar_nav_standalone/obstacle_clusterer.hpp"
#include "origincar_nav_standalone/scan_processor.hpp"
#include "origincar_nav_standalone/static_map_layer.hpp"
#include "origincar_nav_standalone/wall_filter.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

namespace origincar_nav_standalone {

class CostmapBuilder {
public:
    struct Telemetry {
        double match_score = 0.0;
        double evidence_weight = 0.0;
        double min_score = 0.0;
        double score_scale = 1.0;
        int increment = 0;
        int threshold = 0;
        int candidate_count = 0;
        int confirmed_cone_count = 0;
        int inflation_center_count = 0;
        int max_evidence = 0;
        bool using_persistent_evidence = false;
    };

    struct ConeMemoryConfig {
        bool enabled = false;
        double activation_radius = 0.36;
        double merge_radius = 0.10;
        bool keep_stored_cones_in_costmap = true;
        EvidenceGrid::Config persistent_evidence{};
    };

    struct Config {
        std::string map_yaml;
        std::string keepout_yaml;
        std::string map_frame = "map";
        std::string robot_frame = "base_footprint";
        double transform_tolerance = 0.2;
        StaticMapLayer::Config static_map{};
        KeepoutMaskLayer::Config keepout{};
        WallFilterConfig wall_filter{};
        ObstacleRangeOffsetConfig obstacle_range_offset{};
        EvidenceGrid::Config evidence{};
        ConeInflationLayer::Config cone_inflation{};
        ObstacleClusterer::Config obstacle_clustering{};
        ConeMemoryConfig cone_memory{};
        std::string score_topic = "/laser_predictive_localizer/score";
    };

    void initialize(const Config & config) {
        config_ = config;
        // Layer 1: 静态地图(含膨胀)
        StaticMapLayer::Config sc = config.static_map;
        sc.yaml_path = config.map_yaml;
        static_layer_.load(sc);

        // Layer 2: 禁行区
        KeepoutMaskLayer::Config keepout_config = config.keepout;
        keepout_config.yaml_path = config.keepout_yaml;
        keepout_layer_.load(keepout_config);

        // 证据网格初始化(与静态地图同尺寸)
        auto cm = static_layer_.costmap();
        evidence_grid_.initialize(cm->getSizeInCellsX(), cm->getSizeInCellsY(),
                                   cm->getResolution(), cm->getOriginX(), cm->getOriginY());
        evidence_grid_.configure(config.evidence);

        obstacle_clusterer_.configure(config.obstacle_clustering);
        cone_inflation_.configure(config.cone_inflation);

        // 初始融合: Layer1 + Layer2
        fused_ = std::make_shared<nav2_costmap_2d::Costmap2D>(*static_layer_.costmap());
        keepout_layer_.fuseWith(*fused_);
    }

    // 每帧调用
    // scan: 雷达数据
    // tf_buffer: TF缓冲(用于查 map->laser_link 和 map->base_footprint)
    // match_score: 激光定位匹配得分，无有效数据时传0
    void update(const sensor_msgs::msg::LaserScan::SharedPtr scan,
                tf2_ros::Buffer & tf_buffer,
                double match_score,
                const std::optional<Point2D> & robot_position = std::nullopt)
    {
        if (!scan) return;

        // Step 1: 雷达点转到map坐标系(不过滤)
        auto map_points = scanToMap(scan, tf_buffer, config_.map_frame, config_.transform_tolerance);

        // Step 2: 墙体过滤
        auto candidates = filterWallPoints(
            map_points, *static_layer_.costmap(), *static_layer_.rawCostmap(), config_.wall_filter);
        if (auto laser_origin = laserOriginToMap(
                scan, tf_buffer, config_.map_frame, config_.transform_tolerance))
        {
            candidates = extendCandidatesFromLaser(
                candidates, *laser_origin, *static_layer_.costmap(), config_.obstacle_range_offset);
        }

        // Step 3: 证据累加网格更新
        last_using_persistent_evidence_ = isInsideConeMemoryRange(robot_position);
        const auto evidence_config =
            last_using_persistent_evidence_ ?
            config_.cone_memory.persistent_evidence :
            config_.evidence;

        evidence_grid_.decayAll(evidence_config.decay);
        double w = scoreToWeight(
            match_score, evidence_config.min_score, evidence_config.score_scale);
        evidence_grid_.addEvidence(candidates, w, evidence_config.increment);
        auto confirmed_cones = evidence_grid_.getConfirmedCones(evidence_config.threshold);
        auto inflation_centers = obstacle_clusterer_.cluster(confirmed_cones);
        last_inflation_centers_ = inflation_centers;
        last_telemetry_.match_score = match_score;
        last_telemetry_.evidence_weight = w;
        last_telemetry_.min_score = evidence_config.min_score;
        last_telemetry_.score_scale = evidence_config.score_scale;
        last_telemetry_.increment = evidence_config.increment;
        last_telemetry_.threshold = evidence_config.threshold;
        last_telemetry_.candidate_count = static_cast<int>(candidates.size());
        last_telemetry_.confirmed_cone_count = static_cast<int>(confirmed_cones.size());
        last_telemetry_.inflation_center_count = static_cast<int>(inflation_centers.size());
        last_telemetry_.max_evidence = static_cast<int>(evidence_grid_.getMaxEvidence());
        last_telemetry_.using_persistent_evidence = last_using_persistent_evidence_;

        std::vector<Point2D> cone_centers = inflation_centers;
        if (config_.cone_memory.enabled && config_.cone_memory.keep_stored_cones_in_costmap) {
            cone_centers.insert(cone_centers.end(), stored_cones_.begin(), stored_cones_.end());
        }

        // Step 4: 锥桶膨胀
        nav2_costmap_2d::Costmap2D cone_layer(
            fused_->getSizeInCellsX(), fused_->getSizeInCellsY(),
            fused_->getResolution(), fused_->getOriginX(), fused_->getOriginY());
        cone_inflation_.inflate(cone_centers, cone_layer);

        // Step 6: 三层融合 = Layer1 + Layer2 + Layer3
        // 重建fused: 从静态地图开始, 叠加禁行区, 叠加锥桶
        *fused_ = *static_layer_.costmap();
        keepout_layer_.fuseWith(*fused_);
        // OR融合锥桶层
        for (unsigned int y = 0; y < fused_->getSizeInCellsY(); ++y) {
            for (unsigned int x = 0; x < fused_->getSizeInCellsX(); ++x) {
                unsigned char c = cone_layer.getCost(x, y);
                if (c > fused_->getCost(x, y)) {
                    fused_->setCost(x, y, c);
                }
            }
        }
    }

    std::shared_ptr<nav2_costmap_2d::Costmap2D> getCostmap() const { return fused_; }
    const EvidenceGrid & getEvidenceGrid() const { return evidence_grid_; }
    const std::vector<Point2D> & getLastInflationCenters() const { return last_inflation_centers_; }
    const std::vector<Point2D> & getStoredCones() const { return stored_cones_; }
    bool usingPersistentEvidence() const { return last_using_persistent_evidence_; }
    const Telemetry & getLastTelemetry() const { return last_telemetry_; }

    void rememberLastInflationCenters() {
        rememberCones(last_inflation_centers_);
    }

    void rememberCones(const std::vector<Point2D> & cones) {
        if (!config_.cone_memory.enabled) {
            return;
        }

        const double merge_radius = std::max(config_.cone_memory.merge_radius, 0.0);
        const double merge_radius_sq = merge_radius * merge_radius;
        for (const auto & cone : cones) {
            if (merge_radius <= 0.0) {
                stored_cones_.push_back(cone);
                stored_cone_hits_.push_back(1);
                continue;
            }

            auto nearest = stored_cones_.end();
            double nearest_dist_sq = merge_radius_sq;
            for (auto it = stored_cones_.begin(); it != stored_cones_.end(); ++it) {
                const double dx = it->x - cone.x;
                const double dy = it->y - cone.y;
                const double dist_sq = dx * dx + dy * dy;
                if (dist_sq <= nearest_dist_sq) {
                    nearest = it;
                    nearest_dist_sq = dist_sq;
                }
            }

            if (nearest == stored_cones_.end()) {
                stored_cones_.push_back(cone);
                stored_cone_hits_.push_back(1);
                continue;
            }

            const auto idx = static_cast<size_t>(std::distance(stored_cones_.begin(), nearest));
            const unsigned int hits = idx < stored_cone_hits_.size() ? stored_cone_hits_[idx] : 1;
            const double next_hits = static_cast<double>(hits + 1);
            nearest->x = (nearest->x * static_cast<double>(hits) + cone.x) / next_hits;
            nearest->y = (nearest->y * static_cast<double>(hits) + cone.y) / next_hits;
            if (idx < stored_cone_hits_.size()) {
                stored_cone_hits_[idx] = hits + 1;
            }
        }
    }

    void clearStoredCones() {
        stored_cones_.clear();
        stored_cone_hits_.clear();
    }

private:
    bool isInsideConeMemoryRange(const std::optional<Point2D> & robot_position) const {
        if (!config_.cone_memory.enabled || !robot_position ||
            config_.cone_memory.activation_radius <= 0.0)
        {
            return false;
        }

        const double radius_sq =
            config_.cone_memory.activation_radius * config_.cone_memory.activation_radius;
        return std::any_of(stored_cones_.begin(), stored_cones_.end(), [&](const Point2D & cone) {
            const double dx = robot_position->x - cone.x;
            const double dy = robot_position->y - cone.y;
            return dx * dx + dy * dy <= radius_sq;
        });
    }

    Config config_;
    StaticMapLayer static_layer_;
    KeepoutMaskLayer keepout_layer_;
    EvidenceGrid evidence_grid_;
    ObstacleClusterer obstacle_clusterer_;
    ConeInflationLayer cone_inflation_;
    std::shared_ptr<nav2_costmap_2d::Costmap2D> fused_;
    std::vector<Point2D> last_inflation_centers_;
    std::vector<Point2D> stored_cones_;
    std::vector<unsigned int> stored_cone_hits_;
    bool last_using_persistent_evidence_ = false;
    Telemetry last_telemetry_{};
};

}  // namespace origincar_nav_standalone
