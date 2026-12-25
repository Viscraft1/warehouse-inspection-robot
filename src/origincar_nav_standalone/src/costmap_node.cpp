#include <chrono>
#include <algorithm>
#include <cctype>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "origincar_nav_standalone/costmap_builder.hpp"
#include "origincar_nav_standalone/costmap_converter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace origincar_nav_standalone {

class CostmapNode : public rclcpp::Node {
public:
    CostmapNode() : Node("costmap_node") {
        // 参数
        declare_parameter("map_yaml", "");
        declare_parameter("keepout_yaml", "");
        declare_parameter("map_frame", "map");
        declare_parameter("robot_frame", "base_footprint");
        declare_parameter("transform_tolerance", 0.2);
        declare_parameter("update_frequency", 10.0);
        declare_parameter("score_topic", "/laser_predictive_localizer/score");
        declare_parameter("score_timeout", 1.0);
        // Layer参数
        declare_parameter("static_map.inflation_radius", 0.10);
        declare_parameter("static_map.cost_scaling_factor", 1.0);
        declare_parameter("keepout.inflation_radius", 0.0);
        declare_parameter("keepout.lethal_cost", 254);
        declare_parameter("keepout.max_cost", 254);
        declare_parameter("wall_filter.clearance_radius", 0.15);
        declare_parameter("obstacle_range_offset.distance", 0.04);
        declare_parameter("evidence.decay", 1);
        declare_parameter("evidence.increment", 15);
        declare_parameter("evidence.threshold", 40);
        declare_parameter("evidence.min_score", 0.35);
        declare_parameter("evidence.score_scale", 1.0);
        declare_parameter("obstacle_clustering.enabled", true);
        declare_parameter("obstacle_clustering.cluster_radius", 0.20);
        declare_parameter("cone_inflation.inflation_radius", 0.15);
        declare_parameter("cone_inflation.lethal_radius", -1.0);
        declare_parameter("cone_inflation.cost_scaling_factor", 0.5);
        declare_parameter("cone_inflation.max_cost", 100);
        declare_parameter("cone_inflation.min_cost", 0);
        declare_parameter("cone_memory.enabled", true);
        declare_parameter("cone_memory.command_topic", "/cone_memory_command");
        declare_parameter("cone_memory.status_topic", "/cone_memory_status");
        declare_parameter("cone_memory.scan_duration", 5.0);
        declare_parameter("cone_memory.activation_radius", 0.36);
        declare_parameter("cone_memory.merge_radius", 0.10);
        declare_parameter("cone_memory.keep_stored_cones_in_costmap", true);
        declare_parameter("cone_memory.persistent_evidence.decay", 0);
        declare_parameter("cone_memory.persistent_evidence.increment", 70);
        declare_parameter("cone_memory.persistent_evidence.threshold", 100);
        declare_parameter("cone_memory.persistent_evidence.min_score", 0.35);
        declare_parameter("cone_memory.persistent_evidence.score_scale", 1.0);

        // 特殊膨胀区域: 预先声明参数槽位 (最多20个区域)
        // YAML 中通过 cone_inflation.special_zones.sz_0, sz_1, ... 配置
        for (int i = 0; i < 20; ++i) {
            declare_parameter("cone_inflation.special_zones.sz_" + std::to_string(i),
                              std::vector<double>{});
        }

        CostmapBuilder::Config config;
        get_parameter("map_yaml", config.map_yaml);
        get_parameter("keepout_yaml", config.keepout_yaml);
        get_parameter("map_frame", config.map_frame);
        get_parameter("robot_frame", config.robot_frame);
        get_parameter("transform_tolerance", config.transform_tolerance);
        get_parameter("score_topic", config.score_topic);
        get_parameter("score_timeout", score_timeout_);
        get_parameter("static_map.inflation_radius", config.static_map.inflation_radius);
        get_parameter("static_map.cost_scaling_factor", config.static_map.cost_scaling_factor);
        get_parameter("keepout.inflation_radius", config.keepout.inflation_radius);
        get_parameter("keepout.lethal_cost", config.keepout.lethal_cost);
        get_parameter("keepout.max_cost", config.keepout.max_cost);
        get_parameter("wall_filter.clearance_radius", config.wall_filter.clearance_radius);
        get_parameter("obstacle_range_offset.distance", config.obstacle_range_offset.distance);
        get_parameter("evidence.decay", config.evidence.decay);
        get_parameter("evidence.increment", config.evidence.increment);
        get_parameter("evidence.threshold", config.evidence.threshold);
        get_parameter("evidence.min_score", config.evidence.min_score);
        get_parameter("evidence.score_scale", config.evidence.score_scale);
        get_parameter("obstacle_clustering.enabled", config.obstacle_clustering.enabled);
        get_parameter("obstacle_clustering.cluster_radius", config.obstacle_clustering.cluster_radius);
        get_parameter("cone_inflation.inflation_radius", config.cone_inflation.inflation_radius);
        get_parameter("cone_inflation.lethal_radius", config.cone_inflation.lethal_radius);
        get_parameter("cone_inflation.cost_scaling_factor", config.cone_inflation.cost_scaling_factor);
        get_parameter("cone_inflation.max_cost", config.cone_inflation.max_cost);
        get_parameter("cone_inflation.min_cost", config.cone_inflation.min_cost);
        get_parameter("cone_memory.enabled", config.cone_memory.enabled);
        get_parameter("cone_memory.command_topic", cone_memory_command_topic_);
        get_parameter("cone_memory.status_topic", cone_memory_status_topic_);
        get_parameter("cone_memory.scan_duration", cone_memory_scan_duration_);
        get_parameter("cone_memory.activation_radius", config.cone_memory.activation_radius);
        get_parameter("cone_memory.merge_radius", config.cone_memory.merge_radius);
        get_parameter(
            "cone_memory.keep_stored_cones_in_costmap",
            config.cone_memory.keep_stored_cones_in_costmap);
        config.cone_memory.persistent_evidence = config.evidence;
        get_parameter(
            "cone_memory.persistent_evidence.decay",
            config.cone_memory.persistent_evidence.decay);
        get_parameter(
            "cone_memory.persistent_evidence.increment",
            config.cone_memory.persistent_evidence.increment);
        get_parameter(
            "cone_memory.persistent_evidence.threshold",
            config.cone_memory.persistent_evidence.threshold);
        get_parameter(
            "cone_memory.persistent_evidence.min_score",
            config.cone_memory.persistent_evidence.min_score);
        get_parameter(
            "cone_memory.persistent_evidence.score_scale",
            config.cone_memory.persistent_evidence.score_scale);
        cone_memory_enabled_ = config.cone_memory.enabled;
        map_frame_ = config.map_frame;
        robot_frame_ = config.robot_frame;
        transform_tolerance_ = config.transform_tolerance;

        // 读取特殊膨胀区域 (cone_inflation.special_zones.sz_0, sz_1, ...)
        // 每个区域格式: [center_x, center_y, zone_radius, inflation_radius,
        //                lethal_radius, max_cost, min_cost, cost_scaling_factor]
        for (int i = 0; i < 20; ++i) {
            std::string sz_key = "cone_inflation.special_zones.sz_" + std::to_string(i);
            if (!has_parameter(sz_key)) break;
            std::vector<double> zd;
            get_parameter(sz_key, zd);
            if (zd.size() < 8) {
                RCLCPP_WARN(get_logger(), "%s 参数不足8个元素, 跳过", sz_key.c_str());
                continue;
            }
            SpecialZone sz;
            sz.center_x = zd[0];
            sz.center_y = zd[1];
            sz.zone_radius = zd[2];
            sz.inflation_radius = zd[3];
            sz.lethal_radius = zd[4];
            sz.max_cost = static_cast<int>(zd[5]);
            sz.min_cost = static_cast<int>(zd[6]);
            sz.cost_scaling_factor = zd[7];
            config.cone_inflation.special_zones.push_back(sz);
            RCLCPP_INFO(get_logger(),
                "加载特殊膨胀区域 sz_%d: center=(%.2f,%.2f) zone_r=%.2f "
                "infl_r=%.2f lethal_r=%.2f max=%d min=%d sf=%.2f",
                i, sz.center_x, sz.center_y, sz.zone_radius,
                sz.inflation_radius, sz.lethal_radius,
                sz.max_cost, sz.min_cost, sz.cost_scaling_factor);
        }

        // 初始化
        builder_.initialize(config);

        // TF
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 订阅
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                latest_scan_ = msg;
                latest_scan_time_ = now();
            });
        score_sub_ = create_subscription<std_msgs::msg::Float32>(
            config.score_topic, 10,
            [this](const std_msgs::msg::Float32::SharedPtr msg) {
                latest_match_score_ = msg->data;
                latest_score_time_ = now();
            });
        cone_memory_command_sub_ = create_subscription<std_msgs::msg::String>(
            cone_memory_command_topic_, 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                handleConeMemoryCommand(msg->data);
            });

        // 发布
        costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 1);
        cone_memory_status_pub_ =
            create_publisher<std_msgs::msg::String>(cone_memory_status_topic_, 10);
        localization_score_pub_ =
            create_publisher<std_msgs::msg::Float32>("/localization_score", 10);
        debug_match_score_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/match_score", 10);
        debug_min_score_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/min_score", 10);
        debug_evidence_weight_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/evidence_weight", 10);
        debug_score_scale_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/score_scale", 10);
        debug_increment_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/increment", 10);
        debug_threshold_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/threshold", 10);
        debug_candidate_count_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/candidate_count", 10);
        debug_confirmed_count_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/confirmed_cones", 10);
        debug_inflation_count_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/inflation_centers", 10);
        debug_max_evidence_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/max_evidence", 10);
        debug_stored_cones_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/stored_cones", 10);
        debug_using_persistent_pub_ =
            create_publisher<std_msgs::msg::Float32>("/costmap_debug/using_persistent_evidence", 10);

        // 定时器
        double freq = 10.0;
        get_parameter("update_frequency", freq);
        timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / freq)),
            [this]() { updateAndPublish(); });
    }

private:
    void updateAndPublish() {
        if (cone_scan_active_ && cone_scan_deadline_ && now() >= *cone_scan_deadline_) {
            cone_scan_active_ = false;
            cone_scan_deadline_.reset();
            publishConeMemoryStatus("scan_done");
        }

        if (!latest_scan_) return;
        double match_score = 0.0;
        if (latest_score_time_ &&
            (score_timeout_ <= 0.0 || (now() - *latest_score_time_).seconds() < score_timeout_))
        {
            match_score = latest_match_score_;
        }

        // 发布定位匹配得分，供 rqt_plot 等工具监听
        {
            auto msg = std_msgs::msg::Float32();
            msg.data = static_cast<float>(match_score);
            localization_score_pub_->publish(msg);
        }

        const auto robot_position = lookupRobotPosition();
        builder_.update(latest_scan_, *tf_buffer_, match_score, robot_position);
        if (cone_scan_active_) {
            builder_.rememberLastInflationCenters();
        }
        publishDebugTelemetry(builder_.getLastTelemetry(), builder_.getStoredCones().size());

        // 发布 OccupancyGrid
        auto grid = costmapToOccupancyGrid(*builder_.getCostmap(), now(), map_frame_);
        costmap_pub_->publish(grid);
    }

    static std::string normalizeCommand(std::string command) {
        command.erase(command.begin(), std::find_if(command.begin(), command.end(), [](unsigned char ch) {
            return !std::isspace(ch);
        }));
        command.erase(std::find_if(command.rbegin(), command.rend(), [](unsigned char ch) {
            return !std::isspace(ch);
        }).base(), command.end());
        std::transform(command.begin(), command.end(), command.begin(), [](unsigned char ch) {
            return static_cast<char>(std::tolower(ch));
        });
        return command;
    }

    void handleConeMemoryCommand(const std::string & raw_command) {
        const auto command = normalizeCommand(raw_command);
        if (!cone_memory_enabled_) {
            RCLCPP_WARN(get_logger(), "cone_memory is disabled, ignoring command '%s'", command.c_str());
            publishConeMemoryStatus("disabled");
            return;
        }

        if (command == "scan" || command == "start") {
            startConeScan(false);
        } else if (command == "rescan" || command == "restart") {
            startConeScan(true);
        } else if (command == "stop") {
            cone_scan_active_ = false;
            cone_scan_deadline_.reset();
            publishConeMemoryStatus("scan_stopped");
        } else if (command == "clear") {
            cone_scan_active_ = false;
            cone_scan_deadline_.reset();
            builder_.clearStoredCones();
            publishConeMemoryStatus("cleared");
        } else if (command == "status") {
            publishConeMemoryStatus("status");
        } else {
            RCLCPP_WARN(
                get_logger(),
                "Unknown cone memory command '%s'; use scan/start/rescan/stop/clear/status",
                raw_command.c_str());
            publishConeMemoryStatus("unknown_command");
        }
    }

    void startConeScan(bool clear_first) {
        if (clear_first) {
            builder_.clearStoredCones();
        }
        cone_scan_active_ = true;
        if (cone_memory_scan_duration_ > 0.0) {
            cone_scan_deadline_ =
                now() + rclcpp::Duration::from_seconds(cone_memory_scan_duration_);
        } else {
            cone_scan_deadline_.reset();
        }
        publishConeMemoryStatus(clear_first ? "rescan_started" : "scan_started");
    }

    std::optional<Point2D> lookupRobotPosition() {
        try {
            auto tf = tf_buffer_->lookupTransform(
                map_frame_, robot_frame_, tf2::TimePointZero,
                tf2::durationFromSec(transform_tolerance_));
            return Point2D{
                tf.transform.translation.x,
                tf.transform.translation.y};
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", ex.what());
            return std::nullopt;
        }
    }

    void publishConeMemoryStatus(const std::string & event) {
        if (!cone_memory_status_pub_) {
            return;
        }
        std_msgs::msg::String msg;
        std::ostringstream ss;
        ss << event
           << " scan_active=" << (cone_scan_active_ ? "true" : "false")
           << " stored_cones=" << builder_.getStoredCones().size()
           << " persistent_evidence=" << (builder_.usingPersistentEvidence() ? "true" : "false");
        msg.data = ss.str();
        cone_memory_status_pub_->publish(msg);
    }

    static void publishFloat(
        const rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr & pub, double value)
    {
        if (!pub) {
            return;
        }
        std_msgs::msg::Float32 msg;
        msg.data = static_cast<float>(value);
        pub->publish(msg);
    }

    void publishDebugTelemetry(const CostmapBuilder::Telemetry & telemetry, size_t stored_cones) {
        publishFloat(debug_match_score_pub_, telemetry.match_score);
        publishFloat(debug_min_score_pub_, telemetry.min_score);
        publishFloat(debug_evidence_weight_pub_, telemetry.evidence_weight);
        publishFloat(debug_score_scale_pub_, telemetry.score_scale);
        publishFloat(debug_increment_pub_, telemetry.increment);
        publishFloat(debug_threshold_pub_, telemetry.threshold);
        publishFloat(debug_candidate_count_pub_, telemetry.candidate_count);
        publishFloat(debug_confirmed_count_pub_, telemetry.confirmed_cone_count);
        publishFloat(debug_inflation_count_pub_, telemetry.inflation_center_count);
        publishFloat(debug_max_evidence_pub_, telemetry.max_evidence);
        publishFloat(debug_stored_cones_pub_, static_cast<double>(stored_cones));
        publishFloat(debug_using_persistent_pub_, telemetry.using_persistent_evidence ? 1.0 : 0.0);

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "cone_debug score=%.3f min=%.3f scale=%.3f weight=%.3f inc=%d thr=%d cand=%d confirmed=%d infl=%d max=%d stored=%zu persistent=%s",
            telemetry.match_score, telemetry.min_score, telemetry.score_scale, telemetry.evidence_weight,
            telemetry.increment, telemetry.threshold, telemetry.candidate_count,
            telemetry.confirmed_cone_count, telemetry.inflation_center_count,
            telemetry.max_evidence, stored_cones,
            telemetry.using_persistent_evidence ? "true" : "false");
    }

    CostmapBuilder builder_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr score_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cone_memory_command_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cone_memory_status_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr localization_score_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_match_score_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_min_score_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_evidence_weight_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_score_scale_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_increment_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_threshold_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_candidate_count_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_confirmed_count_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_inflation_count_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_max_evidence_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_stored_cones_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr debug_using_persistent_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
    rclcpp::Time latest_scan_time_;
    double latest_match_score_ = 0.0;
    double score_timeout_ = 1.0;
    std::optional<rclcpp::Time> latest_score_time_;
    std::optional<rclcpp::Time> cone_scan_deadline_;
    bool cone_scan_active_ = false;
    bool cone_memory_enabled_ = true;
    double cone_memory_scan_duration_ = 5.0;
    std::string cone_memory_command_topic_ = "/cone_memory_command";
    std::string cone_memory_status_topic_ = "/cone_memory_status";
    std::string map_frame_ = "map";
    std::string robot_frame_ = "base_footprint";
    double transform_tolerance_ = 0.2;
};

}  // namespace origincar_nav_standalone

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<origincar_nav_standalone::CostmapNode>());
    rclcpp::shutdown();
    return 0;
}
