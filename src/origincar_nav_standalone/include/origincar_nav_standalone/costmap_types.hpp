#pragma once

#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace origincar_nav_standalone {

namespace CostValue {
    constexpr unsigned char FREE_SPACE = 0;
    constexpr unsigned char NO_INFORMATION = 255;
    constexpr unsigned char LETHAL_OBSTACLE = 254;
    constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
}

struct Point2D { double x = 0.0; double y = 0.0; };
struct Pose2D { double x = 0.0; double y = 0.0; double yaw = 0.0; };

/// 特殊膨胀区域: 区域内锥桶使用不同于全局的膨胀参数
struct SpecialZone {
    double center_x = 0.0;           // 区域中心 x (m)
    double center_y = 0.0;           // 区域中心 y (m)
    double zone_radius = 0.0;        // 区域半径 (m), 锥桶在此范围内使用本组膨胀参数
    double inflation_radius = 0.36;  // 该区域内膨胀总半径 (m)
    double lethal_radius = -1.0;     // 该区域内核心致命区半径 (m), <0 表示使用1格
    double cost_scaling_factor = 0.5;
    int max_cost = 254;
    int min_cost = 150;
};

}  // namespace origincar_nav_standalone
