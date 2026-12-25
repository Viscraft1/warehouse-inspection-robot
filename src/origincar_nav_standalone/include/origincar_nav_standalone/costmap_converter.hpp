#pragma once

#include <algorithm>
#include <memory>
#include <string>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/time.hpp"

namespace origincar_nav_standalone {

// OccupancyGrid -> Costmap2D
// 遵循 Nav2 costmap_2d 标准映射约定(见技术方案 §10.3)
inline std::shared_ptr<nav2_costmap_2d::Costmap2D> occupancyGridToCostmap(
    const nav_msgs::msg::OccupancyGrid::SharedPtr & grid) {
    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(
        grid->info.width,
        grid->info.height,
        grid->info.resolution,
        grid->info.origin.position.x,
        grid->info.origin.position.y);

    unsigned char * data = costmap->getCharMap();
    for (size_t i = 0; i < grid->data.size(); ++i) {
        int8_t occ = grid->data[i];
        if (occ == -1) {
            data[i] = nav2_costmap_2d::NO_INFORMATION;        // 255
        } else if (occ == 0) {
            data[i] = nav2_costmap_2d::FREE_SPACE;            // 0
        } else if (occ >= 100) {
            data[i] = nav2_costmap_2d::LETHAL_OBSTACLE;       // 254
        } else {
            // [1, 99] -> [1, 252] 按比例
            data[i] = static_cast<unsigned char>(
                std::min(252, static_cast<int>(occ * 252 / 99)));
        }
    }
    return costmap;
}

// Costmap2D -> OccupancyGrid (costmap_node 发布用)
inline nav_msgs::msg::OccupancyGrid costmapToOccupancyGrid(
    const nav2_costmap_2d::Costmap2D & costmap,
    const rclcpp::Time & stamp,
    const std::string & frame_id = "map") {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp;
    grid.header.frame_id = frame_id;
    grid.info.resolution = costmap.getResolution();
    grid.info.width = costmap.getSizeInCellsX();
    grid.info.height = costmap.getSizeInCellsY();
    grid.info.origin.position.x = costmap.getOriginX();
    grid.info.origin.position.y = costmap.getOriginY();
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    const unsigned char * data = costmap.getCharMap();
    grid.data.resize(costmap.getSizeInCellsX() * costmap.getSizeInCellsY());
    for (size_t i = 0; i < grid.data.size(); ++i) {
        unsigned char c = data[i];
        if (c == nav2_costmap_2d::NO_INFORMATION) {
            grid.data[i] = -1;
        } else if (c == nav2_costmap_2d::FREE_SPACE) {
            grid.data[i] = 0;
        } else if (c >= nav2_costmap_2d::LETHAL_OBSTACLE) {
            grid.data[i] = 100;
        } else {
            grid.data[i] = static_cast<int8_t>(
                std::min(99, static_cast<int>(c * 99 / 253)));
        }
    }
    return grid;
}

}  // namespace origincar_nav_standalone
