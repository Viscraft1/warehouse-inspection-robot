#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "yaml-cpp/yaml.h"

namespace origincar_nav_standalone {

struct PGMImage {
    unsigned int width = 0;
    unsigned int height = 0;
    std::vector<unsigned char> pixels;
};

inline PGMImage loadPGM(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) {
        throw std::runtime_error("Cannot open PGM: " + path);
    }
    std::string magic;
    f >> magic;
    if (magic != "P5" && magic != "P2") {
        throw std::runtime_error("Unsupported PGM magic: " + magic);
    }
    f >> std::ws;
    while (f.peek() == '#') { f.ignore(1024, '\n'); f >> std::ws; }
    PGMImage img;
    int max_val;
    f >> img.width >> img.height >> max_val;
    f.get();  // 读取换行符
    img.pixels.resize(img.width * img.height);
    if (magic == "P5") {
        f.read(reinterpret_cast<char*>(img.pixels.data()), img.pixels.size());
    } else {
        for (auto& p : img.pixels) { int v; f >> v; p = static_cast<unsigned char>(v); }
    }
    return img;
}

class StaticMapLayer {
public:
    struct Config {
        std::string yaml_path;
        double occupied_thresh = 0.65;
        double free_thresh = 0.25;
        double inflation_radius = 0.10;     // 静态地图膨胀半径(m)
        double cost_scaling_factor = 1.0;   // 膨胀衰减系数
    };

    void load(const Config& config) {
        config_ = config;
        YAML::Node y = YAML::LoadFile(config.yaml_path);
        std::string pgm_name = y["image"].as<std::string>();
        double resolution = y["resolution"].as<double>();
        double ox = y["origin"][0].as<double>();
        double oy = y["origin"][1].as<double>();
        double occ_t = y["occupied_thresh"] ? y["occupied_thresh"].as<double>() : config.occupied_thresh;
        double free_t = y["free_thresh"] ? y["free_thresh"].as<double>() : config.free_thresh;

        std::string dir = config.yaml_path.substr(0, config.yaml_path.find_last_of("/\\") + 1);
        PGMImage pgm = loadPGM(dir + pgm_name);

        costmap_ = std::make_shared<nav2_costmap_2d::Costmap2D>(
            pgm.width, pgm.height, resolution, ox, oy);

        // 像素值 -> 代价
        unsigned char occ_pixel = static_cast<unsigned char>(occ_t * 255.0);
        unsigned char free_pixel = static_cast<unsigned char>(free_t * 255.0);
        for (unsigned int i = 0; i < pgm.pixels.size(); ++i) {
            unsigned char p = pgm.pixels[i];
            unsigned char cost;
            if (p >= occ_pixel) {
                cost = nav2_costmap_2d::FREE_SPACE;
            } else if (p <= free_pixel) {
                cost = nav2_costmap_2d::LETHAL_OBSTACLE;
            } else {
                cost = nav2_costmap_2d::NO_INFORMATION;
            }
            // PGM行0在顶部, 世界Y轴向上 -> 翻转Y
            unsigned int row = pgm.height - 1 - (i / pgm.width);
            unsigned int col = i % pgm.width;
            costmap_->setCost(col, row, cost);
        }

        raw_costmap_ = std::make_shared<nav2_costmap_2d::Costmap2D>(*costmap_);

        // 静态地图膨胀
        if (config.inflation_radius > 0.0) {
            inflate(config.inflation_radius, config.cost_scaling_factor);
        }
    }

    std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap() const { return costmap_; }
    std::shared_ptr<nav2_costmap_2d::Costmap2D> rawCostmap() const { return raw_costmap_; }

private:
    Config config_;
    std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
    std::shared_ptr<nav2_costmap_2d::Costmap2D> raw_costmap_;

    void inflate(double radius, double cost_scaling_factor) {
        const unsigned int width = costmap_->getSizeInCellsX();
        const unsigned int height = costmap_->getSizeInCellsY();
        const double resolution = costmap_->getResolution();
        int infl_cells = static_cast<int>(std::ceil(radius / resolution));

        struct Cell { unsigned int x, y; int dist; };
        std::queue<Cell> q;
        std::vector<bool> visited(width * height, false);

        // 种子: 所有墙体栅格
        for (unsigned int y = 0; y < height; ++y) {
            for (unsigned int x = 0; x < width; ++x) {
                if (costmap_->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE) {
                    unsigned int idx = y * width + x;
                    if (!visited[idx]) {
                        visited[idx] = true;
                        q.push({x, y, 0});
                    }
                }
            }
        }

        const int dx[] = {-1, 1, 0, 0, -1, -1, 1, 1};
        const int dy[] = {0, 0, -1, 1, -1, 1, -1, 1};

        while (!q.empty()) {
            Cell cur = q.front();
            q.pop();
            int nd = cur.dist + 1;
            if (nd > infl_cells) continue;
            for (int i = 0; i < 8; ++i) {
                int nx_signed = static_cast<int>(cur.x) + dx[i];
                int ny_signed = static_cast<int>(cur.y) + dy[i];
                if (nx_signed < 0 || ny_signed < 0) continue;
                unsigned int nx = static_cast<unsigned int>(nx_signed);
                unsigned int ny = static_cast<unsigned int>(ny_signed);
                if (nx >= width || ny >= height) continue;
                unsigned int ni = ny * width + nx;
                if (visited[ni]) continue;
                visited[ni] = true;
                // 不覆盖墙体本身
                if (costmap_->getCost(nx, ny) == nav2_costmap_2d::LETHAL_OBSTACLE) continue;
                double factor = std::exp(-cost_scaling_factor * (nd - 1));
                unsigned char cost = static_cast<unsigned char>(
                    nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE * factor);
                cost = std::max(cost, static_cast<unsigned char>(1));
                if (cost > costmap_->getCost(nx, ny)) {
                    costmap_->setCost(nx, ny, cost);
                }
                q.push({nx, ny, nd});
            }
        }
    }
};

}  // namespace origincar_nav_standalone
