#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "origincar_nav_standalone/evidence_grid.hpp"
#include "origincar_nav_standalone/obstacle_clusterer.hpp"
#include "origincar_nav_standalone/wall_filter.hpp"

namespace {

using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using origincar_nav_standalone::EvidenceGrid;
using origincar_nav_standalone::ObstacleClusterer;
using origincar_nav_standalone::ObstacleRangeOffsetConfig;
using origincar_nav_standalone::Point2D;
using origincar_nav_standalone::WallFilterConfig;
using origincar_nav_standalone::filterWallPoints;
using origincar_nav_standalone::extendCandidatesFromLaser;
using origincar_nav_standalone::scoreToWeight;

Costmap2D makeCostmap()
{
  Costmap2D map(20, 20, 0.01, 0.0, 0.0);
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      map.setCost(x, y, FREE_SPACE);
    }
  }
  return map;
}

bool hasPointNear(const std::vector<Point2D> & points, double x, double y, double tolerance)
{
  return std::any_of(points.begin(), points.end(), [&](const Point2D & p) {
    return std::hypot(p.x - x, p.y - y) <= tolerance;
  });
}

}  // namespace

TEST(WallFilter, DropsPointsWithinRawWallClearance)
{
  auto inflated = makeCostmap();
  auto raw = makeCostmap();
  raw.setCost(0, 0, LETHAL_OBSTACLE);
  inflated.setCost(0, 0, LETHAL_OBSTACLE);

  WallFilterConfig config;
  config.clearance_radius = 0.15;

  const std::vector<Point2D> points{{0.10, 0.005}, {0.16, 0.005}};
  const auto filtered = filterWallPoints(points, inflated, raw, config);

  ASSERT_EQ(filtered.size(), 1u);
  EXPECT_NEAR(filtered.front().position.x, 0.16, 1e-6);
}

TEST(WallFilter, DropsPointsInInflatedStaticMap)
{
  auto inflated = makeCostmap();
  auto raw = makeCostmap();
  inflated.setCost(10, 10, INSCRIBED_INFLATED_OBSTACLE);

  WallFilterConfig config;
  config.clearance_radius = 0.0;

  const std::vector<Point2D> points{{0.105, 0.105}, {0.16, 0.16}};
  const auto filtered = filterWallPoints(points, inflated, raw, config);

  ASSERT_EQ(filtered.size(), 1u);
  EXPECT_NEAR(filtered.front().position.x, 0.16, 1e-6);
}

TEST(ObstacleRangeOffset, ExtendsFilteredCandidatesFromLaser)
{
  auto map = makeCostmap();
  const auto filtered = filterWallPoints({{0.105, 0.005}}, map, map, WallFilterConfig{0.0});

  ObstacleRangeOffsetConfig config;
  config.distance = 0.04;
  const auto shifted = extendCandidatesFromLaser(filtered, {0.005, 0.005}, map, config);

  ASSERT_EQ(shifted.size(), 1u);
  EXPECT_NEAR(shifted.front().position.x, 0.145, 1e-6);
  EXPECT_NEAR(shifted.front().position.y, 0.005, 1e-6);
  EXPECT_EQ(shifted.front().grid_x, 14u);
  EXPECT_EQ(shifted.front().grid_y, 0u);
}

TEST(ObstacleClusterer, ClustersNearbyPointsToAverageCenter)
{
  ObstacleClusterer clusterer;
  ObstacleClusterer::Config config;
  config.enabled = true;
  config.cluster_radius = 0.20;
  clusterer.configure(config);

  const auto centers = clusterer.cluster({{0.0, 0.0}, {0.10, 0.0}, {0.05, 0.05}});

  ASSERT_EQ(centers.size(), 1u);
  EXPECT_NEAR(centers.front().x, 0.05, 1e-6);
  EXPECT_NEAR(centers.front().y, 0.05 / 3.0, 1e-6);
}

TEST(ObstacleClusterer, KeepsOneMeterSeparatedObstaclesApart)
{
  ObstacleClusterer clusterer;
  ObstacleClusterer::Config config;
  config.enabled = true;
  config.cluster_radius = 0.20;
  clusterer.configure(config);

  const auto centers = clusterer.cluster({{0.0, 0.0}, {0.08, 0.0}, {1.0, 0.0}, {1.08, 0.0}});

  ASSERT_EQ(centers.size(), 2u);
  EXPECT_TRUE(hasPointNear(centers, 0.04, 0.0, 1e-6));
  EXPECT_TRUE(hasPointNear(centers, 1.04, 0.0, 1e-6));
}

TEST(ObstacleClusterer, KeepsSinglePointObstacle)
{
  ObstacleClusterer clusterer;
  ObstacleClusterer::Config config;
  config.enabled = true;
  config.cluster_radius = 0.20;
  clusterer.configure(config);

  const auto centers = clusterer.cluster({{0.42, 0.24}});

  ASSERT_EQ(centers.size(), 1u);
  EXPECT_NEAR(centers.front().x, 0.42, 1e-6);
  EXPECT_NEAR(centers.front().y, 0.24, 1e-6);
}

TEST(ObstacleClusterer, UsesConnectedComponentsAtRadiusBoundary)
{
  ObstacleClusterer clusterer;
  ObstacleClusterer::Config config;
  config.enabled = true;
  config.cluster_radius = 0.20;
  clusterer.configure(config);

  const auto centers = clusterer.cluster({{0.0, 0.0}, {0.20, 0.0}, {0.40, 0.0}});

  ASSERT_EQ(centers.size(), 1u);
  EXPECT_NEAR(centers.front().x, 0.20, 1e-6);
  EXPECT_NEAR(centers.front().y, 0.0, 1e-6);
}

TEST(EvidenceGrid, SupportsOverrideDecayAndThreshold)
{
  EvidenceGrid grid;
  grid.initialize(10, 10, 0.1, 0.0, 0.0);

  const std::vector<origincar_nav_standalone::ConeCandidate> candidates{{{0.15, 0.15}, 1, 1}};
  grid.addEvidence(candidates, 1.0, 80);
  ASSERT_EQ(grid.getConfirmedCones(70).size(), 1u);

  grid.decayAll(10);
  EXPECT_EQ(grid.getEvidence(1, 1), 70);
  EXPECT_EQ(grid.getConfirmedCones(80).size(), 0u);
  EXPECT_EQ(grid.getConfirmedCones(70).size(), 1u);

  grid.decayAll(0);
  EXPECT_EQ(grid.getEvidence(1, 1), 70);
}

TEST(EvidenceGrid, AppliesMinimumScoreAndScaleWithoutMinimumWeight)
{
  EXPECT_DOUBLE_EQ(scoreToWeight(0.34, 0.35, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(scoreToWeight(0.35, 0.35, 1.0), 0.35);
  EXPECT_DOUBLE_EQ(scoreToWeight(0.60, 0.35, 1.2), 0.72);
  EXPECT_DOUBLE_EQ(scoreToWeight(0.90, 0.35, 1.2), 1.0);
  EXPECT_DOUBLE_EQ(scoreToWeight(-0.1, 0.35, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(scoreToWeight(0.8, 0.35, 0.0), 0.0);
}

TEST(EvidenceGrid, ZeroWeightDoesNotAddEvidence)
{
  EvidenceGrid grid;
  grid.initialize(10, 10, 0.1, 0.0, 0.0);

  const std::vector<origincar_nav_standalone::ConeCandidate> candidates{{{0.15, 0.15}, 1, 1}};
  grid.addEvidence(candidates, 0.0, 70);

  EXPECT_EQ(grid.getEvidence(1, 1), 0);
}
