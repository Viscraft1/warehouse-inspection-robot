#include <cmath>
#include <stdexcept>
#include <iostream>
#include "origincar_navigation/local_avoidance/segment_bypass_planner.hpp"
#include "origincar_sim_bypass/heading_control.hpp"

using namespace origincar_navigation::local_avoidance;
void require(bool ok, const char * message) {if (!ok) {throw std::runtime_error(message);}}
int main()
{
  require(origincar_sim_bypass::preserveAlignment(true, .03, .05),
    "Replanning the same rasterized endpoint must preserve heading alignment");
  require(!origincar_sim_bypass::preserveAlignment(true, 1., .05),
    "A new route endpoint must reset heading alignment");
  require(!origincar_sim_bypass::preserveAlignment(true, .03, 3.14),
    "A changed final heading must reset heading alignment");
  require(!origincar_sim_bypass::preserveAlignment(false, .03, .05),
    "Replanning must not prematurely enter heading alignment");
  require(std::abs(origincar_sim_bypass::headingRate(.02, 0., .1, 1.5, .4, .6)-.03) < 1e-8,
    "Physical final heading must use a small proportional correction");
  require(origincar_sim_bypass::headingRate(3., 0., .1, 1.5, .4, .6) <= .060001,
    "Physical heading must retain its lower angular acceleration limit");
  require(origincar_sim_bypass::headingRate(3., 2., .1, 1.5, .4, .6) <= .400001,
    "Physical output must never exceed its angular speed limit");
  require(origincar_sim_bypass::pathRotationEnabled(true, 1., .20),
    "Forward-only patrol must turn toward a new path before translating");
  require(!origincar_sim_bypass::pathRotationEnabled(true, .21, .20),
    "Raster endpoint yaw must not freeze position approach outside action tolerance");
  require(!origincar_sim_bypass::pathRotationEnabled(false, 1., .20),
    "Disabled path rotation must remain disabled");
  require(origincar_sim_bypass::goalAlignment(false, true, .079, .08),
    "Final alignment must begin once position reaches tolerance");
  require(origincar_sim_bypass::goalAlignment(true, true, .081, .08),
    "Small position drift must not switch final alignment back to path heading");
  require(!origincar_sim_bypass::goalAlignment(true, false, .079, .08),
    "Pass-through/reversing segments must not force final heading alignment");
  require(std::abs(origincar_sim_bypass::headingRate(.05, 0., .1)-.15) < 1e-8,
    "Small heading errors need small proportional commands, not full-speed rotation");
  require(std::abs(origincar_sim_bypass::headingRate(6.283185307179586+.05, 0., .1)-.15) < 1e-8,
    "Heading error must wrap across 2pi");
  require(origincar_sim_bypass::headingRate(3., 0., .02) <= .120001,
    "Heading commands must respect angular acceleration");
  nav2_costmap_2d::Costmap2D grid(180, 160, .05, -1., -4., 0);
  SegmentBypassOptions options;
  options.scan_distance = 4.; options.prune_search_distance = 2.;
  options.hybrid_wheelbase = .315; options.hybrid_max_steering_angle = 1.;
  options.hybrid_max_iterations = 50000; options.astar_lethal_cost = 220;
  SegmentBypassPlanner planner(options);
  nav_msgs::msg::Path route; route.header.frame_id = "map";
  for (int i = 0; i <= 80; ++i) {
    geometry_msgs::msg::PoseStamped p; p.header.frame_id = "map";
    p.pose.position.x = i*.05; p.pose.orientation.w = 1.; route.poses.push_back(p);
  }
  route.poses.back().pose.orientation.z = std::sin(.37/2);
  route.poses.back().pose.orientation.w = std::cos(.37/2);
  auto robot = route.poses[10];
  auto clear = planner.updateRoute(robot, route, grid);
  require(clear.success && !clear.blocked_segment_found, "Clear route should remain clear");
  require(clear.active_route.poses.back().pose.orientation == route.poses.back().pose.orientation,
    "Final heading must survive resampling");
  for (unsigned int x = 48; x <= 72; ++x) {
    for (unsigned int y = 67; y <= 93; ++y) {grid.setCost(x, y, 230);}
  }
  auto bypass = planner.updateRoute(robot, route, grid);
  require(bypass.success && bypass.route_changed && !bypass.bypass_path.poses.empty(),
    "Inflated obstacle margin must trigger a local detour before lethal cells");
  require(bypass.active_route.poses.back().pose.orientation == route.poses.back().pose.orientation,
    "Detour must preserve final heading");
  for (unsigned int x = 48; x <= 72; ++x) {
    for (unsigned int y = 0; y < grid.getSizeInCellsY(); ++y) {grid.setCost(x, y, 254);}
  }
  auto blocked = planner.updateRoute(robot, route, grid);
  require(blocked.blocked_segment_found && !blocked.route_changed,
    "Fully blocked corridor must not fabricate a route");
  std::cout << "Clear, detour, blocked and final-heading checks passed\n";
}
