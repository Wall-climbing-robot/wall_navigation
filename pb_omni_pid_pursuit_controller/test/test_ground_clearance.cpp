// SPDX-License-Identifier: Apache-2.0
#include "pb_omni_pid_pursuit_controller/ground_route.hpp"

#include <iostream>
#include <stdexcept>
#include <string>

using namespace pb_omni_pid_pursuit_controller::ground;

namespace
{
void require(bool ok, const char * what)
{
  if (!ok) throw std::runtime_error(what);
}

struct Grid
{
  static constexpr int n = 120;
  std::array<unsigned char, n*n> cells{};
  double getResolution() const {return .05;}
  unsigned char getCost(unsigned i, unsigned j) const {return cells.at(j*n + i);}
  bool worldToMap(double x, double y, unsigned & i, unsigned & j) const
  {
    if (!(x >= -3 && x < 3 && y >= -3 && y < 3)) return false;
    i = static_cast<unsigned>((x+3)*20);
    j = static_cast<unsigned>((y+3)*20);
    return i < n && j < n;
  }
  void mapToWorld(unsigned i, unsigned j, double & x, double & y) const
  {
    x = (i + .5)*.05 - 3;
    y = (j + .5)*.05 - 3;
  }
  void wall(int x0, int y0, int x1, int y1, unsigned char cost = 254)
  {
    for (int j = y0; j < y1; ++j) {
      for (int i = x0; i < x1; ++i) cells[j*n+i] = cost;
    }
  }
};

void geometry()
{
  Grid map;
  Clearance<Grid> check(map, {});
  map.wall(0, 66, 120, 67);
  // Parallel wall y=0.30. Base y=0.02. The old 19 cm circle and
  // both endpoint rectangles fit, but a 90 degree turn crosses the wall.
  const Point near{0, .02};
  require(check.straight(near, 0, .7, 0), "straight approach");
  require(check.straight(near, pi/2, 0, 0), "final orientation fits");
  require(!check.turn(near, 0, pi/2, 0), "corner sweeps into wall");
  require(!check.turn(near, 0, -pi/2, 0), "mirrored corner sweep");
  require(!check.straight({0, .105}, 0, 1, 0), "straight side overlap at 19.5 cm");
  require(!check.straight({0, .07}, 0, 1, .035), "insufficient side margin");
  require(check.turn({0, -.2}, 0, pi, .035), "roomy turn");
  require(!check.straight({-2.8, 0}, 0, -.3, .01), "outside map");
  map.wall(47, 59, 49, 60, 255);
  require(!check.straight({0, 0}, 0, -.5, .01), "unknown behind");
  require(check.straight({0, 0}, 0, .5, .01), "unknown not in forward strip");
  map.wall(69, 60, 70, 61);
  require(!check.straight({0, 0}, 0, .30, .025), "thin object between samples");
  const std::vector<Point> corners{{.29,.21},{.29,-.21},{-.24,-.21},{-.24,.21}};
  require(bounds(corners).front == .29, "asymmetric body");
}

void planning()
{
  Grid map;
  const Body body{.275,.275,.21,.21};
  const Route<Grid> planner(map, body, .06);
  const Clearance<Grid> clearance(map, body);
  map.wall(0, 66, 120, 68);
  map.wall(0, 52, 120, 54);
  const Point start{-1.25, 0}, goal{1.25, 0};
  require(planner.plan(start, 0, goal, {}).size() == 2, "60 cm straight corridor");
  require(planner.plan(start, pi, goal, {}).empty(), "no turn in 60 cm");
  map.wall(63, 54, 64, 66);
  require(planner.plan(start, 0, goal, {}).empty(), "blocked corridor");
  map = {};
  map.wall(56, 54, 64, 66);
  auto path = planner.plan(start, pi/2, goal, {{-.21,.31}, {.21,.31}});
  require(path.size() > 2 && distance(path.back(), goal) < 1e-6, "bypass invalid bend");
  double yaw = pi/2;
  for (std::size_t i = 1; i < path.size(); ++i) {
    require(clearance.leg(path[i-1], yaw, path[i], .06), "all legs feasible");
    yaw = bearing(path[i-1], path[i]);
  }
  map.wall(0, 0, 120, 120, 255);
  require(planner.plan(start, 0, goal, {}).empty(), "unknown is blocked");
}

// Independent truth in a two-wall corridor, with a 20 Hz open-loop plant.
// Distance to both side walls is determined analytically from actual yaw.
bool drive(double yaw, double side, double mismatch, int lag, double drive_brake, bool walls)
{
  Settings cfg;
  cfg.corner_tolerance = .035;
  GroundMotion motion;
  double x = 0., y = 0., v = 0., w = 0.;
  std::vector<Command> queue(lag);
  int stopped = 0;
  for (int i = 0; i < 800; ++i) {
    const double dx = 1.8-x, dy = -y;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto remaining = std::hypot(dx, dy);
    const auto r = std::min(1., .40 / std::max(1e-6, remaining));
    const Target t{{r*(dx*c+dy*s), r*(dy*c-dx*s)}, remaining};
    const auto cmd = remaining <= .07 ? Command{} : motion.step(t, i*.05, cfg);
    require(cmd.linear * cmd.angular == 0, "motion axes overlap");
    queue.push_back(cmd);
    const auto delayed = queue.front();
    queue.erase(queue.begin());
    v += std::clamp(delayed.linear-v, -drive_brake*.05, .03);
    w += std::clamp(delayed.angular-w, -.25, .25);
    require(std::abs(v*w) < 1e-8, "plant did not settle between actions");
    x += v*c*.05;
    y += v*s*.05;
    yaw += (w + mismatch*v/.30)*.05;
    const double gap = side-std::abs(y)-.265*std::abs(std::sin(yaw))-.20*std::abs(std::cos(yaw));
    if (walls) require(gap > 0, "scraped side wall");
    if (v == 0 && w == 0 && remaining <= .07) ++stopped; else stopped = 0;
    if (stopped >= 8) return std::hypot(1.8-x, y) <= .10;
  }
  return false;
}
}  // namespace

int main()
{
  geometry();
  planning();
  for (int scene = 0; scene < 3; ++scene) {
    int successes = 0;
    for (int i = 0; i < 20; ++i) {
      const double sign = i%2 ? 1. : -1.;
      const double heading = (scene == 0 ? 0.008 : scene == 1 ? 1.57 : 3.13)*sign;
      successes += drive(heading, .35, sign*.00035*(i%10), i%3, .85+.05*(i%4), scene == 0);
    }
    std::cout << "Scenario " << scene << " reached " << successes << "/20" << std::endl;
    require(successes >= 19, "insufficient successful stops");
  }
}
