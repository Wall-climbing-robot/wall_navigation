// SPDX-License-Identifier: Apache-2.0
#include "pb_omni_pid_pursuit_controller/ground_motion.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace pb_omni_pid_pursuit_controller::ground;

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)

void testTargets()
{
  auto target = selectTarget(
    {{0, 0}, {0, 0}, {0.05, 0}, {0.2, 0}, {0.2, 0}, {0.2, 0.5}}, 0.4, 0.1, 0.06);
  CHECK(target.aim.x == 0.2 && target.aim.y == 0.0);
  CHECK(target.remaining == 0.2);
  target = selectTarget({{0, 0}, {0.04, 0}, {0.04, 0.5}}, 0.4, 0.1, 0.06);
  CHECK(target.aim.y > 0.0);
  target = selectTarget({{0, 0}, {0, 0.2}, {0.6, 0.2}}, 0.4, 0.1, 0.06);
  CHECK(target.aim.x == 0 && target.aim.y == 0.2);
  target = selectTarget({{0.0, 0.0}}, 0.4, 0.1, 0.06);
  CHECK(target.remaining == 0.0);
  bool rejected = false;
  try {
    selectTarget({}, 0.4, 0.1, 0.06);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  CHECK(rejected);
}

void testSequence()
{
  Settings cfg;
  GroundMotion tracker;
  const Target ahead{{0.4, 0}, 2.0};
  const Target left{{0, 0.4}, 2.0};
  const Target right{{0, -0.4}, 2.0};
  auto tick = [&](const Target & t, int i) {
    const auto c = tracker.step(t, i * 0.05, cfg);
    CHECK(c.linear >= 0 && c.linear <= 0.30 && std::abs(c.angular) <= 1.0);
    CHECK(c.linear == 0 || c.angular == 0);
    return c;
  };
  const auto stopped = [](Command c) { return !c.linear && !c.angular; };
  for (int i = 0; i < 9; ++i) CHECK(stopped(tick(ahead, i)));
  CHECK(tick(ahead, 9).linear == 0.30);
  CHECK(tick({{0.4, 0.03}, 0.20}, 10).linear < 0.30);
  // Replan while moving, then change the route again during the brake interval.
  for (int i = 11; i < 18; ++i) CHECK(stopped(tick(i < 14 ? right : left, i)));
  CHECK(tick(left, 18).angular > 0);
  CHECK(tick({{0.4, 0.03}, 2.0}, 19).angular > 0);  // hysteresis
  for (int i = 20; i < 29; ++i) CHECK(stopped(tick(ahead, i)));
  CHECK(tick(ahead, 30).linear > 0);
  CHECK(stopped(tick(right, 31)));
  for (int i = 32; i < 38; ++i) CHECK(stopped(tick(right, i)));
  CHECK(tick(right, 39).angular < 0);
  CHECK(stopped(tick(ahead, 40)));
  CHECK(stopped(tick(ahead, 60)));  // interruption
  CHECK(stopped(tick({{0, 0}, 0}, 61)));
  tracker.reset();
  for (int i = 0; i < 12; ++i) tick({{-1, 0.001}, 1}, i);
  CHECK(tick({{-1, -0.001}, 1}, 12).angular > 0);
  for (int i = 13; i < 210; ++i) tick(left, i);
  CHECK(tracker.phase() == GroundMotion::Phase::Fault);
  CHECK(stopped(tick(ahead, 210)));
  tracker.reset();
  CHECK(stopped(tick({{std::numeric_limits<double>::quiet_NaN(), 0}, 1}, 0)));
  CHECK(tracker.phase() == GroundMotion::Phase::Fault);
  cfg.turn_exit = cfg.turn_enter;
  CHECK(!cfg.valid());
}

// Closed-loop kinematic harness only. No real ROS, wheel slip or brake feedback.
// A right-angle detour has two turns. Supply dense path points like Theta* and
// trim points passed, just as transformGlobalPlan() does in the plugin.
void testRoute(double turn_sign, double side, double initial_yaw)
{
  Settings cfg;
  cfg.turn_sign = turn_sign;
  GroundMotion tracker;
  std::vector<Point> route;
  for (int j = 0; j <= 20; ++j) route.push_back({0.05 * j, 0});
  for (int j = 1; j <= 20; ++j) route.push_back({1, 0.05 * j * side});
  for (int j = 1; j <= 20; ++j) route.push_back({1 + 0.05 * j, side});
  double x = 0, y = 0, yaw = initial_yaw, v = 0, w = 0;
  int turns = 0;
  for (int i = 0; i < 1000; ++i) {
    if (std::hypot(2 - x, side - y) < 0.10) {
      CHECK(turns == (initial_yaw == 0.0 ? 2 : 3));
      std::cout << "Route reached, steps=" << i << ", turns=" << turns << std::endl;
      return;
    }
    auto distance = [&](Point p) { return std::hypot(p.x - x, p.y - y); };
    while (route.size() > 1 && distance(route[1]) < distance(route[0])) {
      route.erase(route.begin());
    }
    std::vector<Point> local;
    for (const auto p : route) {
      local.push_back({(p.x - x) * std::cos(yaw) + (p.y - y) * std::sin(yaw),
                       (p.y - y) * std::cos(yaw) - (p.x - x) * std::sin(yaw)});
    }
    const auto aim = selectTarget(local, 0.4, cfg.turn_enter, cfg.corner_tolerance);
    route.erase(route.begin(), route.begin() + aim.passed);
    const auto c = tracker.step(aim, 0.05 * i, cfg);
    CHECK(tracker.phase() != GroundMotion::Phase::Fault);
    if (c.angular != 0.0 && w == 0.0) ++turns;
    // Approximate the configured open-loop ramp at 20 Hz.
    v += std::clamp(c.linear - v, -0.225, 0.03);
    const double limit = std::abs(c.angular) > std::abs(w) ? 0.1 : 0.25;
    w += std::clamp(c.angular - w, -limit, limit);
    CHECK(v == 0.0 || w == 0.0);
    CHECK(v < 0.10 || std::abs(std::atan2(aim.aim.y, aim.aim.x)) < 0.12 ||
          (aim.aim.x > 0.0 && std::abs(aim.aim.y) <= 0.03));
    if (x < 0.91) CHECK(std::abs(y) < 0.09);
    if (x > 1.09) CHECK(std::abs(y - side) < 0.09);
    x += 0.05 * v * std::cos(yaw);
    y += 0.05 * v * std::sin(yaw);
    yaw += 0.05 * w * turn_sign;
  }
  throw std::runtime_error("did not reach goal");
}

int main()
{
  testTargets();
  testSequence();
  for (double sign : {-1.0, 1.0}) {
    for (double side : {-1.0, 1.0}) {
      for (double yaw : {0.0, 1.5, 3.14159265}) testRoute(sign, side, yaw);
    }
  }
  std::cout << "Ground motion tests passed" << std::endl;
}
