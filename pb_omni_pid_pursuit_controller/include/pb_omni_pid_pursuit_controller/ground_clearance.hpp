// SPDX-License-Identifier: Apache-2.0
#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_CLEARANCE_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_CLEARANCE_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pb_omni_pid_pursuit_controller/ground_motion.hpp"

namespace pb_omni_pid_pursuit_controller::ground
{
constexpr double pi = 3.141592653589793;
inline double wrap(double a) { return std::remainder(a, 2.0 * pi); }
inline double distance(Point a, Point b) { return std::hypot(b.x - a.x, b.y - a.y); }
inline double bearing(Point a, Point b) { return std::atan2(b.y - a.y, b.x - a.x); }

// Dimensions about base_footprint, in metres. Front/rear and left/right
// can be asymmetric when the base origin differs from the geometric centre.
struct Body
{
  double front = 0.265;
  double rear = 0.265;
  double left = 0.20;
  double right = 0.20;

  double radius() const { return std::hypot(std::max(front, rear), std::max(left, right)); }
  bool valid() const
  {
    return front > 0 && rear > 0 && left > 0 && right > 0 && std::isfinite(radius());
  }
};

// Use the padded polygon configured by the costmap as the single source of
// dimensions. Do not silently fall back to a smaller circular footprint.
template<class Polygon>
Body bounds(const Polygon & footprint)
{
  Body b{0, 0, 0, 0};
  for (const auto & p : footprint) {
    b.front = std::max(b.front, p.x);
    b.rear = std::max(b.rear, -p.x);
    b.left = std::max(b.left, p.y);
    b.right = std::max(b.right, -p.y);
  }
  if (!b.valid() || b.front + b.rear < 0.52999 || b.left + b.right < 0.39999) {
    throw std::invalid_argument("SC-09 needs a footprint of at least 0.53 x 0.40 m");
  }
  return b;
}

// Exact separating-axis test of a swept, fixed-heading rectangle against
// the entire area of every occupied grid cell, including unknown cells.
// The map is read only while holding the caller's costmap mutex.
template<class Grid>
class Clearance
{
public:
  Clearance(const Grid & grid, Body body) : grid_(grid), body_(body) {}

  bool straight(Point start, double yaw, double travel, double margin) const
  {
    if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(yaw) ||
        !std::isfinite(travel) || !std::isfinite(margin) || margin < 0 || !body_.valid()) {
      return false;
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double ax = (body_.front + body_.rear + std::abs(travel)) / 2 + margin;
    const double ay = (body_.left + body_.right) / 2 + margin;
    const double u = (body_.front - body_.rear + travel) / 2;
    const double v = (body_.left - body_.right) / 2;
    const double x = start.x + c * u - s * v, y = start.y + s * u + c * v;
    const double hx = ax * std::abs(c) + ay * std::abs(s);
    const double hy = ax * std::abs(s) + ay * std::abs(c);
    unsigned int x0, y0, x1, y1;
    if (!grid_.worldToMap(x - hx - 1e-8, y - hy - 1e-8, x0, y0) ||
        !grid_.worldToMap(x + hx + 1e-8, y + hy + 1e-8, x1, y1)) {
      return false;
    }
    const double half = grid_.getResolution() * 0.5;
    const double pad = half * (std::abs(c) + std::abs(s));
    for (unsigned int j = y0; j <= y1; ++j) {
      for (unsigned int i = x0; i <= x1; ++i) {
        if (grid_.getCost(i, j) < 254) continue;
        double wx, wy;
        grid_.mapToWorld(i, j, wx, wy);
        const double dx = wx - x, dy = wy - y;
        if (std::abs(dx * c + dy * s) <= ax + pad + 1e-8 &&
            std::abs(dy * c - dx * s) <= ay + pad + 1e-8) {
          return false;
        }
      }
    }
    return true;
  }

  bool turn(Point center, double yaw, double delta, double margin) const
  {
    if (!std::isfinite(delta) || std::abs(delta) > 2 * pi || !(margin >= 0)) return false;
    if (std::abs(delta) < 1e-6) return straight(center, yaw, 0, margin);
    // A clear enclosing square proves the whole rotation is clear. A hit
    // here is inconclusive: still test the actual requested angular sector.
    const double r = body_.radius() + 1.415 * margin;
    unsigned int x0, y0, x1, y1;
    if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(yaw) ||
        !std::isfinite(r) || !body_.valid()) return false;
    if (grid_.worldToMap(center.x-r, center.y-r, x0, y0) &&
        grid_.worldToMap(center.x+r, center.y+r, x1, y1)) {
      bool clear = true;
      for (unsigned int j = y0; j <= y1 && clear; ++j) {
        for (unsigned int i = x0; i <= x1; ++i) {
          if (grid_.getCost(i, j) >= 254) {
            clear = false;
            break;
          }
        }
      }
      if (clear) return true;
    }
    // A corner moves at most r*step/2 to the nearest sample. Expand each
    // sample by that much so the gaps between samples are covered too.
    const int steps = static_cast<int>(std::ceil(std::abs(delta) / 0.05));
    const double step = delta / steps;
    const double pad = (body_.radius() + 1.415 * margin) * std::abs(step) / 2;
    for (int k = 0; k <= steps; ++k) {
      if (!straight(center, yaw + k * step, 0, margin + pad)) return false;
    }
    return true;
  }

  bool leg(Point a, double yaw, Point b, double margin) const
  {
    const double length = distance(a, b);
    if (length < 1e-6) return straight(a, yaw, 0, margin);
    const double angle = bearing(a, b);
    return straight(a, angle, length, margin) &&
           turn(a, yaw, wrap(angle - yaw), margin);
  }

private:
  const Grid & grid_;
  Body body_;
};
}  // namespace pb_omni_pid_pursuit_controller::ground
#endif
