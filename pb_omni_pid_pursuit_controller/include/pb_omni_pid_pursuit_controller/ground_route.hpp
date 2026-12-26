// SPDX-License-Identifier: Apache-2.0
#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_ROUTE_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_ROUTE_HPP_

#include <array>
#include <chrono>
#include <queue>
#include <unordered_map>
#include <vector>

#include "pb_omni_pid_pursuit_controller/ground_clearance.hpp"

namespace pb_omni_pid_pursuit_controller::ground
{
// Validate actual rotate/translate pairs, not just free cell centres.
// Keep a little more room in planning than in the independent execution guard.
template<class Grid>
class Route
{
public:
  Route(const Grid & grid, Body body, double margin)
  : map_(grid), check_(grid, body), margin_(margin) {}

  std::vector<Point> plan(
    Point start, double yaw, Point goal, const std::vector<Point> & candidate) const
  {
    if (!std::isfinite(yaw) || !std::isfinite(goal.x) || !std::isfinite(goal.y) ||
        !check_.straight(start, yaw, 0, 0.0)) return {};
    if (distance(start, goal) < 1e-6) return {start};
    if (check_.leg(start, yaw, goal, margin_)) return {start, goal};

    // Theta* often contains a grid-snapped first point and a tiny final stub.
    // Simplify to the furthest reachable bend. Validate any shortcut in full.
    std::vector<Point> route{start};
    Point from = start;
    double heading = yaw;
    std::size_t first = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
    while (first < candidate.size() && route.size() < 128) {
      std::size_t best = first;
      bool found = false;
      for (std::size_t i = first; i < candidate.size(); ++i) {
        if (std::chrono::steady_clock::now() >= deadline) return search(start, yaw, goal);
        if (distance(from, candidate[i]) < 0.10) continue;
        if (!check_.leg(from, heading, candidate[i], margin_)) {
          if (found) break;
          continue;
        }
        best = i;
        found = true;
      }
      if (!found) break;
      heading = bearing(from, candidate[best]);
      from = candidate[best];
      route.push_back(from);
      first = best + 1;
      if (distance(from, goal) < 1e-6) return route;
      if (check_.leg(from, heading, goal, margin_)) {
        route.push_back(goal);
        return route;
      }
    }
    return search(start, yaw, goal);
  }

private:
  // Bounded heading-aware A*. Cells with different incoming directions
  // must remain distinct: one orientation may fit while another cannot turn.
  struct State
  {
    int x, y, dir;
    bool operator==(const State & b) const { return x == b.x && y == b.y && dir == b.dir; }
  };
  struct Hash
  {
    std::size_t operator()(State a) const
    {
      return (std::size_t(a.x) * 73856093u) ^ (std::size_t(a.y) * 19349663u) ^ unsigned(a.dir);
    }
  };
  struct Record { double cost; State parent; };
  struct Entry
  {
    State s;
    double cost, score;
    bool operator<(const Entry & b) const { return score > b.score; }
  };

  std::vector<Point> search(Point start, double yaw, Point goal) const
  {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(100);
    const double step = std::max(0.10, 2.0 * map_.getResolution());
    const std::array<int, 8> dx{1, 1, 0, -1, -1, -1, 0, 1};
    const std::array<int, 8> dy{0, 1, 1, 1, 0, -1, -1, -1};
    const State root{0, 0, 8};
    std::priority_queue<Entry> open;
    std::unordered_map<State, Record, Hash> best;
    auto position = [&](State s) {return Point{start.x + s.x * step, start.y + s.y * step};};
    best[root] = {0, root};
    open.push({root, 0, distance(start, goal)});
    while (!open.empty() && best.size() < 16000 && Clock::now() < deadline) {
      const auto entry = open.top();
      open.pop();
      const auto s = entry.s;
      if (entry.cost > best.at(s).cost) continue;
      const Point p = position(s);
      const double heading = s.dir == 8 ? yaw : s.dir * pi / 4;
      if (check_.leg(p, heading, goal, margin_)) {
        std::vector<Point> reverse{goal};
        auto at = s;
        int outgoing = -1;
        while (!(at == root)) {
          const auto parent = best.at(at).parent;
          if (at.dir != outgoing && distance(position(at), reverse.back()) > 1e-6) {
            reverse.push_back(position(at));
          }
          outgoing = at.dir;
          at = parent;
        }
        reverse.push_back(start);
        std::reverse(reverse.begin(), reverse.end());
        return reverse;
      }
      for (int d = 0; d < 8; ++d) {
        const State next{s.x + dx[d], s.y + dy[d], d};
        const auto q = position(next);
        const double cost = entry.cost + distance(p, q) + 0.20 * std::abs(wrap(d * pi / 4 - heading));
        const auto seen = best.find(next);
        if (seen != best.end() && seen->second.cost <= cost) continue;
        if (!check_.leg(p, heading, q, margin_)) continue;
        best[next] = {cost, s};
        open.push({next, cost, cost + distance(q, goal)});
      }
    }
    return {};
  }

  const Grid & map_;
  Clearance<Grid> check_;
  double margin_;
};
}  // namespace pb_omni_pid_pursuit_controller::ground
#endif
