// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <mutex>

#include "nav2_core/exceptions.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"
#include "nav2_theta_star_planner/theta_star.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pb_omni_pid_pursuit_controller
{
// Humble's Theta* interpolation can end one or two grid steps before
// the goal cell. FollowPath checks its last pose, not the RViz request.
class GroundThetaStar : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto path = ThetaStarPlanner::createPlan(start, goal);
    if (path.poses.empty()) {
      return path;
    }
    auto * map = planner_->costmap_;
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const auto & point = path.poses.back().pose.position;
    const auto & end = goal.pose.position;
    const double dx = end.x - point.x;
    const double dy = end.y - point.y;
    const double gap = std::hypot(dx, dy);
    // Do not bridge an incomplete plan. Check even a single-cell request.
    if (!std::isfinite(gap) || gap > 3.0 * map->getResolution()) {
      throw nav2_core::PlannerException("Unexpected gap at end of Theta* path");
    }
    for (int i = 0; i <= 12; ++i) {
      const double t = i / 12.0;
      unsigned int mx, my;
      if (!map->worldToMap(point.x + t * dx, point.y + t * dy, mx, my) ||
          map->getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        throw nav2_core::PlannerException("Cannot connect path to requested ground goal");
      }
    }
    if (gap > 1e-6) {
      auto last = goal;
      last.header = path.header;
      path.poses.push_back(last);
    }
    return path;
  }
};
}  // namespace pb_omni_pid_pursuit_controller

PLUGINLIB_EXPORT_CLASS(
  pb_omni_pid_pursuit_controller::GroundThetaStar, nav2_core::GlobalPlanner)
