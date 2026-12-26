// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <mutex>

#include "nav2_core/exceptions.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"
#include "nav2_theta_star_planner/theta_star.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "pb_omni_pid_pursuit_controller/ground_route.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_omni_pid_pursuit_controller
{
class GroundThetaStar : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    ThetaStarPlanner::configure(parent, name, tf, costmap_ros);
    const auto node = parent.lock();
    const auto param = name + ".planning_margin";
    nav2_util::declare_parameter_if_not_declared(node, param, rclcpp::ParameterValue(0.05));
    node->get_parameter(param, margin_);
    if (!std::isfinite(margin_) || margin_ < 0.0) {
      throw nav2_core::PlannerException("Invalid planning_margin");
    }
    body_ = ground::bounds(costmap_ros->getRobotFootprint());
    pending_.clear();
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    const auto & a = start.pose.position;
    const auto & b = goal.pose.position;
    const double yaw = tf2::getYaw(start.pose.orientation);
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) ||
        !std::isfinite(b.y) || !std::isfinite(yaw)) {
      throw nav2_core::PlannerException("Invalid ground goal or start");
    }
    auto path = ThetaStarPlanner::createPlan(start, goal);
    auto * map = planner_->costmap_;
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    std::vector<ground::Point> points;
    for (const auto & p : path.poses) {
      points.push_back({p.pose.position.x, p.pose.position.y});
    }
    // Use the exact original goal even when Theta* stops before the cell edge.
    const ground::Point here{a.x, a.y}, end{b.x, b.y};
    // A grid aligned to a moving start can shift a bend at each 3 Hz update.
    // Keep the outstanding bends only while every remaining motion is clear.
    std::vector<ground::Point> legs{here};
    const ground::Clearance<nav2_costmap_2d::Costmap2D> clear(*map, body_);
    if (!pending_.empty() && ground::distance(end, pending_.back()) < 1e-5 &&
        ground::distance(here, previous_start_) < .30) {
      double heading = yaw;
      for (const auto & bend : pending_) {
        if (legs.size() == 1 && ground::distance(here, bend) <= .035 &&
            ground::distance(bend, end) > 1e-5) continue;
        if (!clear.leg(legs.back(), heading, bend, margin_)) {
          legs.resize(1);
          break;
        }
        heading = ground::bearing(legs.back(), bend);
        legs.push_back(bend);
      }
    }
    // A straight connection that already meets the configured margin has
    // no intermediate bend. Extra bend allowance must not reject a corridor.
    if (legs.size() < 2 && clear.leg(here, yaw, end, margin_)) {
      legs.push_back(end);
    }
    if (legs.size() < 2) {
      // Prefer a trackable bend. The vehicle can finish the preceding leg
      // short of its waypoint, so reserve that positional error outside the
      // planning margin. Recheck narrow routes without this preference if
      // needed, never below the configured planning clearance.
      const ground::Route<nav2_costmap_2d::Costmap2D> preferred(*map, body_, margin_ + 0.05);
      legs = preferred.plan(here, yaw, end, points);
      if (legs.empty()) {
        const ground::Route<nav2_costmap_2d::Costmap2D> route(*map, body_, margin_);
        legs = route.plan(here, yaw, end, points);
      }
    }
    pending_.clear();
    if (legs.empty()) {
      throw nav2_core::PlannerException("No verified straight and turn sequence");
    }
    previous_start_ = here;
    pending_.assign(legs.begin() + 1, legs.end());

    path.header.frame_id = global_frame_;
    path.header.stamp = clock_->now();
    path.poses.clear();
    for (std::size_t i = 1; i < legs.size(); ++i) {
      const auto from = legs[i - 1], to = legs[i];
      const int n = std::max(1, static_cast<int>(
        std::ceil(ground::distance(from, to) / map->getResolution())));
      geometry_msgs::msg::PoseStamped point;
      point.header = path.header;
      point.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        ground::bearing(from, to));
      for (int j = 0; j < n; ++j) {
        const double t = static_cast<double>(j) / n;
        point.pose.position.x = from.x + t * (to.x - from.x);
        point.pose.position.y = from.y + t * (to.y - from.y);
        path.poses.push_back(point);
      }
    }
    path.poses.push_back(goal);
    path.poses.back().header = path.header;
    return path;
  }

private:
  ground::Body body_;
  ground::Point previous_start_{};
  std::vector<ground::Point> pending_;
  double margin_{0.05};
};
}  // namespace pb_omni_pid_pursuit_controller

PLUGINLIB_EXPORT_CLASS(
  pb_omni_pid_pursuit_controller::GroundThetaStar, nav2_core::GlobalPlanner)
