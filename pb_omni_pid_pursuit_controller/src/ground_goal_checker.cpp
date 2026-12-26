// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <limits>
#include <mutex>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pb_omni_pid_pursuit_controller
{
// lidar_odometry has no measured twist. Require a recent, stable odom pose
// from the final velocity guard as well as a position inside the goal radius.
class GroundGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    const auto node = parent.lock();
    clock_ = node->get_clock();
    frame_ = costmap->getGlobalFrameID();
    const auto key = name + ".xy_goal_tolerance";
    nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(0.08));
    node->get_parameter(key, tolerance_);
    if (!(tolerance_ >= 0.07 && tolerance_ <= 0.10)) {
      throw std::invalid_argument("Ground goal tolerance must be between 0.07 and 0.10 m");
    }
    sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "ground_still", 1, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        still_ = *msg;
      });
  }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    still_.header.frame_id.clear();
  }

  bool isGoalReached(
    const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & goal,
    const geometry_msgs::msg::Twist &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (still_.header.frame_id != frame_) return false;
    const auto age = (clock_->now() - rclcpp::Time(still_.header.stamp, clock_->get_clock_type())).seconds();
    const auto & p = still_.pose.position;
    return age >= 0.0 && age <= 0.15 &&
      std::hypot(p.x - pose.position.x, p.y - pose.position.y) < 0.02 &&
      std::hypot(p.x - goal.position.x, p.y - goal.position.y) <= tolerance_ &&
      std::hypot(pose.position.x - goal.position.x, pose.position.y - goal.position.y) <= tolerance_;
  }

  bool getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & velocity) override
  {
    const double ignored = std::numeric_limits<double>::lowest();
    pose.position.x = pose.position.y = tolerance_;
    pose.position.z = ignored;
    pose.orientation.x = pose.orientation.y = pose.orientation.z = pose.orientation.w = ignored;
    velocity.linear.x = velocity.linear.y = velocity.linear.z = ignored;
    velocity.angular = velocity.linear;
    return true;
  }

private:
  double tolerance_{0.08};
  std::string frame_;
  rclcpp::Clock::SharedPtr clock_;
  std::mutex mutex_;
  geometry_msgs::msg::PoseStamped still_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
};
}  // namespace pb_omni_pid_pursuit_controller
PLUGINLIB_EXPORT_CLASS(pb_omni_pid_pursuit_controller::GroundGoalChecker, nav2_core::GoalChecker)
