// SPDX-License-Identifier: Apache-2.0
#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_MOTION_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_MOTION_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace pb_omni_pid_pursuit_controller::ground
{
// All coordinates are in base_footprint. No wheel velocity feedback is assumed.
struct Point
{
  double x, y;
};

inline double range(Point p) { return std::hypot(p.x, p.y); }

struct Target
{
  Point aim;
  double remaining;  // distance to the next corner or the end of the local path
  std::size_t passed = 0;  // remove the incoming leg, retaining the turn point
};

// Theta* adds many points along each straight line. Ignore duplicates and stop
// the lookahead at the first change of direction, even on short segments.
inline Target selectTarget(
  const std::vector<Point> & path, double lookahead, double corner_angle, double corner_tolerance)
{
  if (path.empty() || !(lookahead > 0.0)) {
    throw std::invalid_argument("Invalid ground path or lookahead");
  }
  for (const auto & p : path) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw std::invalid_argument("Invalid ground path point");
    }
  }

  std::size_t start = 0;
  std::size_t end = path.size() - 1;
  Point direction{};
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point edge{path[i].x - path[i - 1].x, path[i].y - path[i - 1].y};
    if (range(edge) < 1e-5) {
      continue;
    }
    if (range(direction) == 0.0) {
      direction = edge;
      continue;
    }
    const double cross = direction.x * edge.y - direction.y * edge.x;
    const double dot = direction.x * edge.x + direction.y * edge.y;
    if (std::abs(std::atan2(cross, dot)) > corner_angle) {
      if (range(path[i - 1]) > corner_tolerance) {
        end = i - 1;
        break;
      }
      // Already within the turn point tolerance. Aim down the outgoing leg.
      start = i - 1;
      direction = edge;
    }
  }
  Point aim = path[end];
  for (std::size_t i = start; i <= end; ++i) {
    if (range(path[i]) >= lookahead) {
      aim = path[i];
      break;
    }
  }
  // On a straight leg, aim along the bearing to its endpoint. Otherwise a
  // small offset left after turning causes repeated short stops to re-aim.
  // Only do this when the whole chord is within the tracking tolerance.
  const auto tip = path[end];
  const double distance = range(tip);
  if (distance > lookahead) {
    const Point unit{tip.x / distance, tip.y / distance};
    bool straight = true;
    for (std::size_t i = start; i < end; ++i) {
      if (std::abs(unit.x * path[i].y - unit.y * path[i].x) > corner_tolerance) {
        straight = false;
        break;
      }
    }
    if (straight) {
      aim = {lookahead * unit.x, lookahead * unit.y};
    }
  }
  return {aim, distance, start};
}

struct Settings
{
  double turn_enter = 0.10;       // rad, driving -> braking
  double turn_exit = 0.025;       // rad, turning -> settling
  double corner_tolerance = 0.06; // m
  double drive_stop_time = 0.35;  // s, includes smoother ramp-down and settling
  double turn_stop_time = 0.45;   // s
  double turn_timeout = 9.0;      // s
  double turn_sign = 1.0;
  double min_turn_speed = 0.16;   // rad/s, above the wheel dead zone
  double max_turn_speed = 1.0;
  double turn_gain = 3.0;
  double min_drive_speed = 0.05;
  double max_drive_speed = 0.30;
  double slow_distance = 0.60;

  bool valid() const
  {
    for (double n : {turn_enter, turn_exit, corner_tolerance, drive_stop_time, turn_stop_time,
                     turn_timeout, min_turn_speed, max_turn_speed, turn_gain, min_drive_speed,
                     max_drive_speed, slow_distance}) {
      if (!std::isfinite(n) || n <= 0.0) {
        return false;
      }
    }
    return std::abs(turn_sign) == 1.0 && turn_exit < turn_enter && turn_enter < 1.57 &&
           min_turn_speed <= max_turn_speed && min_drive_speed <= max_drive_speed &&
           corner_tolerance < slow_distance && turn_timeout > turn_stop_time;
  }
};

struct Command
{
  double linear = 0.0;
  double angular = 0.0;
};

class GroundMotion
{
public:
  enum class Phase { Brake, Turn, Settle, Drive, Fault };

  void reset() { *this = GroundMotion{}; }
  Phase phase() const { return phase_; }

  // now is monotonic seconds. A normal path refresh must NOT reset this timer.
  Command step(const Target & target, double now, const Settings & cfg)
  {
    if (!cfg.valid() || !std::isfinite(now) || !std::isfinite(target.remaining) ||
        !std::isfinite(range(target.aim))) {
      phase_ = Phase::Fault;
    }
    if (phase_ == Phase::Fault) {
      return {};
    }
    if (!started_ || now < last_tick_ || now - last_tick_ > 0.25) {
      // Startup, cancellation or a long gap: allow residual commands to decay.
      started_ = true;
      phase_ = Phase::Brake;
      until_ = now + std::max(cfg.drive_stop_time, cfg.turn_stop_time);
      turn_direction_ = 0;
    }
    last_tick_ = now;
    if (range(target.aim) < 1e-6 || target.remaining < 1e-6) {
      reset();
      return {};
    }

    const double angle = std::atan2(target.aim.y, target.aim.x);
    const double error = std::abs(angle);
    // Near a waypoint, a few mm of lateral error can subtend a large angle.
    const bool on_course = target.aim.x > 0.0 &&
      std::abs(target.aim.y) <= 0.5 * cfg.corner_tolerance;
    if (phase_ == Phase::Drive && error > cfg.turn_enter && !on_course) {
      phase_ = Phase::Brake;
      until_ = now + cfg.drive_stop_time;
    }
    if (phase_ == Phase::Brake || phase_ == Phase::Settle) {
      if (now < until_) {
        return {};
      }
      if (error <= cfg.turn_exit) {
        phase_ = Phase::Drive;
      } else {
        if (phase_ == Phase::Brake) {
          turn_start_ = now;
        }
        phase_ = Phase::Turn;
        turn_direction_ = angle > 0 ? 1 : -1;
      }
    }
    if (phase_ == Phase::Turn) {
      if (now - turn_start_ >= cfg.turn_timeout) {
        phase_ = Phase::Fault;
        return {};
      }
      // At +/- pi, tiny pose noise must not alternate the wheel directions.
      const bool reverse = angle * turn_direction_ < 0 && error < 3.0;
      if (error <= cfg.turn_exit || reverse) {
        phase_ = Phase::Settle;
        until_ = now + cfg.turn_stop_time;
        return {};
      }
      const double speed = std::clamp(
        cfg.turn_gain * error, cfg.min_turn_speed, cfg.max_turn_speed);
      return {0.0, cfg.turn_sign * turn_direction_ * speed};
    }

    // No derivative kick or integral carry-over between axes. Nav2's smoother
    // bounds acceleration. Reduce the speed before a corner as well as a goal.
    const double speed = cfg.max_drive_speed * target.remaining / cfg.slow_distance;
    return {std::clamp(speed, cfg.min_drive_speed, cfg.max_drive_speed), 0.0};
  }

private:
  Phase phase_{Phase::Brake};
  bool started_{false};
  double last_tick_{0.0}, until_{0.0}, turn_start_{0.0};
  int turn_direction_{0};
};
}  // namespace pb_omni_pid_pursuit_controller::ground

#endif  // PB_OMNI_PID_PURSUIT_CONTROLLER__GROUND_MOTION_HPP_
