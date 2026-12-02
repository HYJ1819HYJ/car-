#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <stm32_bridge/safety_geometry.hpp>

namespace maze_planner {

// Bounded, fully checked recovery for a move_base goal whose global planner
// keeps failing. Every candidate is swept with the same 24-vertex footprint and
// the same live /scan point cloud the serial bridge uses, so an escape can
// never move the chassis unchecked.
constexpr double kEscapeReverseSpeed = 0.15;
constexpr double kEscapePredictionTime = 0.40;
constexpr double kEscapeCollisionPadding = 0.03;
constexpr double kEscapeReverseCap = 0.35;
constexpr double kEscapeTriggerFailureSec = 1.0;
constexpr double kEscapeTriggerNoProgressSec = 1.2;
constexpr double kEscapeCooldownSec = 2.0;
constexpr double kEscapeMinDuration = 0.50;
constexpr double kEscapeMaxDuration = 0.90;
constexpr double kEscapeMovedThreshold = 0.12;
constexpr double kEscapeRotatedThreshold = 0.25;

// A target lock normally preempts the running SEARCH goal with an APPROACH goal.
// Doing that in the middle of a narrow gate aimed the robot at the gate wall
// (Map11 r3: approach sent at 7.4 cm wall clearance, wedged at 2.5 cm where the
// 3 cm hard padding forbids any motion). Keep the healthy SEARCH goal for a
// bounded moment until the pose is roomy enough to stage the turn-in.
constexpr double kApproachStagingMaxDeferSec = 2.0;

struct ApproachStagingInput {
  bool search_goal_active{false};
  bool search_plan_healthy{false};
  bool current_pose_roomy{false};
  double deferred_seconds{0.0};
  double max_defer_seconds{kApproachStagingMaxDeferSec};
};

inline bool shouldDeferApproachForStaging(const ApproachStagingInput& input) {
  return input.search_goal_active && input.search_plan_healthy &&
         !input.current_pose_roomy &&
         input.deferred_seconds + 1e-9 < input.max_defer_seconds;
}

struct PlanFailureEscapeInput {
  std::vector<stm32_bridge::SafetyPoint> obstacles;  // fresh /scan, base frame
  stm32_bridge::SafetyFootprint footprint;           // bare 24-vertex outline
  double collision_padding{kEscapeCollisionPadding};
  double prediction_time{kEscapePredictionTime};
  double reverse_speed{kEscapeReverseSpeed};
};

struct PlanFailureEscapeChoice {
  bool moving{false};
  double v{0.0};
  double w{0.0};
  double clearance{0.0};
  bool reverse{false};
  const char* kind{"BLOCKED"};
};

inline bool planFailureEscapeDue(bool plan_failing, double failure_seconds,
                                 double no_progress_seconds, double reverse_budget_m,
                                 bool cooldown_ok) {
  return plan_failing && failure_seconds + 1e-9 >= kEscapeTriggerFailureSec &&
         no_progress_seconds + 1e-9 >= kEscapeTriggerNoProgressSec &&
         reverse_budget_m > 1e-6 && cooldown_ok;
}

inline bool planFailureEscapeFinished(double elapsed, double moved, double rotated,
                                      bool grid_clear) {
  if (elapsed >= kEscapeMaxDuration) return true;
  if (elapsed < kEscapeMinDuration) return false;
  return moved >= kEscapeMovedThreshold || rotated >= kEscapeRotatedThreshold ||
         grid_clear;
}

inline stm32_bridge::SafetyPoint escapeBodyPoint(const stm32_bridge::SafetyPoint& point,
                                                 const stm32_bridge::SafetyPoint& pose,
                                                 double yaw) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double dx = point.x - pose.x;
  const double dy = point.y - pose.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

// Signed distance from a point (already expressed in the footprint frame) to
// the bare outline: positive outside, negative inside.
inline double escapeOutlineDistance(const stm32_bridge::SafetyPoint& body_point,
                                    const stm32_bridge::SafetyFootprint& footprint) {
  const stm32_bridge::SafetyPoint origin{0.0, 0.0};
  stm32_bridge::SafetyFootprint bare = footprint;
  bare.padding = 0.0;
  const bool inside = stm32_bridge::pointInsideFootprint(body_point, origin, 0.0, bare);
  double nearest = std::numeric_limits<double>::infinity();
  const auto consider = [&](const stm32_bridge::SafetyPoint& a,
                            const stm32_bridge::SafetyPoint& b) {
    nearest = std::min(nearest,
                       std::sqrt(stm32_bridge::squaredDistanceToSegment(body_point, a, b)));
  };
  if (footprint.vertices.size() >= 3) {
    for (std::size_t i = 0; i < footprint.vertices.size(); ++i)
      consider(footprint.vertices[i],
               footprint.vertices[(i + 1) % footprint.vertices.size()]);
  } else {
    const stm32_bridge::SafetyPoint corners[4] = {
        {footprint.front, footprint.half_width},
        {footprint.front, -footprint.half_width},
        {footprint.rear, -footprint.half_width},
        {footprint.rear, footprint.half_width}};
    for (int i = 0; i < 4; ++i) consider(corners[i], corners[(i + 1) % 4]);
  }
  return inside ? -nearest : nearest;
}

inline double escapeFootprintClearance(
    const std::vector<stm32_bridge::SafetyPoint>& obstacles,
    const stm32_bridge::SafetyFootprint& footprint,
    const stm32_bridge::SafetyPoint& pose = {0.0, 0.0}, double yaw = 0.0) {
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& obstacle : obstacles) {
    nearest = std::min(nearest, escapeOutlineDistance(
                                    escapeBodyPoint(obstacle, pose, yaw), footprint));
  }
  return nearest;
}

// Highest-clearance candidate that survives the padded and the bare 24-vertex
// sweeps. Reverse must strictly increase the minimum /scan clearance; a
// turn-in-place must preserve or increase it. If nothing qualifies, the robot
// stays still: moving unchecked is never an option.
inline PlanFailureEscapeChoice selectPlanFailureEscape(
    const PlanFailureEscapeInput& input) {
  PlanFailureEscapeChoice choice;
  if (input.obstacles.empty()) return choice;
  const double current = escapeFootprintClearance(input.obstacles, input.footprint);
  choice.clearance = current;
  stm32_bridge::SafetyFootprint padded = input.footprint;
  padded.padding = std::max(0.0, input.collision_padding);
  stm32_bridge::SafetyFootprint bare = input.footprint;
  bare.padding = 0.0;
  const double horizon = std::max(0.10, input.prediction_time);
  const double speed = std::min(kEscapeReverseSpeed,
                                std::max(0.05, input.reverse_speed));

  struct Candidate {
    double v;
    double w;
    bool reverse;
  };
  const Candidate candidates[] = {
      {-speed, 0.0, true},   {-speed, 0.35, true},  {-speed, -0.35, true},
      {-speed, 0.65, true},  {-speed, -0.65, true}, {0.0, 0.75, false},
      {0.0, -0.75, false},   {0.0, 1.10, false},    {0.0, -1.10, false}};
  for (const auto& candidate : candidates) {
    if (stm32_bridge::trajectoryIntersects(input.obstacles, padded, candidate.v,
                                           candidate.w, horizon, 0.10))
      continue;
    if (stm32_bridge::trajectoryIntersects(input.obstacles, bare, candidate.v,
                                           candidate.w, horizon, 0.10))
      continue;
    double yaw = 0.0;
    const auto endpoint = stm32_bridge::integrateTwist(candidate.v, candidate.w,
                                                       horizon, &yaw);
    const double clearance =
        escapeFootprintClearance(input.obstacles, bare, endpoint, yaw);
    if (candidate.reverse && clearance <= current + 1e-6) continue;
    if (!candidate.reverse && clearance < current - 1e-6) continue;
    if (!choice.moving || clearance > choice.clearance + 1e-9) {
      choice.moving = true;
      choice.v = candidate.v;
      choice.w = candidate.w;
      choice.clearance = clearance;
      choice.reverse = candidate.reverse;
      choice.kind = candidate.reverse ? "REVERSE" : "TURN";
    }
  }
  if (!choice.moving) choice.clearance = current;
  return choice;
}

}  // namespace maze_planner
