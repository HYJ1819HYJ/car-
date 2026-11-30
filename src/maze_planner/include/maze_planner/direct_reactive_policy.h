#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <maze_planner/visual_tracking.h>
#include <maze_planner/wall_parking.h>
#include <stm32_bridge/safety_geometry.hpp>

namespace maze_planner {

constexpr double kDirectControlPeriod = .05;

struct ReactiveParameters {
  double max_speed{0.10};
  double min_approach_speed{0.10};
  double max_turn{0.25};
  double turn_gain{1.0};
  double turn_before_drive{0.44};
  double stop_ratio{0.16};
  double stop_bearing{5.0 * M_PI / 180.0};
  double avoid_distance{0.65};
  double target_distance_margin{0.25};
  double lookahead_time{2.0};
  double metric_stop_depth_min{.48};
  double metric_stop_depth_max{.63};
  bool terminal_only{false};
  double wall_align_enable_distance{0.65};
  double wall_align_lateral_deadband{0.10};
  double max_parking_yaw_rad{8.0 * M_PI / 180.0};
  double align_exit_yaw_rad{-1.0};
  double finish_box_margin{0.02};
  double min_finish_box_coverage{1.0};
  bool aim_finish_box_center{false};
  double finish_box_center_depth{0.48};
};

struct ReactiveInput {
  bool target_visible{false};
  double contour_ratio{0.0};
  double bearing{0.0};
  double target_front_distance{std::numeric_limits<double>::infinity()};
  double front_clearance{std::numeric_limits<double>::infinity()};
  bool wall_valid{false};
  bool permit_visual_stop{true};
  Point2 wall_marker;
  Point2 wall_outward{1.0, 0.0};
  std::vector<stm32_bridge::SafetyPoint> obstacles;
  stm32_bridge::SafetyFootprint footprint;
};

struct ReactiveCommand {
  double v{0.0};
  double w{0.0};
  bool complete{false};
  int avoid_side{0};  // ROS left is positive.
  const char* state{"WAIT"};
};

inline double clipped(double value, double limit) {
  return std::max(-limit, std::min(limit, value));
}

inline bool reactivePathClear(const ReactiveInput& input, double v, double w,
                              double duration) {
  return !stm32_bridge::trajectoryIntersects(input.obstacles, input.footprint,
                                               v, w, duration, 0.10);
}

inline double reactiveApproachSpeed(const ReactiveInput& input,
                                    const ReactiveParameters& p) {
  const double low = std::min(p.max_speed, std::max(0.05, p.min_approach_speed));
  if (p.max_speed <= low + 1e-6) return p.max_speed;

  double area_scale = 1.0;
  if (p.stop_ratio > 1e-6) {
    const double start_ratio = 0.45 * p.stop_ratio;
    if (input.contour_ratio > start_ratio) {
      area_scale = std::max(
          0.0, std::min(1.0, (p.stop_ratio - input.contour_ratio) /
                                 (p.stop_ratio - start_ratio)));
    }
  }
  double dist_scale = 1.0;
  if (std::isfinite(input.front_clearance) && input.front_clearance < 0.55) {
    dist_scale = std::max(0.0, std::min(1.0, (input.front_clearance - 0.20) / 0.35));
  }
  return low + (p.max_speed - low) * std::min(area_scale, dist_scale);
}

inline double effectiveAlignExitYaw(const ReactiveParameters& p) {
  if (p.align_exit_yaw_rad >= 0.0) {
    return std::min(p.align_exit_yaw_rad, p.max_parking_yaw_rad);
  }
  return std::max(0.0, std::min(0.65 * p.max_parking_yaw_rad,
                                p.max_parking_yaw_rad - 4.0 * M_PI / 180.0));
}

inline std::vector<Point2> effectiveFootprintPolygon(
    const stm32_bridge::SafetyFootprint& footprint) {
  std::vector<Point2> poly;
  poly.reserve(footprint.vertices.size());
  for (const auto& vertex : footprint.vertices) {
    poly.emplace_back(vertex.x, vertex.y);
  }
  if (poly.size() < 3) {
    poly = {{footprint.front, footprint.half_width},
            {footprint.front, -footprint.half_width},
            {footprint.rear, -footprint.half_width},
            {footprint.rear, footprint.half_width}};
  }
  return poly;
}

inline bool footprintSatisfiesFinishBox(const WallObservation& wall,
                                        const std::vector<Point2>& footprint,
                                        double finish_box_size,
                                        double margin,
                                        double min_coverage) {
  if (min_coverage < 1.0 - 1e-6) {
    return footprintFinishCoverage(wall, {}, 0.0, footprint, finish_box_size, margin) + 1e-9 >=
           min_coverage;
  }
  return footprintInsideFinish(wall, {}, 0.0, footprint, finish_box_size, margin);
}

inline bool parkingStopReached(const ReactiveInput& input, const ReactiveParameters& p) {
  if (!input.wall_valid) {
    return input.permit_visual_stop && visualStopReached(input.target_visible, input.contour_ratio,
        input.bearing, p.stop_ratio, p.stop_bearing);
  }
  const WallObservation wall{input.wall_marker, input.wall_outward};
  const double depth = -dot(wall.marker, wall.outward);
  const double yaw_err = std::abs(parkingYaw(wall));
  if (depth < p.metric_stop_depth_min || depth > p.metric_stop_depth_max ||
      yaw_err > p.max_parking_yaw_rad) {
    return false;
  }
  return footprintSatisfiesFinishBox(
      wall, effectiveFootprintPolygon(input.footprint), 0.80,
      p.finish_box_margin, p.min_finish_box_coverage);
}

inline bool terminalOffsetUnreachable(const ReactiveInput& input,
                                      const ReactiveParameters& p,
                                      double wall_depth) {
  if (!p.terminal_only || !p.aim_finish_box_center || !input.wall_valid ||
      wall_depth > 0.58) {
    return false;
  }
  if (wall_depth <= 0.52 && std::isfinite(input.front_clearance) &&
      input.front_clearance <= 0.14) {
    return true;
  }
  const double wall_lateral = std::abs(
      dot(input.wall_marker, {-input.wall_outward.y, input.wall_outward.x}));
  double remaining_depth = std::max(0.0, wall_depth - p.metric_stop_depth_min);
  if (std::isfinite(input.front_clearance)) {
    remaining_depth = std::min(remaining_depth, std::max(0.0, input.front_clearance - 0.14));
  }
  const double overhang_allowance = p.min_finish_box_coverage < 1.0 - 1e-6
      ? (1.0 - p.min_finish_box_coverage) * 2.0 * input.footprint.half_width
      : 0.0;
  const double base_lat = std::max(
      0.0, 0.40 - p.finish_box_margin - input.footprint.half_width + overhang_allowance);
  const double max_reachable_lat =
      base_lat + remaining_depth * std::tan(std::min(p.max_parking_yaw_rad, 60.0 * M_PI / 180.0));
  return wall_lateral > max_reachable_lat;
}

inline double wallAlignedSteeringBearing(const ReactiveInput& input,
                                         const ReactiveParameters& p) {
  if (!input.wall_valid) {
    return input.bearing;
  }
  const double normal_dist =
      dot(Point2(-input.wall_marker.x, -input.wall_marker.y), input.wall_outward);
  if (p.aim_finish_box_center) {
    const double aim_switch_depth =
        std::max(p.wall_align_enable_distance, p.finish_box_center_depth + 0.08);
    if (normal_dist > aim_switch_depth) {
      const Point2 aim =
          input.wall_marker + p.finish_box_center_depth * input.wall_outward;
      if (norm(aim) > 0.10) return std::atan2(aim.y, aim.x);
    }
    return input.bearing;
  }
  const Point2 tangent(-input.wall_outward.y, input.wall_outward.x);
  const double lat_offset = std::fabs(dot(input.wall_marker, tangent));
  if (normal_dist <= p.wall_align_enable_distance ||
      lat_offset <= p.wall_align_lateral_deadband) {
    return input.bearing;
  }
  const double blend =
      std::min(1.0, (lat_offset - p.wall_align_lateral_deadband) / 0.25);
  const double lead = blend * std::min(0.80, std::max(0.55, 0.55 * normal_dist));
  const Point2 aim = input.wall_marker + lead * input.wall_outward;
  return norm(aim) > 0.10 ? std::atan2(aim.y, aim.x) : input.bearing;
}

// This is local, scan-based steering: it has no map, localization or global
// planner. The serial bridge continues to apply its existing collision checks.
inline ReactiveCommand reactiveVisualCommand(const ReactiveInput& input,
                                             const ReactiveParameters& p,
                                             int previous_avoid_side,
                                             int search_side,
                                             bool previously_aligning = false) {
  ReactiveCommand result;
  if (!input.target_visible && !input.wall_valid) {
    result.state = "SEARCH";
    if (p.terminal_only) return result;
    const int side = search_side < 0 ? -1 : 1;
    if (reactivePathClear(input, 0.0, side*p.max_turn, 1.0)) {
      result.w = side*p.max_turn;
    } else if (reactivePathClear(input, 0.0, -side*p.max_turn, 1.0)) {
      result.w = -side*p.max_turn;
    } else {
      result.state = "BLOCKED";
    }
    return result;
  }

  if (parkingStopReached(input, p)) {
    result.complete = true;
    result.state = "COMPLETE";
    return result;
  }

  const double steer_bearing = wallAlignedSteeringBearing(input, p);

  // At the requested area, finish turning before accepting the stop; also
  // turn first when the paper (or centerline lead point) is far off heading.
  const bool visual_align = !input.wall_valid && input.permit_visual_stop &&
                            input.contour_ratio + 1e-7 >= p.stop_ratio;
  const double wall_depth = -dot(input.wall_marker, input.wall_outward);
  const double normal_yaw = parkingYaw({input.wall_marker, input.wall_outward});
  const double yaw_threshold = previously_aligning
      ? effectiveAlignExitYaw(p)
      : p.max_parking_yaw_rad;
  const bool final_yaw_align = input.wall_valid && wall_depth <= .65 &&
      std::abs(normal_yaw) > yaw_threshold;
  const double steer_threshold = previously_aligning ? .65 * p.turn_before_drive : p.turn_before_drive;
  const bool steer_align = std::fabs(steer_bearing) >= steer_threshold;
  if (p.terminal_only && input.wall_valid && wall_depth <= .65 &&
      !final_yaw_align && steer_align) {
    const double steer_vs_normal = std::atan2(
        std::sin(steer_bearing - normal_yaw),
        std::cos(steer_bearing - normal_yaw));
    if (std::fabs(steer_vs_normal) > p.max_parking_yaw_rad) {
      result.state = "BLOCKED";
      return result;
    }
  }
  if (visual_align || final_yaw_align || steer_align) {
    result.state = "ALIGN";
    const double align_target =
        final_yaw_align ? normal_yaw : (visual_align ? input.bearing : steer_bearing);
    const double min_sweep = .20;
    const double turn = clipped(p.turn_gain*align_target,
                                std::min(p.max_turn, std::abs(align_target) / min_sweep));
    const double duration = turn == 0.0 ? 0.0 :
        std::max(min_sweep, std::min(.55, std::abs(align_target / turn)));
    if (reactivePathClear(input, 0.0, turn, duration)) result.w = turn;
    else result.state = "BLOCKED";
    return result;
  }

  double drive_speed = reactiveApproachSpeed(input, p);
  if (input.wall_valid && wall_depth <= p.metric_stop_depth_min) {
    result.state = "BLOCKED";
    return result;
  }
  if (terminalOffsetUnreachable(input, p, wall_depth)) {
    result.state = "BLOCKED";
    return result;
  }
  if (input.wall_valid)
    drive_speed = std::min(drive_speed, std::max(.06, (wall_depth - p.metric_stop_depth_min) * 1.1));

  // A nearby return is a bypass obstacle when it is clearly in front of the
  // estimated paper plane. The paper's own wall remains the approach target.
  const bool obstacle = input.front_clearance < p.avoid_distance &&
      input.front_clearance + p.target_distance_margin < input.target_front_distance;
  if (obstacle && !p.terminal_only) {
    double left_near = std::numeric_limits<double>::infinity();
    double right_near = std::numeric_limits<double>::infinity();
    for (const auto& point : input.obstacles) {
      if (point.x < 0.0 || point.x > 1.2 || std::fabs(point.y) > 1.0) continue;
      const double distance = std::hypot(point.x, point.y);
      if (point.y >= 0.0) left_near = std::min(left_near, distance);
      else right_near = std::min(right_near, distance);
    }
    int preferred = previous_avoid_side;
    if (preferred == 0) preferred = left_near > right_near ? 1 : -1;
    const int sides[] = {preferred, -preferred};
    for (int side : sides) {
      const double turn = side*p.max_turn;
      if (reactivePathClear(input, drive_speed, turn, p.lookahead_time)) {
        result.v = drive_speed;
        result.w = turn;
        result.avoid_side = side;
        result.state = "AVOID";
        return result;
      }
    }
    for (int side : sides) {
      const double turn = side*p.max_turn;
      if (reactivePathClear(input, 0.0, turn, 1.0)) {
        result.w = turn;
        result.avoid_side = side;
        result.state = "AVOID";
        return result;
      }
    }
    result.state = "BLOCKED";
    return result;
  }

  result.v = drive_speed;
  result.w = clipped(p.turn_gain*steer_bearing, p.max_turn);
  result.state = "APPROACH";
  double duration = .60;
  if (p.terminal_only && obstacle) {
    // In terminal_only mode an oblique approach next to a side wall can trigger
    // straight-ahead front_clearance even when the curved steering arc stays
    // clear. Verify the full swept arc over avoid_distance (and conservatively
    // block if no obstacle cloud is available to verify against).
    if (input.obstacles.empty()) {
      result.v = result.w = 0.0;
      result.state = "BLOCKED";
      return result;
    }
    if (result.v > 0.0) {
      duration = std::min(p.lookahead_time,
                          std::max(duration, p.avoid_distance / result.v));
    }
  }
  if (p.terminal_only && input.wall_valid && result.v > 0.0) {
    // Wall-normal progress cannot exceed the commanded travel distance.
    // Keep a full control period inside the predicted path even at the depth limit.
    const double remaining = wall_depth - p.metric_stop_depth_min;
    result.v = std::min(result.v, remaining / kDirectControlPeriod);
    duration = std::min(duration, remaining / result.v);
  }
  if (p.terminal_only && !reactivePathClear(input, result.v, result.w, duration)) {
    result.v = result.w = 0.0;
    result.state = "BLOCKED";
  }
  return result;
}

}  // namespace maze_planner
