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

// The camera half-HFOV is 37.5 deg (0.655 rad). Start blending the finish-box
// aim back toward the observed marker at 20 deg and follow the marker fully by
// 36.7 deg, so an oblique handoff can never steer the marker out of view.
constexpr double kMarkerFovGuardRad = 0.35;
constexpr double kMarkerFovBlendRad = 0.64;
// A gimbal that is genuinely sweeping buys up to `gimbal_sweep_hold_time`
// before the base rotates. A fixed/stationary gimbal must not freeze the base.
constexpr double kSearchNoGimbalHoldTime = 0.35;
constexpr double kSearchTurnSpeed = 0.80;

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

// If the aim bearing would turn the robot away from a marker that is already
// close to the camera FOV edge, blend the aim back toward the marker bearing.
// Same-side aims are untouched (turning toward the marker cannot lose it).
inline double fovSafeAimBearing(double aim_bearing, double marker_bearing) {
  if (aim_bearing * marker_bearing >= 0.0) return aim_bearing;
  const double magnitude = std::fabs(marker_bearing);
  if (magnitude <= kMarkerFovGuardRad) return aim_bearing;
  const double blend = std::min(1.0, (magnitude - kMarkerFovGuardRad) /
                                         (kMarkerFovBlendRad - kMarkerFovGuardRad));
  return (1.0 - blend) * aim_bearing + blend * marker_bearing;
}

// The gimbal sweep only earns its hold time when the pan joint actually moves.
inline bool searchBaseTurnAllowed(double elapsed, bool gimbal_sweeping,
                                  double gimbal_hold_time) {
  return elapsed >= (gimbal_sweeping ? gimbal_hold_time
                                     : kSearchNoGimbalHoldTime);
}

inline double searchTurnSpeed(const ReactiveParameters& p) {
  return std::min(kSearchTurnSpeed, p.max_turn);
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

  // Terminal wall approach: the metric stop depth already guarantees the last
  // decimetres, so a 0.55 m front_clearance / 45% contour pre-taper would only
  // add a triple-stacked crawl (0.10 m/s) over the final 30 cm. Keep the cruise
  // speed until either the contour is nearly filled or the wall depth taper
  // takes over.
  const bool wall_terminal = p.terminal_only && input.wall_valid;
  double area_scale = 1.0;
  if (p.stop_ratio > 1e-6) {
    const double start_ratio = (wall_terminal ? 0.78 : 0.45) * p.stop_ratio;
    if (input.contour_ratio > start_ratio) {
      area_scale = std::max(
          0.0, std::min(1.0, (p.stop_ratio - input.contour_ratio) /
                                 (p.stop_ratio - start_ratio)));
    }
  }
  const double dist_start = wall_terminal ? 0.36 : 0.55;
  const double dist_floor = wall_terminal ? 0.12 : 0.20;
  double dist_scale = 1.0;
  if (std::isfinite(input.front_clearance) && input.front_clearance < dist_start) {
    dist_scale = std::max(0.0, std::min(1.0, (input.front_clearance - dist_floor) /
                                                 (dist_start - dist_floor)));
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
      if (norm(aim) > 0.10)
        return fovSafeAimBearing(std::atan2(aim.y, aim.x), input.bearing);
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
  const bool steer_align_raw = std::fabs(steer_bearing) >= steer_threshold;
  // Inside the parking zone (wall already in the finish band, body yaw already
  // within max_parking_yaw_rad) a large bearing to the paper now comes from the
  // near-field side view of the blue sheet, not from a real misalignment.
  // Decelerating to zero and spinning there used to cost 1.3-2.4 s and could
  // even increase the yaw error. Keep creeping+steering on the APPROACH arc
  // instead; final_yaw_align, visual_align, the livelock guard below and the
  // swept-arc clearance check stay in force.
  // The parking zone reaches 1.60 m: from there the finish-box aim point keeps
  // the bearing usable and the near-field side view of the blue sheet would
  // otherwise fake a large misalignment (observed 0.67 m depth, 0.32 m front,
  // 1.16 s of in-place spinning 6 cm before the stop point). It also covers the
  // visual handoff at max_handoff_distance 2.10 (R2 crossed at 1.32 m depth and
  // still braked into a 1.0 s ALIGN spin). P5b proved the old 1.05 m band is
  // unstable with the raised speed/TEB limits (R2 diverged: 44 s, 252
  // infeasible, 0% coverage), so the 1.60 m band is the validated setting.
  const double park_zone_depth =
      std::max(p.wall_align_enable_distance, 1.60);
  const bool park_zone_align = p.terminal_only && input.wall_valid &&
      wall_depth <= park_zone_depth && !final_yaw_align &&
      std::fabs(steer_bearing) < 1.05;
  const bool steer_align = steer_align_raw && !park_zone_align;
  if (p.terminal_only && input.wall_valid && wall_depth <= .65 &&
      !final_yaw_align && steer_align_raw) {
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
    drive_speed = std::min(drive_speed, std::max(p.terminal_only ? .13 : .06,
                                                (wall_depth - p.metric_stop_depth_min) * 2.2));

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
  // P5-R2 regression (+5.1 s): inside the 1.60 m parking band park_zone_align
  // suppresses the in-place ALIGN spin, but the fixed turn_gain 1.0 at the
  // 1.05 m/s terminal speed gave R = v / w = 2.10 m with only ~0.8 m left to
  // the wall. The robot drifted laterally out of the finish-box corridor and
  // blocked at 0.58 m (terminalOffsetUnreachable -> BLOCKED -> move_base
  // re-park). Trade speed for yaw rate while the band still has depth: keep
  // APPROACH rolling (never v == 0) on a ~0.45 m radius so a 0.4-0.5 rad
  // correction closes in ~0.4 s. The wall-depth taper above, the remaining
  // depth step limit below and the full swept-arc clearance check stay in
  // force; if the tighter arc is not clear the ALIGN fallback below still
  // stops the robot instead of driving it into the wall.
  if (park_zone_align && steer_align_raw) {
    const double tight_w =
        clipped(std::max(p.turn_gain, 2.2) * steer_bearing, p.max_turn);
    const double heading_scale =
        std::max(0.25, std::cos(std::min(1.2, std::fabs(steer_bearing))));
    result.v = std::min(result.v, std::min(0.45, drive_speed * heading_scale));
    result.w = tight_w;
  }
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
    // Suppressed near-wall ALIGN: if the forward arc is not clear, fall back to
    // the conservative in-place rotation (never a blind drive into the wall).
    if (park_zone_align && steer_align_raw) {
      const double min_sweep = .20;
      const double turn = clipped(p.turn_gain*steer_bearing,
                                  std::min(p.max_turn, std::abs(steer_bearing) / min_sweep));
      const double align_duration = turn == 0.0 ? 0.0 :
          std::max(min_sweep, std::min(.55, std::abs(steer_bearing / turn)));
      if (reactivePathClear(input, 0.0, turn, align_duration)) {
        result.w = turn;
        result.state = "ALIGN";
      }
    }
  }
  return result;
}

}  // namespace maze_planner
