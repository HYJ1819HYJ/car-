#pragma once
// Checked deadlock escapes and narrow-clearance speed limiting for
// ForwardTebLocalPlanner.
//
// Everything here is pure geometry over a costmap snapshot plus the unpadded
// robot outline, so it is unit-testable and costs a bounded number of grid
// reads per 10 Hz control tick.  No function ever returns a motion that was
// not swept against the full outline: the escape candidates all pass through
// pathFreeOrPaddingEscape(), which guarantees zero physical collision at
// padding 0 and a monotone non-increasing padding violation.
#include <maze_smooth_planner/smoother.h>
#include <costmap_2d/cost_values.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace maze_smooth_planner {

// TEB's min_obstacle_dist is 0.05 m, so anything closer makes every one of its
// trajectories infeasible.  That band is the escape hand-back threshold.
constexpr double kTebInfeasibleBand = 0.05;
// Narrow-gate limiter.  "width" is left_clr + right_clr, i.e. the free space
// the body leaves across the corridor: 0.17 m is a 0.65 m gate for a 0.48 m
// body, 0.24 m a 0.72 m gate, 0.27 m a 0.75 m gate.
//
// The previous band capped every medium corridor (0.80 m passage => 0.32 m
// width) and throttled a 0.65 m gate to 0.55 m/s, which cost Map06 +2.8 s and
// Map07 +2.1 s versus the un-limited baseline.  The band now only starts at a
// genuine tight gate (0.73 m passage) and releases completely by 0.75 m, so a
// medium corridor keeps TEB's own speed.  The physical guarantees are
// unchanged: TEB's swept trajectory check, serial_bridge's 24-vertex sweep at
// safety_collision_padding and the 0.12 m emergency stop remain authoritative.
constexpr double kGateBlockedWidth = 0.18;  // at or below: tightest gate cap
constexpr double kGateNarrowWidth = 0.25;   // cap reaches kGateNarrowCap here
constexpr double kGateOpenWidth = 0.27;     // at or above: no gate cap at all
constexpr double kGateBlockedCap = 0.65;    // m/s at a 0.65 m gate
constexpr double kGateNarrowCap = 0.95;     // m/s at a 0.73 m gate
// The pinch band keeps iter1's reach verbatim: below 8 cm of outline clearance
// the robot is one steering error from the 2 cm smooth-planner start padding,
// and getting inside that padding is what turns a nudge into a plan deadlock.
constexpr double kPinchClearance = 0.08;    // outline closer than this is a pinch
constexpr double kPinchBlockedCap = 0.50;   // m/s when touching
constexpr double kPinchOpenCap = 1.00;      // m/s at kPinchClearance
// Turning-corner guard.  At the 1.55-1.75 m/s cruise envelope unlocked in
// Iteration 4, the 80 ms linear / 110 ms angular chassis lag can swing the
// long nose (0.3483 m) or a rear corner into a nearby wall before TEB
// corrects.  Only a *sharp* turn next to an obstacle is capped; straightaways
// (|w| < 0.85 rad/s) and turns with >= 0.14 m of outline clearance keep the
// full cruise command.  The cap scales v and w together, preserving curvature.
constexpr double kCornerTurnRate = 0.85;       // rad/s, minimum turning command
constexpr double kCornerBlockedClearance = 0.08;
constexpr double kCornerClearance = 0.14;      // m, release at or above this
constexpr double kCornerBlockedCap = 0.75;     // m/s at <= 0.08 m
constexpr double kCornerOpenCap = 1.25;        // m/s just below 0.14 m
// The proven 1.35 m/s baseline is left byte-for-byte untouched: the guard
// only trims commands from the higher envelope it exists to protect.
constexpr double kCornerMinSpeed = 1.40;       // m/s, below this: no cap
constexpr double kLimiterMinSpeed = 0.55;   // only trim faster TEB output
constexpr double kFlankProbeRange = 0.60;
constexpr double kFlankStep = 0.01;
// The pinch band only reads 0.08 m, but the turning-corner guard needs the
// exact clearance up to its 0.14 m release point, so probe 0.16 m.
constexpr double kEdgeClearanceRange = 0.16;
constexpr double kProbeSpacing = 0.15;
constexpr double kProbeMinDistance = 0.85;
constexpr double kProbeMaxDistance = 1.10;
constexpr double kProbeTime = 0.65;
constexpr double kEscapeClearanceRange = 0.16;
constexpr double kEscapeGain = 0.005;      // "strictly better clearance" (m)
constexpr double kEscapeAlignGate = 0.20;  // cos() of useful plan progress
constexpr double kAlignWeight = 0.10;      // metres per unit of alignment
constexpr double kProgressWeight = 0.30;   // metres per travelled metre
constexpr double kTurnAlignGate = 0.02;    // minimum cos() gain for a turn
constexpr double kPlanLookahead = 0.60;
constexpr double kMinReverseBudget = 0.02;

// Exact unicycle pose after t seconds at constant (v, w).
inline Pose arcPose(const Pose& start, double v, double w, double t) {
  if (std::abs(w) < 1e-9)
    return {start.x + v * t * std::cos(start.yaw),
            start.y + v * t * std::sin(start.yaw), start.yaw};
  const double yaw = start.yaw + w * t;
  return {start.x + v / w * (std::sin(yaw) - std::sin(start.yaw)),
          start.y + v / w * (std::cos(start.yaw) - std::cos(yaw)), yaw};
}

// Arc sampled at `step` seconds up to `duration`, starting with `start`.
inline std::vector<Pose> arcPath(const Pose& start, double v, double w,
                                 double duration, double step) {
  std::vector<Pose> path{start};
  const int n = std::max(1, static_cast<int>(std::ceil(duration / step)));
  path.reserve(n + 1);
  for (int i = 1; i <= n; ++i) path.push_back(arcPose(start, v, w, duration * i / n));
  return path;
}

// Out-of-map cells are blocked, exactly like poseFree()/collisionCells().
inline bool cellBlocked(const costmap_2d::Costmap2D& map, int x, int y) {
  if (x < 0 || y < 0 || x >= static_cast<int>(map.getSizeInCellsX()) ||
      y >= static_cast<int>(map.getSizeInCellsY()))
    return true;
  return map.getCharMap()[y * map.getSizeInCellsX() + x] >=
         costmap_2d::LETHAL_OBSTACLE;
}

inline bool worldCellBlocked(const costmap_2d::Costmap2D& map, double x, double y) {
  unsigned int mx = 0, my = 0;
  if (!std::isfinite(x + y) || !map.worldToMap(x, y, mx, my)) return true;
  return cellBlocked(map, static_cast<int>(mx), static_cast<int>(my));
}

// Distance from (x, y) to the nearest blocked cell boundary, capped at
// max_range.  Cells are treated as inscribed circles, so the result never
// overstates the free space (axis-aligned walls are exact).
inline double lethalClearance(double x, double y,
                              const costmap_2d::Costmap2D& map,
                              double max_range) {
  unsigned int cx = 0, cy = 0;
  if (!std::isfinite(x + y) || !map.worldToMap(x, y, cx, cy)) return 0.0;
  const double res = map.getResolution();
  const int radius = std::max(1, static_cast<int>(std::ceil(max_range / res)));
  const double half_cell = .5 * res;
  double best = max_range;
  for (int dy = -radius; dy <= radius; ++dy)
    for (int dx = -radius; dx <= radius; ++dx) {
      if (!cellBlocked(map, static_cast<int>(cx) + dx, static_cast<int>(cy) + dy))
        continue;
      best = std::min(best, std::max(0.0, std::hypot(dx, dy) * res - half_cell));
      if (best <= 0.0) return 0.0;
    }
  return best;
}

// Narrowest gap from any point of the unpadded outline to a blocked cell.
inline double footprintClearance(const Pose& pose,
                                 const costmap_2d::Costmap2D& map,
                                 const std::vector<geometry_msgs::Point>& body,
                                 double max_range) {
  if (body.size() < 3 || !std::isfinite(pose.x + pose.y + pose.yaw)) return 0.0;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double best = max_range;
  for (std::size_t i = 0; i < body.size(); ++i) {
    const auto& a = body[i];
    const auto& b = body[(i + 1) % body.size()];
    const double ax = pose.x + c * a.x - s * a.y;
    const double ay = pose.y + s * a.x + c * a.y;
    const double bx = pose.x + c * b.x - s * b.y;
    const double by = pose.y + s * b.x + c * b.y;
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(bx - ax, by - ay) / .05)));
    for (int j = 0; j <= n; ++j) {
      const double t = static_cast<double>(j) / n;
      best = std::min(best, lethalClearance(ax + t * (bx - ax), ay + t * (by - ay),
                                            map, best));
      if (best <= 0.0) return 0.0;
    }
  }
  return best;
}

// Axis-aligned extents of the outline in the body frame.
struct BodyExtents { double min_x = 0, max_x = 0, min_y = 0, max_y = 0; };
inline BodyExtents bodyExtents(const std::vector<geometry_msgs::Point>& body) {
  BodyExtents e;
  if (body.empty()) return e;
  e.min_x = e.max_x = body.front().x;
  e.min_y = e.max_y = body.front().y;
  for (const auto& p : body) {
    e.min_x = std::min(e.min_x, p.x);
    e.max_x = std::max(e.max_x, p.x);
    e.min_y = std::min(e.min_y, p.y);
    e.max_y = std::max(e.max_y, p.y);
  }
  return e;
}

// Distance along `angle` from (x, y) to the first blocked cell.  The march is
// refined by bisection, so the reported gap is the physical one and not a rung
// of the scan; nothing found within max_range reports max_range.
inline double rayGap(double x, double y, double angle,
                     const costmap_2d::Costmap2D& map, double max_range) {
  const double ux = std::cos(angle), uy = std::sin(angle);
  const auto blocked_at = [&](double d) {
    return worldCellBlocked(map, x + ux * d, y + uy * d);
  };
  double last_free = 0.0;
  for (double d = kFlankStep; d <= max_range + 1e-9; d += kFlankStep) {
    if (!blocked_at(d)) { last_free = d; continue; }
    double lo = last_free, hi = d;
    for (int i = 0; i < 6; ++i) {
      const double mid = .5 * (lo + hi);
      (blocked_at(mid) ? hi : lo) = mid;
    }
    return lo;
  }
  return max_range;
}

// Free room in the four body-frame directions, measured from the outline's
// extreme points.  "total" is the room the body can still gain or lose, so it
// is the right progress measure for an escape: backing out of a pin grows the
// front gap even when the flanks stay the corridor bottleneck.
struct DirectionalGaps {
  double front = kFlankProbeRange;
  double rear = kFlankProbeRange;
  double left = kFlankProbeRange;
  double right = kFlankProbeRange;
  double total() const { return front + rear + left + right; }
};

inline DirectionalGaps directionalGaps(const Pose& pose,
                                       const costmap_2d::Costmap2D& map,
                                       const std::vector<geometry_msgs::Point>& body) {
  DirectionalGaps gaps;
  const BodyExtents ext = bodyExtents(body);
  const double mid_x = .5 * (ext.min_x + ext.max_x);
  const double mid_y = .5 * (ext.min_y + ext.max_y);
  const double half_width = .5 * (ext.max_y - ext.min_y);
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const auto at = [&](double x, double y, double heading) {
    return rayGap(pose.x + c * x - s * y, pose.y + s * x + c * y, pose.yaw + heading,
                  map, kFlankProbeRange);
  };
  gaps.front = at(ext.max_x, mid_y, 0.0);
  gaps.rear = at(ext.min_x, mid_y, M_PI);
  gaps.left = at(mid_x, half_width, M_PI_2);
  gaps.right = at(mid_x, -half_width, -M_PI_2);
  return gaps;
}

// Cross-section of the predicted arc: the flank gaps of the narrowest sample
// and the narrowest outline clearance over all samples.
struct CorridorProbe {
  double left = kFlankProbeRange;
  double right = kFlankProbeRange;
  double min_edge = kEdgeClearanceRange;
  double distance = 0.0;
  double width() const { return left + right; }
};

inline CorridorProbe corridorProbe(const Pose& start, double v, double w,
                                   double probe_distance,
                                   const costmap_2d::Costmap2D& map,
                                   const std::vector<geometry_msgs::Point>& body) {
  CorridorProbe probe;
  const BodyExtents ext = bodyExtents(body);
  const double mid_x = .5 * (ext.min_x + ext.max_x);
  const double half_width = .5 * (ext.max_y - ext.min_y);
  const int samples = std::max(1, static_cast<int>(std::ceil(probe_distance / kProbeSpacing)));
  for (int i = 0; i <= samples; ++i) {
    const double d = std::min(probe_distance, kProbeSpacing * i);
    const Pose p = arcPose(start, v, w, v > 1e-6 ? d / v : 0.0);
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    const double left = rayGap(p.x + c * mid_x - s * half_width,
                               p.y + s * mid_x + c * half_width,
                               p.yaw + M_PI_2, map, kFlankProbeRange);
    const double right = rayGap(p.x + c * mid_x + s * half_width,
                                p.y + s * mid_x - c * half_width,
                                p.yaw - M_PI_2, map, kFlankProbeRange);
    if (left + right < probe.left + probe.right) {
      probe.left = left;
      probe.right = right;
    }
    probe.min_edge =
        std::min(probe.min_edge, footprintClearance(p, map, body, kEdgeClearanceRange));
    probe.distance = d;
  }
  return probe;
}

// Corner-only cap for a sharp turn near an obstacle.  This is deliberately
// independent of the gate/pinch bands: it trims exactly the higher-speed
// envelope that Iteration 4 unlocks, and is inactive at the old 1.35 m/s
// cruise whenever the older pinch cap is the lower one.
struct CornerSpeedLimit {
  double scale = 1.0;
  double cap = 0.0;
  bool active = false;
};

inline CornerSpeedLimit turningCornerSpeedLimit(const CorridorProbe& probe,
                                                double v, double w) {
  CornerSpeedLimit limit;
  if (!(v > kCornerMinSpeed) || !std::isfinite(v + w) ||
      std::abs(w) < kCornerTurnRate || probe.min_edge >= kCornerClearance)
    return limit;
  const double t = std::max(0.0, std::min(1.0,
      (probe.min_edge - kCornerBlockedClearance) /
          (kCornerClearance - kCornerBlockedClearance)));
  const double cap = kCornerBlockedCap + (kCornerOpenCap - kCornerBlockedCap) * t;
  if (v <= cap + 1e-9) return limit;
  limit.active = true;
  limit.cap = cap;
  limit.scale = cap / v;
  return limit;
}

// Speed scale for a successful TEB command.  1.0 in open and medium corridors;
// a smooth 0.55..1.0 cap inside tight bilateral gates and one-sided pinches.
struct SpeedLimit {
  double scale = 1.0;
  double cap = 0.0;  // effective m/s cap that produced the scale
  const char* reason = "open";
  CorridorProbe probe;
};

inline SpeedLimit narrowClearanceSpeedLimit(
    const Pose& start, double v, double w, const costmap_2d::Costmap2D& map,
    const std::vector<geometry_msgs::Point>& body) {
  SpeedLimit limit;
  if (!(v > kLimiterMinSpeed) || !std::isfinite(v + w)) {
    limit.reason = "not_limited";
    return limit;
  }
  limit.probe = corridorProbe(
      start, v, w,
      std::min(kProbeMaxDistance, std::max(kProbeMinDistance, v * kProbeTime)), map, body);
  const double width = limit.probe.width();
  double scale = 1.0;
  if (width < kGateOpenWidth) {
    limit.reason = "bilateral_gate";
    if (width <= kGateBlockedWidth) {
      limit.cap = kGateBlockedCap;
    } else if (width <= kGateNarrowWidth) {
      limit.cap = kGateBlockedCap + (kGateNarrowCap - kGateBlockedCap) *
                                        (width - kGateBlockedWidth) /
                                        (kGateNarrowWidth - kGateBlockedWidth);
    } else {
      // Release band: interpolate the scale so the cap reaches 1.0 exactly at
      // kGateOpenWidth without needing an absolute full-speed constant.
      const double narrow_scale = std::min(1.0, kGateNarrowCap / v);
      const double released = narrow_scale + (1.0 - narrow_scale) *
                                                 (width - kGateNarrowWidth) /
                                                 (kGateOpenWidth - kGateNarrowWidth);
      scale = std::min(1.0, released);
      limit.cap = scale * v;
    }
    scale = std::min(scale, std::min(1.0, limit.cap / v));
  }
  if (limit.probe.min_edge < kPinchClearance) {
    const double pinch_cap = kPinchBlockedCap + (kPinchOpenCap - kPinchBlockedCap) *
                                                   (limit.probe.min_edge / kPinchClearance);
    const double pinch_scale = std::min(1.0, pinch_cap / v);
    if (pinch_scale < scale) {
      scale = pinch_scale;
      limit.cap = pinch_cap;
      limit.reason = "pinch";
    }
  }
  const CornerSpeedLimit corner = turningCornerSpeedLimit(limit.probe, v, w);
  if (corner.active && corner.scale < scale) {
    scale = corner.scale;
    limit.cap = corner.cap;
    limit.reason = "turn_corner";
  }
  limit.scale = std::max(0.0, std::min(1.0, scale));
  return limit;
}

// Inputs of the checked TEB-failure escape.  Defaults are the production caps.
struct EscapeParams {
  double padding = 0.02;          // reverse_collision_padding
  double forward_horizon = 0.40;  // s
  double turn_horizon = 0.40;     // s
  double reverse_horizon = 0.60;  // s
  double max_reverse_speed = 0.15;
  double reverse_remaining = 0.40;  // max_continuous_reverse_dist left
  bool allow_reverse = false;
  bool reverse_only = false;  // active reverse-escape hold
  bool have_plan = false;
  double plan_heading = 0.0;  // local-frame yaw toward the plan lookahead
};

struct EscapeCommand {
  bool valid = false;
  double v = 0.0;
  double w = 0.0;
  const char* mode = "teb_fail_all_blocked";
  double clearance = 0.0;
};

// Bounded, fully checked anti-deadlock escape.
//  Priority 1  forward / gentle-arc nudge   v in {0.28, 0.16}, w in {0, +-0.45, +-0.90, +-1.30}
//  Priority 2  turn in place                v = 0,           w in {+-0.70, +-1.15}
//  Priority 3  controlled reverse / arc     v = -min(cap, remaining/horizon), w in {0, +-0.35, +-0.70}
// A candidate is only returned when pathFreeOrPaddingEscape() accepts the whole
// swept arc, so the caller can never publish an unchecked manoeuvre.
inline EscapeCommand selectEscapeCommand(
    const Pose& start, const costmap_2d::Costmap2D& map,
    const std::vector<geometry_msgs::Point>& body, const EscapeParams& p) {
  EscapeCommand result;
  if (body.size() < 3 || !std::isfinite(start.x + start.y + start.yaw)) return result;
  // Only escape when the body is physically free: inside a blocked cell every
  // swept command is meaningless and must stay refused.
  if (!poseFree(start, map, body, 0.0)) return result;
  const double padding = std::max(0.0, p.padding);
  const DirectionalGaps room = directionalGaps(start, map, body);
  const double start_edge = footprintClearance(start, map, body, kEscapeClearanceRange);
  const bool start_padded = !poseFree(start, map, body, padding);
  const double dir_x = std::cos(p.plan_heading), dir_y = std::sin(p.plan_heading);
  double best_score = -1.0e9;

  if (!p.reverse_only) {
    for (const double v : {0.28, 0.16}) {
      for (const double w : {0.0, 0.45, -0.45, 0.90, -0.90, 1.30, -1.30}) {
        const auto arc = arcPath(start, v, w, p.forward_horizon, .05);
        const Pose& end = arc.back();
        const double travel = std::hypot(end.x - start.x, end.y - start.y);
        const double align = !p.have_plan ? 1.0
            : travel > 1e-6 ? ((end.x - start.x) * dir_x + (end.y - start.y) * dir_y) / travel
                            : std::cos(end.yaw - p.plan_heading);
        // A curling "forward" arc that travels backwards is not progress.
        if (p.have_plan && align < 0.0) continue;
        if (!poseFree(end, map, body, 0.0)) continue;  // cheap necessary gate
        if (!pathFreeOrPaddingEscape(arc, map, body, padding)) continue;
        const DirectionalGaps gained = directionalGaps(end, map, body);
        const bool free_end = poseFree(end, map, body, padding);
        const bool gains = gained.total() > room.total() + kEscapeGain &&
                           (!p.have_plan || align > kEscapeAlignGate);
        if (!free_end && !gains) continue;
        const double score = gained.total() + kAlignWeight * align + kProgressWeight * travel;
        if (score > best_score) {
          best_score = score;
          result.valid = true;
          result.v = v;
          result.w = w;
          result.mode = "teb_fail_forward_escape";
          result.clearance = footprintClearance(end, map, body, kEscapeClearanceRange);
        }
      }
    }
    if (result.valid) return result;

    for (const double w : {0.70, -0.70, 1.15, -1.15}) {
      const auto arc = arcPath(start, 0.0, w, p.turn_horizon, .05);
      const Pose& end = arc.back();
      if (!poseFree(end, map, body, 0.0)) continue;
      if (!pathFreeOrPaddingEscape(arc, map, body, padding)) continue;
      const double edge = footprintClearance(end, map, body, kEscapeClearanceRange);
      const double align_gain = !p.have_plan ? 0.0
          : std::cos(end.yaw - p.plan_heading) - std::cos(start.yaw - p.plan_heading);
      const bool gains = edge > start_edge + kEscapeGain;
      const bool aligns = p.have_plan && align_gain > kTurnAlignGate;
      if (!gains && !aligns) continue;
      const double score = edge + .15 * align_gain + (gains ? .05 : 0.0);
      if (score > best_score) {
        best_score = score;
        result.valid = true;
        result.v = 0.0;
        result.w = w;
        result.mode = "teb_fail_turn_escape";
        result.clearance = edge;
      }
    }
    if (result.valid) return result;
  }

  if (p.allow_reverse && p.reverse_remaining > kMinReverseBudget) {
    const double speed = std::min(
        p.max_reverse_speed, p.reverse_remaining / std::max(.05, p.reverse_horizon));
    if (speed > 1e-3) {
      for (const double w : {0.0, 0.35, -0.35, 0.70, -0.70}) {
        const auto arc = arcPath(start, -speed, w, p.reverse_horizon, .05);
        const Pose& end = arc.back();
        if (!poseFree(end, map, body, 0.0)) continue;
        if (!pathFreeOrPaddingEscape(arc, map, body, padding)) continue;
        // Backing out of a pin grows the front gap even when the flanks stay
        // the corridor bottleneck, so progress is measured over all four sides.
        const DirectionalGaps gained = directionalGaps(end, map, body);
        const bool cleared = start_padded && poseFree(end, map, body, padding);
        if (!(gained.total() > room.total() + kEscapeGain || cleared)) continue;
        const double score = gained.total() - .02 * std::abs(w);
        if (score > best_score) {
          best_score = score;
          result.valid = true;
          result.v = -speed;
          result.w = w;
          result.mode = "teb_fail_reverse_escape";
          result.clearance = footprintClearance(end, map, body, kEscapeClearanceRange);
        }
      }
    }
  }
  return result;
}

// Direction of the local plan ~lookahead metres ahead of the nearest plan
// vertex.  Returns false for an empty, one-pose, or stale plan so the caller
// falls back to clearance-only escapes.
inline bool planLookaheadHeading(const std::vector<Pose>& plan, const Pose& start,
                                 double lookahead, double max_distance,
                                 double* heading) {
  if (!heading || plan.size() < 2) return false;
  std::size_t nearest = 0;
  double nearest_distance = 1.0e9;
  for (std::size_t i = 0; i < plan.size(); ++i) {
    const double d = std::hypot(plan[i].x - start.x, plan[i].y - start.y);
    if (d < nearest_distance) { nearest_distance = d; nearest = i; }
  }
  if (nearest_distance > max_distance) return false;
  double travelled = 0.0;
  std::size_t target = nearest;
  for (std::size_t i = nearest + 1; i < plan.size(); ++i) {
    travelled += std::hypot(plan[i].x - plan[i - 1].x, plan[i].y - plan[i - 1].y);
    target = i;
    if (travelled >= lookahead) break;
  }
  if (target == nearest) return false;
  const double dx = plan[target].x - start.x, dy = plan[target].y - start.y;
  if (std::hypot(dx, dy) < 1e-6) return false;
  *heading = std::atan2(dy, dx);
  return true;
}

}  // namespace maze_smooth_planner
