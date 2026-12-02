#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace stm32_bridge {

inline bool limitReverseSpeed(double limit, double& v, double& w) {
  if (v >= -limit) return false;
  w *= -limit / v;
  v = -limit;
  return true;
}

// Inside the front slowdown zone, convert a nearly-in-place or close-wall
// turn-dominated command into a pure rotation (v = 0) so proportional front
// slowdown does not crush angular progress. Full swept collision checking
// (trajectoryIntersects) still validates the resulting rotation.
inline bool keepFrontLimitedRotation(double front_clearance,
                                     double stop_distance,
                                     double slow_distance,
                                     double& v,
                                     double w) {
  if (!std::isfinite(front_clearance) || !(front_clearance < slow_distance) ||
      v <= 1e-3) {
    return false;
  }
  const double span = slow_distance - stop_distance;
  const double scale =
      span > 1e-6
          ? std::max(0.0, std::min(1.0,
                                   (front_clearance - stop_distance) / span))
          : 0.0;
  const double slowed_w = std::abs(w) * scale;
  const bool tiny_creep_rotation = v < 0.03 && std::abs(w) > 0.10;
  const bool close_wall_turn =
      front_clearance <= stop_distance + 0.10 &&
      v <= 0.12 && std::abs(w) >= 0.25 && std::abs(w) >= 2.5 * v;
  // Pinched nose against a wall: the proportional gate drives both v and w
  // towards zero and the caller's autonomous emergency stop then latches w=0,
  // so the car can no longer rotate out of the corner it entered. A turn that
  // already dominates the creep is kept as pure rotation; the caller still
  // validates the (0, w) sweep with the complete footprint.
  const bool deadlocked_wall_turn =
      front_clearance <= stop_distance + 0.06 &&
      std::abs(w) >= 0.20 && std::abs(w) >= 0.8 * v && slowed_w < 0.15;
  // The proportional slowdown above multiplies v and w by the same factor so
  // the arc keeps its curvature, but inside the slow band it can push |w|
  // below the chassis stiction threshold (measured ~0.30 rad/s). There the
  // car crawls almost straight for seconds against a wall it could simply
  // rotate away from. Keep the heading rate and stop translating instead; the
  // caller still sweeps the complete footprint for the (0, w) rotation and
  // zeroes the command when that rotation is not clear.
  const double kStictionTurnRate = 0.30;
  const double kMinUsefulTurnRate = 0.20;
  const bool turn_dominated =
      v <= 0.60 && std::abs(w) >= kMinUsefulTurnRate && std::abs(w) >= 0.6 * v;
  const bool rotation_deadband =
      turn_dominated && slowed_w < kStictionTurnRate &&
      front_clearance > stop_distance + 0.02;
  if (tiny_creep_rotation || close_wall_turn || deadlocked_wall_turn ||
      rotation_deadband) {
    v = 0.0;
    return true;
  }
  return false;
}

inline void stopBlockedTrajectory(bool turn_only_safe, double& v, double& w) {
  v = 0.0;
  if (!turn_only_safe) w = 0.0;
}

struct SafetyPoint {
  double x{0.0};
  double y{0.0};
};

struct SafetyFootprint {
  double front{0.3483};
  double rear{-0.1517};
  double half_width{0.24};
  double padding{0.03};
  // Empty retains the original rectangular model. Otherwise use a validated
  // convex polygon in base_footprint, counter-clockwise, without closing point.
  std::vector<SafetyPoint> vertices;
  bool polygon_bounds_valid{false};
};

inline double cross(const SafetyPoint& a, const SafetyPoint& b,
                    const SafetyPoint& p) {
  return (b.x-a.x)*(p.y-a.y) - (b.y-a.y)*(p.x-a.x);
}

inline bool normalizeConvexFootprint(std::vector<SafetyPoint>* vertices) {
  auto& v = *vertices;
  if (v.size() > 3 && std::hypot(v.front().x-v.back().x,
                               v.front().y-v.back().y) < 1e-9) v.pop_back();
  if (v.size() < 3 || v.size() > 64) return false;
  double twice_area = 0.0;
  for (size_t i=0; i<v.size(); ++i) {
    const auto& a=v[i]; const auto& b=v[(i+1)%v.size()];
    if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
        std::hypot(a.x-b.x,a.y-b.y) < 1e-9) return false;
    twice_area += a.x*b.y-b.x*a.y;
  }
  if (std::fabs(twice_area) < 1e-10) return false;
  if (twice_area < 0.0) std::reverse(v.begin(),v.end());
  for (size_t i=0; i<v.size(); ++i) {
    const auto& a=v[i]; const auto& b=v[(i+1)%v.size()];
    // Checking every vertex also rejects self-intersecting star polygons.
    for (const auto& p:v) if (cross(a,b,p) < -1e-10) return false;
    if (cross(a,b,SafetyPoint{0.0,0.0}) < -1e-10) return false;
  }
  return true;
}

inline double squaredDistanceToSegment(const SafetyPoint& p,
                                      const SafetyPoint& a,
                                      const SafetyPoint& b) {
  const double dx=b.x-a.x,dy=b.y-a.y;
  const double t=std::max(0.0,std::min(1.0,
      ((p.x-a.x)*dx+(p.y-a.y)*dy)/(dx*dx+dy*dy)));
  const double ex=p.x-a.x-t*dx,ey=p.y-a.y-t*dy;
  return ex*ex+ey*ey;
}

// Front/rear clearance must start at the actual outline at this lateral
// position, rather than the rectangular envelope's furthest nose. The body
// interval is the polygon's own extent at |y| (clamped into the outline), so a
// corner that sits beside the tapered nose is not measured against the nose's
// full length. The envelope is only the fallback when no polygon is loaded.
inline void longitudinalBodyLimits(const SafetyFootprint& footprint, double y,
                                   double* rear, double* front) {
  *rear=footprint.rear; *front=footprint.front;
  if (footprint.vertices.empty()) return;
  double ymin=footprint.vertices.front().y,ymax=ymin;
  for (const auto& p:footprint.vertices) {ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);}
  y=std::max(ymin,std::min(ymax,y));
  bool found=false;
  double rear_lim=0.0,front_lim=0.0;
  for (size_t i=0;i<footprint.vertices.size();++i) {
    const auto& a=footprint.vertices[i];
    const auto& b=footprint.vertices[(i+1)%footprint.vertices.size()];
    if (y < std::min(a.y,b.y)-1e-10 || y > std::max(a.y,b.y)+1e-10) continue;
    double lo,hi;
    if (std::fabs(a.y-b.y)<1e-10) {lo=std::min(a.x,b.x);hi=std::max(a.x,b.x);}
    else {lo=hi=a.x+(b.x-a.x)*std::max(0.,std::min(1.,(y-a.y)/(b.y-a.y)));}
    if (!found) {rear_lim=lo;front_lim=hi;found=true;}
    else {rear_lim=std::min(rear_lim,lo);front_lim=std::max(front_lim,hi);}
  }
  // Report the polygon's own boundary: the envelope only applies when no
  // outline is loaded, otherwise the rounded nose would be truncated.
  if (found) { *rear=rear_lim; *front=front_lim; }
}

inline SafetyPoint integrateTwist(const double v, const double w,
                                  const double time, double* yaw) {
  *yaw = w * time;
  if (std::fabs(w) < 1e-6) {
    return SafetyPoint{v * time, 0.0};
  }
  return SafetyPoint{(v / w) * std::sin(*yaw),
                     (v / w) * (1.0 - std::cos(*yaw))};
}

inline bool pointInsideFootprint(const SafetyPoint& point,
                                 const SafetyPoint& robot_position,
                                 const double robot_yaw,
                                 const SafetyFootprint& footprint) {
  const double dx = point.x - robot_position.x;
  const double dy = point.y - robot_position.y;
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  // Transform the fixed obstacle from the current base frame into the
  // predicted vehicle frame.
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  if (!footprint.vertices.empty()) {
    if (!std::isfinite(local_x) || !std::isfinite(local_y)) return false;
    const SafetyPoint p{local_x,local_y};
    const double padding=std::max(0.0,footprint.padding);
    if (footprint.polygon_bounds_valid &&
        (local_x < footprint.rear-padding || local_x > footprint.front+padding ||
         std::fabs(local_y) > footprint.half_width+padding)) return false;
    bool inside=true;
    bool within_margin=false;
    for (size_t i=0; i<footprint.vertices.size(); ++i) {
      const auto& a=footprint.vertices[i];
      const auto& b=footprint.vertices[(i+1)%footprint.vertices.size()];
      if (cross(a,b,p) < -1e-10) inside=false;
      if (squaredDistanceToSegment(p,a,b) <= padding*padding+1e-12)
        within_margin=true;
    }
    return inside || within_margin;
  }
  return local_x >= footprint.rear - footprint.padding &&
         local_x <= footprint.front + footprint.padding &&
         std::fabs(local_y) <= footprint.half_width + footprint.padding;
}

// Check the complete asymmetric rectangular vehicle along a constant-twist
// trajectory.  This is intentionally independent of ROS so it can be tested.
inline bool trajectoryIntersects(const std::vector<SafetyPoint>& obstacles,
                                 const SafetyFootprint& footprint,
                                 const double v, const double w,
                                 const double horizon,
                                 const double requested_step) {
  if (obstacles.empty()) return false;
  const double duration = std::max(0.0, horizon);
  const double step = std::max(0.01, requested_step);
  const int samples = std::max(1, static_cast<int>(std::ceil(duration / step)));
  for (int sample = 0; sample <= samples; ++sample) {
    const double time = duration * static_cast<double>(sample) /
                        static_cast<double>(samples);
    double yaw = 0.0;
    const SafetyPoint pose = integrateTwist(v, w, time, &yaw);
    for (const SafetyPoint& obstacle : obstacles) {
      if (pointInsideFootprint(obstacle, pose, yaw, footprint)) return true;
    }
  }
  return false;
}

}  // namespace stm32_bridge
