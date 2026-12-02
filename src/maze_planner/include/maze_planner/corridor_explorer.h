#pragma once

#include <nav_msgs/OccupancyGrid.h>
#include <maze_planner/wall_parking.h>

#include <array>
#include <cstdint>
#include <functional>
#include <queue>
#include <utility>

namespace maze_planner {

// OccupancyGrid encoding from costmap_2d: 99 is inscribed, 100 is lethal.
class CorridorGrid {
 public:
  explicit CorridorGrid(const nav_msgs::OccupancyGrid& map)
      : width(map.info.width), height(map.info.height), resolution(map.info.resolution),
        origin(map.info.origin.position.x, map.info.origin.position.y),
        yaw(2 * std::atan2(map.info.origin.orientation.z, map.info.origin.orientation.w)),
        cost(map.data) {}

  bool valid() const {
    return width > 0 && height > 0 && resolution > 0 &&
           cost.size() == static_cast<std::size_t>(width) * height;
  }
  int index(int x, int y) const {
    return x >= 0 && y >= 0 && x < width && y < height ? y * width + x : -1;
  }
  Point2 local(const Point2& p) const { return (1.0 / resolution) * rotate(p - origin, -yaw); }
  int cell(const Point2& p) const {
    const auto v = local(p);
    if (!(v.x >= 0 && v.y >= 0 && v.x < width && v.y < height)) return -1;
    return index(std::floor(v.x), std::floor(v.y));
  }
  Point2 center(int i) const {
    return origin + resolution * rotate({i % width + .5, i / width + .5}, yaw);
  }
  bool lethal(int i) const { return i < 0 || cost[i] < 0 || cost[i] >= 100; }

  bool clear(const Point2& p, double radius, int center_limit) const {
    if (!valid()) return false;
    const int i = cell(p);
    if (i < 0 || lethal(i) || cost[i] >= center_limit) return false;
    const int cells = std::ceil(radius / resolution);
    const auto v = local(p);
    for (int y = i / width - cells; y <= i / width + cells; ++y) {
      for (int x = i % width - cells; x <= i % width + cells; ++x) {
        if (!lethal(index(x, y))) continue;
        const double dx = v.x - std::max<double>(x, std::min<double>(v.x, x + 1));
        const double dy = v.y - std::max<double>(y, std::min<double>(v.y, y + 1));
        if (std::hypot(dx, dy) * resolution < radius) return false;
      }
    }
    return true;
  }

  bool footprintClear(const Point2& pose, double heading,
                      const std::vector<Point2>& footprint, double padding = 0.0) const {
    if (!valid() || footprint.size() < 3) return false;
    const int i = cell(pose);
    if (lethal(i) || cost[i] >= 99) return false;
    std::vector<Point2> polygon;
    double x_min = width, y_min = height, x_max = 0, y_max = 0;
    for (const auto& p : footprint) {
      // costmap_2d::padFootprint adds sign0(coordinate) * padding per axis.
      const Point2 padded(p.x + (p.x < 0.0 ? -padding : padding),
                          p.y + (p.y < 0.0 ? -padding : padding));
      const auto v = local(pose + rotate(padded, heading));
      polygon.push_back(v);
      x_min = std::min(x_min, v.x); y_min = std::min(y_min, v.y);
      x_max = std::max(x_max, v.x); y_max = std::max(y_max, v.y);
    }
    if (x_min < 0 || y_min < 0 || x_max >= width || y_max >= height) return false;
    // The STL footprint is a convex hull. Test overlap with the whole cell
    // using separating axes from the polygon and from the cell.
    for (int y = std::floor(y_min); y <= std::floor(y_max); ++y) {
      for (int x = std::floor(x_min); x <= std::floor(x_max); ++x) {
        if (!lethal(index(x, y))) continue;
        bool separated = false;
        for (std::size_t k = 0; k < polygon.size(); ++k) {
          const auto edge = polygon[(k + 1) % polygon.size()] - polygon[k];
          const Point2 axis(-edge.y, edge.x);
          double low = dot(axis, polygon.front()), high = low;
          for (const auto& v : polygon) {
            low = std::min(low, dot(axis, v));
            high = std::max(high, dot(axis, v));
          }
          const double middle = dot(axis, {x + .5, y + .5});
          const double radius = .5 * (std::abs(axis.x) + std::abs(axis.y));
          if (high < middle - radius || low > middle + radius) {
            separated = true;
            break;
          }
        }
        if (!separated) return false;
      }
    }
    return true;
  }

  int width, height;
  double resolution;
  Point2 origin;
  double yaw;
  std::vector<int8_t> cost;
};

inline std::array<int, 8> gridNeighbors(const CorridorGrid& grid, int i) {
  const int x = i % grid.width, y = i / grid.width;
  return {{grid.index(x - 1, y), grid.index(x + 1, y), grid.index(x, y - 1),
           grid.index(x, y + 1), grid.index(x - 1, y - 1), grid.index(x + 1, y - 1),
           grid.index(x - 1, y + 1), grid.index(x + 1, y + 1)}};
}

template <typename PassableFn>
inline std::vector<double> geodesicDistances(
    const CorridorGrid& grid, const std::vector<int>& seeds, PassableFn passable,
    double limit = std::numeric_limits<double>::infinity()) {
  std::vector<double> distance(grid.cost.size(), std::numeric_limits<double>::infinity());
  if (!grid.valid() || !(limit > 0.0)) return distance;
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  for (int seed : seeds) {
    if (seed < 0 || seed >= static_cast<int>(grid.cost.size())) continue;
    if (distance[seed] == 0.0) continue;
    distance[seed] = 0.0;
    queue.emplace(0.0, seed);
  }
  while (!queue.empty()) {
    const auto entry = queue.top();
    queue.pop();
    if (entry.first != distance[entry.second]) continue;
    const auto adjacent = gridNeighbors(grid, entry.second);
    for (std::size_t k = 0; k < adjacent.size(); ++k) {
      const int i = adjacent[k];
      if (!passable(i)) continue;
      if (k >= 4 && (!passable(adjacent[(k - 4) % 2]) || !passable(adjacent[k / 2])))
        continue;
      const double d = entry.first + grid.resolution * (k < 4 ? 1.0 : std::sqrt(2.0));
      if (d < distance[i] && d <= limit) {
        distance[i] = d;
        queue.emplace(d, i);
      }
    }
  }
  return distance;
}

inline std::vector<double> obstacleClearanceMap(const CorridorGrid& grid, double limit) {
  if (!grid.valid() || !(limit > 0.0)) {
    return std::vector<double>(grid.cost.size(), std::numeric_limits<double>::infinity());
  }
  std::vector<int> obstacles;
  for (int i = 0; i < grid.width * grid.height; ++i) {
    if (grid.lethal(i) || i % grid.width == 0 || i % grid.width == grid.width - 1 ||
        i / grid.width == 0 || i / grid.width == grid.height - 1) {
      obstacles.push_back(i);
    }
  }
  return geodesicDistances(grid, obstacles, [](int i) { return i >= 0; }, limit);
}

class CorridorExplorer {
 public:
  void reset(const Point2& start) {
    start_ = start;
    visited_.clear();
    track_.assign(1, start);
  }

  void track(const Point2& robot) {
    if (track_.empty() || norm(robot - track_.back()) >= .4) track_.push_back(robot);
  }

  void visit(const Point2& point) { visited_.push_back(point); }

  bool select(const CorridorGrid& grid, const Point2& robot, Point2* target,
              double* yaw, const Point2* advance_past = nullptr,
              const std::vector<Point2>* footprint = nullptr,
              double padding = 0.0) const {
    if (!grid.valid()) return false;
    const auto clearance = obstacleClearanceMap(grid, 1.5);
    const auto passable = [&](int i) {
      return i >= 0 && !grid.lethal(i) && grid.cost[i] < 99 && clearance[i] >= .28;
    };
    const int robot_cell = grid.cell(robot);
    const auto from_robot = (robot_cell >= 0 && !grid.lethal(robot_cell))
        ? geodesicDistances(grid, {robot_cell}, passable)
        : std::vector<double>(grid.cost.size(), std::numeric_limits<double>::infinity());
    const int start = grid.cell(start_);
    const auto from_start = (start >= 0 && !grid.lethal(start))
        ? geodesicDistances(grid, {start}, passable)
        : from_robot;
    const int previous = advance_past ? grid.cell(*advance_past) : -1;
    double score = -std::numeric_limits<double>::infinity();
    int best = -1;
    double best_heading = 0.0;
    for (int i = 0; i < grid.width * grid.height; ++i) {
      const double clearance_m = std::min(1.5, clearance[i]);
      const double depth = std::isfinite(from_start[i]) ? from_start[i] : from_robot[i];
      if (grid.cost[i] >= 95 || clearance_m < .38 || from_robot[i] <= .40 ||
          !std::isfinite(from_robot[i])) continue;
      if (advance_past && (previous < 0 || depth <= (std::isfinite(from_start[previous])
              ? from_start[previous] : from_robot[previous]) + .15))
        continue;
      const Point2 p = grid.center(i);
      if (std::any_of(visited_.begin(), visited_.end(),
                      [&](const Point2& v) { return norm(p - v) <= 1.4; })) continue;
      const bool tracked = std::any_of(track_.begin(), track_.end(),
                      [&](const Point2& v) { return norm(p - v) < .4; });
      // Preserve narrow junction ordering and give wide corridors a stronger
      // centerline preference once clearance exceeds the former 1 m cap.
      const double clearance_score = 1.6 * clearance_m + .9 * std::max(0.0, clearance_m - 1.0);
      const double candidate = depth + clearance_score -
                               .15 * from_robot[i] - (tracked ? .20 : 0.0);
      if (candidate <= score || !grid.clear(p, .38, 95)) continue;
      const double heading = arrivalHeading(grid, from_robot, i);
      if (footprint && !grid.footprintClear(p, heading, *footprint, padding)) continue;
      best = i;
      score = candidate;
      best_heading = heading;
    }
    if (best < 0) return false;
    *target = grid.center(best);
    *yaw = best_heading;
    return true;
  }

 private:
  // Use a short backward geodesic trace to suppress grid-direction noise.
  static double arrivalHeading(const CorridorGrid& grid, const std::vector<double>& from_robot,
                               int target) {
    int behind = target;
    for (int step = 0; step < std::ceil(.35 / grid.resolution); ++step) {
      int next = behind;
      for (const int id : gridNeighbors(grid, behind)) {
        if (id >= 0 && from_robot[id] < from_robot[next]) next = id;
      }
      if (next == behind) break;
      behind = next;
    }
    const auto direction = grid.center(target) - grid.center(behind);
    return std::atan2(direction.y, direction.x);
  }

  Point2 start_;
  std::vector<Point2> visited_, track_;
};

inline double footprintMinHalfSpan(const std::vector<Point2>& footprint) {
  if (footprint.size() < 3) return 0.0;
  double xmin = footprint.front().x, xmax = xmin;
  double ymin = footprint.front().y, ymax = ymin;
  for (const auto& p : footprint) {
    xmin = std::min(xmin, p.x);
    xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y);
    ymax = std::max(ymax, p.y);
  }
  return 0.5 * std::min(xmax - xmin, ymax - ymin);
}

inline std::vector<bool> reachableMask(const CorridorGrid& grid, const Point2& robot,
                                       double min_clearance = 0.0) {
  if (!grid.valid()) return {};
  std::vector<bool> visited(grid.cost.size(), false);
  const int start = grid.cell(robot);
  if (grid.lethal(start)) return visited;
  const std::vector<double> clearance =
      min_clearance > 0.0 ? obstacleClearanceMap(grid, min_clearance + grid.resolution)
                          : std::vector<double>();
  std::queue<int> pending;
  const auto enqueue = [&](int i) {
    if (grid.lethal(i) || grid.cost[i] >= 99 || visited[i]) return;
    if (min_clearance > 0.0 && clearance[i] < min_clearance &&
        norm(grid.center(i) - robot) > 0.35) {
      return;
    }
    visited[i] = true;
    pending.push(i);
  };
  if (grid.cost[start] == 99) {
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx)
        enqueue(grid.index(start % grid.width + dx, start / grid.width + dy));
  } else {
    enqueue(start);
  }
  while (!pending.empty()) {
    const int i = pending.front();
    pending.pop();
    const int x = i % grid.width, y = i / grid.width;
    enqueue(grid.index(x-1, y));
    enqueue(grid.index(x+1, y));
    enqueue(grid.index(x, y-1));
    enqueue(grid.index(x, y+1));
  }
  return visited;
}

// Defer preempting a healthy move_base goal for a distant blue target while the
// robot is actively rounding a turn, preventing mid-turn TEB resets and full
// stops triggered by noisy long-range optical locks.
inline bool shouldDeferApproachPreemption(double robot_to_target,
                                          double robot_yaw_rate_abs,
                                          bool search_plan_failing,
                                          double min_defer_range = 2.5,
                                          double turn_rate_threshold = 0.35) {
  if (search_plan_failing || !std::isfinite(robot_to_target) ||
      !std::isfinite(robot_yaw_rate_abs)) {
    return false;
  }
  return robot_to_target > min_defer_range &&
         robot_yaw_rate_abs > turn_rate_threshold;
}

inline bool selectFinishEntrance(const CorridorGrid& grid, const WallObservation& wall,
                                 const std::vector<Point2>& footprint,
                                 const std::vector<Point2>& failed, Point2* goal,
                                 double padding = 0.0, const Point2* robot = nullptr,
                                 double robot_yaw = 0.0, bool alternate_view = false,
                                 const nav_msgs::OccupancyGrid* static_map = nullptr,
                                 bool require_reachable = false) {
  if (!grid.valid()) return false;
  const bool check_reachable = require_reachable && robot;
  const double pass_clearance =
      std::max(0.0, footprintMinHalfSpan(footprint) + padding - grid.resolution);
  const auto reachable =
      check_reachable ? reachableMask(grid, *robot, pass_clearance) : std::vector<bool>();
  const CorridorGrid static_grid(static_map ? *static_map : nav_msgs::OccupancyGrid());
  if (static_map && !static_grid.valid()) return false;
  const Point2 tangent(-wall.outward.y, wall.outward.x);
  const double yaw = parkingYaw(wall);
  const std::array<double, 5> depths = alternate_view
      ? std::array<double, 5>{1.15, .68, .80, .95, 1.35}
      : std::array<double, 5>{.80, .95, 1.15, .68, 1.35};
  for (double depth : depths) {
    for (double side : {0.0, -.12, .12, -.25, .25}) {
      const auto p = parkingPosition(wall, depth) + side * tangent;
      if (static_map) {
        const int i = static_grid.cell(p);
        if (i < 0 || static_grid.cost[i] != 0) continue;
      }
      if (check_reachable) {
        const int i = grid.cell(p);
        if (i < 0 || !reachable[i]) continue;
      }
      if (std::any_of(failed.begin(), failed.end(),
                      [&](const Point2& other) { return norm(p - other) < .09; }))
        continue;
      if (robot) {
        const auto offset = p - *robot;
        const double distance = norm(offset);
        if (distance < .55 && dot(offset, {std::cos(robot_yaw), std::sin(robot_yaw)}) <
                                  -.25 * distance) continue;
      }
      if (grid.footprintClear(p, yaw, footprint, padding)) {
        *goal = p;
        return true;
      }
    }
  }
  return false;
}

// Compute an oblique entrance yaw biased toward the natural incoming
// direction from robot -> wall.marker, clamped within ±max_oblique_rad
// of parkingYaw(wall).
inline double obliqueEntranceYaw(const WallObservation& wall,
                                 const Point2& robot,
                                 double max_oblique_rad) {
  const double normal_yaw = parkingYaw(wall);
  if (!(max_oblique_rad > 0.0) || !std::isfinite(max_oblique_rad)) return normal_yaw;
  const Point2 to_target = wall.marker - robot;
  if (norm(to_target) < 0.25) return normal_yaw;
  const double incoming = std::atan2(to_target.y, to_target.x);
  const double delta = std::atan2(std::sin(incoming - normal_yaw),
                                  std::cos(incoming - normal_yaw));
  const double clamped = std::max(-max_oblique_rad,
                                  std::min(max_oblique_rad, delta));
  return std::atan2(std::sin(normal_yaw + clamped),
                    std::cos(normal_yaw + clamped));
}

// Pick the largest collision-free oblique entrance yaw biased toward robot ->
// wall.marker, stepping down through (1.0, 0.7, 0.4) of max_oblique_rad before
// falling back to parkingYaw(wall).
inline double selectClearObliqueEntranceYaw(const CorridorGrid& grid,
                                            const WallObservation& wall,
                                            const Point2& entrance,
                                            const Point2& robot,
                                            double max_oblique_rad,
                                            const std::vector<Point2>& footprint,
                                            double padding = 0.0) {
  const double normal_yaw = parkingYaw(wall);
  if (!(max_oblique_rad > 0.0) || !std::isfinite(max_oblique_rad)) return normal_yaw;
  for (double scale : {1.0, 0.7, 0.4}) {
    const double candidate = obliqueEntranceYaw(wall, robot, scale * max_oblique_rad);
    if (grid.footprintClear(entrance, candidate, footprint, padding)) return candidate;
  }
  return normal_yaw;
}

// Distance-tiered hysteresis for refreshing an active finish-entrance goal.
inline bool shouldRefreshEntranceGoal(double robot_to_goal,
                                      double goal_shift,
                                      double yaw_shift,
                                      bool wall_valid,
                                      double goal_update_distance) {
  double distance_threshold = 0.30;
  double angle_threshold = 0.25;
  if (robot_to_goal > 2.0) {
    distance_threshold = std::max(0.45, goal_update_distance);
    angle_threshold = 0.35;
  } else if (robot_to_goal > 1.0) {
    distance_threshold = std::max(0.30, goal_update_distance);
    angle_threshold = 0.25;
  } else {
    distance_threshold = wall_valid ? 0.30 : goal_update_distance;
    angle_threshold = wall_valid ? 0.25 : M_PI / 30.0;
  }
  return goal_shift >= distance_threshold || std::fabs(yaw_shift) >= angle_threshold;
}

// Allow a significantly closer, wall-anchored observation on the same wall
// plane to refine a noisy long-range lock (e.g. a 6 m projection biased
// tangentially beyond kAssociationRadius).
inline bool canRefineSameWallTarget(bool locked_wall_valid,
                                    const Point2& locked_pos,
                                    const Point2& locked_outward,
                                    double locked_range,
                                    bool candidate_wall_valid,
                                    const Point2& candidate_pos,
                                    const Point2& candidate_outward,
                                    double candidate_range) {
  if (!locked_wall_valid || !candidate_wall_valid) return false;
  if (!std::isfinite(locked_range) || !std::isfinite(candidate_range)) return false;
  if (!(candidate_range < locked_range - 0.8)) return false;
  if (dot(locked_outward, candidate_outward) < 0.92) return false;
  const Point2 delta = candidate_pos - locked_pos;
  const double normal_shift = std::fabs(dot(delta, locked_outward));
  const Point2 tangent(-locked_outward.y, locked_outward.x);
  const double tangent_shift = std::fabs(dot(delta, tangent));
  return normal_shift <= 0.25 && tangent_shift <= 1.20;
}

struct TargetTrackSample {
  Point2 position;
  Point2 outward;
  double range{std::numeric_limits<double>::infinity()};
  bool wall_valid{false};
};

enum class TargetUpdateDecision {
  Reject,        // Outside association radius and not a valid anchor/refinement
  ObserveOnly,   // Within radius, optical-only against a wall-anchored lock
  Smooth,        // Within radius; safe to smooth the locked estimate in place
  AnchorToWall,  // Optical-only lock upgraded to a lidar/map wall anchor
  RefineOnWall,  // Significantly closer wall observation on the same wall plane
};

// Unified target-lock association and upgrade rule used by both observation
// filtering and competition target-lock updates.
inline TargetUpdateDecision classifyTargetUpdate(const TargetTrackSample& locked,
                                                 const TargetTrackSample& candidate,
                                                 const Point2& robot,
                                                 double association_radius = 0.55) {
  if (!locked.wall_valid && candidate.wall_valid) {
    const Point2 previous = locked.position - robot;
    const Point2 current = candidate.position - robot;
    const double bearing_diff = std::atan2(
        std::sin(std::atan2(current.y, current.x) - std::atan2(previous.y, previous.x)),
        std::cos(std::atan2(current.y, current.x) - std::atan2(previous.y, previous.x)));
    if (std::fabs(bearing_diff) <= 0.25) return TargetUpdateDecision::AnchorToWall;
  }
  if (norm(candidate.position - locked.position) <= association_radius) {
    return (candidate.wall_valid || !locked.wall_valid)
        ? TargetUpdateDecision::Smooth
        : TargetUpdateDecision::ObserveOnly;
  }
  if (canRefineSameWallTarget(locked.wall_valid, locked.position, locked.outward,
                              locked.range, candidate.wall_valid, candidate.position,
                              candidate.outward, candidate.range)) {
    return TargetUpdateDecision::RefineOnWall;
  }
  return TargetUpdateDecision::Reject;
}

}  // namespace maze_planner
