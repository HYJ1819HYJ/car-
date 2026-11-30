#include <maze_smooth_planner/smoother.h>
#include <costmap_2d/cost_values.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace maze_smooth_planner {
namespace {
constexpr int kDirections = 8;
constexpr int kHeadings = 2 * kDirections;

// Interpolate each candidate at the same maximum sweep step as pathFree.
bool paddingEscape(const Pose& start, const costmap_2d::Costmap2D& map,
                   const std::vector<geometry_msgs::Point>& body, const Config& cfg,
                   Pose& escape, double& reverse_used) {
  double radius = 0.0;
  for (const auto& p : body)
    radius = std::max(radius, std::hypot(p.x, p.y) + 2 * cfg.collision_padding);
  double best = std::numeric_limits<double>::infinity();
  const int initial = collisionCells(start, map, body, cfg.collision_padding);
  const double sweep_step = map.getResolution() / 2;
  // A differential drive follows a constant-curvature arc while its heading
  // changes. Straight lines and in-place turns alone cannot recenter a body
  // that is already offset or slightly rotated inside a long oblique slot:
  // the padded footprint keeps touching one wall until curvature pulls it back.
  const auto consider = [&](double ds, double dyaw) {
    if (ds < 0 && (!cfg.allow_reverse || -ds > cfg.max_reverse_distance + 1e-9)) return;
    const double sweep = std::abs(ds) + radius * std::abs(dyaw);
    if (sweep >= best) return;
    std::vector<Pose> arc;
    if (std::abs(ds) < 1e-9) {
      arc = {start, Pose{start.x, start.y, start.yaw + dyaw}};
    } else {
      const double curvature = dyaw / ds;
      const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(ds) / sweep_step)));
      arc.reserve(static_cast<size_t>(steps) + 1);
      arc.push_back(start);
      for (int i = 1; i <= steps; ++i) {
        const double s = ds * i / steps;
        const double yaw = start.yaw + curvature * s;
        double px, py;
        if (std::abs(curvature) < 1e-6) {
          px = start.x + s * std::cos(start.yaw);
          py = start.y + s * std::sin(start.yaw);
        } else {
          px = start.x + (std::sin(yaw) - std::sin(start.yaw)) / curvature;
          py = start.y - (std::cos(yaw) - std::cos(start.yaw)) / curvature;
        }
        arc.push_back(Pose{px, py, yaw});
      }
    }
    const Pose& end = arc.back();
    if (!poseFree(end, map, body, cfg.collision_padding) ||
        !pathFree(arc, map, body, 0.0)) return;
    // Contact may only shrink along the escape: never trade one wall for another.
    int previous = initial;
    for (size_t i = 1; i < arc.size(); ++i) {
      const double dx = arc[i].x - arc[i - 1].x, dy = arc[i].y - arc[i - 1].y;
      const double dyaw_step = arc[i].yaw - arc[i - 1].yaw;
      const double segment = std::hypot(dx, dy) + radius * std::abs(dyaw_step);
      const int steps = std::max(1, static_cast<int>(std::ceil(segment / sweep_step)));
      for (int j = 1; j <= steps; ++j) {
        const double t = static_cast<double>(j) / steps;
        const int hits = collisionCells({arc[i - 1].x + t * dx, arc[i - 1].y + t * dy,
                                         arc[i - 1].yaw + t * dyaw_step},
                                        map, body, cfg.collision_padding);
        if (hits > previous) return;
        previous = hits;
      }
    }
    best = sweep;
    escape = end;
    reverse_used = std::max(0.0, -ds);
  };
  // A differential-drive vehicle can translate only along its heading.
  for (double ds : {.05, .10, .15, .20, .25, .35, .45, .55,
                    -.05, -.10, -.15, -.20, -.25, -.35}) consider(ds, 0.0);
  for (int degrees : {10, -10, 20, -20, 30, -30}) consider(0.0, degrees * M_PI / 180);
  // Shallow forward arcs are the differential-drive way out of a slot.
  for (double ds : {.15, .25, .40})
    for (int degrees : {6, -6, 12, -12, 18, -18}) consider(ds, degrees * M_PI / 180);
  return std::isfinite(best);
}
bool searchLattice(const Pose& search_start, const Pose& goal,
                   const costmap_2d::Costmap2D& map,
                   const std::vector<geometry_msgs::Point>& body, const Config& cfg,
                   int heading_count, double initial_reverse, bool start_escaped,
                   std::chrono::steady_clock::time_point begin, double deadline,
                   std::vector<Pose>& out) {
  const bool grid_aligned = heading_count == kDirections;
  const double heading_step = 2 * M_PI / heading_count;
  const double step=2*map.getResolution();
  const int nx=(map.getSizeInCellsX()+1)/2, ny=(map.getSizeInCellsY()+1)/2;
  if (nx<1 || ny<1) return false;
  const size_t cells=static_cast<size_t>(nx)*ny;
  const size_t count=cells*heading_count;
  // Bound allocations on accidentally enormous maps as well as search time.
  if (count>4000000) return false;
  const double ox=map.getOriginX()+map.getResolution()/2;
  const double oy=map.getOriginY()+map.getResolution()/2;
  const int dx[kDirections]={1,1,0,-1,-1,-1,0,1};
  const int dy[kDirections]={0,1,1,1,0,-1,-1,-1};
  auto index=[&](int x,int y,int h){return (y*nx+x)*heading_count+h;};
  auto grid_pose=[&](int id){
    const int h=id%heading_count,cell=id/heading_count;
    return Pose{ox+(cell%nx)*step,oy+(cell/nx)*step,h*heading_step};
  };
  auto inside=[&](int x,int y){return x>=0 && y>=0 && x<nx && y<ny;};
  auto elapsed=[&](){return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();};
  // Chebyshev distance to occupied/unknown cells is a conservative lower
  // bound on Euclidean clearance. It permits cheap whole-circle proofs in
  // open space; near walls the exact polygon/sweep checks still run.
  const int mw=map.getSizeInCellsX(),mh=map.getSizeInCellsY();
  std::vector<int> coarse_clearance(static_cast<size_t>(nx)*ny,nx+ny);
  std::queue<int> wave;
  for (int y=0; y<ny; ++y) {
    if (elapsed() >= deadline) return false;
    for (int x=0; x<nx; ++x) {
      bool blocked = x==0 || y==0 || x==nx-1 || y==ny-1;
      for (int yy=2*y; !blocked && yy<std::min(2*y+2,mh); ++yy)
        for (int xx=2*x; xx<std::min(2*x+2,mw); ++xx)
          blocked |= map.getCost(xx,yy) >= costmap_2d::LETHAL_OBSTACLE;
      if (blocked) {
        const int id = y*nx+x;
        coarse_clearance[id] = 0;
        wave.push(id);
      }
    }
  }
  std::size_t wave_steps = 0;
  while(!wave.empty()){
    if ((wave_steps++ & 255) == 0 && elapsed() >= deadline) return false;
    int id=wave.front();wave.pop();int x=id%nx,y=id/nx;
    for(int dir=0;dir<kDirections;++dir){int xx=x+dx[dir],yy=y+dy[dir];
      if(!inside(xx, yy))continue;
      int next=yy*nx+xx;
      if(coarse_clearance[next]>coarse_clearance[id]+1){
        coarse_clearance[next]=coarse_clearance[id]+1;wave.push(next);
      }
    }
  }
  double radius=0;
  for(const auto& p:body)radius=std::max(radius,std::hypot(p.x,p.y)+2*cfg.collision_padding);
  auto room=[&](const Pose& p){unsigned int x,y;
    return map.worldToMap(p.x,p.y,x,y) ? (coarse_clearance[(y/2)*nx+x/2]-std::sqrt(2.))*step : 0.;};
  std::vector<double> distance(count,std::numeric_limits<double>::infinity());
  std::vector<Pose> poses(grid_aligned ? 0 : count);
  std::vector<int> previous(count,-2);
  std::vector<bool> settled(count, false);
  std::vector<double> reverse_used(cfg.allow_reverse ? count : 0, 0.0);
  std::vector<signed char> free_cache(count,-1);
  const auto pose_at = [&](int id) { return grid_aligned ? grid_pose(id) : poses[id]; };
  auto grid_pose_free=[&](int id){
    if(free_cache[id]<0) {
      const Pose p = grid_pose(id);
      free_cache[id]=(room(p)>radius || poseFree(p,map,body,cfg.collision_padding))?1:0;
    }
    return free_cache[id]==1;
  };
  using Item=std::pair<double,int>;
  std::priority_queue<Item,std::vector<Item>,std::greater<Item>> open;
  // A bounded reverse Dijkstra supplies a wall- and width-aware guide to the
  // heading search. Cells where no discrete heading fits the exact padded
  // footprint are pruned from the guide,
  // preventing the guide from pouring search budget into impassable slits.
  const int unreachable = std::numeric_limits<int>::max();
  std::vector<int> reverse_distance(cells, unreachable);
  std::vector<signed char> cell_passable(cells, -1);
  using GridItem = std::pair<int, int>;
  std::priority_queue<GridItem, std::vector<GridItem>, std::greater<GridItem>> reverse_open;
  const int sx = std::lround((search_start.x - ox) / step);
  const int sy = std::lround((search_start.y - oy) / step);
  const int sh = (static_cast<int>(std::lround(search_start.yaw / heading_step)) % heading_count +
                  heading_count) % heading_count;
  const int gx = std::lround((goal.x - ox) / step);
  const int gy = std::lround((goal.y - oy) / step);
  const auto open_cell = [&](int x, int y) {
    return inside(x, y) && map.getCost(2 * x, 2 * y) < costmap_2d::LETHAL_OBSTACLE;
  };
  const auto any_heading_free = [&](int x, int y) {
    if (!inside(x, y)) return false;
    const int cell = y * nx + x;
    if (cell_passable[cell] < 0) {
      if (coarse_clearance[cell] == 0) {
        cell_passable[cell] = 0;
      } else if ((coarse_clearance[cell] - std::sqrt(2.)) * step > radius) {
        cell_passable[cell] = 1;
      } else {
        // Try the original 45-degree headings before testing the half steps.
        const int first = index(x, y, 0);
        const int spacing = grid_aligned ? 1 : 2;
        for (int offset = 0; offset < spacing; ++offset)
          for (int h = offset; h < heading_count; h += spacing)
            if (grid_pose_free(first + h)) {
              cell_passable[cell] = 1;
              return true;
            }
        cell_passable[cell] = 0;
      }
    }
    return cell_passable[cell] == 1;
  };
  const auto cost_multiplier = [&](int x, int y) {
    return 1.0 + static_cast<double>(std::min<int>(map.getCost(2 * x, 2 * y), 252)) / 84.0;
  };
  for (int y = gy - 1; y <= gy + 1; ++y) {
    for (int x = gx - 1; x <= gx + 1; ++x) {
      if (!open_cell(x, y)) continue;
      const int cell = y * nx + x;
      const auto p = grid_pose(index(x, y, 0));
      const double proximity = std::hypot(p.x - goal.x, p.y - goal.y);
      if (proximity > 1.5 * step) continue;
      reverse_distance[cell] = std::lround(proximity * 10 / step);
      reverse_open.emplace(reverse_distance[cell], cell);
    }
  }
  const double guide_deadline = elapsed() + std::min(25.0, .25 * cfg.replan_compute_ms);
  std::size_t guide_steps = 0;
  while (!reverse_open.empty()) {
    if ((guide_steps++ & 127) == 0 &&
        elapsed() >= std::min(guide_deadline, deadline)) break;
    const auto item = reverse_open.top();
    reverse_open.pop();
    const int cost = item.first, cell = item.second;
    if (cost != reverse_distance[cell]) continue;
    const int x = cell % nx, y = cell / nx;
    for (int dir = 0; dir < kDirections; ++dir) {
      const int xx = x + dx[dir], yy = y + dy[dir];
      if (!open_cell(xx, yy)) continue;
      const bool near_start = std::abs(xx - sx) <= 1 && std::abs(yy - sy) <= 1;
      if (!near_start && !any_heading_free(xx, yy)) continue;
      const bool diagonal = dx[dir] && dy[dir];
      if (diagonal && (!open_cell(xx, y) || !open_cell(x, yy))) continue;
      const int next = yy * nx + xx;
      const int step_cost = std::max(1, static_cast<int>(std::lround(
          (diagonal ? 14.0 : 10.0) * cost_multiplier(xx, yy))));
      const int candidate = cost + step_cost;
      if (candidate >= reverse_distance[next]) continue;
      reverse_distance[next] = candidate;
      reverse_open.emplace(candidate, next);
    }
  }
  const auto distance_to_goal = [&](const Pose& p) {
    return std::hypot(p.x - goal.x, p.y - goal.y);
  };
  const auto heuristic = [&](int id) {
    const int guide = reverse_distance[id / heading_count];
    const double direct = distance_to_goal(pose_at(id));
    return 1.20 * (guide == unreachable ? direct : std::max(direct, .1 * step * guide));
  };
  const auto motion = [](const Pose& a, const Pose& b) {
    return (b.x-a.x)*std::cos(a.yaw)+(b.y-a.y)*std::sin(a.yaw);
  };
  const auto bounded = [&](double used, double ds) {
    return ds >= -1e-9 || (cfg.allow_reverse && used - ds <= cfg.max_reverse_distance + 1e-6);
  };
  // Connect the exact robot pose; never quantize its published start away.
  // In the 16-heading pass a half-cell (2.5 cm) snap can consume the whole
  // lateral budget of a narrow slot, so seed the true continuous pose as a
  // zero-cost node instead of forcing the search to start on the coarse grid.
  const int exact_start = (!grid_aligned && inside(sx, sy)) ? index(sx, sy, sh) : -1;
  if (exact_start >= 0) {
    poses[exact_start] = search_start;
    distance[exact_start] = 0.0;
    if (cfg.allow_reverse) reverse_used[exact_start] = initial_reverse;
    previous[exact_start] = -1;
    open.push({heuristic(exact_start), exact_start});
  }
  for(int y=sy-1;y<=sy+1;++y)for(int x=sx-1;x<=sx+1;++x){
    if(!inside(x,y))continue;
    // Also bridge the exact pose to the two neighbouring headings: a small
    // heading offset is cheap to unroll, while the coarse grid alone may not
    // contain any padded-clear heading inside a slot.
    for (int turn : {0, 1, -1}) {
      const int hh = (sh + turn + heading_count) % heading_count;
      const int id=index(x,y,hh);
      if (id == exact_start) continue;
      const auto p=grid_pose(id);
      const double length = std::hypot(p.x-search_start.x,p.y-search_start.y);
      const double projection = motion(search_start, p);
      const double ds = projection < -1e-9 ? -length : projection;
      if ((cfg.allow_reverse || start_escaped) && !bounded(initial_reverse, ds)) continue;
      if((!grid_aligned || grid_pose_free(id)) && pathFree({search_start,p},map,body,cfg.collision_padding)){
        if (!grid_aligned) poses[id]=p;
        const double candidate = ds < -1e-9 ? length * cfg.reverse_cost_multiplier : length;
        if (candidate >= distance[id] - 1e-9) continue;
        distance[id]=candidate;
        if (cfg.allow_reverse) {
          reverse_used[id] = ds > 1e-9 ? 0.0 : initial_reverse + std::max(0.0, -ds);
        }
        previous[id]=-1;
        open.push({distance[id]+heuristic(id),id});
      }
    }
  }
  int finish=-1;
  while(!open.empty() && elapsed()<deadline){
    auto item=open.top();open.pop();int id=item.second;
    if(settled[id] || item.first>distance[id]+heuristic(id)+1e-8)continue;
    settled[id] = true;
    const auto a=pose_at(id);
    const int h=id%heading_count;
    const double used = cfg.allow_reverse ? reverse_used[id] : 0.0;
    const double goal_distance = distance_to_goal(a);
    const double goal_motion = motion(a, goal) < -1e-9 ? -goal_distance : 0.0;
    if(goal_distance<=1.5*step &&
       ((!cfg.allow_reverse && !start_escaped) || bounded(used, goal_motion)) &&
       pathFree({a,goal},map,body,cfg.collision_padding)){
      finish=id;break;
    }
    const double room_at_a = room(a);
    const auto expand = [&](int xx, int yy, int hh, const Pose& b, int direction) {
      if(!inside(xx,yy))return;
      const int next=index(xx,yy,hh);
      if(settled[next])return;
      const double length = std::hypot(b.x-a.x,b.y-a.y);
      if (direction < 0 && !bounded(used,-length)) return;
      double edge = grid_aligned ? .12 : .06;
      // Retain the costmap preference for wider corridors as a soft cost.
      if (direction > 0) edge = length * cost_multiplier(xx, yy);
      if (direction < 0) edge = length * cfg.reverse_cost_multiplier;
      const double candidate=distance[id]+edge;
      if(candidate>=distance[next]-1e-9 || (grid_aligned && !grid_pose_free(next)))return;
      // Check every translation and rotational sweep, not only node poses.
      if(room_at_a<=radius+length && !pathFree({a,b},map,body,cfg.collision_padding))return;
      distance[next]=candidate;
      previous[next]=id;
      if (!grid_aligned) poses[next]=b;
      if (cfg.allow_reverse) reverse_used[next] = direction > 0 ? 0.0 : used - direction * length;
      open.push({candidate+heuristic(next),next});
    };
    const int cell = id / heading_count;
    const int x = cell % nx, y = cell / nx;
    const auto translate = [&](int direction) {
      if (grid_aligned) {
        const int xx=x+direction*dx[h], yy=y+direction*dy[h];
        if (inside(xx, yy)) expand(xx, yy, h, grid_pose(index(xx, yy, h)), direction);
        return;
      }
      // Step into a neighboring grid cell while retaining the continuous
      // endpoint and a translation aligned with the differential drive.
      const double ux = std::cos(a.yaw), uy = std::sin(a.yaw);
      const double length = step / std::max(std::abs(ux), std::abs(uy));
      const Pose b{a.x + direction * length * ux, a.y + direction * length * uy, a.yaw};
      expand(std::lround((b.x - ox) / step), std::lround((b.y - oy) / step), h, b, direction);
    };
    translate(1);
    for (int turn : {1, -1}) {
      const int hh = (h + turn + heading_count) % heading_count;
      expand(x, y, hh, {a.x, a.y, hh * heading_step}, 0);
    }
    if (cfg.allow_reverse && cfg.max_reverse_distance >= step) translate(-1);
  }
  if(finish<0)return false;
  for(int id=finish;id>=0;id=previous[id])out.push_back(pose_at(id));
  std::reverse(out.begin(),out.end());
  if (std::hypot(out.front().x-search_start.x,out.front().y-search_start.y)>1e-6||
      std::abs(out.front().yaw-search_start.yaw)>1e-6)out.insert(out.begin(),search_start);
  out.push_back(goal);
  // A final independent complete-path check also covers exact connectors.
  if(!pathFree(out,map,body,cfg.collision_padding)){out.clear();return false;}
  return true;
}
}  // namespace

bool footprintReplan(const Pose& start, const Pose& goal,
                     const costmap_2d::Costmap2D& map,
                     const std::vector<geometry_msgs::Point>& body,
                     const Config& cfg, std::vector<Pose>& out) {
  out.clear();
  if (!std::isfinite(cfg.replan_compute_ms) || cfg.replan_compute_ms <= 0 ||
      !poseFree(goal, map, body, cfg.collision_padding)) return false;
  const auto begin = std::chrono::steady_clock::now();
  Pose search_start = start;
  double initial_reverse = 0.0;
  const bool start_escaped = !poseFree(start, map, body, cfg.collision_padding);
  if (start_escaped &&
      (!cfg.allow_start_padding_escape || !poseFree(start, map, body, 0.0) ||
       !paddingEscape(start, map, body, cfg, search_start, initial_reverse))) return false;
  // Keep the grid-aligned search for routes that already fit. A bounded first
  // pass leaves most of the search budget for the 22.5-degree lattice.
  const double first_deadline = std::min(60.0, .4 * cfg.replan_compute_ms);
  if (!searchLattice(search_start, goal, map, body, cfg, kDirections,
                     initial_reverse, start_escaped, begin, first_deadline, out) &&
      !searchLattice(search_start, goal, map, body, cfg, kHeadings,
                     initial_reverse, start_escaped, begin, cfg.replan_compute_ms, out)) return false;
  if (start_escaped) {
    if (!pathFree({start, search_start}, map, body, 0.0)) {out.clear();return false;}
    out.insert(out.begin(), start);
  }
  return true;
}
}  // namespace maze_smooth_planner
