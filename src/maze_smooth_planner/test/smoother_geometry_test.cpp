#include <gtest/gtest.h>
#include <maze_smooth_planner/smoother.h>
#include <maze_smooth_planner/forward_teb_helpers.h>
#include <maze_planner/corridor_explorer.h>
#include <chrono>
#include <costmap_2d/cost_values.h>
#include <cmath>
#include <fstream>
using namespace maze_smooth_planner;
int main(int argc,char** argv){::testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
std::vector<geometry_msgs::Point> body() {
  std::vector<geometry_msgs::Point> p(4);
  p[0].x=p[1].x=.3483;p[2].x=p[3].x=-.1517;
  p[0].y=p[3].y=.24;p[1].y=p[2].y=-.24;return p;
}
costmap_2d::Costmap2D freeMap(){return costmap_2d::Costmap2D(240,240,.025,-3,-3,0);}
TEST(Collision,OccupiedInteriorIsBlocked) {
  auto map=freeMap();unsigned int x,y;map.worldToMap(.10,0,x,y);map.setCost(x,y,254);
  EXPECT_FALSE(poseFree({0,0,0},map,body(),0));
}
TEST(Collision,UnknownAndBoundaryAreBlocked) {
  auto map=freeMap();unsigned int x,y;map.worldToMap(.1,0,x,y);map.setCost(x,y,255);
  EXPECT_FALSE(poseFree({0,0,0},map,body(),0));
  EXPECT_FALSE(poseFree({2.9,0,0},map,body(),0));
}
TEST(Collision,InflationIsNotDoubleCountedAsWall) {
  auto map=freeMap();unsigned int x,y;map.worldToMap(.1,0,x,y);map.setCost(x,y,253);
  EXPECT_TRUE(poseFree({0,0,0},map,body(),0));
}
TEST(Collision,RotationalSweepBetweenFreeEndpointsIsBlocked) {
  auto map=freeMap();unsigned int x,y;map.worldToMap(.30,.26,x,y);map.setCost(x,y,254);
  EXPECT_TRUE(poseFree({0,0,0},map,body(),0));
  EXPECT_TRUE(poseFree({0,0,M_PI/2},map,body(),0));
  EXPECT_FALSE(pathFree({{0,0,0},{0,0,M_PI/2}},map,body(),0));
}
TEST(Smoothing,OpenCornerHasContinuousTangentAndPreservedEndpoints) {
  auto map=freeMap();std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{-1,0,0},{0,0,0},{0,1,M_PI/2}},map,body(),c,out,s));
  ASSERT_GT(s.rounded_corners,0);ASSERT_FALSE(s.fallback);ASSERT_GT(out.size(),20u);
  EXPECT_DOUBLE_EQ(out.front().x,-1);EXPECT_DOUBLE_EQ(out.back().y,1);
  double max_turn=0;
  for(size_t i=1;i<out.size();++i)max_turn=std::max(max_turn,std::abs(std::atan2(std::sin(out[i].yaw-out[i-1].yaw),std::cos(out[i].yaw-out[i-1].yaw))));
  EXPECT_LT(max_turn,.2);EXPECT_TRUE(pathFree(out,map,body(),c.collision_padding));
}
TEST(Smoothing,BlockedCutInRetainsCollisionFreeRoute) {
  auto map=freeMap();
  for(unsigned int y=0;y<map.getSizeInCellsY();++y)for(unsigned int x=0;x<map.getSizeInCellsX();++x){double wx,wy;map.mapToWorld(x,y,wx,wy);if(wx<-.32&&wy>.32)map.setCost(x,y,254);}
  std::vector<Pose> out;Statistics s;Config c;c.preferred_radius=.8;
  ASSERT_TRUE(smooth({{-1,0,0},{0,0,M_PI/2},{0,1,M_PI/2}},map,body(),c,out,s));
  EXPECT_TRUE(pathFree(out,map,body(),c.collision_padding));
  std::vector<Pose> open;Statistics open_stats;auto empty=freeMap();
  ASSERT_TRUE(smooth({{-1,0,0},{0,0,M_PI/2},{0,1,M_PI/2}},empty,body(),c,open,open_stats));
  auto closest=[](const std::vector<Pose>& p){double d=100;for(const auto& v:p)d=std::min(d,std::hypot(v.x,v.y));return d;};
  EXPECT_LT(closest(out),closest(open)*.9);
}
TEST(Smoothing,InfeasibleReferenceReturnsNoUnsafeFallback) {
  auto map=freeMap();unsigned int x,y;map.worldToMap(0,0,x,y);map.setCost(x,y,254);
  std::vector<Pose> out;Statistics s;Config c;
  EXPECT_FALSE(smooth({{-1,0,0},{1,0,0}},map,body(),c,out,s));EXPECT_TRUE(out.empty());
}
TEST(Smoothing,CenterSafeRouteMovesAwayFromBodyCollision) {
  auto map=freeMap();
  for(unsigned int y=0;y<map.getSizeInCellsY();++y)for(unsigned int x=0;x<map.getSizeInCellsX();++x){double wx,wy;map.mapToWorld(x,y,wx,wy);if(std::abs(wx)<.1&&wy>.20&&wy<.40)map.setCost(x,y,254);}
  std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{-1,0,0},{0,0,0},{1,0,0}},map,body(),c,out,s));
  EXPECT_GT(s.repair_steps,0);EXPECT_FALSE(s.fallback);
  EXPECT_TRUE(pathFree(out,map,body(),c.collision_padding));
}
TEST(Smoothing,DuplicatesAreRemovedWithoutNonfiniteOutput) {
  auto map=freeMap();std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{-1,0,0},{-1,0,0},{0,0,0},{0,0,0},{1,0,0}},map,body(),c,out,s));
  for(const auto& p:out)EXPECT_TRUE(std::isfinite(p.x+p.y+p.yaw));
}
TEST(Smoothing,ExactGoalAfterGridOvershootDoesNotCreateReverseTangent) {
  auto map=freeMap();std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{-1,0,0},{0,0,0},{1.025,0,0},{1,0,0}},map,body(),c,out,s));
  EXPECT_DOUBLE_EQ(out.back().x,1);
  for(size_t i=1;i<out.size();++i){EXPECT_GE(out[i].x-out[i-1].x,-1e-8);EXPECT_NEAR(out[i].yaw,0,1e-8);}
}
TEST(Smoothing,GoalApproachNearUnknownBoundaryKeepsValidatedFallback) {
  auto map=freeMap();
  for(unsigned int y=0;y<map.getSizeInCellsY();++y)for(unsigned int x=0;x<map.getSizeInCellsX();++x){double wx,wy;map.mapToWorld(x,y,wx,wy);if(wy<-.30)map.setCost(x,y,255);}
  std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{1,1,-M_PI/2},{.2,.5,-M_PI/2},{0,0,M_PI}},map,body(),c,out,s));
  ASSERT_GE(out.size(),2u);
  EXPECT_DOUBLE_EQ(out.back().yaw,M_PI);
  EXPECT_TRUE(pathFree(out,map,body(),c.collision_padding));
}
TEST(Smoothing,GoalTangentIsRespectedByContinuousOpenApproach) {
  auto map=freeMap();std::vector<Pose> out;Statistics s;Config c;
  ASSERT_TRUE(smooth({{1,1,-M_PI/2},{.2,.5,-M_PI/2},{0,0,M_PI}},map,body(),c,out,s));
  ASSERT_GT(out.size(),20u);EXPECT_FALSE(s.fallback);
  EXPECT_NEAR(std::sin(out[out.size()-2].yaw-M_PI),0,.02);
  EXPECT_TRUE(pathFree(out,map,body(),c.collision_padding));
}

TEST(FootprintSearch,RecordedTurnFindsDifferentSweptSafeRoute) {
  std::ifstream f(std::string(MAZE_PLANNER_TEST_DATA)+"/blocked_turn_20261014.txt");
  ASSERT_TRUE(f.good());
  unsigned int w,h;double res,ox,oy;f>>w>>h>>res>>ox>>oy;
  costmap_2d::Costmap2D map(w,h,res,ox,oy,0);
  for(unsigned int i=0;i<w*h;++i){int value;f>>value;map.getCharMap()[i]=value;}
  size_t n;f>>n;std::vector<geometry_msgs::Point> outline(n);
  for(auto& p:outline)f>>p.x>>p.y;
  Pose start,goal;f>>start.x>>start.y>>start.yaw>>goal.x>>goal.y>>goal.yaw;
  f>>n;std::vector<Pose> old(n);for(auto& p:old)f>>p.x>>p.y>>p.yaw;
  ASSERT_TRUE(f.good());ASSERT_FALSE(pathFree(old,map,outline,.02));
  Config cfg;cfg.replan_compute_ms=1500;std::vector<Pose> out;
  ASSERT_TRUE(footprintReplan(start,goal,map,outline,cfg,out));
  ASSERT_GT(out.size(),10u);ASSERT_TRUE(pathFree(out,map,outline,.02));
  EXPECT_DOUBLE_EQ(out.front().x,start.x);EXPECT_DOUBLE_EQ(out.front().yaw,start.yaw);
  EXPECT_DOUBLE_EQ(out.back().x,goal.x);EXPECT_DOUBLE_EQ(out.back().yaw,goal.yaw);
  // All interior translation primitives move forward along their heading.
  // The exact start/goal connectors are independently sweep checked above.
  for(size_t i=2;i+1<out.size();++i){
    double dx=out[i].x-out[i-1].x,dy=out[i].y-out[i-1].y;
    if(std::hypot(dx,dy)<1e-8)continue;
    EXPECT_GT(dx*std::cos(out[i-1].yaw)+dy*std::sin(out[i-1].yaw),0);
    EXPECT_NEAR(dx*std::sin(out[i-1].yaw)-dy*std::cos(out[i-1].yaw),0,1e-8);
  }
}

TEST(FootprintSearch,UnknownBarrierNeverProducesUnsafePath) {
  auto map=freeMap();
  for(unsigned int y=0;y<map.getSizeInCellsY();++y)
    for(unsigned int x=115;x<125;++x)map.setCost(x,y,255);
  Config cfg;cfg.replan_compute_ms=30;std::vector<Pose> out;
  EXPECT_FALSE(footprintReplan({-1,0,0},{1,0,0},map,body(),cfg,out));
  EXPECT_TRUE(out.empty());
}

TEST(FootprintSearch,BlockedStartAndInvalidBudgetAreRejected) {
  auto map=freeMap();Config cfg;std::vector<Pose> out;
  EXPECT_FALSE(footprintReplan({2.9,0,0},{0,0,0},map,body(),cfg,out));
  cfg.replan_compute_ms=0;
  EXPECT_FALSE(footprintReplan({-1,0,0},{1,0,0},map,body(),cfg,out));
  EXPECT_TRUE(out.empty());
}

TEST(FootprintSearch, SemiEnclosedCornerEscapesWithBoundedReverse) {
  auto map = freeMap();
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y)
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x,y,wx,wy);
      if (wx > .375 || (wx > .10 && std::abs(wy) > .275))
        map.setCost(x,y,costmap_2d::LETHAL_OBSTACLE);
    }
  const Pose start{0,0,0}, goal{-1,0,M_PI};
  const auto outline = body();
  Config cfg;
  std::vector<Pose> out;
  ASSERT_TRUE(poseFree(start,map,outline,cfg.collision_padding));
  ASSERT_FALSE(pathFree({start,{0,0,M_PI/4}},map,outline,cfg.collision_padding));
  EXPECT_FALSE(footprintReplan(start,goal,map,outline,cfg,out));
  cfg.allow_reverse = true;
  ASSERT_TRUE(footprintReplan(start,goal,map,outline,cfg,out));
  EXPECT_TRUE(pathFree(out,map,outline,cfg.collision_padding));
  double reverse = 0.0, longest = 0.0;
  for (std::size_t i = 1; i < out.size(); ++i) {
    const auto& a = out[i-1];
    const auto& b = out[i];
    const double projection = (b.x-a.x)*std::cos(a.yaw) + (b.y-a.y)*std::sin(a.yaw);
    if (projection > 1e-6) reverse = 0.0;
    if (projection < -1e-6) reverse += std::hypot(b.x-a.x,b.y-a.y);
    longest = std::max(longest,reverse);
  }
  EXPECT_NEAR(longest,.25,.055);
  EXPECT_LE(longest,.40+1e-6);
  for (const unsigned char blocked : {costmap_2d::NO_INFORMATION,costmap_2d::LETHAL_OBSTACLE}) {
    auto blocked_map = map;
    unsigned int x, y;
    ASSERT_TRUE(blocked_map.worldToMap(-.325,0,x,y));
    for (unsigned int j = 0; j < map.getSizeInCellsY(); ++j) blocked_map.setCost(x,j,blocked);
    EXPECT_FALSE(footprintReplan(start,goal,blocked_map,outline,cfg,out));
  }
  auto open = freeMap();
  ASSERT_TRUE(footprintReplan(start,{1,0,0},open,outline,cfg,out));
  for (std::size_t i = 1; i < out.size(); ++i)
    EXPECT_GE(out[i].x,out[i-1].x-1e-6);
}

namespace {

// attempt-02/navigation_0.bag. Each fixture stores the latest preceding
// published costmap, the raw path and the nearest AMCL pose to anchor its start.
// For t100 the preceding full costmap publication was at t=92.73 s.
bool loadMockSnapshot(const std::string& name, nav_msgs::OccupancyGrid* grid,
                      costmap_2d::Costmap2D* map, std::vector<geometry_msgs::Point>* footprint,
                      std::vector<Pose>* raw) {
  std::ifstream f(std::string(MAZE_PLANNER_TEST_DATA) + "/" + name + ".txt");
  auto& info = grid->info;
  auto& origin = info.origin;
  std::size_t runs;
  f >> info.width >> info.height >> info.resolution >> origin.position.x >> origin.position.y >> runs;
  if (!f) return false;
  origin.orientation.w = 1.0;
  map->resizeMap(info.width, info.height, info.resolution, origin.position.x, origin.position.y);
  grid->data.reserve(info.width * info.height);
  for (std::size_t i = 0; i < runs; ++i) {
    int occupancy;
    unsigned int count;
    if (!(f >> occupancy >> count) || grid->data.size() + count > info.width * info.height)
      return false;
    // Invert the published costmap_2d translation table.
    const int cost = occupancy < 0 ? 255 : occupancy == 100 ? 254 :
        occupancy == 99 ? 253 : occupancy == 0 ? 0 :
        1 + static_cast<int>(std::lround((occupancy - 1) * 251.0 / 97));
    std::fill_n(map->getCharMap() + grid->data.size(), count, cost);
    grid->data.insert(grid->data.end(), count, occupancy);
  }
  if (grid->data.size() != info.width * info.height) return false;
  std::size_t count;
  if (!(f >> count)) return false;
  footprint->resize(count);
  for (auto& p : *footprint) f >> p.x >> p.y;
  if (!(f >> count)) return false;
  raw->resize(count);
  for (auto& p : *raw) f >> p.x >> p.y >> p.yaw;
  return f.good() && !raw->empty() && footprint->size() >= 3;
}

}  // namespace

TEST(FootprintSearch, StartPaddingGrazeEscapesWithoutPhysicalCollision) {
  // attempt-04 at t=105 s. Crop the t=104.637 s costmap to 1.8 m
  // around the localized start, retaining lethal and unknown cells.
  nav_msgs::OccupancyGrid occupancy;
  costmap_2d::Costmap2D map;
  std::vector<geometry_msgs::Point> outline;
  std::vector<Pose> recorded, out;
  ASSERT_TRUE(loadMockSnapshot("mock1126_attempt04_t105", &occupancy, &map, &outline, &recorded));
  ASSERT_EQ(recorded.size(),2u);
  const Pose start = recorded.front(), goal = recorded.back();
  Config cfg;
  cfg.allow_reverse = true;
  ASSERT_TRUE(poseFree(start,map,outline,0.0));
  ASSERT_EQ(collisionCells(start,map,outline,cfg.collision_padding),9);
  cfg.allow_start_padding_escape = false;
  EXPECT_FALSE(footprintReplan(start,goal,map,outline,cfg,out));
  cfg.allow_start_padding_escape = true;
  ASSERT_TRUE(footprintReplan(start,goal,map,outline,cfg,out));
  ASSERT_GE(out.size(),3u);
  EXPECT_DOUBLE_EQ(out.front().x,start.x);
  EXPECT_TRUE(pathFree({out.front(),out[1]},map,outline,0.0));
  const std::vector<Pose> tail(out.begin()+1,out.end());
  EXPECT_TRUE(pathFree(tail,map,outline,cfg.collision_padding));
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(start.x,start.y,x,y));
  map.setCost(x,y,costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(poseFree(start,map,outline,0.0));
  EXPECT_FALSE(footprintReplan(start,goal,map,outline,cfg,out));
  EXPECT_TRUE(out.empty());
}

TEST(Collision, LocalReverseEscapeMatchesStartPaddingGrazeOnRecordedAttempt04) {
  nav_msgs::OccupancyGrid occupancy;
  costmap_2d::Costmap2D map;
  std::vector<geometry_msgs::Point> outline;
  std::vector<Pose> recorded;
  ASSERT_TRUE(loadMockSnapshot("mock1126_attempt04_t105", &occupancy, &map, &outline, &recorded));
  const Pose start = recorded.front();
  ASSERT_TRUE(poseFree(start, map, outline, 0.0));
  ASSERT_EQ(collisionCells(start, map, outline, 0.02), 9);

  // Backing straight out by 0.09 m (v=-0.15 m/s over 0.60 s) clears the grazed
  // 2 cm padding band without ever touching an obstacle with the unpadded body.
  std::vector<Pose> reverse_arc{start};
  for (int i = 1; i <= 12; ++i) {
    const double t = 0.60 * i / 12.0;
    const double ds = -0.15 * t;
    reverse_arc.push_back({start.x + ds * std::cos(start.yaw),
                           start.y + ds * std::sin(start.yaw), start.yaw});
  }
  EXPECT_FALSE(pathFree(reverse_arc, map, outline, 0.02));
  EXPECT_TRUE(pathFreeOrPaddingEscape(reverse_arc, map, outline, 0.02));

  // Driving forward into the wall increases padded hits and must be rejected.
  const Pose forward_deeper{start.x + 0.06 * std::cos(start.yaw),
                            start.y + 0.06 * std::sin(start.yaw), start.yaw};
  EXPECT_FALSE(pathFreeOrPaddingEscape({start, forward_deeper}, map, outline, 0.02));

  // Once the start is free at full padding, entering the padding band is rejected.
  const Pose clear_start = reverse_arc.back();
  ASSERT_TRUE(poseFree(clear_start, map, outline, 0.02));
  EXPECT_FALSE(pathFreeOrPaddingEscape({clear_start, start}, map, outline, 0.02));

  // If the unpadded body itself collides, escape must be rejected.
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(start.x, start.y, x, y));
  map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(pathFreeOrPaddingEscape(reverse_arc, map, outline, 0.02));
}

TEST(Collision, CorridorEntranceAgreesWithPlannerOnRecordedGoal9) {
  nav_msgs::OccupancyGrid occupancy;
  costmap_2d::Costmap2D map;
  std::vector<geometry_msgs::Point> footprint;
  std::vector<Pose> raw;
  ASSERT_TRUE(loadMockSnapshot("mock1126_goal9", &occupancy, &map, &footprint, &raw));
  const maze_planner::CorridorGrid grid(occupancy);
  std::vector<maze_planner::Point2> outline;
  for (const auto& p : footprint) outline.emplace_back(p.x, p.y);
  const auto& goal = raw.back();
  EXPECT_NEAR(goal.x, 2.869, .001);
  EXPECT_NEAR(goal.y, .054, .001);
  EXPECT_TRUE(grid.footprintClear({goal.x, goal.y}, goal.yaw, outline));
  EXPECT_FALSE(grid.footprintClear({goal.x, goal.y}, goal.yaw, outline, .025));
  EXPECT_FALSE(poseFree(goal, map, footprint, .02));
  int checked_clear = 0;
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      for (double yaw : {goal.yaw - .20, goal.yaw, goal.yaw + .20}) {
        const Pose sample{goal.x + .02 * x, goal.y + .02 * y, yaw};
        if (!grid.footprintClear({sample.x, sample.y}, yaw, outline, .025)) continue;
        ++checked_clear;
        EXPECT_TRUE(poseFree(sample, map, footprint, .02));
      }
    }
  }
  EXPECT_GT(checked_clear, 0);
}

TEST(FootprintSearch, MockRaceNarrowPassageSnapshotsRespectPlanningBudget) {
  for (const auto* name : {"mock1126_t100", "mock1126_t110"}) {
    SCOPED_TRACE(name);
    nav_msgs::OccupancyGrid occupancy;
    costmap_2d::Costmap2D map;
    std::vector<geometry_msgs::Point> footprint;
    std::vector<Pose> raw, out;
    ASSERT_TRUE(loadMockSnapshot(name, &occupancy, &map, &footprint, &raw));
    Config config;
    config.max_compute_ms = 50.0;
    config.replan_compute_ms = 120.0;
    config.max_lateral_adjustment = .22;
    Statistics stats;
    const auto start = std::chrono::steady_clock::now();
    const bool found = smooth(raw, map, footprint, config, out, stats) ||
        footprintReplan(raw.front(), raw.back(), map, footprint, config, out);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    std::cout << name << ": " << ms << " ms, path_found=" << found << '\n';
    if (std::string(name) == "mock1126_t100") {
      EXPECT_TRUE(found);
    }
    if (found) {
      EXPECT_LT(ms, 150.0);
      EXPECT_TRUE(pathFree(out, map, footprint, config.collision_padding));
    } else {
      EXPECT_LT(ms, 170.0);
      EXPECT_TRUE(out.empty());
    }
  }
}

TEST(FootprintSearch, ShorterImpassableRightSlitReroutesFastToWiderLeftCorridor) {
  auto map = freeMap();
  // Southbound corridor: West wall x < -1.20 (robot's right), East wall x > 1.20 (robot's left).
  // Center box x in [-0.78, +0.10], y in [-0.40, +0.40] leaves a 0.42 m right slit
  // (passable for a 0.15 m rear inscribed radius, impassable for the 0.48 m+padding body)
  // and a 1.10 m wide left corridor.
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      const bool outer_wall = wx < -1.20 || wx > 1.20;
      const bool box = wx >= -0.78 && wx <= 0.10 && wy >= -0.40 && wy <= 0.40;
      if (outer_wall || box) {
        map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  const Pose start{-0.90, 1.40, -M_PI / 2};
  const Pose goal{-0.90, -1.40, -M_PI / 2};
  Config cfg;
  cfg.replan_compute_ms = 200.0;
  cfg.allow_reverse = true;
  std::vector<Pose> out;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(footprintReplan(start, goal, map, body(), cfg, out));
  const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(ms, 150.0);
  EXPECT_TRUE(pathFree(out, map, body(), cfg.collision_padding));
  // Verify the route went around the wider East/Left corridor (x > +0.35), not through the right slit.
  double max_x = -1e9;
  for (const auto& p : out) max_x = std::max(max_x, p.x);
  EXPECT_GT(max_x, 0.35);
}

TEST(FootprintSearch, FitsObliqueSlotBetweenTwoBoxesWithinPlanningBudget) {
  auto map = freeMap();
  const double yaw = -67.0 * M_PI / 180.0;
  const double ux = std::cos(yaw), uy = std::sin(yaw);
  // Two boxes meet the outer walls, leaving a single 0.62 m slot.
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      const double along = ux * wx + uy * wy;
      const double across = -uy * wx + ux * wy;
      if (std::abs(across) >= 0.90 ||
          (std::abs(along) <= 0.90 && std::abs(across) >= 0.31)) {
        map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  auto outline = body();
  for (auto& point : outline) point.y = std::copysign(0.245, point.y);
  const Pose start{-1.30 * ux, -1.30 * uy, yaw};
  const Pose goal{1.30 * ux, 1.30 * uy, yaw};
  Config cfg;
  cfg.replan_compute_ms = 120.0;
  ASSERT_TRUE(pathFree({start, goal}, map, outline, cfg.collision_padding));
  for (int heading = 0; heading < 8; ++heading) {
    ASSERT_FALSE(poseFree({0.0, 0.0, heading * M_PI / 4}, map, outline, cfg.collision_padding));
  }
  std::vector<Pose> out;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(footprintReplan(start, goal, map, outline, cfg, out));
  const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(ms, 150.0);
  EXPECT_TRUE(pathFree(out, map, outline, cfg.collision_padding));
}

TEST(FootprintSearch, PaddingEscapeClearsLongNarrowSlotForward) {
  auto map = freeMap();
  // Create a short 0.51 m wide pinch along x in [-0.20, +0.20] (body width is 0.48 m:
  // unpadded body fits cleanly, 0.02 m padding touches both pinch walls until the
  // rear clears x > +0.20 via a ~0.35 m straight-ahead exit).
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      const bool pinch = wx >= -0.20 && wx <= 0.16 && std::abs(wy) >= 0.255 && std::abs(wy) <= 0.50;
      const bool rear_wall = wx >= -0.55 && wx <= -0.25 && std::abs(wy) <= 0.45;
      if (pinch || rear_wall) {
        map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  const Pose start{0.05, 0.0, 0.0};
  const Pose goal{1.20, 0.0, 0.0};
  ASSERT_TRUE(poseFree(start, map, body(), 0.0));
  ASSERT_FALSE(poseFree(start, map, body(), 0.02));
  ASSERT_FALSE(poseFree(Pose{start.x + 0.15, 0.0, 0.0}, map, body(), 0.02));
  Config cfg;
  cfg.allow_start_padding_escape = true;
  cfg.collision_padding = 0.02;
  cfg.replan_compute_ms = 200.0;
  std::vector<Pose> out;
  ASSERT_TRUE(footprintReplan(start, goal, map, body(), cfg, out));
  EXPECT_TRUE(pathFree(out, map, body(), 0.0));
  EXPECT_NEAR(out.back().x, goal.x, 0.06);
  EXPECT_NEAR(out.back().y, goal.y, 0.06);
}

TEST(FootprintSearch, RecoversFromPaddingContactInsideObliqueSlot) {
  auto map = freeMap();
  const double yaw = -67.0 * M_PI / 180.0;
  const double ux = std::cos(yaw), uy = std::sin(yaw);
  // Same 0.62 m oblique slot as the acceptance case: two boxes meet the outer
  // walls, so the only way through is the slot itself.
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      const double along = ux * wx + uy * wy;
      const double across = -uy * wx + ux * wy;
      if (std::abs(across) >= 0.90 ||
          (std::abs(along) <= 0.90 && std::abs(across) >= 0.31)) {
        map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  auto outline = body();
  for (auto& point : outline) point.y = std::copysign(0.245, point.y);
  Config cfg;
  cfg.replan_compute_ms = 200.0;
  cfg.collision_padding = 0.02;
  cfg.allow_start_padding_escape = true;
  // The robot is already inside the slot and just rotated enough that the bare
  // outline is still legal while the 2 cm padding band touches a slot wall.
  Pose start{0, 0, 0};
  bool found = false;
  for (double along = -0.45; !found && along >= -0.80; along -= 0.05) {
    for (double error = 0.22; !found && error >= 0.06; error -= 0.005) {
      for (int side = 1; side >= -1 && !found; side -= 2) {
        const Pose candidate{along * ux, along * uy, yaw + side * error};
        if (poseFree(candidate, map, outline, 0.0) &&
            !poseFree(candidate, map, outline, cfg.collision_padding)) {
          start = candidate;
          found = true;
        }
      }
    }
  }
  ASSERT_TRUE(found);
  const Pose goal{1.30 * ux, 1.30 * uy, yaw};
  std::vector<Pose> out;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(footprintReplan(start, goal, map, outline, cfg, out));
  const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(ms, 150.0);
  // The unpadded route stays collision free for its whole length, including the
  // short escape out of the padding band.
  EXPECT_TRUE(pathFree(out, map, outline, 0.0));
  size_t last_contact = 0;
  for (size_t i = 0; i < out.size(); ++i)
    if (!poseFree(out[i], map, outline, cfg.collision_padding)) last_contact = i;
  std::vector<Pose> cleared(out.begin() + last_contact + 1, out.end());
  ASSERT_FALSE(cleared.empty());
  Pose bad{0,0,0};
  const bool cleared_ok = pathFree(cleared, map, outline, cfg.collision_padding, &bad);
  EXPECT_TRUE(cleared_ok) << "n=" << out.size() << " last_contact=" << last_contact
                          << " bad=" << bad.x << "," << bad.y << "," << bad.yaw
                          << " start=" << start.x << "," << start.y << "," << start.yaw
                          << " cells=" << collisionCells(bad, map, outline, cfg.collision_padding);
  EXPECT_NEAR(out.back().x, goal.x, 0.06);
  EXPECT_NEAR(out.back().y, goal.y, 0.06);
}

namespace {
std::vector<Pose> tangentPolyline(std::initializer_list<Pose> points) {
  std::vector<Pose> path(points);
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    path[i].yaw = std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
  }
  if (path.size() > 1) path.back().yaw = path[path.size() - 2].yaw;
  return path;
}
std::vector<Pose> straightPath(const Pose& start, const Pose& goal) {
  const int n = std::max(2, static_cast<int>(std::ceil(std::hypot(goal.x - start.x, goal.y - start.y) / 0.05)));
  std::vector<Pose> path;
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    path.push_back({start.x + t * (goal.x - start.x), start.y + t * (goal.y - start.y),
                    std::atan2(goal.y - start.y, goal.x - start.x)});
  }
  path.front().yaw = start.yaw;
  path.back().yaw = goal.yaw;
  return path;
}
}

TEST(Homotopy, RetainsCollisionFreePreviousBranchAgainstNearEqualDetour) {
  auto map = freeMap();
  const Pose start{0, 0, 0}, goal{2, 0, 0};
  const auto upper = tangentPolyline({{0, 0, 0}, {0.5, 0.9, 0}, {1.5, 0.9, 0}, {2, 0, 0}});
  const auto lower = tangentPolyline({{0, 0, 0}, {0.5, -0.9, 0}, {1.5, -0.9, 0}, {2, 0, 0}});
  Config cfg;
  ASSERT_TRUE(pathFree(upper, map, body(), cfg.collision_padding));
  ASSERT_TRUE(pathFree(lower, map, body(), cfg.collision_padding));
  std::vector<Pose> retained;
  ASSERT_TRUE(preferPreviousHomotopy(start, goal, upper, goal, lower, map, body(), cfg, retained));
  ASSERT_GE(retained.size(), 2u);
  EXPECT_TRUE(pathFree(retained, map, body(), cfg.collision_padding));
  EXPECT_NEAR(retained.front().x, start.x, 1e-9);
  EXPECT_NEAR(retained.back().x, goal.x, 1e-9);
  // The retained route is the still-safe upper branch, not the fresh lower one.
  double upper_clear = 0, lower_clear = 0;
  for (const auto& p : retained) upper_clear = std::max(upper_clear, p.y);
  for (const auto& p : lower) lower_clear = std::max(lower_clear, -p.y);
  EXPECT_GT(upper_clear, 0.5);
  EXPECT_GT(lower_clear, 0.5);

  // A genuinely shorter (>=25%) route wins immediately and ends the hysteresis.
  const auto direct = straightPath(start, goal);
  std::vector<Pose> switched;
  EXPECT_FALSE(preferPreviousHomotopy(start, goal, upper, goal, direct, map, body(), cfg, switched));
}

TEST(Homotopy, SwitchesImmediatelyWhenPreviousBranchBlockedByNewObstacle) {
  auto map = freeMap();
  const Pose start{0, 0, 0}, goal{2, 0, 0};
  const auto upper = tangentPolyline({{0, 0, 0}, {0.5, 0.9, 0}, {1.5, 0.9, 0}, {2, 0, 0}});
  const auto lower = tangentPolyline({{0, 0, 0}, {0.5, -0.9, 0}, {1.5, -0.9, 0}, {2, 0, 0}});
  Config cfg;
  ASSERT_TRUE(pathFree(upper, map, body(), cfg.collision_padding));
  for (double x = 0.85; x <= 1.15; x += 0.05) {
    unsigned int mx, my;
    ASSERT_TRUE(map.worldToMap(x, 0.9, mx, my));
    map.setCost(mx, my, costmap_2d::LETHAL_OBSTACLE);
  }
  ASSERT_FALSE(pathFree(upper, map, body(), cfg.collision_padding));
  std::vector<Pose> retained;
  EXPECT_FALSE(preferPreviousHomotopy(start, goal, upper, goal, lower, map, body(), cfg, retained));
  std::vector<Pose> suffix;
  EXPECT_FALSE(previousPlanSuffix(start, goal, upper, goal, map, body(), cfg, suffix));
}

namespace {
// Lethal cells are addressed through their exact centre coordinate so the
// escape/probe margins below are arithmetic, not raster luck. freeMap() has
// 0.025 m cells whose centres are -2.9875 + 0.025*k (so 0.4125, 0.4375, ...).
template <typename Predicate>
void markBlocked(costmap_2d::Costmap2D& map, Predicate blocked) {
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y)
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      if (blocked(wx, wy)) map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
    }
}
// Production values of the checked escape (see ForwardTebLocalPlanner).
EscapeParams escapeParams(double plan_heading) {
  EscapeParams p;
  p.padding = .02;  // reverse_collision_padding
  p.forward_horizon = .40;
  p.turn_horizon = .40;
  p.reverse_horizon = .60;
  p.max_reverse_speed = .15;
  p.reverse_remaining = .40;
  p.allow_reverse = true;
  p.have_plan = true;
  p.plan_heading = plan_heading;
  return p;
}
}

TEST(TebEscape, ForwardNudgeWhenForwardClear) {
  auto map = freeMap();
  const Pose start{0, 0, 0};
  const auto escape = selectEscapeCommand(start, map, body(), escapeParams(0.0));
  ASSERT_TRUE(escape.valid);
  EXPECT_EQ(std::string(escape.mode), "teb_fail_forward_escape");
  EXPECT_GT(escape.v, 0.0);
  EXPECT_LE(escape.v, .28 + 1e-9);
  // Nothing is in the way: the straight, fastest nudge scores best.
  EXPECT_NEAR(escape.w, 0.0, 1e-9);
  EXPECT_TRUE(poseFree({start.x + escape.v * .40, start.y, 0}, map, body(), 0));
}

TEST(TebEscape, TurnsInPlaceWhenForwardBlockedAndRotationClear) {
  auto map = freeMap();
  // Only the robot's left front quadrant is walled (lethal cells whose centres
  // are x >= 0.4375 and y >= 0.0625), so the wall edge is x=0.425, y=0.050.
  markBlocked(map, [](double wx, double wy) {
    return wx >= .4375 - 1e-9 && wy >= .0625 - 1e-9;
  });
  // The body starts 0.15 rad off the wall normal: a creep drives its padded
  // front-left corner 15..80 mm into the wall, while a rotation to -0.13 rad
  // swings that corner along the wall and keeps the padded front edge at
  // 0.403 m, i.e. 22 mm clear.
  const Pose start{0, 0, .15};
  ASSERT_TRUE(poseFree(start, map, body(), .02));
  ASSERT_FALSE(poseFree(arcPose(start, .16, 0.0, .40), map, body(), .02));
  ASSERT_FALSE(poseFree(arcPose(start, .28, 0.0, .40), map, body(), 0));
  ASSERT_TRUE(poseFree({start.x, start.y, start.yaw - .28}, map, body(), .02));
  EscapeParams p = escapeParams(-.6);
  const auto escape = selectEscapeCommand(start, map, body(), p);
  ASSERT_TRUE(escape.valid);
  EXPECT_EQ(std::string(escape.mode), "teb_fail_turn_escape");
  EXPECT_DOUBLE_EQ(escape.v, 0.0);
  EXPECT_LT(escape.w, 0.0);  // toward the plan, never into the wall
  EXPECT_TRUE(poseFree({start.x, start.y, start.yaw + escape.w * p.turn_horizon},
                       map, body(), .02));
}

TEST(TebEscape, ReversesWhenFrontPinned) {
  auto map = freeMap();
  // First lethal cell centre x=0.4125 (cell spans 0.400..0.425): 5.2 cm gap.
  markBlocked(map, [](double wx, double) { return wx >= .4125 - 1e-9; });
  const Pose start{0, 0, 0};
  ASSERT_TRUE(poseFree(start, map, body(), .02));
  ASSERT_FALSE(poseFree({start.x, start.y, .28}, map, body(), .02));   // no rotation
  ASSERT_FALSE(poseFree({start.x + .16 * .40, 0, 0}, map, body(), 0)); // no creep
  ASSERT_TRUE(poseFree({start.x - .09, 0, 0}, map, body(), .02));      // rear clear
  EscapeParams p = escapeParams(0.0);
  const auto escape = selectEscapeCommand(start, map, body(), p);
  ASSERT_TRUE(escape.valid);
  EXPECT_EQ(std::string(escape.mode), "teb_fail_reverse_escape");
  EXPECT_LT(escape.v, 0.0);
  EXPECT_GE(escape.v, -.15 - 1e-9);
  EXPECT_LE(-escape.v * p.reverse_horizon, .40 + 1e-9);
  EXPECT_TRUE(poseFree({start.x - .09, start.y, 0}, map, body(), 0));
}

TEST(TebEscape, ReverseNeverExceedsRemainingContinuousBudget) {
  auto map = freeMap();
  markBlocked(map, [](double wx, double) { return wx >= .4125 - 1e-9; });
  EscapeParams p = escapeParams(0.0);
  p.reverse_remaining = .05;
  const auto escape = selectEscapeCommand({0, 0, 0}, map, body(), p);
  ASSERT_TRUE(escape.valid);
  EXPECT_EQ(std::string(escape.mode), "teb_fail_reverse_escape");
  EXPECT_NEAR(escape.v, -.05 / .60, 1e-9);  // speed shrinks to the budget left
  EXPECT_LE(-escape.v * p.reverse_horizon, .05 + 1e-9);
}

TEST(TebEscape, RejectsEveryCandidateWhenFullyBoxedIn) {
  auto map = freeMap();
  markBlocked(map, [](double wx, double wy) {
    return wx >= .4125 - 1e-9 || wx <= -.2125 + 1e-9 || std::abs(wy) >= .2625 - 1e-9;
  });
  const Pose start{0, 0, 0};
  ASSERT_TRUE(poseFree(start, map, body(), 0.0));
  EscapeParams p = escapeParams(0.0);
  const auto escape = selectEscapeCommand(start, map, body(), p);
  EXPECT_FALSE(escape.valid);
  EXPECT_EQ(std::string(escape.mode), "teb_fail_all_blocked");
  p.allow_reverse = false;
  EXPECT_FALSE(selectEscapeCommand(start, map, body(), p).valid);
}

TEST(TebEscape, ReverseIsFoundWhenTheRearIsOpen) {
  // Front wall 5.2 cm ahead, padding-free sides and an open rear: the only
  // checked manoeuvre left is a bounded reverse, never an unchecked one.
  auto map = freeMap();
  markBlocked(map, [](double wx, double wy) {
    return wx >= .4125 - 1e-9 || std::abs(wy) >= .2875 - 1e-9;
  });
  const Pose start{0, 0, 0};
  ASSERT_TRUE(poseFree(start, map, body(), .02));
  ASSERT_FALSE(poseFree({start.x + .16 * .40, 0, 0}, map, body(), 0));
  const auto reverse = selectEscapeCommand(start, map, body(), escapeParams(0.0));
  ASSERT_TRUE(reverse.valid);
  EXPECT_EQ(std::string(reverse.mode), "teb_fail_reverse_escape");
  EXPECT_LT(reverse.v, 0.0);
  EXPECT_GE(reverse.v, -.15 - 1e-9);
  // Reverse is only a fallback: it must not be reachable from the plan's side.
  EscapeParams no_reverse = escapeParams(0.0);
  no_reverse.allow_reverse = false;
  EXPECT_FALSE(selectEscapeCommand(start, map, body(), no_reverse).valid);
}

TEST(TebEscape, RejectsEverythingWhenTheUnpaddedBodyAlreadyCollides) {
  auto map = freeMap();
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(0, 0, x, y));
  map.setCost(x, y, costmap_2d::LETHAL_OBSTACLE);
  ASSERT_FALSE(poseFree({0, 0, 0}, map, body(), 0.0));
  for (bool allow_reverse : {false, true}) {
    EscapeParams p = escapeParams(0.0);
    p.allow_reverse = allow_reverse;
    const auto escape = selectEscapeCommand({0, 0, 0}, map, body(), p);
    EXPECT_FALSE(escape.valid);
    EXPECT_EQ(std::string(escape.mode), "teb_fail_all_blocked");
    EXPECT_DOUBLE_EQ(escape.v, 0.0);
    EXPECT_DOUBLE_EQ(escape.w, 0.0);
  }
}

TEST(TebEscape, PlanLookaheadHeadingFollowsTheLocalPlan) {
  const std::vector<Pose> plan{{0, 0, 0}, {.30, 0, 0}, {.60, 0, 0}, {.90, 0, 0}};
  double heading = 9.0;
  ASSERT_TRUE(planLookaheadHeading(plan, {0, 0, M_PI}, .55, .80, &heading));
  EXPECT_NEAR(heading, 0.0, 1e-9);
  // A plan that ends before the lookahead still yields its final direction.
  ASSERT_TRUE(planLookaheadHeading({{0, 0, 0}, {.20, .20, 0}}, {0, 0, 0}, .55, .80, &heading));
  EXPECT_NEAR(heading, M_PI / 4, 1e-9);
  // Stale plans far from the robot must not steer an escape.
  EXPECT_FALSE(planLookaheadHeading(plan, {2.5, 2.5, 0}, .55, .80, &heading));
  EXPECT_FALSE(planLookaheadHeading({}, {0, 0, 0}, .55, .80, &heading));
}

TEST(NarrowGate, BilateralGateCapsSpeedAndReleasesInTheOpen) {
  auto map = freeMap();
  // 0.675 m corridor: |y| >= 0.3375 leaves 0.675 m between the lethal edges.
  markBlocked(map, [](double, double wy) { return std::abs(wy) >= .3375 - 1e-9; });
  const auto gate = narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, map, body());
  EXPECT_STREQ(gate.reason, "bilateral_gate");
  // A 0.65 m-class gate is now capped at 0.65 m/s, not the old 0.55 m/s that
  // made Map06 pay 2.8 s and Map11 1.3 s.
  EXPECT_NEAR(gate.cap, .65, .01);
  EXPECT_NEAR(gate.scale, .65 / 1.35, .02);
  EXPECT_LT(gate.scale, .60);
  EXPECT_GT(gate.probe.width(), 0.0);
  EXPECT_LT(gate.probe.width(), .20);

  // 0.85 m between the lethal edges is wider than the 0.75 m release point:
  // no gate cap remains, so medium/open corridors keep their TEB speed.
  auto medium = freeMap();
  markBlocked(medium, [](double, double wy) { return std::abs(wy) >= .4375 - 1e-9; });
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, medium, body()).scale, 1.0);

  // A 0.70 m passage is still a genuine gate, but the old band capped it at
  // 0.65 m/s; it now keeps 0.82 m/s.  A 0.80 m medium corridor is untouched.
  auto snug = freeMap();
  markBlocked(snug, [](double, double wy) { return std::abs(wy) >= .36 - 1e-9; });
  const auto snug_limit = narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, snug, body());
  EXPECT_STREQ(snug_limit.reason, "bilateral_gate");
  EXPECT_NEAR(snug_limit.cap, .82, .03);
  EXPECT_GT(snug_limit.scale, .60);
  auto eighty = freeMap();
  markBlocked(eighty, [](double, double wy) { return std::abs(wy) >= .4125 - 1e-9; });
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, eighty, body()).scale, 1.0);

  const auto open = freeMap();
  const auto free_limit = narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, open, body());
  EXPECT_STREQ(free_limit.reason, "open");
  EXPECT_DOUBLE_EQ(free_limit.scale, 1.0);
  // Slow commands are left alone; the cap only trims fast TEB output.
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, .50, 0.0, map, body()).scale, 1.0);
  // A curved arc samples at least as narrow a section, so it is never faster;
  // the scale is applied to v and w together by forward_teb, preserving it.
  const auto turning = narrowClearanceSpeedLimit({0, 0, 0}, 1.35, .40, map, body());
  EXPECT_LT(turning.scale, 1.0);
  EXPECT_LE(turning.scale, gate.scale + 1e-9);
}

TEST(NarrowGate, PinchCapsSpeedButOneSidedWallsDoNot) {
  auto pinch = freeMap();
  // A single wall 2.5 cm outside the left flank: dangerous, not bilateral.
  markBlocked(pinch, [](double, double wy) { return wy >= .2625 - 1e-9; });
  const auto limit = narrowClearanceSpeedLimit({0, 0, 0}, 1.20, 0.0, pinch, body());
  EXPECT_STREQ(limit.reason, "pinch");
  EXPECT_LT(limit.probe.min_edge, .08);
  EXPECT_LT(limit.scale, .65);
  EXPECT_LE(limit.cap, 1.00 + 1e-9);

  // Driving parallel to an open wall 30 cm away must never slow the robot,
  // and neither must a wide (1.5 m) corridor.
  auto wall = freeMap();
  markBlocked(wall, [](double, double wy) { return wy >= .5475 - 1e-9; });
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, wall, body()).scale, 1.0);
  auto corridor = freeMap();
  markBlocked(corridor, [](double, double wy) { return std::abs(wy) >= .7375 - 1e-9; });
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.35, 0.0, corridor, body()).scale, 1.0);
}

TEST(NarrowGate, TurningCornerGuardCapsOnlySharpTurnsNearObstacles) {
  CorridorProbe probe;
  // A 0.10 m one-sided clearance on a straight line: no corner cap.
  probe.min_edge = .10;
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.75, 0.0).active);
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.75, .849).active);
  // A sharp turn at 0.10 m ramps between 0.75 m/s at 0.08 m and 1.25 at 0.14.
  const auto corner = turningCornerSpeedLimit(probe, 1.75, 1.20);
  ASSERT_TRUE(corner.active);
  EXPECT_NEAR(corner.cap, .75 + .5 * (.10 - .08) / (.14 - .08), 1e-9);
  EXPECT_NEAR(corner.scale, corner.cap / 1.75, 1e-9);
  // A right turn is symmetric: the guard looks at |w|, not its sign.
  const auto right = turningCornerSpeedLimit(probe, 1.75, -1.20);
  ASSERT_TRUE(right.active);
  EXPECT_NEAR(right.cap, corner.cap, 1e-9);
  // The ramp holds the 0.75 m/s floor below 0.08 m and releases at 0.14 m.
  probe.min_edge = .08;
  EXPECT_NEAR(turningCornerSpeedLimit(probe, 1.75, 1.20).cap, .75, 1e-9);
  probe.min_edge = .1399;
  const auto release = turningCornerSpeedLimit(probe, 1.75, 1.20);
  ASSERT_TRUE(release.active);
  EXPECT_LT(release.cap, 1.25);
  EXPECT_GT(release.cap, 1.24);
  probe.min_edge = .14;
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.75, 1.20).active);
  probe.min_edge = .16;
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.75, 1.20).active);
  // A command already below the cap is not trimmed, even at the tightest edge.
  probe.min_edge = .08;
  EXPECT_FALSE(turningCornerSpeedLimit(probe, .60, 1.20).active);
  // The proven 1.35 m/s baseline must stay untouched; only the higher envelope
  // this guard exists to protect is trimmed.
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.35, 1.20).active);
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.39, 1.20).active);
  EXPECT_TRUE(turningCornerSpeedLimit(probe, 1.45, 1.20).active);
  EXPECT_FALSE(turningCornerSpeedLimit(probe, 1.75, std::nan("")).active);
}

TEST(NarrowGate, CornerGuardLeavesStraightAndOpenTurnsAtFullCruise) {
  // A single wall gives the 0.10 m-class outline clearance used by the guard.
  auto map = freeMap();
  markBlocked(map, [](double, double wy) { return wy >= .3525 - 1e-9; });
  const auto straight = narrowClearanceSpeedLimit({0, 0, 0}, 1.75, 0.0, map, body());
  EXPECT_DOUBLE_EQ(straight.scale, 1.0);
  const auto right = narrowClearanceSpeedLimit({0, 0, 0}, 1.75, -1.20, map, body());
  EXPECT_STREQ(right.reason, "turn_corner");
  EXPECT_LT(right.scale, .70);
  EXPECT_GE(right.scale, .50);
  // A sharp turn in the open stays at full cruise: the guard is clearance-only.
  const auto open = freeMap();
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.75, 1.20, open, body()).scale, 1.0);
  EXPECT_DOUBLE_EQ(narrowClearanceSpeedLimit({0, 0, 0}, 1.75, -1.20, open, body()).scale, 1.0);
}

TEST(NarrowGate, ProbeAndEscapeStayInsideTheControlBudget) {
  auto map = freeMap();
  // A 0.525 m wide slot with a front and a rear wall: every candidate class
  // is evaluated and rejected, which is the worst-case escape cost.
  markBlocked(map, [](double wx, double wy) {
    return wx >= .4125 - 1e-9 || wx <= -1.20 + 1e-9 || std::abs(wy) >= .2625 - 1e-9;
  });
  const Pose start{-.60, 0, 0};
  const auto begin = std::chrono::steady_clock::now();
  const int iterations = 200;
  double total = 0.0;
  for (int i = 0; i < iterations; ++i) {
    total += narrowClearanceSpeedLimit(start, 1.35, .10, map, body()).scale;
    total += selectEscapeCommand(start, map, body(), escapeParams(0.0)).valid ? 1.0 : 0.0;
  }
  const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
  std::cout << "probe+escape: " << ms / iterations << " ms/tick, sink=" << total << '\n';
  EXPECT_LT(ms / iterations, 0.50);
}
