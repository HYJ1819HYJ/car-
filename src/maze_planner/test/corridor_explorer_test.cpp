#include <gtest/gtest.h>
#include <maze_planner/corridor_explorer.h>
#include <maze_planner/finish_target_verification.h>

namespace {

nav_msgs::OccupancyGrid room(bool fork = false) {
  nav_msgs::OccupancyGrid map;
  map.info.width = 160;
  map.info.height = 100;
  map.info.resolution = .05;
  map.info.origin.orientation.w = 1.0;
  for (int y = 0; y < 100; ++y) {
    for (int x = 0; x < 160; ++x) {
      const bool corridor = x >= 8 && x < 142 && y >= 37 && y < 63;
      const bool branch = fork && x >= 110 && x < 136 && y >= 10 && y < 94;
      map.data.push_back(corridor || branch ? 0 : 100);
    }
  }
  return map;
}

const std::vector<maze_planner::Point2> rectangle{
    {.3483, .245}, {.3483, -.245}, {-.1517, -.245}, {-.1517, .245}};

}  // namespace

TEST(CorridorExplorer, SelectsTheDeepReachablePointInOneCorridor) {
  const maze_planner::CorridorGrid grid(room());
  maze_planner::CorridorExplorer explorer;
  const maze_planner::Point2 start(1.0, 2.50);
  explorer.reset(start);
  maze_planner::Point2 goal;
  double yaw = 0;
  ASSERT_TRUE(explorer.select(grid, start, &goal, &yaw));
  EXPECT_GT(goal.x, 6.3);
  EXPECT_NEAR(goal.y, 2.5, .15);
  EXPECT_NEAR(yaw, 0.0, .15);
  EXPECT_TRUE(grid.clear(goal, .38, 95));
}

TEST(CorridorExplorer, ReplacesFrontierAsSoonAsTheCostmapBlocksIt) {
  maze_planner::CorridorGrid grid(room());
  maze_planner::CorridorExplorer explorer;
  const maze_planner::Point2 start(1.0, 2.50);
  explorer.reset(start);
  maze_planner::Point2 original, replacement;
  double yaw = 0;
  ASSERT_TRUE(explorer.select(grid, start, &original, &yaw));
  const int gx = grid.cell(original) % grid.width;
  for (int y = 37; y < 63; ++y)
    for (int x = gx - 8; x < gx + 1; ++x)
      grid.cost[grid.index(x, y)] = 100;
  EXPECT_FALSE(grid.clear(original, .30, 95));
  ASSERT_TRUE(explorer.select(grid, start, &replacement, &yaw));
  EXPECT_LT(replacement.x, original.x - .5);
}

TEST(CorridorExplorer, VisitsTheOtherSideOfTheForkAndClearsVisitsOnReset) {
  const maze_planner::CorridorGrid grid(room(true));
  maze_planner::CorridorExplorer explorer;
  const maze_planner::Point2 start(1.0, 2.5);
  explorer.reset(start);
  maze_planner::Point2 first, second, next_round;
  double yaw = 0;
  ASSERT_TRUE(explorer.select(grid, start, &first, &yaw));
  explorer.visit(first);
  ASSERT_TRUE(explorer.select(grid, first, &second, &yaw));
  EXPECT_GT(first.y, 3.6);
  EXPECT_LT(second.y, 1.5);
  explorer.reset(start);
  ASSERT_TRUE(explorer.select(grid, start, &next_round, &yaw));
  EXPECT_LT(maze_planner::norm(first - next_round), .05);
}

TEST(CorridorExplorer, CentersFrontierInWideCorridorWithOffCenterStart) {
  auto map = room();
  for (int y = 22; y < 78; ++y)
    for (int x = 8; x < 142; ++x)
      map.data[y * map.info.width + x] = 0;
  const maze_planner::CorridorGrid grid(map);
  maze_planner::CorridorExplorer explorer;
  const maze_planner::Point2 start(1.5, 3.25);
  explorer.reset(start);
  maze_planner::Point2 goal;
  double yaw = 0.0;
  ASSERT_TRUE(explorer.select(grid, start, &goal, &yaw));
  EXPECT_GT(goal.x, 5.3);
  EXPECT_LT(std::abs(goal.y - 2.50), .25);
}

TEST(FinishEntrance, AllowsCornerWithSoftInflationAndRejectsLethalFootprintCells) {
  auto map = room();
  for (int y = 37; y < 45; ++y)
    for (int x = 8; x < 142; ++x)
      map.data[y * map.info.width + x] = 90;
  maze_planner::CorridorGrid grid(map);
  const maze_planner::WallObservation wall{{7.10, 2.25}, {-1, 0}};
  maze_planner::Point2 goal;
  ASSERT_TRUE(maze_planner::selectFinishEntrance(grid, wall, rectangle, {}, &goal));
  EXPECT_NEAR(goal.x, 6.30, 1e-6);
  EXPECT_NEAR(goal.y, 2.25, 1e-6);
  grid.cost[grid.cell({goal.x + .30, goal.y})] = 100;
  EXPECT_FALSE(grid.footprintClear(goal, 0.0, rectangle));
  ASSERT_TRUE(maze_planner::selectFinishEntrance(grid, wall, rectangle, {}, &goal));
  EXPECT_GT(maze_planner::norm(goal - maze_planner::Point2(6.30, 2.25)), .1);
}

TEST(FinishEntrance, AvoidsGoalsCloseBehindTheRobotDuringReselection) {
  const maze_planner::CorridorGrid grid(room());
  const maze_planner::WallObservation wall{{7.15, 2.50}, {-1, 0}};
  const maze_planner::Point2 robot(6.60, 2.50);
  maze_planner::Point2 goal;
  ASSERT_TRUE(maze_planner::selectFinishEntrance(grid, wall, rectangle, {}, &goal,
                                                .025, &robot, 0));
  const auto offset = goal - robot;
  const double distance = maze_planner::norm(offset);
  EXPECT_FALSE(distance < .55 && offset.x < -.5 * distance);
}

TEST(FinishEntrance, SelectFinishEntranceRejectsDisconnectedPocketAndStaticUnknown) {
  auto map = room();
  const maze_planner::WallObservation wall{{7.10,2.5},{-1,0}};
  for (int y = 37; y < 63; ++y) map.data[y*map.info.width+120] = 99;
  maze_planner::CorridorGrid grid(map);
  const maze_planner::Point2 robot{2,2.5};
  maze_planner::Point2 entrance;
  grid.cost[grid.cell(robot)] = 99;
  auto static_map = room();
  const int pocket = grid.cell({6.30,2.5});
  static_map.data[pocket] = -1;
  ASSERT_TRUE(grid.footprintClear({6.30,2.5},0,rectangle));
  EXPECT_FALSE(maze_planner::reachableMask(grid,robot)[pocket]);
  EXPECT_EQ(static_map.data[pocket],-1);
  ASSERT_TRUE(maze_planner::selectFinishEntrance(
      grid,wall,rectangle,{},&entrance,.02,&robot,0,false,&static_map,true));
  EXPECT_NEAR(entrance.x,5.95,1e-6);
  EXPECT_EQ(static_map.data[grid.cell(entrance)],0);
  const auto clear = maze_planner::CorridorGrid(room());
  ASSERT_TRUE(maze_planner::selectFinishEntrance(
      clear,wall,rectangle,{},&entrance,.02,&robot,0,false,&static_map,true));
  EXPECT_GT(maze_planner::norm(entrance-maze_planner::Point2(6.30,2.5)),.1);
}

TEST(FinishVerification, SuppressesOnlyAfterTwoBlindEntranceScans) {
  using namespace maze_planner;
  using Result = FinishTargetVerification::Result;
  FinishTargetVerification verify;
  const Point2 target(2.87, .05);
  FalseFinishTargets blacklist;
  verify.seen(ros::Time(10.0));
  verify.arrive(ros::Time(10.5));
  EXPECT_EQ(Result::Waiting, verify.result(ros::Time(13.5), 2.6));
  EXPECT_EQ(Result::Missing, verify.result(ros::Time(14.0), 2.6));
  ASSERT_TRUE(verify.needsAlternateView());
  verify.arrive(ros::Time(15.0));
  EXPECT_EQ(Result::Waiting, verify.result(ros::Time(17.5), 2.6));
  const ros::Time rejected_at(17.7);
  ASSERT_EQ(Result::FalseTarget, verify.result(rejected_at, 2.6));
  blacklist.add(target, rejected_at);
  EXPECT_TRUE(blacklist.blocks({target.x + .8, target.y}, .002, rejected_at));
  EXPECT_FALSE(blacklist.blocks({target.x + .91, target.y}, .002, rejected_at));
  EXPECT_FALSE(blacklist.blocks(target, static_cast<float>(.03), rejected_at));
  EXPECT_FALSE(blacklist.blocks(target, .002, ros::Time(62.7)));
}

TEST(FinishVerification, ValidSeenTargetDoesNotCountAsAFalseMarker) {
  using namespace maze_planner;
  using Result = FinishTargetVerification::Result;
  FinishTargetVerification verify;
  verify.arrive(ros::Time(10.0));
  ASSERT_EQ(Result::Missing, verify.result(ros::Time(12.7), 2.6));
  verify.arrive(ros::Time(14.0));
  verify.seen(ros::Time(14.2));
  EXPECT_EQ(Result::Seen, verify.result(ros::Time(16.7), 2.6));
  EXPECT_FALSE(verify.needsAlternateView());
}

TEST(FinishEntrance, ObliqueEntranceYawBiasesTowardIncomingAndClamps) {
  // Wall normal outward = (0, 1) -> parkingYaw = -pi/2 (-90 deg).
  const maze_planner::WallObservation wall{{4.27, -5.16}, {0.0, 1.0}};
  const double normal_yaw = maze_planner::parkingYaw(wall);
  const double max_oblique = 35.0 * M_PI / 180.0;
  const auto angle_diff = [](double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
  };

  // Incoming +20 deg from normal_yaw -> preserves +20 deg.
  const double dir_20 = normal_yaw + 20.0 * M_PI / 180.0;
  const maze_planner::Point2 robot_20 =
      wall.marker - 2.0 * maze_planner::Point2(std::cos(dir_20), std::sin(dir_20));
  const double yaw_20 = maze_planner::obliqueEntranceYaw(wall, robot_20, max_oblique);
  EXPECT_NEAR(angle_diff(yaw_20, normal_yaw), 20.0 * M_PI / 180.0, 1e-6);

  // Incoming +60 deg from normal_yaw -> clamped to +35 deg.
  const double dir_60 = normal_yaw + 60.0 * M_PI / 180.0;
  const maze_planner::Point2 robot_60 =
      wall.marker - 2.0 * maze_planner::Point2(std::cos(dir_60), std::sin(dir_60));
  const double yaw_60 = maze_planner::obliqueEntranceYaw(wall, robot_60, max_oblique);
  EXPECT_NEAR(angle_diff(yaw_60, normal_yaw), max_oblique, 1e-6);

  // Incoming -60 deg from normal_yaw -> clamped to -35 deg.
  const double dir_neg60 = normal_yaw - 60.0 * M_PI / 180.0;
  const maze_planner::Point2 robot_neg60 =
      wall.marker - 2.0 * maze_planner::Point2(std::cos(dir_neg60), std::sin(dir_neg60));
  const double yaw_neg60 = maze_planner::obliqueEntranceYaw(wall, robot_neg60, max_oblique);
  EXPECT_NEAR(angle_diff(yaw_neg60, normal_yaw), -max_oblique, 1e-6);

  // Disabled (0 deg) or robot too close (<0.25m) -> falls back to normal_yaw.
  EXPECT_NEAR(angle_diff(maze_planner::obliqueEntranceYaw(wall, robot_20, 0.0), normal_yaw),
              0.0, 1e-6);
  const maze_planner::Point2 robot_near = wall.marker + maze_planner::Point2(0.0, 0.15);
  EXPECT_NEAR(angle_diff(maze_planner::obliqueEntranceYaw(wall, robot_near, max_oblique),
                         normal_yaw),
              0.0, 1e-6);
}

TEST(FinishEntrance, EntranceGoalRefreshHysteresisByDistance) {
  // Far (>2.0m): suppresses small 6 deg / 0.30m jitter; refreshes on >=0.45m or >=0.35 rad.
  EXPECT_FALSE(maze_planner::shouldRefreshEntranceGoal(4.5, 0.40, 0.30, true, 0.25));
  EXPECT_FALSE(maze_planner::shouldRefreshEntranceGoal(4.5, 0.20, M_PI / 20.0, false, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(4.5, 0.46, 0.05, true, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(4.5, 0.05, 0.36, true, 0.25));

  // Mid (1.0m..2.0m): refreshes on >=0.30m or >=0.25 rad.
  EXPECT_FALSE(maze_planner::shouldRefreshEntranceGoal(1.5, 0.28, 0.24, true, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(1.5, 0.31, 0.05, true, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(1.5, 0.05, 0.26, true, 0.25));

  // Near (<=1.0m): wall_valid preserves 0.30m / 0.25 rad; unanchored preserves 0.25m / 6 deg.
  EXPECT_FALSE(maze_planner::shouldRefreshEntranceGoal(0.8, 0.28, 0.24, true, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(0.8, 0.31, 0.0, true, 0.25));
  EXPECT_FALSE(maze_planner::shouldRefreshEntranceGoal(0.8, 0.20, 0.08, false, 0.25));
  EXPECT_TRUE(maze_planner::shouldRefreshEntranceGoal(0.8, 0.05, M_PI / 25.0, false, 0.25));
}

TEST(FinishEntrance, SameWallCloserObservationRefinesNoisyFarLock) {
  const maze_planner::Point2 locked_pos(3.59, -5.19);
  const maze_planner::Point2 south_outward(0.0, 1.0);

  // Significantly closer observation on the same wall (attempt-17: 5.9m -> 3.1m, +0.69m east).
  EXPECT_TRUE(maze_planner::canRefineSameWallTarget(
      true, locked_pos, south_outward, 5.9,
      true, {4.28, -5.17}, south_outward, 3.1));

  // Not significantly closer (<0.8m improvement) -> reject to prevent far-range churn.
  EXPECT_FALSE(maze_planner::canRefineSameWallTarget(
      true, locked_pos, south_outward, 5.9,
      true, {4.28, -5.17}, south_outward, 5.4));

  // Perpendicular wall (e.g. ghost target on east wall vs real target on north wall) -> reject.
  EXPECT_FALSE(maze_planner::canRefineSameWallTarget(
      true, locked_pos, south_outward, 5.9,
      true, {4.28, -5.17}, {-1.0, 0.0}, 2.5));

  // Parallel wall in a different corridor (normal offset > 0.25m) -> reject.
  EXPECT_FALSE(maze_planner::canRefineSameWallTarget(
      true, locked_pos, south_outward, 5.9,
      true, {4.10, -4.50}, south_outward, 2.5));

  // Too far along the wall (> 1.20m) -> reject.
  EXPECT_FALSE(maze_planner::canRefineSameWallTarget(
      true, locked_pos, south_outward, 5.9,
      true, {5.10, -5.17}, south_outward, 2.5));
}

TEST(FinishEntrance, GradedObliqueEntranceYawStepsDownNearSideWall) {
  auto map = room();
  // Create a room with south wall at y=1.85m (cell y=37) and place an east side wall
  // close enough that a full 35 deg oblique rotation at entrance clips it, while a
  // smaller stepped-down oblique angle (0.7x or 0.4x) remains collision-free.
  for (int y = 20; y < 80; ++y)
    for (int x = 20; x < 120; ++x)
      map.data[y * map.info.width + x] = 0;
  // South wall at y < 20 (world y=1.00), east wall at x >= 100 (world x=5.00).
  for (int y = 0; y < 100; ++y)
    for (int x = 100; x < 160; ++x)
      map.data[y * map.info.width + x] = 100;
  const maze_planner::CorridorGrid grid(map);
  const maze_planner::WallObservation wall{{4.65, 1.00}, {0.0, 1.0}};
  const double normal_yaw = maze_planner::parkingYaw(wall);  // -pi/2
  const double max_oblique = 35.0 * M_PI / 180.0;
  const maze_planner::Point2 robot(3.0, 2.5);

  // Pick an entrance x close to east wall x=5.00 so normal_yaw (-90 deg) and 0.4x
  // oblique are clear, while full 35 deg oblique swings the front-left corner into x=5.00.
  maze_planner::Point2 tight_entrance(4.67, 1.80);
  // Adjust slightly until 1.0x fails and 0.4x succeeds, proving step-down behavior.
  bool found = false;
  for (double ex = 4.55; ex <= 4.74; ex += 0.01) {
    const maze_planner::Point2 cand(ex, 1.80);
    const double yaw_full = maze_planner::obliqueEntranceYaw(wall, robot, max_oblique);
    const double yaw_step = maze_planner::obliqueEntranceYaw(wall, robot, 0.4 * max_oblique);
    if (!grid.footprintClear(cand, yaw_full, rectangle, 0.025) &&
        grid.footprintClear(cand, yaw_step, rectangle, 0.025)) {
      tight_entrance = cand;
      found = true;
      break;
    }
  }
  ASSERT_TRUE(found);
  const double chosen = maze_planner::selectClearObliqueEntranceYaw(
      grid, wall, tight_entrance, robot, max_oblique, rectangle, 0.025);
  const double delta = std::atan2(std::sin(chosen - normal_yaw), std::cos(chosen - normal_yaw));
  EXPECT_TRUE(grid.footprintClear(tight_entrance, chosen, rectangle, 0.025));
  EXPECT_GT(delta, 10.0 * M_PI / 180.0);
  EXPECT_LT(delta, max_oblique - 1e-3);
}

TEST(FinishEntrance, ReachableMaskBlocksImpassableNarrowSlit) {
  auto map = room();  // 160x100, res=0.05m -> 8.0m x 5.0m
  // Build a vertical wall at x=80 (4.0m) with ONLY a 0.35m slit (y=47..53, 7 cells=0.35m)
  // that is wider than inscribed radius (0.15m) but narrower than the 0.48m vehicle.
  for (int y = 0; y < 100; ++y) {
    if (y >= 47 && y <= 53) continue;
    map.data[y * map.info.width + 80] = 100;
  }
  const maze_planner::CorridorGrid grid(map);
  const maze_planner::Point2 robot(2.0, 2.5);
  const maze_planner::Point2 beyond(6.0, 2.5);
  // Raw cost-only reachableMask leaks through the 0.35m slit.
  const auto raw_mask = maze_planner::reachableMask(grid, robot, 0.0);
  EXPECT_TRUE(raw_mask[grid.cell(beyond)]);
  // Width-checked reachableMask (0.24m half-width) blocks the 0.35m slit.
  const auto width_mask = maze_planner::reachableMask(grid, robot, 0.24);
  EXPECT_FALSE(width_mask[grid.cell(beyond)]);
  // Widening the slit to 0.70m (y=43..56) allows passage.
  for (int y = 43; y <= 56; ++y) map.data[y * map.info.width + 80] = 0;
  const maze_planner::CorridorGrid wide_grid(map);
  const auto wide_mask = maze_planner::reachableMask(wide_grid, robot, 0.24);
  EXPECT_TRUE(wide_mask[wide_grid.cell(beyond)]);
}

TEST(FinishEntrance, DeferApproachPreemptionDuringFarTurnOnly) {
  // Mid-turn far target (>2.5m, |w|>0.35) with healthy SEARCH -> defer.
  EXPECT_TRUE(maze_planner::shouldDeferApproachPreemption(5.5, 0.90, false));
  // Straightaway far target (|w|<=0.35) -> switch immediately.
  EXPECT_FALSE(maze_planner::shouldDeferApproachPreemption(5.5, 0.15, false));
  // Close target (<=2.5m) even while turning -> switch immediately.
  EXPECT_FALSE(maze_planner::shouldDeferApproachPreemption(2.0, 0.90, false));
  // SEARCH plan failing -> never defer.
  EXPECT_FALSE(maze_planner::shouldDeferApproachPreemption(5.5, 0.90, true));
}

TEST(FinishEntrance, ClassifyTargetUpdateUnifiesAnchorRefineSmoothAndObserve) {
  using namespace maze_planner;
  const Point2 robot(3.5, 0.0);
  const TargetTrackSample optical_lock{{3.5, -5.0}, {0.0, 1.0}, 5.0, false};
  const TargetTrackSample wall_anchor{{3.6, -5.2}, {0.0, 1.0}, 5.2, true};
  EXPECT_EQ(classifyTargetUpdate(optical_lock, wall_anchor, robot),
            TargetUpdateDecision::AnchorToWall);

  // Wall-anchored lock should not be downgraded by a nearby optical-only sighting,
  // but still counts as ObserveOnly so verification sees the marker.
  const TargetTrackSample wall_lock{{3.59, -5.19}, {0.0, 1.0}, 5.9, true};
  const TargetTrackSample nearby_optical{{3.70, -5.10}, {0.0, 1.0}, 5.8, false};
  EXPECT_EQ(classifyTargetUpdate(wall_lock, nearby_optical, robot),
            TargetUpdateDecision::ObserveOnly);

  // Nearby wall-anchored observation smooths in place.
  const TargetTrackSample nearby_wall{{3.70, -5.15}, {0.0, 1.0}, 5.6, true};
  EXPECT_EQ(classifyTargetUpdate(wall_lock, nearby_wall, robot),
            TargetUpdateDecision::Smooth);

  // Significantly closer observation on the same wall outside 0.55m refines the lock.
  const TargetTrackSample closer_wall{{4.28, -5.17}, {0.0, 1.0}, 3.1, true};
  EXPECT_EQ(classifyTargetUpdate(wall_lock, closer_wall, robot),
            TargetUpdateDecision::RefineOnWall);

  // Unrelated distant observation on another wall is rejected.
  const TargetTrackSample unrelated{{6.0, -2.0}, {-1.0, 0.0}, 3.0, true};
  EXPECT_EQ(classifyTargetUpdate(wall_lock, unrelated, robot),
            TargetUpdateDecision::Reject);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
