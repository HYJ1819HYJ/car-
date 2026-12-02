#include <gtest/gtest.h>
#include <maze_planner/direct_reactive_policy.h>
#include <maze_planner/plan_failure_escape.h>

#include <cmath>
#include <vector>

namespace {
maze_planner::ReactiveInput visible(double bearing, double area) {
  maze_planner::ReactiveInput input;
  input.target_visible = true;
  input.bearing = bearing;
  input.contour_ratio = area;
  input.target_front_distance = 2.0;
  input.footprint.padding = .03;
  return input;
}

stm32_bridge::SafetyFootprint rectangularFootprint() {
  stm32_bridge::SafetyFootprint footprint;
  footprint.front = 0.3483;
  footprint.rear = -0.1517;
  footprint.half_width = 0.24;
  footprint.padding = 0.0;
  return footprint;
}

std::vector<stm32_bridge::SafetyPoint> wall(double x, double y0, double y1) {
  std::vector<stm32_bridge::SafetyPoint> points;
  for (double y = y0; y <= y1 + 1e-9; y += 0.02)
    points.push_back({x, y});
  return points;
}

maze_planner::PlanFailureEscapeInput escapeInput() {
  maze_planner::PlanFailureEscapeInput input;
  input.footprint = rectangularFootprint();
  return input;
}
}

TEST(DirectReactive, TurnsTowardTargetAndOnlyStopsWhenBothConditionsHold) {
  maze_planner::ReactiveParameters p;
  auto input = visible(-.8, .02);
  auto command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_DOUBLE_EQ(command.v, 0.0);
  EXPECT_LT(command.w, 0.0);  // Target on the robot's right.
  input = visible(.03, .159);
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_GT(command.v, 0.0);
  EXPECT_GT(command.w, 0.0);
  input = visible(.12, .16);
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_FALSE(command.complete);
  EXPECT_DOUBLE_EQ(command.v, 0.0);
  EXPECT_GT(command.w, 0.0);
  input.bearing = .03;
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_TRUE(command.complete);
  EXPECT_DOUBLE_EQ(command.v, 0.0);
  EXPECT_DOUBLE_EQ(command.w, 0.0);
}

TEST(DirectReactive, AvoidsCloserObstacleButApproachesTheTargetWall) {
  maze_planner::ReactiveParameters p;
  auto input = visible(0.0, .05);
  input.front_clearance = .35;
  input.obstacles = {{.70, .12}, {.70, .35}};
  auto command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "AVOID");
  EXPECT_LT(command.w, 0.0);  // Prefer the open right side.

  input.front_clearance = .13;
  input.target_front_distance = .20;  // The near surface is the target wall.
  input.obstacles = {{.478, 0.0}};
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "APPROACH");
  EXPECT_GT(command.v, 0.0);  // Existing serial bridge enforces the 12 cm stop.
}

TEST(DirectReactive, KeepsFinalYawAlignmentUntilLowerThreshold) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  auto input = visible(0.0, .06);
  input.wall_valid = true;
  const auto set_yaw = [&](double degrees) {
    const double yaw = degrees * M_PI / 180.0;
    input.wall_outward = {-std::cos(yaw), -std::sin(yaw)};
    input.wall_marker = -.64 * input.wall_outward;
  };
  set_yaw(9.0);
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(input, p, 0, 1, false).state, "ALIGN");
  set_yaw(6.0);
  const auto aligning = maze_planner::reactiveVisualCommand(input, p, 0, 1, true);
  EXPECT_STREQ(aligning.state, "ALIGN");
  EXPECT_DOUBLE_EQ(aligning.v, 0.0);
  EXPECT_GT(aligning.w, 0.0);
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(input, p, 0, 1, false).state, "APPROACH");
  set_yaw(4.0);
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(input, p, 0, 1, true).state, "APPROACH");
}

TEST(DirectReactive, NearWallGoodYawKeepsApproachingInsteadOfAligning) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.turn_before_drive = .10;  // A ~6 deg residual bearing already counts as large.
  auto input = visible(.12, .06);
  input.wall_valid = true;
  // Robot faces +x; the wall normal points back at it, so body yaw is on normal.
  input.wall_outward = {-1.0, 0.0};
  const auto set_pose = [&](double depth, double lateral) {
    input.wall_marker = {depth, lateral};
    input.bearing = std::atan2(lateral, depth);
  };
  // Wall inside the parking band and body yaw on the normal: the old policy
  // spun in place here (v == 0) because the near-field bearing was large.
  set_pose(.64, .06);  // Inside the band, above the 0.63 m stop window.
  const auto in_band = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(in_band.state, "APPROACH");
  EXPECT_GT(in_band.v, 0.0);
  // The R5 regression pose: 0.67 m from the wall (0.32 m front) still in motion.
  set_pose(.67, .18);
  const auto just_outside_old_band =
      maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(just_outside_old_band.state, "APPROACH");
  EXPECT_GT(just_outside_old_band.v, 0.0);
  // 0.85 m: the R4 pose that used to brake and spin for ~1 s.
  set_pose(.85, .18);
  const auto mid_band = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(mid_band.state, "APPROACH");
  EXPECT_GT(mid_band.v, 0.0);
  // A genuinely large bearing (> 60 deg) still aligns even inside the zone.
  set_pose(.75, .60);
  const auto steep_in_zone = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(steep_in_zone.state, "ALIGN");
  EXPECT_DOUBLE_EQ(steep_in_zone.v, 0.0);
  // 1.30 m (the R2 handoff depth): still inside the widened parking zone, so
  // the same moderate bearing drives on instead of braking into an ALIGN spin.
  set_pose(1.30, .18);
  const auto outside_old_band = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(outside_old_band.state, "APPROACH");
  EXPECT_GT(outside_old_band.v, 0.0);
  // Outside the widened zone (1.60 m) the same bearing must still align first.
  set_pose(1.80, .18);
  const auto outside = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(outside.state, "ALIGN");
  EXPECT_DOUBLE_EQ(outside.v, 0.0);
}

TEST(DirectReactive, ParkZoneLargeBearingTurnsTightlyInsteadOfOvershooting) {
  // R2 regression: inside the 1.60 m parking band the old fixed turn_gain=1.0
  // produced R = v / w = 1.05 / 0.50 = 2.10 m with the robot only ~0.8 m from
  // the wall, so it drifted past the finish-box corridor and blocked at 0.58 m
  // (move_base re-park, +5.1 s). The compact turn-in law must keep APPROACH
  // (v > 0) while trading speed for yaw rate so the radius closes to < 0.6 m.
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.max_speed = 1.05;              // production visual_max_speed
  p.min_approach_speed = 0.10;
  p.max_turn = 1.40;               // production visual_max_turn
  p.turn_gain = 1.0;               // production default
  p.aim_finish_box_center = true;  // production terminal aim
  p.metric_stop_depth_min = 0.42;
  p.metric_stop_depth_max = 0.66;
  p.max_parking_yaw_rad = 45.0 * M_PI / 180.0;
  p.min_finish_box_coverage = 0.75;
  auto input = visible(0.0, .06);
  input.wall_valid = true;
  input.wall_outward = {-1.0, 0.0};  // Robot faces +x, wall normal faces back.
  const auto set_pose = [&](double depth, double lateral) {
    input.wall_marker = {depth, lateral};
    input.bearing = std::atan2(lateral, depth);
  };

  // 0.85 m depth, 0.18 m lateral: park-zone suppressed ALIGN, bearing 0.45 rad
  // (aim point at finish_box_center_depth 0.48 m). Must not overshoot.
  set_pose(.85, .18);
  const double aim_bearing = std::atan2(.18, .85 - .48);
  const auto tight = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(tight.state, "APPROACH");
  EXPECT_GT(tight.v, 0.0);
  EXPECT_LE(tight.v, 0.45 + 1e-9);
  EXPECT_GT(std::fabs(tight.w), std::fabs(aim_bearing));  // gain >= 2.2x
  EXPECT_GT(std::fabs(tight.w), 0.0);
  EXPECT_LT(tight.v / std::fabs(tight.w), 0.60);  // Radius was 2.10 m.

  // The existing wall-depth taper still caps the compact turn-in speed near
  // the stop point (0.18 m above metric_stop_depth_min -> 0.396 m/s).
  set_pose(.60, .50);
  const double taper_bearing = std::atan2(.50, .60);
  const auto near_limit = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(near_limit.state, "APPROACH");
  EXPECT_GT(near_limit.v, 0.0);
  EXPECT_LE(near_limit.v, (.60 - p.metric_stop_depth_min) * 2.2 + 1e-9);
  EXPECT_LE(near_limit.v, 0.45 + 1e-9);
  EXPECT_GT(std::fabs(near_limit.w), std::fabs(taper_bearing));
}

TEST(DirectReactive, FovSafeAimKeepsObliqueMarkerInsideCamera) {
  // Map02 r2/r3: handoff at yaw -0.89/-0.94 rad with the blue marker already
  // ~25-35 deg to the right, while the finish-box-center aim point lay to the
  // robot's left. The old policy followed the aim and rotated the marker past
  // the 37.5 deg half-HFOV (4.9-5.0 s SEARCH freeze). An aim that turns away
  // from a marker near the FOV edge must blend back toward the observed marker.
  EXPECT_DOUBLE_EQ(maze_planner::fovSafeAimBearing(0.30, -0.20), 0.30);
  EXPECT_DOUBLE_EQ(maze_planner::fovSafeAimBearing(0.30, 0.40), 0.30);
  EXPECT_NEAR(maze_planner::fovSafeAimBearing(0.30, -0.68), -0.68, 1e-9);
  const double blended = maze_planner::fovSafeAimBearing(0.30, -0.55);
  EXPECT_LT(blended, -0.10);
  EXPECT_GT(blended, -0.55);
}

TEST(DirectReactive, TerminalAimDoesNotRotateObliqueMarkerOutOfView) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.max_speed = 1.30;
  p.max_turn = 1.75;
  p.aim_finish_box_center = true;
  p.metric_stop_depth_min = 0.42;
  p.metric_stop_depth_max = 0.66;
  p.max_parking_yaw_rad = 45.0 * M_PI / 180.0;
  p.min_finish_box_coverage = 0.75;
  auto input = visible(-0.55, .04);
  input.wall_valid = true;
  input.wall_outward = {-1.0, 0.0};
  // The fitted wall sits left of the robot while the near-field blue sheet is
  // seen at -0.55 rad: following the raw box-center aim would turn left.
  input.wall_marker = {1.15, 0.20};
  input.front_clearance = 1.0;
  const auto command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "APPROACH");
  EXPECT_GT(command.v, 0.0);
  EXPECT_LE(command.w, 0.0);
  const double raw_aim = std::atan2(0.20, 1.15 - p.finish_box_center_depth);
  const double steer = maze_planner::wallAlignedSteeringBearing(input, p);
  EXPECT_LT(std::fabs(steer - input.bearing), std::fabs(raw_aim - input.bearing));
}

TEST(DirectReactive, SearchesWhenTheTargetIsAbsent) {
  maze_planner::ReactiveParameters p;
  maze_planner::ReactiveInput input;
  auto command = maze_planner::reactiveVisualCommand(input, p, 0, -1);
  EXPECT_STREQ(command.state, "SEARCH");
  EXPECT_DOUBLE_EQ(command.v, 0.0);
  EXPECT_LT(command.w, 0.0);
}

TEST(DirectReactive, SearchStartsBaseRotationWhenGimbalIsNotSweeping) {
  // The simulation gimbal never moves (pan fixed at 0). Waiting the full 2.6 s
  // gimbal hold before rotating froze Map02 r2/r3 for 4.9-5.0 s. When the
  // gimbal is not actually sweeping, start the base sweep after 0.35 s, and
  // rotate well above the ~0.30 rad/s chassis stiction knee.
  maze_planner::ReactiveParameters p;
  p.max_turn = 1.40;
  EXPECT_FALSE(maze_planner::searchBaseTurnAllowed(0.34, false, 2.6));
  EXPECT_TRUE(maze_planner::searchBaseTurnAllowed(0.36, false, 2.6));
  EXPECT_FALSE(maze_planner::searchBaseTurnAllowed(2.55, true, 2.6));
  EXPECT_TRUE(maze_planner::searchBaseTurnAllowed(2.61, true, 2.6));
  EXPECT_NEAR(maze_planner::searchTurnSpeed(p), 0.80, 1e-9);
  EXPECT_GE(maze_planner::searchTurnSpeed(p), 0.30);
  p.max_turn = 0.50;
  EXPECT_NEAR(maze_planner::searchTurnSpeed(p), 0.50, 1e-9);
}

TEST(DirectReactive, SteersTowardWallNormalCenterlineAndTapersSpeedNearStop) {
  maze_planner::ReactiveParameters p;
  p.max_speed = 0.30;
  p.min_approach_speed = 0.10;
  p.max_turn = 0.50;

  // Marker is at x=2.0, y=-0.65 (right of robot), wall outward normal is (-1, 0).
  // Direct bearing to marker is atan2(-0.65, 2.0) = -0.314 rad, whereas the lead
  // point on the wall normal (1.20, -0.65) has bearing atan2(-0.65, 1.20) = -0.496 rad,
  // steering more strongly onto the 0.8 m square's centerline before final approach.
  auto far_offset = visible(std::atan2(-0.65, 2.0), 0.02);
  far_offset.wall_valid = true;
  far_offset.wall_marker = maze_planner::Point2(2.0, -0.65);
  far_offset.wall_outward = maze_planner::Point2(-1.0, 0.0);
  auto cmd_align = maze_planner::reactiveVisualCommand(far_offset, p, 0, -1);
  EXPECT_LT(cmd_align.w, -0.40);

  // Centered far away -> full boosted cruise speed (0.30 m/s).
  auto far_centered = visible(0.0, 0.02);
  far_centered.front_clearance = 1.80;
  auto cmd_fast = maze_planner::reactiveVisualCommand(far_centered, p, 0, 1);
  EXPECT_NEAR(cmd_fast.v, 0.30, 1e-6);

  // Close to 16% stop threshold -> smoothly tapered toward 0.10 m/s soft landing.
  auto near_stop = visible(0.0, 0.15);
  near_stop.front_clearance = 0.24;
  auto cmd_slow = maze_planner::reactiveVisualCommand(near_stop, p, 0, 1);
  EXPECT_GT(cmd_slow.v, 0.09);
  EXPECT_LT(cmd_slow.v, 0.15);
}

TEST(ParkingStop, RejectsLargeContourOutsideFinishAndStopsWithSmallContourInside) {
  maze_planner::ReactiveParameters p;
  auto input = visible(0.0, .35);
  input.wall_valid = true;
  input.wall_outward = {-1.0, 0.0};
  input.wall_marker = {.85, 0.0};
  EXPECT_FALSE(maze_planner::parkingStopReached(input, p));
  EXPECT_GT(maze_planner::reactiveVisualCommand(input, p, 0, 1).v, 0.0);
  input.wall_marker = {.55, 0.0};
  input.contour_ratio = .09;
  EXPECT_TRUE(maze_planner::parkingStopReached(input, p));
  input.target_visible = false;
  EXPECT_TRUE(maze_planner::reactiveVisualCommand(input, p, 0, 1).complete);
}

TEST(ParkingStop, ChecksRotatedFootprintBeforeAcceptingMetricFallback) {
  maze_planner::ReactiveParameters p;
  auto input = visible(.02, .30);
  input.wall_valid = true;
  input.wall_outward = maze_planner::rotate({-1.0, 0.0}, .13);
  input.wall_marker = maze_planner::rotate({.55, .138}, .13);
  EXPECT_FALSE(maze_planner::parkingStopReached(input, p));
  input.wall_valid = false;
  EXPECT_TRUE(maze_planner::parkingStopReached(input, p));
}

TEST(DirectReactive, AlignChecksRequestedTurnWithoutSweepingPastIt) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.max_turn = .50;
  p.turn_gain = 4.0;
  auto input = visible(.18, .16);
  input.obstacles = {{.15, .35}};
  EXPECT_FALSE(maze_planner::reactivePathClear(input, 0.0, .50, 1.0));
  auto command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "ALIGN");
  EXPECT_DOUBLE_EQ(command.w, .50);

  input.obstacles.push_back({.32, .29});
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "BLOCKED");
  EXPECT_DOUBLE_EQ(command.w, 0.0);
}

TEST(DirectReactive, ApproachSweepsToStopDepthAndStillBlocksNearbyObstacles) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.turn_gain = 0.0;
  auto input = visible(.01, .09);
  input.wall_valid = true;
  input.wall_marker = {.485, .18};
  input.wall_outward = {-1.0, 0.0};
  input.target_front_distance = .137;
  input.obstacles = {{.395, 0.0}};
  EXPECT_FALSE(maze_planner::reactivePathClear(input, .04, 0.0, .60));
  auto command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "APPROACH");
  EXPECT_GT(command.v, 0.0);

  input.obstacles.push_back({.381, 0.0});
  command = maze_planner::reactiveVisualCommand(input, p, 0, 1);
  EXPECT_STREQ(command.state, "BLOCKED");
  EXPECT_DOUBLE_EQ(command.v, 0.0);
}

TEST(DirectReactive, ObliqueParkingStopsInsideFinishWithoutAlignSpin) {
  maze_planner::ReactiveParameters p;
  p.terminal_only = true;
  p.max_speed = 0.45;
  p.max_turn = 0.50;
  p.max_parking_yaw_rad = 35.0 * M_PI / 180.0;
  p.aim_finish_box_center = true;
  p.finish_box_center_depth = 0.48;
  p.finish_box_margin = 0.03;
  p.metric_stop_depth_min = 0.46;
  p.metric_stop_depth_max = 0.63;

  // Real 24-vertex chamfered STL footprint from src/maze_bridge/config/footprint_stl.yaml.
  stm32_bridge::SafetyFootprint stl_footprint;
  stl_footprint.vertices = {
      {0.140278153, 0.245001},    {-0.056407332, 0.245001},
      {-0.06398156, 0.242971492}, {-0.070770555, 0.239051863},
      {-0.076506663, 0.233315756},{-0.116634234, 0.163812763},
      {-0.1517218, 0.032864185},  {-0.1517218, -0.032864201},
      {-0.11663423, -0.163812793},{-0.076506678, -0.233315752},
      {-0.070770588, -0.239051842},{-0.063981594, -0.242971469},
      {-0.056407283, -0.245001},  {0.14027815, -0.245001},
      {0.203040853, -0.228183784},{0.251784475, -0.200041641},
      {0.298029454, -0.153796662},{0.331332336, -0.096114379},
      {0.3482802, -0.032864089},  {0.3482802, 0.032864073},
      {0.33133234, 0.096114349},  {0.298029423, 0.153796693},
      {0.25178447, 0.200041646},  {0.203040856, 0.228183784}};
  ASSERT_TRUE(stm32_bridge::normalizeConvexFootprint(&stl_footprint.vertices));
  stl_footprint.front = 0.3482802;
  stl_footprint.rear = -0.1517218;
  stl_footprint.half_width = 0.245001;
  stl_footprint.padding = 0.03;
  stl_footprint.polygon_bounds_valid = true;

  const auto make_wall_input = [&](double depth, double lat, double yaw_deg) {
    const double yaw = yaw_deg * M_PI / 180.0;
    maze_planner::ReactiveInput in = visible(0.0, 0.08);
    in.footprint = stl_footprint;
    in.wall_valid = true;
    in.wall_outward = {-std::cos(yaw), -std::sin(yaw)};
    const maze_planner::Point2 tangent(-in.wall_outward.y, in.wall_outward.x);
    in.wall_marker = -depth * in.wall_outward + lat * tangent;
    in.bearing = std::atan2(in.wall_marker.y, in.wall_marker.x);
    in.target_front_distance = std::max(0.0, depth - stl_footprint.front);
    return in;
  };

  // 1) depth=0.55m, 28 deg oblique, centered -> stops immediately without ALIGN spin.
  auto centered = make_wall_input(0.55, 0.0, 28.0);
  auto cmd_stop = maze_planner::reactiveVisualCommand(centered, p, 0, 1, false);
  EXPECT_TRUE(cmd_stop.complete);
  EXPECT_STREQ(cmd_stop.state, "COMPLETE");
  EXPECT_DOUBLE_EQ(cmd_stop.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd_stop.w, 0.0);

  // 2) depth=0.55m, 28 deg oblique, laterally outside finish box -> must not false-stop.
  auto off_box = make_wall_input(0.55, 0.16, 28.0);
  auto cmd_off = maze_planner::reactiveVisualCommand(off_box, p, 0, 1, false);
  EXPECT_FALSE(cmd_off.complete);

  // 3) Near box (depth=0.62m) at 28 deg (<= 35 deg) -> continues APPROACH without ALIGN spin.
  auto near_oblique = make_wall_input(0.62, 0.05, 28.0);
  near_oblique.bearing = 0.10;
  auto cmd_near = maze_planner::reactiveVisualCommand(near_oblique, p, 0, 1, false);
  EXPECT_STREQ(cmd_near.state, "APPROACH");
  EXPECT_GT(cmd_near.v, 0.0);

  // 4) Extreme yaw (38 deg > 35 deg) enters ALIGN and exits below 0.65 * 35 deg (22.75 deg).
  auto too_steep = make_wall_input(0.62, 0.0, 38.0);
  too_steep.bearing = 0.10;
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(too_steep, p, 0, 1, false).state, "ALIGN");
  auto mid_align = make_wall_input(0.62, 0.0, 25.0);
  mid_align.bearing = 0.10;
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(mid_align, p, 0, 1, true).state, "ALIGN");
  auto exit_align = make_wall_input(0.62, 0.0, 21.0);
  exit_align.bearing = 0.10;
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(exit_align, p, 0, 1, true).state, "APPROACH");

  // 5) depth=1.20m, lat=0.50m -> steers directly toward box_center (depth 0.48m),
  //    not the legacy wall-normal lead point (depth 0.66m..0.80m).
  auto far_oblique = visible(std::atan2(0.50, 1.20), 0.02);
  far_oblique.footprint = stl_footprint;
  far_oblique.wall_valid = true;
  far_oblique.wall_marker = {1.20, 0.50};
  far_oblique.wall_outward = {-1.0, 0.0};
  const double expected_box_bearing = std::atan2(0.50, 1.20 - 0.48);
  const double steer_box = maze_planner::wallAlignedSteeringBearing(far_oblique, p);
  EXPECT_NEAR(steer_box, expected_box_bearing, 1e-6);
  auto legacy_p = p;
  legacy_p.aim_finish_box_center = false;
  const double steer_legacy = maze_planner::wallAlignedSteeringBearing(far_oblique, legacy_p);
  EXPECT_LT(steer_box, steer_legacy - 0.10);

  // 6) Livelock guard: inside depth <= 0.65m, steer_align that would violate max_parking_yaw_rad
  //    yields BLOCKED so visual_handoff_manager can recover to move_base instead of oscillating.
  auto conflict = make_wall_input(0.62, -0.35, -22.0);
  conflict.bearing = 0.50;
  auto cmd_conflict = maze_planner::reactiveVisualCommand(conflict, p, 0, 1, false);
  EXPECT_STREQ(cmd_conflict.state, "BLOCKED");

  // 7) Side-wall oblique handoff: straight-ahead front_clearance sees a side wall
  //    at <0.65m, but steering curves cleanly away -> APPROACH continues; a real
  //    obstacle along the curved arc still immediately returns BLOCKED.
  auto corner_oblique = visible(-0.22, 0.02);
  corner_oblique.footprint = stl_footprint;
  corner_oblique.wall_valid = true;
  // Robot at (5.791, 0.976, +37.4 deg) facing north-east toward marker (7.0, 1.18) with north wall y=1.60.
  const double cyaw = 0.653587;
  corner_oblique.wall_outward = maze_planner::rotate({-1.0, 0.0}, -cyaw);
  corner_oblique.wall_marker = maze_planner::rotate({7.0 - 5.7907, 1.18 - 0.9765}, -cyaw);
  corner_oblique.bearing = std::atan2(corner_oblique.wall_marker.y, corner_oblique.wall_marker.x);
  corner_oblique.target_front_distance = 0.86;
  corner_oblique.front_clearance = 0.49;
  for (int i = 0; i <= 40; ++i) {
    const double wx = 5.4 + 0.04 * i;
    const auto pt = maze_planner::rotate({wx - 5.7907, 1.60 - 0.9765}, -cyaw);
    corner_oblique.obstacles.push_back({pt.x, pt.y});
  }
  auto cmd_corner = maze_planner::reactiveVisualCommand(corner_oblique, p, 0, -1, false);
  EXPECT_STREQ(cmd_corner.state, "APPROACH");
  EXPECT_GT(cmd_corner.v, 0.0);
  EXPECT_LT(cmd_corner.w, 0.0);

  // Place a real obstacle directly on the curved approach path -> must BLOCK immediately.
  corner_oblique.obstacles.push_back({0.75, -0.10});
  auto cmd_corner_blocked = maze_planner::reactiveVisualCommand(corner_oblique, p, 0, -1, false);
  EXPECT_STREQ(cmd_corner_blocked.state, "BLOCKED");
  EXPECT_DOUBLE_EQ(cmd_corner_blocked.v, 0.0);

  // 8) Near-wall unrecoverable lateral offset (attempt-17: depth=0.56m, lat=0.26m)
  //    immediately yields BLOCKED instead of creeping for 10s; recoverable lat=0.14m continues.
  auto unrecoverable_lat = make_wall_input(0.56, 0.26, 24.0);
  unrecoverable_lat.bearing = 0.08;
  auto cmd_unrec = maze_planner::reactiveVisualCommand(unrecoverable_lat, p, 0, 1, false);
  EXPECT_STREQ(cmd_unrec.state, "BLOCKED");
  auto recoverable_lat = make_wall_input(0.56, 0.14, 24.0);
  recoverable_lat.bearing = 0.08;
  auto cmd_rec = maze_planner::reactiveVisualCommand(recoverable_lat, p, 0, 1, false);
  EXPECT_STREQ(cmd_rec.state, "APPROACH");
  EXPECT_GT(cmd_rec.v, 0.0);

  // 9) Relaxed 75%-coverage mode (matching >= 2/3 rule with safety buffer):
  //    - attempt-30 stuck pose (d=0.464, lat=-0.157, yaw=-17.8 deg) and oblique pre-ALIGN
  //      pose (d=0.65, lat=-0.24, yaw=-40 deg) both complete immediately without retrying;
  //    - far-off lateral pose (< 75% coverage) still does not false-stop, and when pinned
  //      at front_clearance <= 0.14m yields BLOCKED instead of freezing in APPROACH.
  auto relaxed_p = p;
  relaxed_p.max_parking_yaw_rad = 45.0 * M_PI / 180.0;
  relaxed_p.align_exit_yaw_rad = 35.0 * M_PI / 180.0;
  relaxed_p.finish_box_margin = 0.01;
  relaxed_p.min_finish_box_coverage = 0.75;
  relaxed_p.metric_stop_depth_min = 0.42;
  relaxed_p.metric_stop_depth_max = 0.66;

  auto att30_stuck = make_wall_input(0.464, -0.157, -17.8);
  att30_stuck.front_clearance = 0.123;
  EXPECT_TRUE(maze_planner::reactiveVisualCommand(att30_stuck, relaxed_p, 0, 1, false).complete);

  auto pre_align_oblique = make_wall_input(0.65, -0.24, -40.0);
  EXPECT_TRUE(
      maze_planner::reactiveVisualCommand(pre_align_oblique, relaxed_p, 0, 1, false).complete);

  auto too_far_off = make_wall_input(0.55, 0.38, 0.0);
  too_far_off.bearing = 0.05;
  EXPECT_FALSE(maze_planner::parkingStopReached(too_far_off, relaxed_p));

  auto pinned_far_off = make_wall_input(0.48, 0.38, 0.0);
  pinned_far_off.bearing = 0.05;
  pinned_far_off.front_clearance = 0.13;
  EXPECT_STREQ(
      maze_planner::reactiveVisualCommand(pinned_far_off, relaxed_p, 0, 1, false).state,
      "BLOCKED");

  // Strict mode (coverage=1.0) also exits dead zone when pinned at wall (attempt-28/30).
  auto strict_pinned = make_wall_input(0.47, -0.135, -14.7);
  strict_pinned.bearing = 0.05;
  strict_pinned.front_clearance = 0.13;
  EXPECT_STREQ(maze_planner::reactiveVisualCommand(strict_pinned, p, 0, 1, false).state, "BLOCKED");
}


TEST(PlanFailureEscape, RequiresContinuousPlanFailureAndNoProgress) {
  EXPECT_FALSE(maze_planner::planFailureEscapeDue(false, 5.0, 5.0, 0.35, true));
  EXPECT_FALSE(maze_planner::planFailureEscapeDue(true, 0.9, 5.0, 0.35, true));
  EXPECT_FALSE(maze_planner::planFailureEscapeDue(true, 5.0, 1.1, 0.35, true));
  EXPECT_FALSE(maze_planner::planFailureEscapeDue(true, 5.0, 5.0, 0.0, true));
  EXPECT_FALSE(maze_planner::planFailureEscapeDue(true, 5.0, 5.0, 0.35, false));
  EXPECT_TRUE(maze_planner::planFailureEscapeDue(true, 1.0, 1.2, 0.35, true));
}

TEST(PlanFailureEscape, EscalatesOnTimeoutAndStopsAfterMinimalCheckedMotion) {
  EXPECT_FALSE(maze_planner::planFailureEscapeFinished(0.2, 0.2, 0.5, true));
  EXPECT_FALSE(maze_planner::planFailureEscapeFinished(0.45, 0.12, 0.3, true));
  EXPECT_TRUE(maze_planner::planFailureEscapeFinished(0.55, 0.12, 0.0, false));
  EXPECT_TRUE(maze_planner::planFailureEscapeFinished(0.55, 0.0, 0.25, false));
  EXPECT_TRUE(maze_planner::planFailureEscapeFinished(0.55, 0.0, 0.0, true));
  EXPECT_TRUE(maze_planner::planFailureEscapeFinished(0.9, 0.0, 0.0, false));
}

TEST(PlanFailureEscape, PicksClearanceIncreasingReverseWhenFrontPinned) {
  auto input = escapeInput();
  input.obstacles = wall(0.385, -0.30, 0.30);
  const auto choice = maze_planner::selectPlanFailureEscape(input);
  ASSERT_TRUE(choice.moving);
  EXPECT_TRUE(choice.reverse);
  EXPECT_DOUBLE_EQ(choice.v, -0.15);
  EXPECT_DOUBLE_EQ(choice.w, 0.0);
  EXPECT_GT(choice.clearance, 0.036);
  EXPECT_STREQ(choice.kind, "REVERSE");
}

TEST(PlanFailureEscape, ReverseSpeedNeverExceedsTheHardFifteenCentimetreCap) {
  auto input = escapeInput();
  input.obstacles = wall(0.385, -0.30, 0.30);
  input.reverse_speed = 0.50;
  const auto choice = maze_planner::selectPlanFailureEscape(input);
  ASSERT_TRUE(choice.moving);
  EXPECT_DOUBLE_EQ(choice.v, -0.15);
}

TEST(PlanFailureEscape, PicksCheckedTurnAwayFromRearBlockedObstacle) {
  auto input = escapeInput();
  // Rear-left obstacle at 4.8 cm: reversing closes it, turning clockwise sweeps
  // it away and increases the minimum /scan clearance.
  input.obstacles = {{-0.20, 0.05}, {-0.20, 0.10}, {-0.20, 0.15}};
  const auto choice = maze_planner::selectPlanFailureEscape(input);
  ASSERT_TRUE(choice.moving);
  EXPECT_FALSE(choice.reverse);
  EXPECT_DOUBLE_EQ(choice.v, 0.0);
  EXPECT_LT(choice.w, 0.0);
  EXPECT_GT(choice.clearance, 0.048);
  EXPECT_STREQ(choice.kind, "TURN");
}

TEST(PlanFailureEscape, StaysStillWhenBoxedInOrNotChecked) {
  auto boxed = escapeInput();
  boxed.obstacles = wall(0.40, -0.30, 0.30);
  const auto rear = wall(-0.20, -0.30, 0.30);
  boxed.obstacles.insert(boxed.obstacles.end(), rear.begin(), rear.end());
  for (double x = -0.30; x <= 0.50; x += 0.02) {
    boxed.obstacles.push_back({x, 0.29});
    boxed.obstacles.push_back({x, -0.29});
  }
  const auto boxed_choice = maze_planner::selectPlanFailureEscape(boxed);
  EXPECT_FALSE(boxed_choice.moving);
  EXPECT_DOUBLE_EQ(boxed_choice.v, 0.0);
  EXPECT_DOUBLE_EQ(boxed_choice.w, 0.0);
  EXPECT_STREQ(boxed_choice.kind, "BLOCKED");

  // No live scan points: never move unchecked.
  const auto unchecked = maze_planner::selectPlanFailureEscape(escapeInput());
  EXPECT_FALSE(unchecked.moving);
  EXPECT_DOUBLE_EQ(unchecked.v, 0.0);
  EXPECT_DOUBLE_EQ(unchecked.w, 0.0);
}

TEST(PlanFailureEscape, RefusesToMoveWhileInsideTheThreeCentimetreSafetyPadding) {
  auto input = escapeInput();
  // 2.17 cm from the nose: already inside the 3 cm padding at t=0, so the
  // 24-vertex padded sweep rejects every candidate (serial_bridge would too).
  input.obstacles = wall(0.37, -0.30, 0.30);
  const auto choice = maze_planner::selectPlanFailureEscape(input);
  EXPECT_FALSE(choice.moving);
  EXPECT_DOUBLE_EQ(choice.v, 0.0);
  EXPECT_DOUBLE_EQ(choice.w, 0.0);
}

TEST(PlanFailureEscape, DefersApproachPreemptionInATightPassageButNotForever) {
  maze_planner::ApproachStagingInput input;
  EXPECT_FALSE(maze_planner::shouldDeferApproachForStaging(input));
  input.search_goal_active = true;
  input.search_plan_healthy = true;
  input.current_pose_roomy = false;
  EXPECT_TRUE(maze_planner::shouldDeferApproachForStaging(input));
  input.current_pose_roomy = true;
  EXPECT_FALSE(maze_planner::shouldDeferApproachForStaging(input));
  input.current_pose_roomy = false;
  input.search_plan_healthy = false;
  EXPECT_FALSE(maze_planner::shouldDeferApproachForStaging(input));
  input.search_plan_healthy = true;
  input.deferred_seconds = maze_planner::kApproachStagingMaxDeferSec + 0.01;
  EXPECT_FALSE(maze_planner::shouldDeferApproachForStaging(input));
  input.search_goal_active = false;
  input.deferred_seconds = 0.0;
  EXPECT_FALSE(maze_planner::shouldDeferApproachForStaging(input));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
