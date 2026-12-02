#pragma once
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/Point.h>
#include <vector>

namespace maze_smooth_planner {
struct Pose { double x, y, yaw; };
struct Config {
  double sample_spacing = 0.025;
  double shortcut_deviation = 0.06;
  double shortcut_length = 0.80;
  double preferred_radius = 0.35;
  double smoothing_clearance = 0.05;
  double collision_padding = 0.02;
  double max_compute_ms = 80.0;
  double max_lateral_adjustment = 0.15;
  double goal_tangent_length = 0.30;
  double replan_compute_ms = 250.0;
  bool allow_reverse = false;
  double max_reverse_distance = 0.40;
  double reverse_cost_multiplier = 4.0;
  bool allow_start_padding_escape = true;
};
struct Statistics { int rounded_corners = 0; int repair_steps = 0; bool fallback = false; double elapsed_ms = 0; Pose failed_pose{0,0,0}; };
// Unknown cells and map boundaries are blocked. Checks polygon interiors,
// not just footprint edges. Rotational sweep uses angular subdivisions.
bool poseFree(const Pose&, const costmap_2d::Costmap2D&,
              const std::vector<geometry_msgs::Point>&, double padding);
int collisionCells(const Pose&, const costmap_2d::Costmap2D&,
                   const std::vector<geometry_msgs::Point>&, double padding, bool count_all = true);
bool pathFree(const std::vector<Pose>&, const costmap_2d::Costmap2D&,
              const std::vector<geometry_msgs::Point>&, double padding, Pose* failed_pose=nullptr);
bool pathFreeOrPaddingEscape(const std::vector<Pose>&, const costmap_2d::Costmap2D&,
                             const std::vector<geometry_msgs::Point>&, double padding);
bool footprintReplan(const Pose& start, const Pose& goal,
                     const costmap_2d::Costmap2D&,
                     const std::vector<geometry_msgs::Point>&, const Config&,
                     std::vector<Pose>&);
// Rebuild the still-collision-free remainder of the previous global plan that
// starts at the current pose. Returns false (and an empty suffix) unless the
// previous plan is relevant, close to the robot, and passes the hard padded
// footprint sweep. A new dynamic obstacle therefore invalidates it instantly.
bool previousPlanSuffix(const Pose& start, const Pose& goal,
                        const std::vector<Pose>& previous_plan,
                        const Pose& previous_goal,
                        const costmap_2d::Costmap2D&,
                        const std::vector<geometry_msgs::Point>&, const Config&,
                        std::vector<Pose>& suffix_out);
// Hysteresis for the global homotopy branch. Keeps the previous branch while
// it is still collision-free unless the fresh candidate is a clearly different,
// at-least-25%-shorter detour. Same-branch refinements always use the fresh plan.
bool preferPreviousHomotopy(const Pose& start, const Pose& goal,
                            const std::vector<Pose>& previous_plan,
                            const Pose& previous_goal,
                            const std::vector<Pose>& candidate_plan,
                            const costmap_2d::Costmap2D&,
                            const std::vector<geometry_msgs::Point>&, const Config&,
                            std::vector<Pose>& retained_out);
bool smooth(const std::vector<Pose>&, const costmap_2d::Costmap2D&,
            const std::vector<geometry_msgs::Point>&, const Config&,
            std::vector<Pose>&, Statistics&);
}
