#include <maze_smooth_planner/smoother.h>
#include <maze_smooth_planner/forward_teb_helpers.h>
#include <nav_core/base_local_planner.h>
#include <teb_local_planner/teb_local_planner_ros.h>
#include <pluginlib/class_list_macros.h>
#include <boost/thread/locks.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace maze_smooth_planner {
namespace {
// Consecutive unusable TEB ticks before the checked escape engages (0.2 s at
// the production 10 Hz controller).  A single tick can be a transient.
constexpr int kEscapeTriggerTicks = 2;
// An escape reverse latches for at least this long (and no longer than the
// hold) so the body backs cleanly out of TEB's 0.05 m infeasible band instead
// of chattering forward/reverse.
constexpr double kEscapeReverseMinHold = 0.20;
constexpr double kEscapeReverseHold = 0.45;
constexpr double kStallLinear = 0.02;
constexpr double kStallAngular = 0.05;
// Cached global-plan lookahead.  The plan arrives in the global planner frame
// (map) and the local costmap runs in odom, so it is re-transformed whenever
// it ages or the robot leaves the last transform anchor.
constexpr double kPlanMaxDistance = 0.80;
constexpr double kPlanRefreshPeriod = 0.20;
constexpr double kPlanRefreshDistance = 0.25;
constexpr std::size_t kPlanTransformLimit = 80;
}  // namespace

class ForwardTebLocalPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name, tf2_ros::Buffer* tf,
                  costmap_2d::Costmap2DROS* map) override {
    if (map_) return;
    map_ = map;
    tf_ = tf;
    teb_.initialize("TebLocalPlannerROS", tf, map);
    ros::NodeHandle nh("~/" + name);
    nh.param("allow_controlled_reverse", allow_reverse_, false);
    nh.param("max_reverse_speed", max_reverse_speed_, .15);
    nh.param("max_continuous_reverse_dist", max_reverse_dist_, .40);
    nh.param("reverse_check_horizon", reverse_horizon_, .60);
    nh.param("reverse_collision_padding", reverse_padding_, .02);
    max_reverse_speed_ = std::max(0.0, std::min(.15, max_reverse_speed_));
    max_reverse_dist_ = std::max(0.0, std::min(.40, max_reverse_dist_));
    reverse_horizon_ = std::max(.60, std::min(2.0, reverse_horizon_));
    reverse_padding_ = std::max(.02, reverse_padding_);
    // An unobserved cell must stay unavailable for reverse, even in a
    // rolling map where the default is to initialize every cell as free.
    ros::NodeHandle local("~/" + map_->getName());
    bool tracks_unknown = false;
    local.param("track_unknown_space", tracks_unknown, false);
    if (allow_reverse_ && !tracks_unknown) {
      ROS_ERROR("Controlled reverse requires track_unknown_space in the local costmap");
      allow_reverse_ = false;
    }
    diagnostic_ = nh.advertise<std_msgs::String>("diagnostics", 1, true);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    // move_base hands the local planner the global plan in the global planner
    // frame (map); the local costmap and this controller run in odom.  Keep the
    // raw plan and its frame, and transform it lazily in planHeading().
    plan_ = plan;
    plan_frame_ = plan.empty() ? std::string() : plan.front().header.frame_id;
    const bool ok = teb_.setPlan(plan);
    have_plan_ = ok && plan.size() >= 2;
    local_plan_.clear();
    plan_stamp_ = ros::Time(0);
    return ok;
  }

  bool isGoalReached() override { return teb_.isGoalReached(); }

  bool computeVelocityCommands(geometry_msgs::Twist& command) override {
    command = geometry_msgs::Twist();
    if (!map_) return false;
    geometry_msgs::PoseStamped robot;
    const bool have_pose = map_->getRobotPose(robot);
    const Pose start{robot.pose.position.x, robot.pose.position.y, tf2::getYaw(robot.pose.orientation)};
    if (allow_reverse_ && have_pose && (!have_last_pose_ || robot.header.stamp > last_pose_stamp_)) {
      if (have_last_pose_) {
        const double ds = (start.x-last_pose_.x)*std::cos(last_pose_.yaw) +
                          (start.y-last_pose_.y)*std::sin(last_pose_.yaw);
        continuous_reverse_dist_ = std::max(0.0, continuous_reverse_dist_ - ds);
      }
      last_pose_ = start;
      last_pose_stamp_ = robot.header.stamp;
      have_last_pose_ = true;
    }

    geometry_msgs::Twist proposed;
    const bool teb_ok = teb_.computeVelocityCommands(proposed) &&
                        std::isfinite(proposed.linear.x) && std::isfinite(proposed.angular.z);
    const bool goal = teb_.isGoalReached();

    // The costmap snapshot is only needed by the escape and by the clearance
    // limiter, so it is copied lazily inside the control tick.
    costmap_2d::Costmap2D snapshot;
    bool have_snapshot = false;
    std::vector<geometry_msgs::Point> body;
    const auto snapshot_ready = [&]() {
      if (have_snapshot) return true;
      if (!map_->isCurrent() || !have_pose) return false;
      {
        boost::unique_lock<costmap_2d::Costmap2D::mutex_t> guard(*map_->getCostmap()->getMutex());
        snapshot = *map_->getCostmap();
      }
      body = map_->getUnpaddedRobotFootprint();
      if (body.size() < 3) return false;
      have_snapshot = true;
      return true;
    };

    // 1. TEB forward / in-place rotation: optionally trimmed to the local
    //    clearance so a 1.35 m/s command cannot overshoot a 0.65 m gate.
    if (teb_ok && proposed.linear.x >= 0.0) {
      consec_unusable_ = 0;
      reverse_escape_active_ = false;
      command = proposed;
      std::ostringstream extra;
      bool limited = false;
      if (proposed.linear.x > kLimiterMinSpeed && snapshot_ready()) {
        const SpeedLimit limit = narrowClearanceSpeedLimit(
            start, proposed.linear.x, proposed.angular.z, snapshot, body);
        limited = limit.scale < 1.0;
        if (limited) {
          // Scale v and w together so the checked curvature is preserved.
          command.linear.x = proposed.linear.x * limit.scale;
          command.angular.z = proposed.angular.z * limit.scale;
        }
        extra << ",\"scale\":" << limit.scale << ",\"limit\":\"" << limit.reason << "\""
              << ",\"left\":" << limit.probe.left << ",\"right\":" << limit.probe.right
              << ",\"min_edge\":" << limit.probe.min_edge;
      }
      report(limited ? "forward_narrow_gate" : "forward", proposed, extra.str());
      return true;
    }

    // 2. TEB reverse, unchanged: it stays inside the 0.15 m/s and 0.40 m caps
    //    and is only published when the complete swept footprint is verified.
    bool teb_unusable = !teb_ok;
    const char* why = "teb_failed";
    if (teb_ok) {
      if (!snapshot_ready()) return false;
      const Pose finish{start.x, start.y, start.yaw + proposed.angular.z * 0.60};
      const double remaining = max_reverse_dist_ - continuous_reverse_dist_;
      const double reverse_speed = std::min({-proposed.linear.x, max_reverse_speed_,
                                            remaining / reverse_horizon_});
      if (allow_reverse_ && reverse_speed > 1e-3) {
        const double v = -reverse_speed, w = proposed.angular.z * v / proposed.linear.x;
        const auto arc = arcPath(start, v, w, reverse_horizon_, .05);
        if (pathFreeOrPaddingEscape(arc, snapshot, body, reverse_padding_)) {
          command.linear.x = v;
          command.angular.z = w;
          consec_unusable_ = 0;
          report(poseFree(start, snapshot, body, reverse_padding_) ?
              "controlled_reverse" : "controlled_reverse_escape", proposed);
          return true;
        }
      }
      // Never preserve the angular part of a rejected reverse arc unchecked.
      // This is a different maneuver, tested with the complete physical body.
      if (std::abs(proposed.angular.z) > 1e-3 &&
          pathFreeOrPaddingEscape({start, finish}, snapshot, body, 0.02)) {
        command.angular.z = proposed.angular.z;
        consec_unusable_ = 0;
        report(poseFree(start, snapshot, body, 0.02) ?
            "checked_turn_in_place" : "checked_turn_escape", proposed);
        return true;
      }
      teb_unusable = true;
      why = "reverse_rejected";
    }

    // 3. TEB stalled: a near-zero command away from the goal is not progress.
    if (!teb_unusable && !goal && std::abs(proposed.linear.x) < kStallLinear &&
        std::abs(proposed.angular.z) < kStallAngular) {
      teb_unusable = true;
      why = "teb_stalled";
    }
    if (!teb_unusable || goal) return false;

    if (!have_plan_ || !snapshot_ready()) {
      report("teb_unusable_no_escape", proposed);
      return false;
    }
    consec_unusable_ = std::min(consec_unusable_ + 1, 1000);
    // Engage after kEscapeTriggerTicks unusable ticks, or at once when TEB
    // fails while the body already sits inside its 0.05 m infeasible band.
    const bool inside_band = !poseFree(start, snapshot, body, kTebInfeasibleBand);
    if (consec_unusable_ < kEscapeTriggerTicks && !(!teb_ok && inside_band)) {
      report(why, proposed);
      return false;
    }

    // Latch: keep reversing until the 0.05 m band is clear (after a minimum
    // hold) or the hold expires, so forward/reverse cannot chatter.
    if (reverse_escape_active_) {
      const ros::Time now = ros::Time::now();
      const bool held = (now - reverse_escape_start_).toSec() >= kEscapeReverseMinHold;
      if ((held && poseFree(start, snapshot, body, kTebInfeasibleBand)) ||
          now >= reverse_escape_until_) {
        reverse_escape_active_ = false;
      }
    }

    EscapeParams params;
    params.padding = reverse_padding_;
    params.max_reverse_speed = max_reverse_speed_;
    params.reverse_remaining = max_reverse_dist_ - continuous_reverse_dist_;
    params.reverse_horizon = reverse_horizon_;
    params.allow_reverse = allow_reverse_;
    params.reverse_only = reverse_escape_active_;
    double heading = 0.0;
    params.have_plan = planHeading(start, &heading);
    params.plan_heading = heading;
    const EscapeCommand escape = selectEscapeCommand(start, snapshot, body, params);
    std::ostringstream extra;
    extra << ",\"clearance\":" << escape.clearance
          << ",\"have_plan\":" << (params.have_plan ? "true" : "false")
          << ",\"reverse_left\":" << params.reverse_remaining;
    if (!escape.valid) {
      report("teb_fail_all_blocked", proposed, extra.str());
      return false;
    }
    command.linear.x = escape.v;
    command.angular.z = escape.w;
    if (escape.v < 0.0) {
      if (!reverse_escape_active_) reverse_escape_start_ = ros::Time::now();
      reverse_escape_active_ = true;
      reverse_escape_until_ = reverse_escape_start_ + ros::Duration(kEscapeReverseHold);
      extra << ",\"hold\":true";
    }
    extra << ",\"cmd_v\":" << escape.v << ",\"cmd_w\":" << escape.w;
    report(escape.mode, proposed, extra.str());
    return true;
  }

 private:
  // Local-frame plan lookahead direction.  The plan arrives in the global
  // planner frame (map) while the local costmap runs in odom, so it is
  // re-transformed whenever it is stale; a failed transform simply disables the
  // plan-aware parts of the escape (the clearance logic still applies).
  bool planHeading(const Pose& start, double* heading) {
    if (!have_plan_ || !tf_ || !map_) return false;
    const std::string frame = map_->getGlobalFrameID();
    const ros::Time now = ros::Time::now();
    const bool stale = plan_stamp_.isZero() ||
        (now - plan_stamp_).toSec() > kPlanRefreshPeriod ||
        std::hypot(start.x - plan_origin_.x, start.y - plan_origin_.y) > kPlanRefreshDistance;
    if (stale) {
      local_plan_.clear();
      plan_stamp_ = now;
      plan_origin_ = start;
      if (plan_frame_.empty() || plan_frame_ == frame) {
        // An empty frame is treated as the local frame; every frame id the
        // planner is given in this stack is explicit.
        local_plan_.reserve(plan_.size());
        for (const auto& p : plan_) local_plan_.push_back(toPose(p));
      } else {
        const std::size_t stride = std::max<std::size_t>(1, plan_.size() / kPlanTransformLimit);
        for (std::size_t i = 0; i < plan_.size(); i += stride) {
          geometry_msgs::PoseStamped out;
          try {
            // A zero timeout keeps a missing transform from stalling the 10 Hz
            // control loop; the next tick simply retries.
            tf_->transform(plan_[i], out, frame, ros::Duration(0.0));
          } catch (const tf2::TransformException&) {
            local_plan_.clear();
            plan_stamp_ = ros::Time(0);  // retry on the next tick
            break;
          }
          local_plan_.push_back(toPose(out));
        }
      }
    }
    return planLookaheadHeading(local_plan_, start, kPlanLookahead, kPlanMaxDistance, heading);
  }

  static Pose toPose(const geometry_msgs::PoseStamped& p) {
    const auto& q = p.pose.orientation;
    return {p.pose.position.x, p.pose.position.y,
            std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
  }

  void report(const char* mode, const geometry_msgs::Twist& input,
              const std::string& extra = std::string()) {
    std::ostringstream json;
    json << "{\"mode\":\"" << mode << "\",\"teb_v\":" << input.linear.x
         << ",\"teb_w\":" << input.angular.z << extra << "}";
    std_msgs::String msg; msg.data = json.str(); diagnostic_.publish(msg);
  }

  teb_local_planner::TebLocalPlannerROS teb_;
  costmap_2d::Costmap2DROS* map_ = nullptr;
  tf2_ros::Buffer* tf_ = nullptr;
  bool allow_reverse_{false}, have_last_pose_{false};
  double max_reverse_speed_{.15}, max_reverse_dist_{.40}, reverse_horizon_{.60}, reverse_padding_{.02};
  double continuous_reverse_dist_{0.0};
  Pose last_pose_{0, 0, 0};
  ros::Time last_pose_stamp_;
  std::vector<geometry_msgs::PoseStamped> plan_;
  std::string plan_frame_;
  bool have_plan_{false};
  std::vector<Pose> local_plan_;
  ros::Time plan_stamp_;
  Pose plan_origin_{0, 0, 0};
  int consec_unusable_{0};
  bool reverse_escape_active_{false};
  ros::Time reverse_escape_start_;
  ros::Time reverse_escape_until_;
  ros::Publisher diagnostic_;
};
}
PLUGINLIB_EXPORT_CLASS(maze_smooth_planner::ForwardTebLocalPlanner, nav_core::BaseLocalPlanner)
