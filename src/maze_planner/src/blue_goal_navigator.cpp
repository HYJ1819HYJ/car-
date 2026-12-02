#include <ros/ros.h>

#include <actionlib/client/simple_action_client.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <stm32_bridge/BlueTargetObservation.h>
#include <stm32_bridge/BlackLineObservation.h>

#include <maze_planner/wall_parking.h>
#include <maze_planner/visual_tracking.h>
#include <maze_planner/search_waypoint_order.h>
#include <maze_planner/corridor_explorer.h>
#include <maze_planner/gimbal_history.h>
#include <maze_planner/finish_target_verification.h>
#include <maze_planner/navigation_grid.h>
#include <maze_planner/plan_failure_escape.h>
#include <XmlRpcException.h>
#include <XmlRpcValue.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace {

double yawDifference(double from, double to) {
  return std::atan2(std::sin(to - from), std::cos(to - from));
}

double clampValue(double value, double low, double high) {
  return std::max(low, std::min(high, value));
}

double yawFromQuaternion(const geometry_msgs::Quaternion& quaternion) {
  tf2::Quaternion q(quaternion.x, quaternion.y, quaternion.z, quaternion.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;
}

geometry_msgs::Quaternion quaternionFromYaw(double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  geometry_msgs::Quaternion result;
  result.x = q.x();
  result.y = q.y();
  result.z = q.z();
  result.w = q.w();
  return result;
}

}  // namespace

class BlueGoalNavigator {
 public:
  using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;

  BlueGoalNavigator()
      : nh_(), pnh_("~"), move_base_("move_base", true),
        tf_listener_(tf_buffer_) {
    pnh_.param<bool>("auto_start", auto_start_, false);
    pnh_.param<double>("start_delay", start_delay_, 5.0);
    pnh_.param<bool>("search_enabled", search_enabled_, true);
    pnh_.param<bool>("acquire_target_in_navigation", acquire_target_in_navigation_, true);
    pnh_.param<bool>("hold_at_course_end", hold_at_course_end_, false);
    pnh_.param<bool>("competition_mode", competition_mode_, false);
    pnh_.param<double>("origin_start_x", origin_start_.x,
                       std::numeric_limits<double>::quiet_NaN());
    pnh_.param<double>("origin_start_y", origin_start_.y,
                       std::numeric_limits<double>::quiet_NaN());
    pnh_.param<double>("waypoint_pass_radius", waypoint_pass_radius_, 0.0);
    pnh_.param<bool>("require_localization", require_localization_, true);
    pnh_.param<bool>("require_gimbal", require_gimbal_, false);
    pnh_.param<bool>("require_camera_info", require_camera_info_, false);
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
    pnh_.param<double>("camera_z", camera_z_, 0.42);
    pnh_.param<double>("min_target_z", min_target_z_, 0.02);
    pnh_.param<double>("max_target_z", max_target_z_, 0.72);
    pnh_.param<double>("gimbal_max_skew", gimbal_max_skew_, 0.55);
    pnh_.param<double>("planner_collision_padding", planner_collision_padding_, 0.025);
    planner_collision_padding_ = std::max(0.0, planner_collision_padding_);
    pnh_.param<double>("camera_x", camera_x_, 0.145);
    pnh_.param<double>("camera_y", camera_y_, 0.0);
    pnh_.param<double>("paper_height", paper_height_, 0.297);
    pnh_.param<double>("fallback_hfov_deg", fallback_hfov_deg_, 70.0);
    pnh_.param<double>("camera_pitch_offset", camera_pitch_offset_, 0.0);
    pnh_.param<double>("min_pixel_height", min_pixel_height_, 18.0);
    pnh_.param<double>("min_target_range", min_target_range_, 0.45);
    pnh_.param<double>("max_target_range", max_target_range_, 8.0);
    pnh_.param<int>("target_sample_count", target_sample_count_, 10);
    pnh_.param<double>("target_sample_max_age", target_sample_max_age_, 1.5);
    pnh_.param<double>("target_max_stddev", target_max_stddev_, 0.30);
    pnh_.param<double>("target_lost_timeout", target_lost_timeout_, 1.5);
    pnh_.param<double>("approach_standoff", approach_standoff_, 0.65);
    pnh_.param<double>("approach_clearance", approach_clearance_, 0.46);
    pnh_.param<double>("goal_update_distance", goal_update_distance_, 0.25);
    pnh_.param<double>("goal_update_period", goal_update_period_, 2.0);
    double entrance_max_oblique_deg = 0.0;
    pnh_.param<double>("entrance_max_oblique_deg", entrance_max_oblique_deg, 0.0);
    entrance_max_oblique_rad_ =
        clampValue(entrance_max_oblique_deg, 0.0, 90.0) * M_PI / 180.0;
    pnh_.param<double>("map_target_margin", map_target_margin_, 0.50);
    map_target_margin_ = std::max(0.0, map_target_margin_);
    pnh_.param<double>("search_spacing", search_spacing_, 1.5);
    pnh_.param<double>("search_clearance", search_clearance_, 0.50);
    pnh_.param<double>("search_goal_timeout", search_goal_timeout_, 30.0);
    pnh_.param<int>("max_search_waypoints", max_search_waypoints_, 250);
    pnh_.param<bool>("prefer_forward_search", prefer_forward_search_, false);
    pnh_.param<bool>("line_guidance_enabled", line_guidance_enabled_, true);
    pnh_.param<double>("waypoint_observation_time", waypoint_observation_time_, 3.0);
    pnh_.param<double>("line_scan_hold_time", line_scan_hold_time_, 10.0);
    pnh_.param<double>("line_retrigger_cooldown", line_retrigger_cooldown_, 12.0);
    pnh_.param<double>("black_line_timeout", black_line_timeout_, 0.6);
    pnh_.param<bool>("wall_parking_enabled", wall_parking_enabled_, false);
    pnh_.param<double>("wall_parking_standoff", wall_parking_standoff_, 0.56);
    pnh_.param<double>("wall_parking_xy_tolerance", wall_parking_xy_tolerance_, 0.04);
    pnh_.param<double>("wall_parking_yaw_tolerance", wall_parking_yaw_tolerance_, 0.08);
    pnh_.param<bool>("visual_tracking_parking_enabled", visual_tracking_parking_enabled_, false);
    pnh_.param<double>("visual_stop_area_ratio", visual_stop_area_ratio_, 0.16);
    pnh_.param<double>("visual_facing_tolerance_deg", visual_facing_tolerance_deg_, 5.0);
    pnh_.param<double>("visual_approach_standoff", visual_approach_standoff_, 0.48);
    pnh_.param<double>("visual_approach_step", visual_approach_step_, 0.05);
    pnh_.param<double>("visual_goal_xy_tolerance", visual_goal_xy_tolerance_, 0.04);
    pnh_.param<double>("visual_goal_yaw_tolerance", visual_goal_yaw_tolerance_, 0.08);
    pnh_.param<double>("visual_goal_update_period", visual_goal_update_period_, 1.0);
    pnh_.param<double>("max_localization_position_stddev",
                        max_localization_position_stddev_, 0.50);
    pnh_.param<double>("max_localization_yaw_stddev",
                        max_localization_yaw_stddev_, 0.50);

    target_sample_count_ = std::max(3, target_sample_count_);
    max_search_waypoints_ = std::max(1, max_search_waypoints_);
    paper_height_ = std::max(0.05, paper_height_);
    approach_standoff_ = std::max(0.20, approach_standoff_);
    search_spacing_ = std::max(0.30, search_spacing_);
    waypoint_observation_time_ = std::max(0.5, waypoint_observation_time_);
    line_scan_hold_time_ = std::max(1.0, line_scan_hold_time_);
    line_retrigger_cooldown_ = std::max(1.0, line_retrigger_cooldown_);
    black_line_timeout_ = std::max(0.1, black_line_timeout_);
    visual_stop_area_ratio_ = clampValue(visual_stop_area_ratio_, 0.0, 1.0);
    visual_facing_tolerance_deg_ = clampValue(visual_facing_tolerance_deg_, 0.0, 180.0);
    visual_approach_standoff_ = std::max(0.0, visual_approach_standoff_);
    visual_approach_step_ = std::max(0.01, visual_approach_step_);
    visual_goal_xy_tolerance_ = std::max(0.001, visual_goal_xy_tolerance_);
    visual_goal_yaw_tolerance_ = std::max(0.001, visual_goal_yaw_tolerance_);
    current_visual_standoff_ = visual_approach_standoff_;
    visual_goal_update_period_ = std::max(0.1, visual_goal_update_period_);
    if (wall_parking_enabled_ || visual_tracking_parking_enabled_)
      min_target_range_ = std::min(min_target_range_, 0.25);

    observation_sub_ = nh_.subscribe("/blue_target/observation", 10,
                                     &BlueGoalNavigator::observationCb, this);
    if (!competition_mode_) {
      black_line_sub_ = nh_.subscribe("/black_line/observation", 10,
                                      &BlueGoalNavigator::blackLineCb, this);
    }
    scan_sub_ = nh_.subscribe("/scan", 1, &BlueGoalNavigator::scanCb, this);
    camera_info_sub_ = nh_.subscribe("/usb_cam/camera_info", 2,
                                     &BlueGoalNavigator::cameraInfoCb, this);
    map_sub_ = nh_.subscribe("/map", 1, &BlueGoalNavigator::mapCb, this);
    if (competition_mode_) {
      costmap_sub_ = nh_.subscribe("/move_base/global_costmap/costmap", 1,
                                  &BlueGoalNavigator::costmapCb, this);
      planner_diagnostics_sub_ = nh_.subscribe("/move_base/SmoothGlobalPlanner/diagnostics", 1,
          &BlueGoalNavigator::plannerDiagnosticsCb, this);
      validated_observation_pub_ =
          nh_.advertise<stm32_bridge::BlueTargetObservation>("/blue_target/validated_observation", 2);
      observe_cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/handoff/cmd_vel_nav", 1);
      terminal_sub_ = nh_.subscribe("/handoff/visual_enable", 1,
                                    &BlueGoalNavigator::terminalCb, this);
    }
    amcl_sub_ = nh_.subscribe("/amcl_pose", 2, &BlueGoalNavigator::amclCb, this);
    joint_sub_ = nh_.subscribe("/gimbal/joint_states", 5,
                               &BlueGoalNavigator::jointCb, this);
    gimbal_connected_sub_ = nh_.subscribe("/gimbal/connected", 2,
                                          &BlueGoalNavigator::gimbalConnectedCb, this);
    gimbal_ready_sub_ = nh_.subscribe("/gimbal/servo_ready", 2,
                                      &BlueGoalNavigator::gimbalReadyCb, this);
    gimbal_locked_sub_ = nh_.subscribe("/gimbal/target_locked", 2,
                                       &BlueGoalNavigator::gimbalLockedCb, this);
    enable_sub_ = nh_.subscribe("/blue_autonomy/enable", 2,
                                &BlueGoalNavigator::enableCb, this);
    if (!competition_mode_) {
      tolerance_client_ = nh_.serviceClient<dynamic_reconfigure::Reconfigure>(
          "/move_base/TebLocalPlannerROS/set_parameters");
    }
    loadFootprint();
    if (!competition_mode_) loadCourseWaypoints();

    state_pub_ = nh_.advertise<std_msgs::String>("/blue_autonomy/state", 1, true);
    target_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(
        "/blue_target/map_pose", 10);
    approach_goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(
        "/blue_target/approach_goal", 10, true);
    goal_reached_pub_ = nh_.advertise<std_msgs::Bool>("/goal_reached", 1, true);

    node_start_time_ = ros::Time::now();
    enabled_ = auto_start_;
    mission_enable_time_ = node_start_time_;
    publishGoalReached(false);
    setState(enabled_ ? State::WAIT_SYSTEM : State::IDLE,
             enabled_ ? "waiting for navigation, localization and camera" :
                        "disabled; publish true on /blue_autonomy/enable");
    timer_ = nh_.createTimer(ros::Duration(competition_mode_ ? .04 : .10), &BlueGoalNavigator::timerCb, this);
  }

 private:
  enum class State {
    IDLE, WAIT_SYSTEM, SEARCH, OBSERVE, LINE_SCAN, ACQUIRE, APPROACH, COMPLETE, FAILED
  };
  enum class GoalKind { NONE, SEARCH, APPROACH };

  struct TargetEstimate {
    double x{0.0};
    double y{0.0};
    double range{0.0};
    double contour_ratio{0.0};
    ros::Time stamp;
    maze_planner::Point2 outward;
    bool wall_valid{false};
  };

  struct Point2D {
    double x{0.0};
    double y{0.0};
  };

  void loadCourseWaypoints() {
    XmlRpc::XmlRpcValue values;
    if (!pnh_.getParam("course_waypoints", values)) return;
    if (values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
      ROS_ERROR("course_waypoints must be an array of [x, y] points");
      return;
    }
    for (int i = 0; i < values.size(); ++i) {
      if (values[i].getType() != XmlRpc::XmlRpcValue::TypeArray ||
          values[i].size() != 2) {
        ROS_ERROR("Invalid course waypoint at index %d", i);
        course_waypoints_.clear();
        return;
      }
      double coordinates[2];
      for (int j = 0; j < 2; ++j) {
        const auto type = values[i][j].getType();
        if (type == XmlRpc::XmlRpcValue::TypeInt)
          coordinates[j] = static_cast<int>(values[i][j]);
        else if (type == XmlRpc::XmlRpcValue::TypeDouble)
          coordinates[j] = static_cast<double>(values[i][j]);
        else {
          ROS_ERROR("Invalid course waypoint coordinate at index %d", i);
          course_waypoints_.clear();
          return;
        }
        if (!std::isfinite(coordinates[j])) {
          ROS_ERROR("Non-finite course waypoint at index %d", i);
          course_waypoints_.clear();
          return;
        }
      }
      course_waypoints_.push_back(Point2D{coordinates[0], coordinates[1]});
    }
    ROS_INFO("Loaded %zu mapped-course waypoints", course_waypoints_.size());
  }

  void loadFootprint() {
    XmlRpc::XmlRpcValue value;
    if (nh_.getParam("/robot_geometry/footprint", value) &&
        value.getType() == XmlRpc::XmlRpcValue::TypeArray) {
      for (int i = 0; i < value.size(); ++i) {
        if (value[i].getType() != XmlRpc::XmlRpcValue::TypeArray ||
            value[i].size() != 2) continue;
        try {
          const double x = value[i][0].getType() == XmlRpc::XmlRpcValue::TypeInt
              ? static_cast<int>(value[i][0]) : static_cast<double>(value[i][0]);
          const double y = value[i][1].getType() == XmlRpc::XmlRpcValue::TypeInt
              ? static_cast<int>(value[i][1]) : static_cast<double>(value[i][1]);
          footprint_.emplace_back(x, y);
        } catch (const XmlRpc::XmlRpcException&) {
          footprint_.clear();
          break;
        }
      }
    }
    if (footprint_.size() < 3) {
      ROS_WARN("STL footprint unavailable; using configured rectangular extent for finish check");
      footprint_ = {maze_planner::Point2(0.3483, 0.245),
                    maze_planner::Point2(0.3483, -0.245),
                    maze_planner::Point2(-0.1517, -0.245),
                    maze_planner::Point2(-0.1517, 0.245)};
    }
    buildEscapeFootprint();
  }

  // The independent escape checker uses the exact same 24-vertex outline and
  // 3 cm padding as stm32_bridge::trajectoryIntersects. Keep it in base frame.
  void buildEscapeFootprint() {
    escape_footprint_ = stm32_bridge::SafetyFootprint();
    escape_footprint_.vertices.clear();
    for (const auto& vertex : footprint_)
      escape_footprint_.vertices.push_back({vertex.x, vertex.y});
    if (escape_footprint_.vertices.size() >= 3) {
      if (stm32_bridge::normalizeConvexFootprint(&escape_footprint_.vertices))
        escape_footprint_.polygon_bounds_valid = true;
      else
        escape_footprint_.vertices.clear();
    }
    double front = 0.3483, rear = -0.1517, half_width = 0.245;
    if (!escape_footprint_.vertices.empty()) {
      front = rear = escape_footprint_.vertices.front().x;
      half_width = std::fabs(escape_footprint_.vertices.front().y);
      for (const auto& vertex : escape_footprint_.vertices) {
        front = std::max(front, vertex.x);
        rear = std::min(rear, vertex.x);
        half_width = std::max(half_width, std::fabs(vertex.y));
      }
    }
    escape_footprint_.front = front;
    escape_footprint_.rear = rear;
    escape_footprint_.half_width = half_width;
    escape_footprint_.padding = 0.0;
  }

  void scanCb(const sensor_msgs::LaserScan::ConstPtr& msg) {
    latest_scan_ = *msg;
    last_scan_time_ = ros::Time::now();
    have_scan_ = true;
  }

  bool setParkingTolerance(bool parking) {
    if ((!wall_parking_enabled_ && !visual_tracking_parking_enabled_) ||
        parking == parking_tolerance_active_) return true;
    const std::string prefix = "/move_base/TebLocalPlannerROS/";
    if (parking) {
      nh_.param<double>(prefix + "xy_goal_tolerance", previous_xy_tolerance_, 0.12);
      nh_.param<double>(prefix + "yaw_goal_tolerance", previous_yaw_tolerance_, 0.12);
    }
    dynamic_reconfigure::Reconfigure request;
    dynamic_reconfigure::DoubleParameter xy;
    xy.name = "xy_goal_tolerance";
    xy.value = parking ? (visual_tracking_parking_enabled_ ? visual_goal_xy_tolerance_
                                                          : wall_parking_xy_tolerance_)
                       : previous_xy_tolerance_;
    dynamic_reconfigure::DoubleParameter yaw;
    yaw.name = "yaw_goal_tolerance";
    yaw.value = parking ? (visual_tracking_parking_enabled_ ? visual_goal_yaw_tolerance_
                                                           : wall_parking_yaw_tolerance_)
                        : previous_yaw_tolerance_;
    request.request.config.doubles.push_back(xy);
    request.request.config.doubles.push_back(yaw);
    if (!tolerance_client_.call(request)) {
      ROS_WARN_THROTTLE(5.0, "Unable to update TEB goal tolerance for wall parking");
      return false;
    }
    parking_tolerance_active_ = parking;
    ROS_INFO("TEB goal tolerances set to xy=%.3f yaw=%.3f", xy.value, yaw.value);
    return true;
  }

  bool targetBearingInBase(double* bearing) {
    if (!bearing || !have_target_observation_ || !target_visible_ ||
        (ros::Time::now() - last_target_seen_time_).toSec() > 0.5 ||
        (require_gimbal_ && (ros::Time::now() - last_joint_time_).toSec() > 1.5))
      return false;

    const stm32_bridge::BlueTargetObservation& observation = latest_observation_;
    if (!observation.image_width || !observation.image_height) return false;
    double fx = 0.0, fy = 0.0;
    double cx = 0.5 * observation.image_width;
    double cy = 0.5 * observation.image_height;
    if (have_camera_info_ && camera_info_.width > 0 && camera_info_.height > 0) {
      const double sx = static_cast<double>(observation.image_width) / camera_info_.width;
      const double sy = static_cast<double>(observation.image_height) / camera_info_.height;
      fx = camera_info_.K[0] * sx;
      fy = camera_info_.K[4] * sy;
      cx = camera_info_.K[2] * sx;
      cy = camera_info_.K[5] * sy;
    } else {
      const double hfov = clampValue(fallback_hfov_deg_, 20.0, 150.0) * M_PI / 180.0;
      fx = observation.image_width / (2.0 * std::tan(0.5 * hfov));
      fy = fx;
    }
    if (fx <= 1.0 || fy <= 1.0) return false;
    const bool fresh_gimbal = (ros::Time::now() - last_joint_time_).toSec() <= 1.5;
    const double pan = fresh_gimbal ? pan_angle_ : 0.0;
    const double tilt = fresh_gimbal ? tilt_angle_ : 0.0;
    const double optical_tilt = tilt + camera_pitch_offset_;
    return maze_planner::visualBearing(pan, optical_tilt, observation.center_x,
                                      observation.center_y, cx, cy, fx, fy, bearing);
  }

  bool visualParkingReached() {
    double bearing = 0.0;
    return targetBearingInBase(&bearing) &&
           maze_planner::visualStopReached(target_visible_, latest_observation_.contour_ratio,
                                            bearing, visual_stop_area_ratio_,
                                            visual_facing_tolerance_deg_ * M_PI / 180.0);
  }

  bool targetWallInMap(maze_planner::WallObservation* result) {
    double bearing = 0.0;
    if (!result || !have_scan_ || (ros::Time::now() - last_scan_time_).toSec() > 0.5 ||
        !targetBearingInBase(&bearing)) return false;

    geometry_msgs::TransformStamped laser_to_base;
    try {
      laser_to_base = tf_buffer_.lookupTransform(base_frame_, latest_scan_.header.frame_id,
                                                 ros::Time(0), ros::Duration(0.05));
    } catch (const std::exception& error) {
      ROS_WARN_THROTTLE(3.0, "Wall fitting cannot transform laser scan: %s", error.what());
      return false;
    }
    const double laser_yaw = yawFromQuaternion(laser_to_base.transform.rotation);
    const double lx = laser_to_base.transform.translation.x;
    const double ly = laser_to_base.transform.translation.y;
    std::vector<maze_planner::Point2> scan;
    scan.reserve(latest_scan_.ranges.size());
    for (std::size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
      const double range = latest_scan_.ranges[i];
      if (!std::isfinite(range) || range <= latest_scan_.range_min ||
          range >= latest_scan_.range_max || range > 4.0) continue;
      const double angle = laser_yaw + latest_scan_.angle_min + i * latest_scan_.angle_increment;
      scan.emplace_back(lx + range * std::cos(angle), ly + range * std::sin(angle));
    }
    maze_planner::WallObservation wall;
    if (!maze_planner::fitTargetWall(scan, maze_planner::Point2(camera_x_, camera_y_),
                                    bearing, &wall)) return false;
    double x = 0.0, y = 0.0, robot_yaw = 0.0;
    if (!robotPose(&x, &y, &robot_yaw)) return false;
    result->marker = maze_planner::Point2(x, y) + maze_planner::rotate(wall.marker, robot_yaw);
    result->outward = maze_planner::rotate(wall.outward, robot_yaw);
    result->inliers = wall.inliers;
    result->span = wall.span;
    return true;
  }

  const char* stateName(State state) const {
    switch (state) {
      case State::IDLE: return "IDLE";
      case State::WAIT_SYSTEM: return "WAIT_SYSTEM";
      case State::SEARCH: return "SEARCH";
      case State::OBSERVE: return "OBSERVE";
      case State::LINE_SCAN: return "LINE_SCAN";
      case State::ACQUIRE: return "ACQUIRE";
      case State::APPROACH: return "APPROACH";
      case State::COMPLETE: return "COMPLETE";
      case State::FAILED: return "FAILED";
    }
    return "UNKNOWN";
  }

  void setState(State state, const std::string& reason) {
    if (state_ == state && reason == state_reason_) return;
    state_ = state;
    state_reason_ = reason;
    std_msgs::String message;
    message.data = std::string(stateName(state_)) + ": " + reason;
    state_pub_.publish(message);
    ROS_INFO("Blue autonomy state -> %s", message.data.c_str());
  }

  void publishGoalReached(bool reached) {
    std_msgs::Bool message;
    message.data = reached;
    goal_reached_pub_.publish(message);
  }

  void enableCb(const std_msgs::Bool::ConstPtr& msg) {
    if (!msg->data) {
      enabled_ = false;
      last_localization_good_time_ = ros::Time();
      if (goal_active_) move_base_.cancelGoal();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      estimates_.clear();
      setParkingTolerance(false);
      publishGoalReached(false);
      setState(State::IDLE, "disabled by /blue_autonomy/enable");
      return;
    }

    if (!enabled_ || state_ == State::COMPLETE || state_ == State::FAILED) {
      enabled_ = true;
      last_localization_good_time_ = ros::Time();
      mission_enable_time_ = ros::Time::now();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      search_index_ = 0;
      course_index_ = 0;
      explorer_started_ = false;
      rejected_entrances_.clear();
      verification_.reset();
      have_entrance_goal_ = false;
      false_targets_.clear();
      estimates_.clear();
      target_visible_ = false;
      target_pose_valid_ = false;
      target_locked_ = false;
      last_target_seen_time_ = ros::Time(0);
      last_search_check_ = ros::Time(0);
      entrance_unavailable_since_ = ros::Time();
      target_reacquire_after_ = ros::Time();
      last_pose_time_ = ros::Time();
      robot_yaw_rate_abs_ = 0.0;
      plan_stalled_entrances_ = 0;
      pending_observation_.reset();
      escape_active_ = escape_grid_checked_ = escape_episode_started_ = false;
      escape_goal_kind_ = GoalKind::NONE;
      escape_reverse_m_ = 0.0;
      escape_attempts_ = 0;
      escape_last_time_ = ros::Time();
      escape_goal_stamp_ = ros::Time();
      approach_stage_start_ = ros::Time();
      current_goal_is_course_ = false;
      current_visual_standoff_ = visual_approach_standoff_;
      setParkingTolerance(false);
      black_line_visible_ = false;
      publishGoalReached(false);
      setState(State::WAIT_SYSTEM, "mission enabled");
    }
  }

  void mapCb(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    const bool geometry_changed = !have_map_ ||
        map_.info.width != msg->info.width || map_.info.height != msg->info.height ||
        std::fabs(map_.info.resolution - msg->info.resolution) > 1e-9 ||
        std::fabs(map_.info.origin.position.x - msg->info.origin.position.x) > 1e-6 ||
        std::fabs(map_.info.origin.position.y - msg->info.origin.position.y) > 1e-6;
    map_ = *msg;
    have_map_ = true;
    if (geometry_changed) {
      search_waypoints_.clear();
      search_index_ = 0;
    }
  }

  void cameraInfoCb(const sensor_msgs::CameraInfo::ConstPtr& msg) {
    camera_info_ = *msg;
    have_camera_info_ = std::isfinite(msg->K[0]) && std::isfinite(msg->K[4]) &&
                        msg->K[0] > 1.0 && msg->K[4] > 1.0;
    if (!have_camera_info_) {
      ROS_WARN_THROTTLE(10.0, "CameraInfo has no valid calibration; using HFOV fallback");
    }
  }

  void amclCb(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    have_amcl_ = true;
    const double sx = std::sqrt(std::max(0.0, msg->pose.covariance[0]));
    const double sy = std::sqrt(std::max(0.0, msg->pose.covariance[7]));
    const double syaw = std::sqrt(std::max(0.0, msg->pose.covariance[35]));
    localization_good_ = std::max(sx, sy) <= max_localization_position_stddev_ &&
                         syaw <= max_localization_yaw_stddev_;
    if (localization_good_) last_localization_good_time_ = ros::Time::now();
    localization_position_stddev_ = std::max(sx, sy);
    localization_yaw_stddev_ = syaw;
  }

  void jointCb(const sensor_msgs::JointState::ConstPtr& msg) {
    if (competition_mode_) gimbal_history_.add(*msg);
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      if (msg->name[i] == "camera_pan_joint") pan_angle_ = msg->position[i];
      if (msg->name[i] == "camera_tilt_joint") tilt_angle_ = msg->position[i];
    }
    last_joint_time_ = ros::Time::now();
  }

  void gimbalConnectedCb(const std_msgs::Bool::ConstPtr& msg) {
    gimbal_connected_ = msg->data;
  }

  void gimbalReadyCb(const std_msgs::Bool::ConstPtr& msg) {
    gimbal_ready_ = msg->data;
  }

  void gimbalLockedCb(const std_msgs::Bool::ConstPtr& msg) {
    gimbal_locked_ = msg->data;
  }

  bool robotPose(double* x, double* y, double* yaw, const ros::Time& stamp = ros::Time(0)) {
    try {
      geometry_msgs::TransformStamped transform;
      try {
        transform = tf_buffer_.lookupTransform(map_frame_, base_frame_, stamp,
                                               ros::Duration(stamp.isZero() ? .05 : 0.0));
      } catch (const tf2::ExtrapolationException&) {
        const auto near_now = [&]() {
          return !stamp.isZero() && std::abs((ros::Time::now() - stamp).toSec()) <= .06;
        };
        if (!near_now()) throw;
        try {
          transform = tf_buffer_.lookupTransform(map_frame_, base_frame_, stamp, ros::Duration(.025));
        } catch (const tf2::ExtrapolationException&) {
          transform = tf_buffer_.lookupTransform(map_frame_, base_frame_, ros::Time(0));
          if (!transform.header.stamp.isZero() &&
              (transform.header.stamp > stamp ||
               (stamp - transform.header.stamp).toSec() >= .06)) throw;
        }
      }
      *x = transform.transform.translation.x;
      *y = transform.transform.translation.y;
      *yaw = yawFromQuaternion(transform.transform.rotation);
      return true;
    } catch (const std::exception& error) {
      ROS_WARN_THROTTLE(2.0, "Cannot transform %s -> %s: %s",
                        base_frame_.c_str(), map_frame_.c_str(), error.what());
      return false;
    }
  }

  bool systemReady(std::string* reason) {
    if (!move_base_.isServerConnected()) {
      *reason = "waiting for move_base action server";
      return false;
    }
    if (!have_map_) {
      *reason = "waiting for /map";
      return false;
    }
    if ((ros::Time::now() - last_observation_time_).toSec() > 1.0) {
      *reason = "waiting for camera/blue detector";
      return false;
    }
    if (require_camera_info_ && !have_camera_info_) {
      *reason = "waiting for calibrated /usb_cam/camera_info";
      return false;
    }
    if (require_localization_ && (!have_amcl_ || !localization_good_)) {
      // A dynamic obstacle can briefly inflate AMCL covariance mid-drive. While a
      // mission is running, tolerate a spike that follows a good pose within 1.5 s
      // instead of cancelling the goal and hard-stopping back to WAIT_SYSTEM.
      const bool mission_running = state_ != State::IDLE && state_ != State::WAIT_SYSTEM;
      const bool recent_good =
          have_amcl_ && !last_localization_good_time_.isZero() &&
          (ros::Time::now() - last_localization_good_time_).toSec() <= 1.5;
      if (!(mission_running && recent_good)) {
        std::ostringstream stream;
        stream << "AMCL not converged (position_std=" << localization_position_stddev_
               << ", yaw_std=" << localization_yaw_stddev_ << ")";
        *reason = stream.str();
        return false;
      }
    }
    if (require_gimbal_ && (!gimbal_connected_ || !gimbal_ready_)) {
      *reason = "waiting for required gimbal serial and both servos";
      return false;
    }
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    if (!robotPose(&x, &y, &yaw)) {
      *reason = "waiting for map -> base_footprint TF";
      return false;
    }
    return true;
  }

  void observationCb(const stm32_bridge::BlueTargetObservation::ConstPtr& msg) {
    last_observation_time_ = ros::Time::now();
    if (!acquire_target_in_navigation_) {
      // The handoff manager independently observes the target and only switches
      // after its lidar corridor check. Do not interrupt the mapped course.
      target_visible_ = false;
      return;
    }
    if (competition_mode_) {
      if (enabled_ && !terminal_active_ && msg->header.stamp >= mission_enable_time_ &&
          msg->header.stamp >= target_reacquire_after_)
        pending_observation_ = msg;
      return;
    }
    target_visible_ = msg->detected;
    if (!msg->detected) return;
    latest_observation_ = *msg;
    have_target_observation_ = true;
    last_target_seen_time_ = ros::Time::now();
    if (!enabled_ || state_ == State::COMPLETE) return;

    // 已经连续确认蓝纸时先停车获取稳定观测，避免云台锁定期间底盘仍在
    // 沿搜索路径运动。之后只有锁定且位置样本稳定才会发送接近目标。
    if (state_ == State::SEARCH || state_ == State::OBSERVE || state_ == State::LINE_SCAN) {
      if (goal_active_) move_base_.cancelGoal();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      estimates_.clear();
      current_visual_standoff_ = visual_approach_standoff_;
      setState(State::ACQUIRE, "blue target detected; stabilizing map position");
    }

    if (visual_tracking_parking_enabled_ &&
        (state_ == State::ACQUIRE || state_ == State::APPROACH) &&
        visualParkingReached()) {
      finishMission();
      return;
    }

    // Visual following uses the measured pan and the current image offset even
    // while the firmware's lock flag flickers; estimateTarget still requires a
    // fresh joint reading when a gimbal is configured.
    if (require_gimbal_ && !gimbal_locked_ && !visual_tracking_parking_enabled_) return;

    TargetEstimate estimate;
    if (estimateTarget(*msg, &estimate)) addEstimate(estimate);
  }

  static maze_planner::TargetTrackSample toTrackSample(const TargetEstimate& estimate) {
    return {{estimate.x, estimate.y}, estimate.outward, estimate.range, estimate.wall_valid};
  }

  void addEstimate(const TargetEstimate& estimate, const maze_planner::Point2& robot = {}) {
    if (competition_mode_ && target_locked_) {
      const auto decision = maze_planner::classifyTargetUpdate(
          toTrackSample(locked_target_), toTrackSample(estimate), robot,
          maze_planner::FinishTargetVerification::kAssociationRadius);
      if (decision == maze_planner::TargetUpdateDecision::Reject) return;
    }
    if (!estimates_.empty() && estimate.stamp <= estimates_.back().stamp) return;
    if (competition_mode_ && target_locked_) verification_.seen(estimate.stamp);
    target_pose_valid_ = true;
    latest_target_ = estimate;
    estimates_.push_back(estimate);
    trimEstimates();

    geometry_msgs::PoseStamped target;
    target.header.stamp = estimate.stamp;
    target.header.frame_id = map_frame_;
    target.pose.position.x = estimate.x;
    target.pose.position.y = estimate.y;
    target.pose.orientation.w = 1.0;
    target_pose_pub_.publish(target);
  }

  bool estimateTarget(const stm32_bridge::BlueTargetObservation& observation,
                      TargetEstimate* estimate) {
    if (observation.image_width == 0 || observation.image_height == 0 ||
        observation.pixel_height < min_pixel_height_) return false;

    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.5 * observation.image_width;
    double cy = 0.5 * observation.image_height;
    if (have_camera_info_ && camera_info_.width > 0 && camera_info_.height > 0) {
      const double sx = static_cast<double>(observation.image_width) / camera_info_.width;
      const double sy = static_cast<double>(observation.image_height) / camera_info_.height;
      fx = camera_info_.K[0] * sx;
      fy = camera_info_.K[4] * sy;
      cx = camera_info_.K[2] * sx;
      cy = camera_info_.K[5] * sy;
    } else {
      const double hfov = clampValue(fallback_hfov_deg_, 20.0, 150.0) * M_PI / 180.0;
      fx = observation.image_width / (2.0 * std::tan(0.5 * hfov));
      fy = fx;
    }

    if (fx <= 1.0 || fy <= 1.0) return false;
    const double slant_range = fy * paper_height_ / observation.pixel_height;
    if (!std::isfinite(slant_range) || slant_range < min_target_range_ ||
        slant_range > max_target_range_) return false;

    const bool fresh_gimbal = (ros::Time::now() - last_joint_time_).toSec() <= 1.5;
    double pan = fresh_gimbal ? pan_angle_ : 0.0;
    double tilt = fresh_gimbal ? tilt_angle_ : 0.0;
    if (competition_mode_) {
      pan = tilt = 0.0;
      if (!gimbal_history_.angles(observation.header.stamp, &pan, &tilt, gimbal_max_skew_) && require_gimbal_)
        return false;
    } else if (require_gimbal_ && !fresh_gimbal) {
      return false;
    }
    const double pixel_bearing = std::atan2(cx - observation.center_x, fx);
    const double pixel_down_angle = std::atan2(observation.center_y - cy, fy);
    const double optical_tilt = tilt + camera_pitch_offset_;
    double bearing = pan + pixel_bearing;
    if (competition_mode_ &&
        !maze_planner::visualBearing(pan, optical_tilt, observation.center_x,
                                     observation.center_y, cx, cy, fx, fy, &bearing))
      return false;
    const double down_angle = optical_tilt + pixel_down_angle;
    if (competition_mode_ && !maze_planner::plausibleTargetHeight(
            camera_z_, slant_range, down_angle, min_target_z_, max_target_z_)) return false;
    const double horizontal_range = slant_range * std::cos(down_angle);
    if (!std::isfinite(horizontal_range) || horizontal_range <= 0.0) return false;

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    if (!robotPose(&robot_x, &robot_y, &robot_yaw,
                   competition_mode_ ? observation.header.stamp : ros::Time(0))) return false;
    const double local_x = camera_x_ + horizontal_range * std::cos(bearing);
    const double local_y = camera_y_ + horizontal_range * std::sin(bearing);
    estimate->x = robot_x + std::cos(robot_yaw) * local_x - std::sin(robot_yaw) * local_y;
    estimate->y = robot_y + std::sin(robot_yaw) * local_x + std::cos(robot_yaw) * local_y;
    estimate->range = horizontal_range;
    estimate->contour_ratio = observation.contour_ratio;
    estimate->stamp = competition_mode_ ? observation.header.stamp : ros::Time::now();
    if (competition_mode_) {
      if (!insideMapMargin(estimate->x, estimate->y)) return false;
      const auto camera = maze_planner::Point2(robot_x, robot_y) +
                          maze_planner::rotate({camera_x_, camera_y_}, robot_yaw);
      const double angle = robot_yaw + bearing;
      estimate->outward = {-std::cos(angle), -std::sin(angle)};
      localizeFinishWall(camera, angle, horizontal_range, estimate);
      if (!insideMapMargin(estimate->x, estimate->y)) return false;
    }
    return true;
  }

  void trimEstimates() {
    const ros::Time cutoff = ros::Time::now() - ros::Duration(target_sample_max_age_);
    while (!estimates_.empty() &&
           (estimates_.front().stamp < cutoff ||
            static_cast<int>(estimates_.size()) > target_sample_count_ * (competition_mode_ ? 1 : 3))) {
      estimates_.pop_front();
    }
  }

  bool stableTarget(TargetEstimate* result, double* stddev) {
    trimEstimates();
    if (static_cast<int>(estimates_.size()) < target_sample_count_) return false;
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_range = 0.0;
    double largest_contour = 0.0;
    maze_planner::Point2 normal;
    int wall_samples = 0;
    for (const TargetEstimate& value : estimates_) {
      mean_x += value.x;
      mean_y += value.y;
      mean_range += value.range;
      largest_contour = std::max(largest_contour, value.contour_ratio);
      normal = normal + value.outward;
      wall_samples += value.wall_valid;
    }
    const double count = static_cast<double>(estimates_.size());
    mean_x /= count;
    mean_y /= count;
    mean_range /= count;
    double variance = 0.0;
    for (const TargetEstimate& value : estimates_) {
      const double dx = value.x - mean_x;
      const double dy = value.y - mean_y;
      variance += dx * dx + dy * dy;
    }
    *stddev = std::sqrt(variance / count);
    if (*stddev > target_max_stddev_) return false;
    result->x = mean_x;
    result->y = mean_y;
    result->range = mean_range;
    if (competition_mode_ && false_targets_.blocks(
            {mean_x, mean_y}, largest_contour, ros::Time::now())) return false;
    const double normal_length = maze_planner::norm(normal);
    if (competition_mode_ && normal_length < .75 * count) return false;
    result->wall_valid = wall_samples >= (target_sample_count_ + 1) / 2;
    if (normal_length > 1e-6) result->outward = (1.0 / normal_length) * normal;
    result->stamp = ros::Time::now();
    return true;
  }

  maze_planner::Point2 mapLocal(double wx, double wy) const {
    const auto& origin = map_.info.origin;
    return maze_planner::rotate({wx - origin.position.x, wy - origin.position.y},
                                -yawFromQuaternion(origin.orientation));
  }

  bool insideMapMargin(double wx, double wy) const {
    int mx, my;
    if (worldToMap(wx, wy, &mx, &my)) return true;
    if (!have_map_ || map_.info.resolution <= 0.0) return false;
    const auto p = mapLocal(wx, wy);
    const double width = map_.info.width * map_.info.resolution;
    const double height = map_.info.height * map_.info.resolution;
    return std::hypot(p.x - clampValue(p.x, 0.0, width),
                      p.y - clampValue(p.y, 0.0, height)) <= map_target_margin_;
  }

  bool worldToMap(double wx, double wy, int* mx, int* my) const {
    if (!have_map_ || map_.info.resolution <= 0.0 ||
        !std::isfinite(wx) || !std::isfinite(wy)) return false;
    const auto p = mapLocal(wx, wy);
    *mx = static_cast<int>(std::floor(p.x / map_.info.resolution));
    *my = static_cast<int>(std::floor(p.y / map_.info.resolution));
    return *mx >= 0 && *my >= 0 && *mx < static_cast<int>(map_.info.width) &&
           *my < static_cast<int>(map_.info.height);
  }

  Point2D mapToWorld(int mx, int my) const {
    const double local_x = (mx + 0.5) * map_.info.resolution;
    const double local_y = (my + 0.5) * map_.info.resolution;
    const double origin_yaw = yawFromQuaternion(map_.info.origin.orientation);
    Point2D result;
    result.x = map_.info.origin.position.x +
               std::cos(origin_yaw) * local_x - std::sin(origin_yaw) * local_y;
    result.y = map_.info.origin.position.y +
               std::sin(origin_yaw) * local_x + std::cos(origin_yaw) * local_y;
    return result;
  }

  bool cellHasClearance(int mx, int my, double clearance) const {
    if (!have_map_) return false;
    const int radius = static_cast<int>(std::ceil(clearance / map_.info.resolution));
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        if (dx * dx + dy * dy > radius * radius) continue;
        const int x = mx + dx;
        const int y = my + dy;
        if (x < 0 || y < 0 || x >= static_cast<int>(map_.info.width) ||
            y >= static_cast<int>(map_.info.height)) return false;
        const std::size_t index = static_cast<std::size_t>(y) * map_.info.width + x;
        if (index >= map_.data.size() || map_.data[index] != 0) return false;
      }
    }
    return true;
  }

  bool pointHasClearance(double wx, double wy, double clearance) const {
    int mx = 0;
    int my = 0;
    return worldToMap(wx, wy, &mx, &my) && cellHasClearance(mx, my, clearance);
  }

  void generateSearchWaypoints() {
    search_waypoints_.clear();
    search_index_ = 0;
    if (!have_map_ || map_.info.resolution <= 0.0) return;
    const int stride = std::max(1, static_cast<int>(std::round(
        search_spacing_ / map_.info.resolution)));
    const int margin = std::max(1, static_cast<int>(std::ceil(
        search_clearance_ / map_.info.resolution)));
    bool reverse = false;
    for (int my = margin; my < static_cast<int>(map_.info.height) - margin;
         my += stride) {
      if (!reverse) {
        for (int mx = margin; mx < static_cast<int>(map_.info.width) - margin;
             mx += stride) {
          if (cellHasClearance(mx, my, search_clearance_))
            search_waypoints_.push_back(mapToWorld(mx, my));
        }
      } else {
        for (int mx = static_cast<int>(map_.info.width) - 1 - margin;
             mx >= margin; mx -= stride) {
          if (cellHasClearance(mx, my, search_clearance_))
            search_waypoints_.push_back(mapToWorld(mx, my));
        }
      }
      reverse = !reverse;
      if (static_cast<int>(search_waypoints_.size()) >= max_search_waypoints_) break;
    }

    if (search_waypoints_.empty()) {
      ROS_ERROR("No safe free-space waypoint found in /map");
      return;
    }
    if (static_cast<int>(search_waypoints_.size()) > max_search_waypoints_)
      search_waypoints_.resize(max_search_waypoints_);

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    if (robotPose(&robot_x, &robot_y, &robot_yaw)) {
      const std::size_t first = maze_planner::searchStartIndex(
          search_waypoints_, robot_x, robot_y, robot_yaw,
          prefer_forward_search_ && course_waypoints_.empty());
      std::rotate(search_waypoints_.begin(), search_waypoints_.begin() + first,
                  search_waypoints_.end());
    }
    ROS_INFO("Generated %zu autonomous blue-target search waypoints",
             search_waypoints_.size());
  }

  void sendMoveBaseGoal(double x, double y, double yaw, GoalKind kind) {
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.header.frame_id = map_frame_;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation = quaternionFromYaw(yaw);
    move_base_.sendGoal(goal);
    goal_active_ = true;
    goal_kind_ = kind;
    goal_x_ = x;
    goal_y_ = y;
    goal_yaw_ = yaw;
    goal_sent_time_ = ros::Time::now();
    plan_failure_since_ = ros::Time();
    last_plan_failure_ = ros::Time();
  }

  std::vector<maze_planner::Point2> liveObstaclesInMap(double robot_x, double robot_y,
                                                       double robot_yaw) {
    std::vector<maze_planner::Point2> result;
    if (!have_scan_ || (ros::Time::now() - last_scan_time_).toSec() > 0.5) return result;
    geometry_msgs::TransformStamped laser_to_base;
    try {
      laser_to_base = tf_buffer_.lookupTransform(base_frame_, latest_scan_.header.frame_id,
                                                 ros::Time(0), ros::Duration(0.05));
    } catch (const std::exception&) {
      return result;
    }
    const double laser_yaw = yawFromQuaternion(laser_to_base.transform.rotation);
    const double lx = laser_to_base.transform.translation.x;
    const double ly = laser_to_base.transform.translation.y;
    result.reserve(latest_scan_.ranges.size() / 2);
    for (std::size_t i = 0; i < latest_scan_.ranges.size(); i += 2) {
      const double range = latest_scan_.ranges[i];
      if (!std::isfinite(range) || range <= latest_scan_.range_min ||
          range >= latest_scan_.range_max || range > 5.0) continue;
      const double angle = laser_yaw + latest_scan_.angle_min + i * latest_scan_.angle_increment;
      const maze_planner::Point2 base_pt(lx + range * std::cos(angle),
                                         ly + range * std::sin(angle));
      result.push_back(maze_planner::Point2(robot_x, robot_y) +
                       maze_planner::rotate(base_pt, robot_yaw));
    }
    return result;
  }

  void sendNextSearchGoal() {
    setParkingTolerance(false);
    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    if (!robotPose(&robot_x, &robot_y, &robot_yaw)) return;
    Point2D target;
    current_goal_is_course_ = course_index_ < course_waypoints_.size();
    if (current_goal_is_course_) {
      // Advance only when the action finishes. A temporary camera, lidar, or
      // localization interruption cancels the goal and must retry this point.
      target = course_waypoints_[course_index_];
    } else {
      if (search_waypoints_.empty()) generateSearchWaypoints();
      if (search_waypoints_.empty()) {
        setState(State::FAILED, "map contains no safe search waypoint");
        return;
      }
      if (search_index_ >= search_waypoints_.size()) search_index_ = 0;
      target = search_waypoints_[search_index_++];
    }
    double yaw = std::atan2(target.y - robot_y, target.x - robot_x);
    if (current_goal_is_course_ && course_index_ + 1 < course_waypoints_.size()) {
      const Point2D& next_wp = course_waypoints_[course_index_ + 1];
      if (std::hypot(next_wp.x - target.x, next_wp.y - target.y) > 0.10) {
        yaw = std::atan2(next_wp.y - target.y, next_wp.x - target.x);
      }
    }
    sendMoveBaseGoal(target.x, target.y, yaw, GoalKind::SEARCH);
    setState(State::SEARCH, current_goal_is_course_ ?
        "following mapped course toward the finish area" :
        "scanning map free space for blue A4 paper");
  }

  bool chooseApproachGoal(const TargetEstimate& target,
                          Point2D* position, double* yaw) {
    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    if (!robotPose(&robot_x, &robot_y, &robot_yaw)) return false;
    const double from_target_to_robot = std::atan2(robot_y - target.y,
                                                    robot_x - target.x);
    const double offsets_deg[] = {0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0, 180.0};
    for (double offset_deg : offsets_deg) {
      const double angle = from_target_to_robot + offset_deg * M_PI / 180.0;
      const Point2D candidate{target.x + approach_standoff_ * std::cos(angle),
                              target.y + approach_standoff_ * std::sin(angle)};
      if (!pointHasClearance(candidate.x, candidate.y, approach_clearance_)) continue;
      *position = candidate;
      *yaw = std::atan2(target.y - candidate.y, target.x - candidate.x);
      return true;
    }
    return false;
  }

  bool sendApproachGoal(const TargetEstimate& target) {
    Point2D position;
    double yaw = 0.0;
    maze_planner::WallObservation wall;
    const bool use_visual = visual_tracking_parking_enabled_;
    const bool use_wall = !use_visual && wall_parking_enabled_ && targetWallInMap(&wall);
    if (use_visual) {
      double robot_x = 0.0, robot_y = 0.0, robot_yaw = 0.0, bearing = 0.0;
      if (!robotPose(&robot_x, &robot_y, &robot_yaw) || !targetBearingInBase(&bearing))
        return false;
      const double camera_map_x = robot_x + std::cos(robot_yaw)*camera_x_ -
                                  std::sin(robot_yaw)*camera_y_;
      const double camera_map_y = robot_y + std::sin(robot_yaw)*camera_x_ +
                                  std::cos(robot_yaw)*camera_y_;
      double target_x = camera_map_x + target.range * std::cos(robot_yaw + bearing);
      double target_y = camera_map_y + target.range * std::sin(robot_yaw + bearing);
      // Prefer the ray/wall intersection when the laser sees the target wall;
      // otherwise continue with the existing A4-height range estimate.
      if (targetWallInMap(&wall)) {
        target_x = wall.marker.x;
        target_y = wall.marker.y;
      }
      if (!maze_planner::visualApproachGoal(robot_x, robot_y, target_x, target_y,
                                           current_visual_standoff_, &position.x,
                                           &position.y, &yaw)) return false;
      if (!pointHasClearance(position.x, position.y, approach_clearance_)) {
        // A closer retry must not fall back to an older, farther goal. The
        // existing static clearance test still determines whether it can be planned.
        if (current_visual_standoff_ + 1e-6 < visual_approach_standoff_) {
          ROS_WARN_THROTTLE(3.0, "No closer visual approach pose passes static-map clearance");
          return false;
        }
        // Keep obstacle routing in move_base when the direct sight-line goal
        // is not available; the requested heading still points at the paper.
        if (!chooseApproachGoal(target, &position, &yaw)) return false;
        yaw = std::atan2(target_y - robot_y, target_x - robot_x);
      }
    } else if (use_wall) {
      const maze_planner::Point2 goal = maze_planner::parkingPosition(
          wall, wall_parking_standoff_);
      position.x = goal.x;
      position.y = goal.y;
      yaw = maze_planner::parkingYaw(wall);
      if (!pointHasClearance(position.x, position.y, approach_clearance_)) {
        ROS_WARN_THROTTLE(3.0, "Wall-normal parking pose fails static-map clearance");
        return false;
      }
    } else if (!chooseApproachGoal(target, &position, &yaw)) {
      ROS_WARN_THROTTLE(3.0, "No statically safe approach pose around estimated blue target");
      return false;
    }
    if (goal_active_ && goal_kind_ == GoalKind::APPROACH &&
        use_wall == current_goal_uses_wall_ && use_visual == current_goal_uses_visual_) {
      const double displacement = std::hypot(position.x - current_approach_goal_.x,
                                             position.y - current_approach_goal_.y);
      const double yaw_error = std::fabs(std::atan2(std::sin(yaw - current_approach_yaw_),
                                                    std::cos(yaw - current_approach_yaw_)));
      if (use_visual && displacement < 0.10 && yaw_error < 0.08) return true;
      if (use_wall && displacement < 0.06 && yaw_error < 0.08) return true;
      if (!use_visual && !use_wall && displacement < goal_update_distance_ &&
          (ros::Time::now() - last_approach_update_).toSec() < goal_update_period_) return true;
    }

    if (goal_active_) move_base_.cancelGoal();
    setParkingTolerance(use_wall || use_visual);
    current_approach_goal_ = position;
    current_approach_yaw_ = yaw;
    current_goal_uses_wall_ = use_wall;
    current_goal_uses_visual_ = use_visual;
    last_approach_update_ = ros::Time::now();
    sendMoveBaseGoal(position.x, position.y, yaw, GoalKind::APPROACH);

    geometry_msgs::PoseStamped published;
    published.header.stamp = ros::Time::now();
    published.header.frame_id = map_frame_;
    published.pose.position.x = position.x;
    published.pose.position.y = position.y;
    published.pose.orientation = quaternionFromYaw(yaw);
    approach_goal_pub_.publish(published);
    setState(State::APPROACH, use_visual ?
        "following blue target direction using gimbal and image" : use_wall ?
        "wall and blue target localized; navigating to wall-normal parking pose" :
        "stable blue target localized; navigating to coarse approach pose");
    return true;
  }

  void enterLineScan(const std::string& reason) {
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    line_scan_start_time_ = ros::Time::now();
    setState(State::LINE_SCAN, reason);
  }

  void blackLineCb(const stm32_bridge::BlackLineObservation::ConstPtr& msg) {
    last_black_line_time_ = ros::Time::now();
    black_line_visible_ = msg->detected;
    if (!line_guidance_enabled_ || !enabled_ || !msg->detected || target_visible_) return;
    if (state_ != State::SEARCH && state_ != State::OBSERVE) return;
    if ((ros::Time::now() - last_line_scan_finish_time_).toSec() <
        line_retrigger_cooldown_) return;
    enterLineScan("black finish line detected; base stopped for horizontal gimbal scan");
  }

  void finishMission() {
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    setParkingTolerance(false);
    publishGoalReached(true);
    setState(State::COMPLETE, visual_tracking_parking_enabled_ ?
        "blue target area and facing thresholds reached; base stop latched" : wall_parking_enabled_ ?
        "estimated footprint inside finish area; base stop latched for judge confirmation" :
        "approach goal reached; base stop latched for judge confirmation");
  }

  bool shouldHoldAtCourseEnd() const {
    if (!hold_at_course_end_) return false;
    return !course_waypoints_.empty() &&
           course_index_ >= course_waypoints_.size();
  }

  void costmapCb(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    if (msg->header.frame_id != map_frame_ || !maze_planner::CorridorGrid(*msg).valid()) return;
    costmap_ = msg;
    costmap_received_ = ros::Time::now();
  }

  void terminalCb(const std_msgs::Bool::ConstPtr& msg) {
    if (terminal_active_ == msg->data) return;
    terminal_active_ = msg->data;
    if (terminal_active_ && goal_active_) move_base_.cancelGoal();
    if (terminal_active_ && escape_active_) {
      escape_active_ = false;
      escape_grid_checked_ = false;
      escape_goal_kind_ = GoalKind::NONE;
      stopEscapeCommand();
    }
    if (!terminal_active_ && enabled_ && target_locked_ && have_entrance_goal_)
      rejected_entrances_.emplace_back(current_approach_goal_.x, current_approach_goal_.y);
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    verification_.leaveEntrance();
    last_search_check_ = ros::Time();
  }

  maze_planner::CorridorGrid activeGrid(const maze_planner::Point2& robot, double yaw) {
    if (costmap_ && (ros::Time::now() - costmap_received_).toSec() <= 1.0)
      return maze_planner::CorridorGrid(*costmap_);
    maze_planner::CorridorGrid grid(map_);
    if (!grid.valid()) return grid;
    for (auto& value : grid.cost)
      if (value > 0) value = value >= 50 ? 100 : -1;
    for (const auto& point : liveObstaclesInMap(robot.x, robot.y, yaw)) {
      const int i = grid.cell(point);
      if (i >= 0) grid.cost[i] = 100;
    }
    return grid;
  }

  void publishObservationTurn(double angular) {
    geometry_msgs::Twist cmd;
    cmd.angular.z = angular;
    observe_cmd_pub_.publish(cmd);
  }

  // =========================================================================
  // Plan-failure escape: the global planner can keep rejecting a start pose
  // that sits inside its own padding/grid quantization. move_base then never
  // calls TEB and the robot sits still forever. Back out with a bounded,
  // fully checked reverse/turn, then retry the same goal.
  // =========================================================================
  bool escapeScanPoints(std::vector<stm32_bridge::SafetyPoint>* points) const {
    if (!points || !have_scan_ ||
        (ros::Time::now() - last_scan_time_).toSec() > .5) return false;
    geometry_msgs::TransformStamped laser_to_base;
    try {
      laser_to_base = tf_buffer_.lookupTransform(
          base_frame_, latest_scan_.header.frame_id, ros::Time(0), ros::Duration(0.05));
    } catch (const std::exception&) {
      return false;
    }
    const double laser_yaw = yawFromQuaternion(laser_to_base.transform.rotation);
    const double lx = laser_to_base.transform.translation.x;
    const double ly = laser_to_base.transform.translation.y;
    points->clear();
    for (std::size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
      const double range = latest_scan_.ranges[i];
      if (!std::isfinite(range) || range <= latest_scan_.range_min ||
          range >= latest_scan_.range_max || range > 5.0) continue;
      const double angle = laser_yaw + latest_scan_.angle_min +
                           i * latest_scan_.angle_increment;
      const stm32_bridge::SafetyPoint point{lx + range * std::cos(angle),
                                            ly + range * std::sin(angle)};
      if (stm32_bridge::pointInsideFootprint(point, {0.0, 0.0}, 0.0,
                                             escape_footprint_)) continue;
      points->push_back(point);
    }
    return !points->empty();
  }

  void stopEscapeCommand() { observe_cmd_pub_.publish(geometry_msgs::Twist()); }

  void beginPlanFailureEscape(const ros::Time& now,
                              const maze_planner::Point2& robot, double yaw) {
    escape_goal_kind_ = goal_kind_;
    escape_goal_x_ = goal_x_;
    escape_goal_y_ = goal_y_;
    escape_goal_yaw_ = goal_yaw_;
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    plan_failure_since_ = ros::Time();
    last_plan_failure_ = ros::Time();
    escape_active_ = true;
    escape_start_ = now;
    escape_last_tick_ = now;
    escape_start_pose_ = robot;
    escape_start_yaw_ = yaw;
    escape_grid_checked_ = false;
    ++escape_attempts_;
    if (!escape_episode_started_) {
      escape_episode_started_ = true;
      escape_episode_origin_ = robot;
    }
    stopEscapeCommand();
    setState(escape_goal_kind_ == GoalKind::APPROACH ? State::APPROACH : State::SEARCH,
             "planner blocked; running a checked escape");
  }

  void finishPlanFailureEscape(const ros::Time& now, bool resume) {
    escape_active_ = false;
    escape_last_time_ = now;
    escape_grid_checked_ = false;
    stopEscapeCommand();
    plan_failure_since_ = ros::Time();
    last_plan_failure_ = ros::Time();
    const GoalKind kind = escape_goal_kind_;
    escape_goal_kind_ = GoalKind::NONE;
    if (!resume) return;
    if (kind == GoalKind::SEARCH) {
      sendMoveBaseGoal(escape_goal_x_, escape_goal_y_, escape_goal_yaw_, GoalKind::SEARCH);
      setState(State::SEARCH, "checked escape complete; resuming corridor search");
    } else if (kind == GoalKind::APPROACH) {
      sendMoveBaseGoal(escape_goal_x_, escape_goal_y_, escape_goal_yaw_, GoalKind::APPROACH);
      setState(State::APPROACH, "checked escape complete; resuming entrance approach");
    }
  }

  bool runPlanFailureEscape(const ros::Time& now,
                            const maze_planner::Point2& robot, double yaw) {
    if (escape_active_) {
      const double dt = std::max(0.0, std::min(0.10, (now - escape_last_tick_).toSec()));
      escape_last_tick_ = now;
      const double elapsed = (now - escape_start_).toSec();
      const double moved = maze_planner::norm(robot - escape_start_pose_);
      const double rotated = std::fabs(yawDifference(escape_start_yaw_, yaw));
      bool grid_clear = false;
      if (!escape_grid_checked_ && elapsed >= maze_planner::kEscapeMinDuration) {
        escape_grid_checked_ = true;
        const auto grid = activeGrid(robot, yaw);
        grid_clear = grid.valid() && grid.footprintClear(
            robot, yaw, footprint_, planner_collision_padding_);
      }
      std::vector<stm32_bridge::SafetyPoint> obstacles;
      maze_planner::PlanFailureEscapeChoice choice;
      if (escapeScanPoints(&obstacles)) {
        maze_planner::PlanFailureEscapeInput input;
        input.obstacles.swap(obstacles);
        input.footprint = escape_footprint_;
        choice = maze_planner::selectPlanFailureEscape(input);
      }
      if (choice.moving) {
        geometry_msgs::Twist cmd;
        cmd.linear.x = choice.v;
        cmd.angular.z = choice.w;
        observe_cmd_pub_.publish(cmd);
        if (choice.reverse) escape_reverse_m_ += std::fabs(choice.v) * dt;
      } else {
        stopEscapeCommand();
      }
      if (maze_planner::planFailureEscapeFinished(elapsed, moved, rotated, grid_clear) ||
          escape_reverse_m_ + 1e-9 >= maze_planner::kEscapeReverseCap)
        finishPlanFailureEscape(now, true);
      return true;
    }
    if (!goal_active_ ||
        (goal_kind_ != GoalKind::SEARCH && goal_kind_ != GoalKind::APPROACH))
      return false;
    if (goal_sent_time_ != escape_goal_stamp_) {
      escape_goal_stamp_ = goal_sent_time_;
      escape_progress_pose_ = robot;
      escape_progress_time_ = now;
    }
    if (maze_planner::norm(robot - escape_progress_pose_) >= .05) {
      escape_progress_pose_ = robot;
      escape_progress_time_ = now;
    }
    if (escape_episode_started_ &&
        maze_planner::norm(robot - escape_episode_origin_) >= .50) {
      escape_attempts_ = 0;
      escape_reverse_m_ = 0.0;
      escape_episode_started_ = false;
    }
    const bool plan_failing = !plan_failure_since_.isZero() &&
        (now - last_plan_failure_).toSec() <= 1.5;
    const double failure_seconds =
        plan_failure_since_.isZero() ? 0.0 : (now - plan_failure_since_).toSec();
    const double no_progress = (now - escape_progress_time_).toSec();
    const bool cooldown = escape_last_time_.isZero() ||
        (now - escape_last_time_).toSec() >= maze_planner::kEscapeCooldownSec;
    if (escape_attempts_ >= 4) return false;
    if (!maze_planner::planFailureEscapeDue(
            plan_failing, failure_seconds, no_progress,
            maze_planner::kEscapeReverseCap - escape_reverse_m_, cooldown))
      return false;
    ROS_WARN("Plan failed %.1fs with %.1fs and <0.05 m progress at (%.2f, %.2f); "
             "checked escape #%d", failure_seconds, no_progress, robot.x, robot.y,
             escape_attempts_ + 1);
    beginPlanFailureEscape(now, robot, yaw);
    return true;
  }

  void plannerDiagnosticsCb(const std_msgs::String::ConstPtr& msg) {
    if (!goal_active_ || (goal_kind_ != GoalKind::SEARCH && goal_kind_ != GoalKind::APPROACH))
      return;
    if (msg->data.find("\"valid\":false") == std::string::npos) {
      plan_failure_since_ = ros::Time();
      return;
    }
    const auto now = ros::Time::now();
    if (plan_failure_since_.isZero() || (now - last_plan_failure_).toSec() > 1.5)
      plan_failure_since_ = now;
    last_plan_failure_ = now;
  }

  bool nextFrontier(const maze_planner::CorridorGrid& grid, const maze_planner::Point2& robot,
                    const maze_planner::Point2* advance_past = nullptr) {
    maze_planner::Point2 point;
    double yaw = 0.0;
    if (!explorer_.select(grid, robot, &point, &yaw, advance_past, &footprint_,
                          planner_collision_padding_))
      return false;
    const double wall_yaw = maze_planner::detail::refineHeadingTowardWall(
        map_, maze_planner::detail::gridOriginYaw(map_), point.x, point.y, yaw, 1.2);
    const double correction = yawDifference(yaw, wall_yaw);
    yaw += clampValue(correction, -.35, .35);
    if (!grid.footprintClear(point, yaw, footprint_, planner_collision_padding_)) {
      yaw -= clampValue(correction, -.35, .35);
      if (!grid.footprintClear(point, yaw, footprint_, planner_collision_padding_)) return false;
    }
    if (state_ == State::OBSERVE) publishObservationTurn(0.0);
    frontier_ = point;
    frontier_progress_pose_ = robot;
    frontier_progress_time_ = ros::Time::now();
    plan_failure_since_ = ros::Time();
    advance_checked_ = false;
    sendMoveBaseGoal(point.x, point.y, yaw, GoalKind::SEARCH);
    setState(State::SEARCH, "exploring reachable corridor");
    return true;
  }

  void beginObserve(double yaw, const ros::Time& now) {
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    observe_since_ = now;
    observe_heading_ = yaw;
    observe_direction_ = 1;
    publishObservationTurn(0.0);
    setState(State::OBSERVE, "holding base for gimbal sweep");
  }

  // =========================================================================
  // Competition Mode (frontier corridor exploration + finish-entrance handoff)
  // =========================================================================

  void updateRobotYawRate(double yaw, const ros::Time& now) {
    if (last_pose_time_.isZero()) {
      last_robot_yaw_ = yaw;
      last_pose_time_ = now;
      return;
    }
    const double dt = (now - last_pose_time_).toSec();
    if (dt >= 0.03 && dt <= 0.30) {
      const double inst = std::fabs(yawDifference(last_robot_yaw_, yaw)) / dt;
      robot_yaw_rate_abs_ = 0.5 * robot_yaw_rate_abs_ + 0.5 * inst;
      last_robot_yaw_ = yaw;
      last_pose_time_ = now;
    } else if (dt > 0.30) {
      robot_yaw_rate_abs_ = 0.0;
      last_robot_yaw_ = yaw;
      last_pose_time_ = now;
    }
  }

  void runCompetition() {
    double x = 0, y = 0, yaw = 0;
    if (!robotPose(&x, &y, &yaw)) return;
    const maze_planner::Point2 robot(x, y);
    const ros::Time now = ros::Time::now();
    updateRobotYawRate(yaw, now);
    if (!explorer_started_) {
      explorer_.reset(std::isfinite(origin_start_.x) && std::isfinite(origin_start_.y)
                          ? origin_start_ : robot);
      explorer_started_ = true;
    }
    if (pending_observation_) {
      const auto frame = pending_observation_;
      pending_observation_.reset();
      TargetEstimate estimate;
      if (frame->detected && estimateTarget(*frame, &estimate) &&
          !false_targets_.blocks({estimate.x, estimate.y}, estimate.contour_ratio, now)) {
        // Handoff validates the current sight line and may use a frame even
        // when the navigator cannot use it to update its locked map target.
        validated_observation_pub_.publish(frame);
        addEstimate(estimate, robot);
      } else {
        auto rejected = *frame;
        rejected.detected = false;
        validated_observation_pub_.publish(rejected);
      }
    }
    if (terminal_active_) return;
    explorer_.track(robot);

    TargetEstimate stable;
    double spread = 0.0;
    if (now >= target_reacquire_after_ && stableTarget(&stable, &spread)) {
      if (!target_locked_) {
        target_locked_ = true;
        locked_target_ = stable;
        verification_.reset();
        verification_.seen(estimates_.back().stamp);
      } else {
        using Decision = maze_planner::TargetUpdateDecision;
        const auto decision = maze_planner::classifyTargetUpdate(
            toTrackSample(locked_target_), toTrackSample(stable), robot,
            maze_planner::FinishTargetVerification::kAssociationRadius);
        const double shift = maze_planner::norm(
            maze_planner::Point2(stable.x, stable.y) - lockedTargetPoint());
        const bool nearby = shift <= maze_planner::FinishTargetVerification::kAssociationRadius;
        if (decision == Decision::AnchorToWall || decision == Decision::RefineOnWall) {
          const bool anchor_upgrade = decision == Decision::AnchorToWall;
          ROS_INFO("Blue target %s at (%.2f, %.2f), shifted %.2f m (range %.2f -> %.2f m)",
                   anchor_upgrade ? "anchored to wall" : "refined on wall",
                   stable.x, stable.y, shift, locked_target_.range, stable.range);
          rejected_entrances_.clear();
          verification_.reset();
          verification_.seen(estimates_.back().stamp);
          entrance_unavailable_since_ = ros::Time();
          last_approach_update_ = ros::Time();
          if (!nearby && goal_active_ && goal_kind_ == GoalKind::APPROACH &&
              (anchor_upgrade || move_base_.getState().isDone())) {
            // Cancel only on optical->wall anchor; if already done at the old
            // entrance, clear goal_active_ so runEntrance sends the refined goal.
            if (anchor_upgrade && !move_base_.getState().isDone()) move_base_.cancelGoal();
            goal_active_ = false;
            goal_kind_ = GoalKind::NONE;
          }
          locked_target_ = stable;
        } else if (decision == Decision::Smooth) {
          locked_target_ = stable;
        }
      }
    }

    const bool scan_fresh = have_scan_ && (now - last_scan_time_).toSec() <= .5;
    if (!scan_fresh) {
      verification_.leaveEntrance();
      if (goal_active_) move_base_.cancelGoal();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      setState(State::WAIT_SYSTEM, "waiting for fresh lidar");
      return;
    }

    if (runPlanFailureEscape(now, robot, yaw)) return;

    if (target_locked_) {
      const bool search_active = goal_active_ && goal_kind_ == GoalKind::SEARCH;
      const bool search_plan_failing = !plan_failure_since_.isZero() &&
          (now - last_plan_failure_).toSec() <= 1.5;
      const bool defer_mid_turn = search_active &&
          maze_planner::shouldDeferApproachPreemption(
              maze_planner::norm(lockedTargetPoint() - robot),
              robot_yaw_rate_abs_, search_plan_failing);
      if (!defer_mid_turn) {
        const auto grid = activeGrid(robot, yaw);
        // Swapping a healthy SEARCH goal for an APPROACH goal in the middle of
        // a tight gate can turn the robot into the gate wall. Map11 r3 sent
        // the approach at 7.4 cm wall clearance and wedged at 2.5 cm, where
        // the 3 cm hard padding correctly forbids every motion. Keep the
        // working SEARCH goal for at most 2 s until the pose is roomy.
        const bool roomy = grid.valid() && grid.footprintClear(
            robot, yaw, footprint_, planner_collision_padding_ + .05);
        const double deferred = approach_stage_start_.isZero()
            ? 0.0 : (now - approach_stage_start_).toSec();
        maze_planner::ApproachStagingInput staging;
        staging.search_goal_active = search_active;
        staging.search_plan_healthy = !search_plan_failing;
        staging.current_pose_roomy = roomy;
        staging.deferred_seconds = deferred;
        if (maze_planner::shouldDeferApproachForStaging(staging)) {
          if (approach_stage_start_.isZero()) approach_stage_start_ = now;
        } else {
          approach_stage_start_ = ros::Time();
          if (runEntrance(grid, robot, yaw, now)) return;
        }
      }
    }

    if (!last_search_check_.isZero() && (now - last_search_check_).toSec() < .5) return;
    last_search_check_ = now;
    const auto grid = activeGrid(robot, yaw);
    if (goal_active_ && goal_kind_ == GoalKind::SEARCH) {
      const auto action = move_base_.getState();
      const bool reached = action == actionlib::SimpleClientGoalState::SUCCEEDED;
      const bool blocked = !grid.clear(frontier_, .30, 95);
      if (maze_planner::norm(robot - frontier_progress_pose_) >= .08) {
        frontier_progress_pose_ = robot;
        frontier_progress_time_ = now;
      }
      const bool stalled = !plan_failure_since_.isZero() &&
          (now - last_plan_failure_).toSec() <= 1.5 &&
          (now - plan_failure_since_).toSec() >= 5.0 &&
          (now - frontier_progress_time_).toSec() >= 6.0;
      const bool timeout = (now - goal_sent_time_).toSec() > search_goal_timeout_;
      if (blocked || (action.isDone() && !reached) || timeout || (stalled && !reached)) {
        if (stalled && !reached)
          ROS_WARN("Frontier (%.2f, %.2f) stalled with continuous invalid plans",
                   frontier_.x, frontier_.y);
        if (!action.isDone()) move_base_.cancelGoal();
        goal_active_ = false;
        goal_kind_ = GoalKind::NONE;
        if (!blocked) explorer_.visit(frontier_);
        if (nextFrontier(grid, robot)) return;
        beginObserve(yaw, now);
      } else if (reached || maze_planner::norm(robot - frontier_) <= .60) {
        if (!advance_checked_) {
          advance_checked_ = true;
          const auto previous = frontier_;
          const bool advanced = nextFrontier(grid, robot, &previous);
          explorer_.visit(previous);
          if (advanced) return;
        }
        if (reached) beginObserve(yaw, now);
      }
      return;
    }
    if (state_ != State::OBSERVE) {
      if (!nextFrontier(grid, robot)) beginObserve(yaw, now);
      return;
    }
    if ((now - observe_since_).toSec() < waypoint_observation_time_) return;
    if (nextFrontier(grid, robot)) return;

    const double offset = yawDifference(observe_heading_, yaw);
    if (observe_direction_ * offset >= M_PI / 4 - .17) observe_direction_ *= -1;
    const double turn = .28 * observe_direction_;
    // Check the complete next command interval, including the angled footprint.
    bool clear = true;
    for (double dt : {.15, .30, .45, .60})
      clear &= grid.footprintClear(robot, yaw + dt * turn, footprint_);
    publishObservationTurn(clear ? turn : 0.0);
  }

  maze_planner::Point2 lockedTargetPoint() const {
    return {locked_target_.x, locked_target_.y};
  }

  bool releaseEntrance(const ros::Time& now, const std::string& reason) {
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    target_locked_ = target_visible_ = target_pose_valid_ = false;
    estimates_.clear();
    pending_observation_.reset();
    rejected_entrances_.clear();
    have_entrance_goal_ = false;
    verification_.reset();
    entrance_unavailable_since_ = ros::Time();
    plan_stalled_entrances_ = 0;
    target_reacquire_after_ = now + ros::Duration(2.0);
    last_search_check_ = ros::Time();
    setState(State::SEARCH, reason);
    return false;
  }

  bool runEntrance(const maze_planner::CorridorGrid& grid, const maze_planner::Point2& robot,
                   double robot_yaw, const ros::Time& now) {
    const maze_planner::WallObservation wall{lockedTargetPoint(), locked_target_.outward};
    const maze_planner::Point2 current(current_approach_goal_.x, current_approach_goal_.y);
    bool refreshing_entrance = false;
    const bool alternate_view = verification_.needsAlternateView();
    if (goal_active_ && goal_kind_ == GoalKind::APPROACH) {
      const auto action = move_base_.getState();
      const bool made_progress = maze_planner::norm(robot - approach_progress_pose_) >= .08;
      if (made_progress) {
        approach_progress_pose_ = robot;
        approach_progress_time_ = now;
      }
      const bool plan_failing = !plan_failure_since_.isZero() &&
          (now - last_plan_failure_).toSec() <= 1.5;
      const double no_progress = (now - approach_progress_time_).toSec();
      const bool stalled = !action.isDone() && plan_failing &&
          (now - plan_failure_since_).toSec() >= 1.8 && no_progress >= 2.0;
      if (stalled) {
        ++plan_stalled_entrances_;
        ROS_WARN("Approach entrance (%.2f, %.2f) stalled with continuous invalid plans",
                 current.x, current.y);
      }
      const bool occupied = !grid.footprintClear(
          current, current_approach_yaw_, footprint_, planner_collision_padding_);
      if (!occupied && action == actionlib::SimpleClientGoalState::SUCCEEDED) {
        if ((now - last_observation_time_).toSec() > 1.0 ||
            (require_gimbal_ && (!gimbal_connected_ || !gimbal_ready_ ||
                                (now - last_joint_time_).toSec() > 1.5)))
          return releaseEntrance(now, "no fresh camera or gimbal feedback for entrance verification");
        if (!verification_.arrived()) {
          verification_.arrive(now);
          setState(State::APPROACH, "entrance reached; verifying terminal corridor");
        }
        using Result = maze_planner::FinishTargetVerification::Result;
        const auto result = verification_.result(now, waypoint_observation_time_);
        if (result == Result::Waiting) return true;
        if (result == Result::FalseTarget) {
          false_targets_.add(lockedTargetPoint(), now);
          explorer_.visit(current);
          ROS_WARN("False blue target at (%.2f, %.2f): two entrance scans found no marker",
                   locked_target_.x, locked_target_.y);
          return releaseEntrance(now, "false blue target suppressed; exploring again");
        }
      } else if (!occupied && !stalled && !action.isDone() &&
                 (now - goal_sent_time_).toSec() <= (alternate_view ? 5.0 : search_goal_timeout_)) {
        if (plan_failing && !made_progress)
          setState(State::APPROACH, "waiting for a clear path to blue-marker entrance");
        else
          setState(State::APPROACH, "navigating to blue-marker entrance");
        if (alternate_view || !verification_.seenAfter(goal_sent_time_) ||
            (now - last_approach_update_).toSec() < goal_update_period_) return true;
        if (maze_planner::shouldDeferApproachPreemption(
                maze_planner::norm(lockedTargetPoint() - robot),
                robot_yaw_rate_abs_, false)) {
          return true;
        }
        refreshing_entrance = true;
      } else if (alternate_view && !stalled) {
        return releaseEntrance(now, "alternate observation entrance unreachable; exploring again");
      }
      if (!refreshing_entrance) {
        if (!action.isDone()) move_base_.cancelGoal();
        goal_active_ = false;
        goal_kind_ = GoalKind::NONE;
        verification_.leaveEntrance();
        rejected_entrances_.push_back(current);
      }
    }

    if (rejected_entrances_.size() >= 4 || plan_stalled_entrances_ >= 2) {
      if (have_entrance_goal_) explorer_.visit(current);
      return releaseEntrance(now, plan_stalled_entrances_ >= 2
          ? "entrances unplannable; exploring from another view"
          : "four entrances failed; exploring from another view");
    }

    maze_planner::Point2 entrance;
    double yaw = maze_planner::parkingYaw(wall);
    if (maze_planner::selectFinishEntrance(grid, wall, footprint_, rejected_entrances_, &entrance,
          planner_collision_padding_, &robot, robot_yaw, verification_.needsAlternateView(),
          &map_, true)) {
      if (entrance_max_oblique_rad_ > 0.0 && !verification_.needsAlternateView()) {
        yaw = maze_planner::selectClearObliqueEntranceYaw(
            grid, wall, entrance, robot, entrance_max_oblique_rad_,
            footprint_, planner_collision_padding_);
      }
      entrance_unavailable_since_ = ros::Time();
      last_approach_update_ = now;
      if (refreshing_entrance &&
          !maze_planner::shouldRefreshEntranceGoal(
              maze_planner::norm(robot - current),
              maze_planner::norm(entrance - current),
              yawDifference(current_approach_yaw_, yaw),
              locked_target_.wall_valid,
              goal_update_distance_)) {
        return true;
      }
      if (state_ == State::OBSERVE) publishObservationTurn(0.0);
      have_entrance_goal_ = true;
      current_approach_goal_ = {entrance.x, entrance.y};
      current_approach_yaw_ = yaw;
      sendMoveBaseGoal(entrance.x, entrance.y, yaw, GoalKind::APPROACH);
      approach_progress_pose_ = robot;
      approach_progress_time_ = now;
      geometry_msgs::PoseStamped pose;
      pose.header.stamp = now;
      pose.header.frame_id = map_frame_;
      pose.pose.position.x = entrance.x;
      pose.pose.position.y = entrance.y;
      pose.pose.orientation = quaternionFromYaw(yaw);
      approach_goal_pub_.publish(pose);
      setState(State::APPROACH, "navigating to blue-marker entrance");
      return true;
    }

    if (refreshing_entrance) {
      last_approach_update_ = now;
      return true;
    }
    if (goal_active_ && goal_kind_ == GoalKind::SEARCH) {
      // Target entrance is not yet reachable/clear; keep executing the healthy
      // SEARCH exploration goal rather than canceling it and stopping in place.
      return false;
    }
    if (goal_active_) move_base_.cancelGoal();
    goal_active_ = false;
    goal_kind_ = GoalKind::NONE;
    if (state_ == State::OBSERVE) publishObservationTurn(0.0);
    if (entrance_unavailable_since_.isZero()) {
      entrance_unavailable_since_ = now;
      setState(State::APPROACH, "waiting for a clear blue-marker entrance");
    }
    if ((now - entrance_unavailable_since_).toSec() < target_lost_timeout_) return true;
    if (have_entrance_goal_) explorer_.visit(current);
    return releaseEntrance(now, "entrance unavailable; exploring again");
  }

  void localizeFinishWall(const maze_planner::Point2& camera, double bearing,
                          double range, TargetEstimate* estimate) {
    const double map_yaw = maze_planner::detail::gridOriginYaw(map_);
    double static_range = 0.0;
    maze_planner::Point2 hit;
    const bool static_hit = maze_planner::detail::raycastOccupiedWall(
        map_, map_yaw, camera.x, camera.y, bearing, max_target_range_, &static_range, &hit);
    const bool static_matches = static_hit && std::abs(static_range - range) <= .45 * range;

    std::vector<maze_planner::Point2> points;
    if (have_scan_ && std::abs((estimate->stamp - latest_scan_.header.stamp).toSec()) <= .25) {
      try {
        const auto transform = tf_buffer_.lookupTransform(
            map_frame_, latest_scan_.header.frame_id, latest_scan_.header.stamp);
        const auto& origin = transform.transform.translation;
        const double yaw = yawFromQuaternion(transform.transform.rotation);
        for (std::size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
          const double r = latest_scan_.ranges[i];
          if (!std::isfinite(r) || r <= latest_scan_.range_min ||
              r >= latest_scan_.range_max || r > max_target_range_) continue;
          const double a = yaw + latest_scan_.angle_min + i * latest_scan_.angle_increment;
          points.emplace_back(origin.x + r * std::cos(a), origin.y + r * std::sin(a));
        }
      } catch (const tf2::TransformException&) {
        // A synchronized scan may be unavailable while AMCL warms up.
      }
    }
    maze_planner::WallObservation wall;
    const double expected = static_matches ? static_range : range;
    const double tolerance = static_matches ? .23 : std::max(.25, .30 * range);
    if (maze_planner::fitTargetWall(points, camera, bearing, &wall,
                                    max_target_range_, expected, tolerance)) {
      hit = wall.marker;
      estimate->outward = wall.outward;
      estimate->wall_valid = true;
    } else if (static_matches) {
      // Fit a local patch around the ray hit so a neighboring side wall
      // cannot dominate the normal at a corner.
      std::vector<maze_planner::Point2> hits;
      for (int i = -24; i <= 24; ++i) {
        const double a = bearing + std::atan2(i * .018, static_range);
        double distance;
        maze_planner::Point2 side;
        if (maze_planner::detail::raycastOccupiedWall(
                map_, map_yaw, camera.x, camera.y, a, max_target_range_, &distance, &side) &&
            maze_planner::norm(side - hit) < .65)
          hits.push_back(side);
      }
      if (maze_planner::fitTargetWall(hits, camera, bearing, &wall,
                                      max_target_range_, static_range, .15)) {
        estimate->outward = wall.outward;
      } else {
        const double normal_yaw = maze_planner::detail::refineHeadingTowardWall(
            map_, map_yaw, camera.x, camera.y, bearing, max_target_range_);
        estimate->outward = {-std::cos(normal_yaw), -std::sin(normal_yaw)};
      }
      estimate->wall_valid = true;
    } else {
      return;
    }
    estimate->x = hit.x;
    estimate->y = hit.y;
  }

  // =========================================================================
  // Legacy Non-Competition Mode (preserved for standalone/mock compatibility)
  // =========================================================================

  void handleSearchState() {
    if (target_visible_) return;
    if (!goal_active_) {
      sendNextSearchGoal();
      return;
    }
    if (current_goal_is_course_ &&
        waypoint_pass_radius_ > 0.0 &&
        course_index_ + 1 < course_waypoints_.size()) {
      double rx = 0.0, ry = 0.0, ryaw = 0.0;
      if (robotPose(&rx, &ry, &ryaw) &&
          std::hypot(rx - course_waypoints_[course_index_].x,
                     ry - course_waypoints_[course_index_].y) <= waypoint_pass_radius_) {
        ++course_index_;
        sendNextSearchGoal();
        return;
      }
    }
    const actionlib::SimpleClientGoalState action_state = move_base_.getState();
    const bool timeout = (ros::Time::now() - goal_sent_time_).toSec() > search_goal_timeout_;
    if (action_state.isDone() || timeout) {
      if (timeout) move_base_.cancelGoal();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      const bool was_course_goal = current_goal_is_course_;
      if (was_course_goal) ++course_index_;
      if (!timeout && action_state == actionlib::SimpleClientGoalState::SUCCEEDED) {
        if (was_course_goal && course_index_ < course_waypoints_.size()) {
          sendNextSearchGoal();
        } else {
          waypoint_observation_start_time_ = ros::Time::now();
          setState(State::OBSERVE, was_course_goal && shouldHoldAtCourseEnd() ?
              "mapped course end reached; scanning for blue marker" :
              "search waypoint reached; observing for blue paper and black line");
        }
      } else if (was_course_goal && course_index_ >= course_waypoints_.size()) {
        setState(State::FAILED, "mapped course end could not be reached");
      } else {
        sendNextSearchGoal();
      }
    }
  }

  void handleObserveState() {
    if (target_visible_) return;
    if (shouldHoldAtCourseEnd()) return;
    const bool line_fresh = black_line_visible_ &&
        (ros::Time::now() - last_black_line_time_).toSec() <= black_line_timeout_;
    if (line_guidance_enabled_ && line_fresh &&
        (ros::Time::now() - last_line_scan_finish_time_).toSec() >=
            line_retrigger_cooldown_) {
      enterLineScan("black finish line confirmed at observation waypoint");
      return;
    }
    if ((ros::Time::now() - waypoint_observation_start_time_).toSec() >=
        waypoint_observation_time_) {
      setState(State::SEARCH, "no target at observation waypoint; continuing map fallback search");
      sendNextSearchGoal();
    }
  }

  void handleLineScanState() {
    if (target_visible_) return;
    if ((ros::Time::now() - line_scan_start_time_).toSec() < line_scan_hold_time_) return;
    last_line_scan_finish_time_ = ros::Time::now();
    black_line_visible_ = false;
    setState(State::SEARCH, "black-line scan timed out; resuming map fallback search");
    sendNextSearchGoal();
  }

  void handleAcquireState() {
    if ((ros::Time::now() - last_target_seen_time_).toSec() > target_lost_timeout_) {
      estimates_.clear();
      if (search_enabled_) {
        setState(State::SEARCH, "blue target lost before localization; resuming search");
        sendNextSearchGoal();
      } else {
        setState(State::WAIT_SYSTEM, "blue target lost; waiting in place");
      }
      return;
    }

    TargetEstimate stable;
    double stddev = 0.0;
    if (stableTarget(&stable, &stddev)) {
      if (visual_tracking_parking_enabled_ && visualParkingReached()) {
        finishMission();
        return;
      }
      if (!visual_tracking_parking_enabled_ && wall_parking_enabled_ &&
          robotInsideDetectedFinish()) {
        finishMission();
        return;
      }
      if (!sendApproachGoal(stable)) {
        setState(State::ACQUIRE, "target stable but no collision-free approach pose");
      }
    }
  }

  bool robotInsideDetectedFinish() {
    maze_planner::WallObservation wall;
    double x = 0.0, y = 0.0, yaw = 0.0;
    return targetWallInMap(&wall) && robotPose(&x, &y, &yaw) &&
           maze_planner::footprintInsideFinish(wall, maze_planner::Point2(x, y), yaw,
                                              footprint_);
  }

  void handleApproachState() {
    if (!goal_active_ || goal_kind_ != GoalKind::APPROACH) return;
    // The competition scores the whole vehicle inside the square, not its
    // distance from one nominal pose. Stop as soon as the currently observed
    // marker/wall and footprint establish that geometric condition.
    if (visual_tracking_parking_enabled_ && visualParkingReached()) {
      finishMission();
      return;
    }
    if (!visual_tracking_parking_enabled_ && wall_parking_enabled_ && current_goal_uses_wall_) {
      if (robotInsideDetectedFinish()) {
        finishMission();
        return;
      }
    }
    const actionlib::SimpleClientGoalState action_state = move_base_.getState();
    if (action_state == actionlib::SimpleClientGoalState::SUCCEEDED) {
      if (visual_tracking_parking_enabled_) {
        goal_active_ = false;
        goal_kind_ = GoalKind::NONE;
        estimates_.clear();
        current_visual_standoff_ = std::max(0.0, current_visual_standoff_ - visual_approach_step_);
        setState(State::ACQUIRE, "approach goal reached; visual thresholds unmet, planning closer");
        return;
      }
      if (wall_parking_enabled_) {
        maze_planner::WallObservation wall;
        double x = 0.0, y = 0.0, yaw = 0.0;
        const bool have_wall = current_goal_uses_wall_ && targetWallInMap(&wall);
        const bool have_pose = robotPose(&x, &y, &yaw);
        if (!have_wall || !have_pose ||
            !maze_planner::footprintInsideFinish(wall, maze_planner::Point2(x, y), yaw,
                                                footprint_)) {
          goal_active_ = false;
          goal_kind_ = GoalKind::NONE;
          estimates_.clear();
          setState(State::ACQUIRE, !have_wall ?
              "coarse goal reached; observing blue target and wall for parking" :
              "parking pose reached; refining estimated footprint and alignment");
          return;
        }
      }
      finishMission();
      return;
    }
    if (action_state.isDone()) {
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      if ((ros::Time::now() - last_target_seen_time_).toSec() <= target_lost_timeout_) {
        estimates_.clear();
        setState(State::ACQUIRE, "approach plan failed; re-estimating target");
      } else if (search_enabled_) {
        setState(State::SEARCH, "approach failed and target lost; resuming search");
        sendNextSearchGoal();
      } else {
        setState(State::FAILED, "move_base could not reach blue target approach pose");
      }
      return;
    }

    TargetEstimate stable;
    double stddev = 0.0;
    const double update_period = visual_tracking_parking_enabled_ ?
        visual_goal_update_period_ : goal_update_period_;
    if (stableTarget(&stable, &stddev) &&
        (ros::Time::now() - last_approach_update_).toSec() >= update_period) {
      sendApproachGoal(stable);
    }
  }

  void timerCb(const ros::TimerEvent&) {
    if (!enabled_ || state_ == State::IDLE || state_ == State::COMPLETE ||
        state_ == State::FAILED) return;
    if ((ros::Time::now() - mission_enable_time_).toSec() < start_delay_) {
      setState(State::WAIT_SYSTEM, "start delay active");
      return;
    }

    std::string not_ready_reason;
    if (!systemReady(&not_ready_reason)) {
      if (goal_active_) move_base_.cancelGoal();
      goal_active_ = false;
      goal_kind_ = GoalKind::NONE;
      setState(State::WAIT_SYSTEM, not_ready_reason);
      return;
    }

    if (competition_mode_) {
      runCompetition();
      return;
    }
    if (state_ == State::WAIT_SYSTEM) {
      if (target_visible_ && target_pose_valid_) {
        setState(State::ACQUIRE, "blue target already visible");
      } else if (shouldHoldAtCourseEnd()) {
        setState(State::OBSERVE, "mapped course end reached; scanning for blue marker");
      } else if (line_guidance_enabled_ && black_line_visible_ &&
                 (ros::Time::now() - last_black_line_time_).toSec() <=
                     black_line_timeout_) {
        enterLineScan("black finish line visible at mission start");
      } else if (search_enabled_) {
        generateSearchWaypoints();
        sendNextSearchGoal();
      } else {
        setState(State::ACQUIRE, "waiting in place for blue target");
      }
      return;
    }
    if (state_ == State::SEARCH) handleSearchState();
    else if (state_ == State::OBSERVE) handleObserveState();
    else if (state_ == State::LINE_SCAN) handleLineScanState();
    else if (state_ == State::ACQUIRE) handleAcquireState();
    else if (state_ == State::APPROACH) handleApproachState();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  MoveBaseClient move_base_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  ros::Subscriber observation_sub_;
  ros::Subscriber black_line_sub_;
  ros::Subscriber scan_sub_, planner_diagnostics_sub_;
  ros::Subscriber camera_info_sub_;
  ros::Subscriber map_sub_;
  ros::Subscriber amcl_sub_;
  ros::Subscriber joint_sub_;
  ros::Subscriber gimbal_connected_sub_;
  ros::Subscriber gimbal_ready_sub_;
  ros::Subscriber gimbal_locked_sub_;
  ros::Subscriber enable_sub_;
  ros::Subscriber terminal_sub_;
  ros::Subscriber costmap_sub_;
  ros::Publisher observe_cmd_pub_;
  ros::Publisher state_pub_;
  ros::Publisher target_pose_pub_, validated_observation_pub_;
  ros::Publisher approach_goal_pub_;
  ros::Publisher goal_reached_pub_;
  ros::ServiceClient tolerance_client_;
  ros::Timer timer_;

  bool competition_mode_{false}, explorer_started_{false}, target_locked_{false};
  nav_msgs::OccupancyGrid::ConstPtr costmap_;
  ros::Time costmap_received_, last_search_check_, entrance_unavailable_since_;
  ros::Time observe_since_, target_reacquire_after_, last_pose_time_;
  ros::Time plan_failure_since_, last_plan_failure_, frontier_progress_time_;
  ros::Time approach_progress_time_;
  ros::Time last_localization_good_time_;
  double last_robot_yaw_{0.0}, robot_yaw_rate_abs_{0.0};
  int plan_stalled_entrances_{0};
  // Plan-failure escape state (bounded, fully checked; see runPlanFailureEscape).
  bool escape_active_{false}, escape_grid_checked_{false}, escape_episode_started_{false};
  GoalKind escape_goal_kind_{GoalKind::NONE};
  double escape_goal_x_{0.0}, escape_goal_y_{0.0}, escape_goal_yaw_{0.0};
  double goal_x_{0.0}, goal_y_{0.0}, goal_yaw_{0.0};
  double escape_start_yaw_{0.0}, escape_reverse_m_{0.0};
  int escape_attempts_{0};
  ros::Time escape_start_, escape_last_tick_, escape_last_time_, escape_goal_stamp_;
  ros::Time escape_progress_time_;
  ros::Time approach_stage_start_;
  maze_planner::Point2 escape_start_pose_, escape_progress_pose_, escape_episode_origin_;
  stm32_bridge::SafetyFootprint escape_footprint_;
  maze_planner::Point2 frontier_progress_pose_, approach_progress_pose_;
  maze_planner::FinishTargetVerification verification_;
  maze_planner::FalseFinishTargets false_targets_;
  maze_planner::CorridorExplorer explorer_;
  maze_planner::Point2 origin_start_, frontier_;
  std::vector<maze_planner::Point2> rejected_entrances_;
  maze_planner::GimbalHistory gimbal_history_;
  stm32_bridge::BlueTargetObservation::ConstPtr pending_observation_;
  TargetEstimate locked_target_;
  bool terminal_active_{false}, advance_checked_{false}, have_entrance_goal_{false};
  double observe_heading_{0.0};
  int observe_direction_{1};

  bool auto_start_{false};
  double start_delay_{5.0};
  bool search_enabled_{true};
  bool require_localization_{true};
  bool require_gimbal_{false};
  bool require_camera_info_{false};
  std::string map_frame_{"map"};
  std::string base_frame_{"base_footprint"};
  double camera_x_{0.145};
  double camera_y_{0.0};
  double camera_z_{0.42}, min_target_z_{0.02}, max_target_z_{0.72};
  double gimbal_max_skew_{0.55}, planner_collision_padding_{0.025};
  double paper_height_{0.297};
  double fallback_hfov_deg_{70.0};
  double camera_pitch_offset_{0.0};
  double min_pixel_height_{18.0};
  double min_target_range_{0.45};
  double max_target_range_{8.0};
  int target_sample_count_{10};
  double target_sample_max_age_{1.5};
  double target_max_stddev_{0.30};
  double target_lost_timeout_{1.5};
  double approach_standoff_{0.65};
  double approach_clearance_{0.46};
  double goal_update_distance_{0.25};
  double goal_update_period_{2.0};
  double entrance_max_oblique_rad_{0.0};
  double map_target_margin_{.50};
  double search_spacing_{1.5};
  double search_clearance_{0.50};
  double search_goal_timeout_{30.0};
  int max_search_waypoints_{250};
  bool line_guidance_enabled_{true};
  bool prefer_forward_search_{false};
  bool acquire_target_in_navigation_{true};
  bool hold_at_course_end_{false};
  double waypoint_pass_radius_{0.0};
  double waypoint_observation_time_{3.0};
  double line_scan_hold_time_{10.0};
  double line_retrigger_cooldown_{12.0};
  double black_line_timeout_{0.6};
  bool wall_parking_enabled_{false};
  double wall_parking_standoff_{0.56};
  double wall_parking_xy_tolerance_{0.04};
  double wall_parking_yaw_tolerance_{0.08};
  bool visual_tracking_parking_enabled_{false};
  double visual_stop_area_ratio_{0.16};
  double visual_facing_tolerance_deg_{5.0};
  double visual_approach_standoff_{0.48};
  double visual_approach_step_{0.05};
  double visual_goal_xy_tolerance_{0.04};
  double visual_goal_yaw_tolerance_{0.08};
  double current_visual_standoff_{0.48};
  double visual_goal_update_period_{1.0};
  double previous_xy_tolerance_{0.12};
  double previous_yaw_tolerance_{0.12};
  double max_localization_position_stddev_{0.50};
  double max_localization_yaw_stddev_{0.50};

  State state_{State::IDLE};
  GoalKind goal_kind_{GoalKind::NONE};
  std::string state_reason_;
  bool enabled_{false};
  bool goal_active_{false};
  bool target_visible_{false};
  bool target_pose_valid_{false};
  bool black_line_visible_{false};
  bool have_map_{false};
  bool have_scan_{false};
  bool have_target_observation_{false};
  bool parking_tolerance_active_{false};
  bool current_goal_uses_wall_{false};
  bool current_goal_uses_visual_{false};
  bool have_camera_info_{false};
  bool have_amcl_{false};
  bool localization_good_{false};
  bool gimbal_connected_{false};
  bool gimbal_ready_{false};
  bool gimbal_locked_{false};
  double localization_position_stddev_{std::numeric_limits<double>::infinity()};
  double localization_yaw_stddev_{std::numeric_limits<double>::infinity()};
  double pan_angle_{0.0};
  double tilt_angle_{0.0};
  nav_msgs::OccupancyGrid map_;
  sensor_msgs::CameraInfo camera_info_;
  sensor_msgs::LaserScan latest_scan_;
  stm32_bridge::BlueTargetObservation latest_observation_;
  std::vector<maze_planner::Point2> footprint_;
  std::deque<TargetEstimate> estimates_;
  TargetEstimate latest_target_;
  std::vector<Point2D> search_waypoints_;
  std::vector<Point2D> course_waypoints_;
  std::size_t course_index_{0};
  bool current_goal_is_course_{false};
  std::size_t search_index_{0};
  Point2D current_approach_goal_;
  double current_approach_yaw_{0.0};
  ros::Time node_start_time_;
  ros::Time mission_enable_time_;
  ros::Time last_observation_time_;
  ros::Time last_scan_time_;
  ros::Time last_target_seen_time_;
  ros::Time last_joint_time_;
  ros::Time goal_sent_time_;
  ros::Time last_approach_update_;
  ros::Time last_black_line_time_;
  ros::Time waypoint_observation_start_time_;
  ros::Time line_scan_start_time_;
  ros::Time last_line_scan_finish_time_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "blue_goal_navigator");
  BlueGoalNavigator node;
  ros::spin();
  return 0;
}
