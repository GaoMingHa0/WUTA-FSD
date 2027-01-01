#include "path_generator/path_generator_node.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace path_generator
{
namespace
{
double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double yawFromPose(const geometry_msgs::msg::PoseStamped & pose)
{
  return yawFromQuaternion(pose.pose.orientation);
}

double longitudinalOffset(
  const geometry_msgs::msg::PoseStamped & pose,
  double yaw,
  const geometry_msgs::msg::Point & point)
{
  const double dx = point.x - pose.pose.position.x;
  const double dy = point.y - pose.pose.position.y;
  return std::cos(yaw) * dx + std::sin(yaw) * dy;
}

bool sameLaneGeometry(
  const autoware_msgs::msg::Lane & lhs,
  const autoware_msgs::msg::Lane & rhs)
{
  if (lhs.waypoints.size() != rhs.waypoints.size()) return false;
  for (std::size_t i = 0; i < lhs.waypoints.size(); ++i) {
    const auto & a = lhs.waypoints[i].pose.pose.position;
    const auto & b = rhs.waypoints[i].pose.pose.position;
    if (std::hypot(a.x - b.x, a.y - b.y) > 1e-6) return false;
  }
  return true;
}
}  // namespace

using State = wuta_msgs::msg::MissionState;

PathGeneratorNode::PathGeneratorNode(const rclcpp::NodeOptions & options)
: Node("path_generator_node", options)
{
  trackdrive_explore_max_velocity_ = declare_parameter(
    "trackdrive.speed.explore.max_velocity", trackdrive_explore_max_velocity_);
  trackdrive_explore_min_velocity_ = declare_parameter(
    "trackdrive.speed.explore.min_velocity", trackdrive_explore_min_velocity_);
  trackdrive_explore_lateral_accel_limit_ = declare_parameter(
    "trackdrive.speed.explore.lateral_accel_limit",
    trackdrive_explore_lateral_accel_limit_);
  trackdrive_race_lap2_max_velocity_ = declare_parameter(
    "trackdrive.speed.race.lap2_max_velocity", trackdrive_race_lap2_max_velocity_);
  trackdrive_race_lap3_max_velocity_ = declare_parameter(
    "trackdrive.speed.race.lap3_max_velocity", trackdrive_race_lap3_max_velocity_);
  trackdrive_race_min_velocity_ = declare_parameter(
    "trackdrive.speed.race.min_velocity", trackdrive_race_min_velocity_);
  trackdrive_race_lateral_accel_limit_ = declare_parameter(
    "trackdrive.speed.race.lateral_accel_limit", trackdrive_race_lateral_accel_limit_);
  trackdrive_launch_velocity_ = declare_parameter(
    "trackdrive.speed.launch.velocity", trackdrive_launch_velocity_);
  trackdrive_launch_distance_ = declare_parameter(
    "trackdrive.speed.launch.distance", trackdrive_launch_distance_);
  trackdrive_resample_spacing_ = declare_parameter(
    "trackdrive.path.resample_spacing", trackdrive_resample_spacing_);
  trackdrive_min_forward_target_ = declare_parameter(
    "trackdrive.path.min_forward_target", trackdrive_min_forward_target_);
  trackdrive_full_speed_forward_distance_ = declare_parameter(
    "trackdrive.path.full_speed_forward_distance", trackdrive_full_speed_forward_distance_);
  trackdrive_degraded_velocity_ = declare_parameter(
    "trackdrive.speed.degraded_velocity", trackdrive_degraded_velocity_);
  trackdrive_short_centerline_points_ = declare_parameter(
    "trackdrive.path.short_centerline_points", trackdrive_short_centerline_points_);
  trackdrive_confidence_slow_threshold_ = declare_parameter(
    "trackdrive.speed.confidence.slow_threshold", trackdrive_confidence_slow_threshold_);
  trackdrive_confidence_full_threshold_ = declare_parameter(
    "trackdrive.speed.confidence.full_threshold", trackdrive_confidence_full_threshold_);
  trackdrive_confidence_timeout_sec_ = declare_parameter(
    "trackdrive.speed.confidence.timeout_sec", trackdrive_confidence_timeout_sec_);
  trackdrive_global_horizon_distance_ = declare_parameter(
    "trackdrive.global.horizon_distance", trackdrive_global_horizon_distance_);
  trackdrive_global_reslice_remaining_distance_ = declare_parameter(
    "trackdrive.global.reslice_remaining_distance",
    trackdrive_global_reslice_remaining_distance_);
  trackdrive_global_search_points_ = declare_parameter(
    "trackdrive.global.search_points", trackdrive_global_search_points_);
  trackdrive_global_min_points_ = declare_parameter(
    "trackdrive.global.min_points", trackdrive_global_min_points_);
  trackdrive_global_publish_period_sec_ = declare_parameter(
    "trackdrive.global.publish_period_sec", trackdrive_global_publish_period_sec_);
  trackdrive_finish_brake_ = declare_parameter(
    "trackdrive.anchor.brake", trackdrive_finish_brake_);
  trackdrive_finish_stop_ = declare_parameter(
    "trackdrive.anchor.stop", trackdrive_finish_stop_);
  if (!(trackdrive_finish_brake_ >= 0.0 && trackdrive_finish_brake_ < trackdrive_finish_stop_ &&
        std::isfinite(trackdrive_finish_stop_))) {
    throw std::invalid_argument("Expected 0 <= trackdrive.anchor.brake < trackdrive.anchor.stop");
  }

  map_origin_.x = declare_parameter("map_origin.x", map_origin_.x);
  map_origin_.y = declare_parameter("map_origin.y", map_origin_.y);
  map_origin_.yaw = declare_parameter("map_origin.yaw", map_origin_.yaw);

  const auto read_anchor = [this](const std::string & prefix) {
      Anchor anchor;
      anchor.x = declare_parameter(prefix + ".x", anchor.x);
      anchor.y = declare_parameter(prefix + ".y", anchor.y);
      anchor.yaw = declare_parameter(prefix + ".yaw", anchor.yaw);
      if (!std::isfinite(anchor.x) || !std::isfinite(anchor.y) || !std::isfinite(anchor.yaw)) {
        throw std::invalid_argument(prefix + " must contain finite x/y/yaw");
      }
      return anchor;
    };

  const auto read_spacing = [this](const std::string & name, double & spacing) {
      spacing = declare_parameter(name, spacing);
      if (!std::isfinite(spacing) || spacing <= 0.0) {
        throw std::invalid_argument(name + " must be a positive finite value");
      }
    };

  skidpad_radius_ = declare_parameter("skidpad.geometry.radius", skidpad_radius_);
  skidpad_points_ = declare_parameter("skidpad.geometry.points", skidpad_points_);
  skidpad_crossing_ = read_anchor("skidpad.geometry.crossing");
  skidpad_entry_ = read_anchor("skidpad.anchor.entry");
  skidpad_brake_ = read_anchor("skidpad.anchor.brake");
  skidpad_stop_ = read_anchor("skidpad.anchor.stop");
  skidpad_velocity_ = declare_parameter("skidpad.speed.velocity", skidpad_velocity_);
  read_spacing("skidpad.path.spacing", skidpad_path_spacing_);

  skidpad_u_turn_enabled_ = declare_parameter("skidpad.u_turn_test.enabled", skidpad_u_turn_enabled_);
  skidpad_u_turn_straight_ = declare_parameter("skidpad.u_turn_test.straight_distance", skidpad_u_turn_straight_);
  skidpad_u_turn_radius_ = declare_parameter("skidpad.u_turn_test.radius", skidpad_u_turn_radius_);
  skidpad_u_turn_velocity_ = declare_parameter("skidpad.u_turn_test.velocity", skidpad_u_turn_velocity_);
  skidpad_u_turn_brake_distance_ = declare_parameter("skidpad.u_turn_test.brake_distance", skidpad_u_turn_brake_distance_);
  if (skidpad_u_turn_enabled_ &&
      (!std::isfinite(skidpad_u_turn_straight_) || skidpad_u_turn_straight_ <= 0.0 ||
       !std::isfinite(skidpad_u_turn_radius_) || skidpad_u_turn_radius_ <= 0.0 ||
       !std::isfinite(skidpad_u_turn_velocity_) || skidpad_u_turn_velocity_ <= 0.0 ||
       !std::isfinite(skidpad_u_turn_brake_distance_) || skidpad_u_turn_brake_distance_ <= 0.0 ||
       skidpad_u_turn_brake_distance_ > skidpad_u_turn_straight_ ||
       !std::isfinite(skidpad_entry_.x) || !std::isfinite(skidpad_entry_.y) ||
       !std::isfinite(skidpad_entry_.yaw))) {
    throw std::invalid_argument("Invalid skidpad.u_turn_test geometry/speed or entry anchor");
  }

  driven_trajectory_smoothing_alpha_ = declare_parameter(
    "driven_trajectory.smoothing_alpha", driven_trajectory_smoothing_alpha_);
  driven_trajectory_min_distance_ = declare_parameter(
    "driven_trajectory.min_distance", driven_trajectory_min_distance_);
  driven_trajectory_max_step_ = declare_parameter(
    "driven_trajectory.max_step", driven_trajectory_max_step_);
  driven_trajectory_display_window_m_ = declare_parameter(
    "driven_trajectory.display_window_m", driven_trajectory_display_window_m_);

  const auto read_frame = [this](const std::string & mission, std::string & frame) {
      frame = declare_parameter<std::string>(mission + ".anchor_frame", frame);
      if (frame != "start_pose" && frame != "map") {
        throw std::invalid_argument(mission + ".anchor_frame must be start_pose or map");
      }
    };
  read_frame("skidpad", skidpad_anchor_frame_);
  read_frame("acceleration", acceleration_anchor_frame_);
  read_frame("ebs", ebs_anchor_frame_);

  acceleration_entry_ = read_anchor("acceleration.anchor.entry");
  acceleration_brake_ = read_anchor("acceleration.anchor.brake");
  acceleration_stop_ = read_anchor("acceleration.anchor.stop");
  acceleration_velocity_ = declare_parameter(
    "acceleration.speed.velocity", acceleration_velocity_);
  read_spacing("acceleration.path.spacing", acceleration_path_spacing_);

  acceleration_use_cone_direction_ = declare_parameter(
    "acceleration.use_cone_direction", acceleration_use_cone_direction_);
  if (acceleration_use_cone_direction_ && (acceleration_anchor_frame_ != "start_pose" ||
    !std::isfinite(acceleration_entry_.x) || !std::isfinite(acceleration_brake_.x) ||
    !std::isfinite(acceleration_stop_.x) ||
    std::abs(acceleration_entry_.y) > 1e-6 || std::abs(acceleration_brake_.y) > 1e-6 ||
    std::abs(acceleration_stop_.y) > 1e-6 ||
    !std::isfinite(acceleration_entry_.y) || !std::isfinite(acceleration_brake_.y) ||
    !std::isfinite(acceleration_stop_.y) ||
    acceleration_brake_.x <= acceleration_entry_.x || acceleration_stop_.x <= acceleration_brake_.x)) {
    throw std::invalid_argument(
      "cone-directed acceleration requires start_pose and increasing collinear X anchors (Y=0)");
  }

  ebs_entry_ = read_anchor("ebs.anchor.entry");
  ebs_brake_ = read_anchor("ebs.anchor.brake");
  ebs_stop_ = read_anchor("ebs.anchor.stop");
  ebs_velocity_ = declare_parameter("ebs.speed.velocity", ebs_velocity_);
  read_spacing("ebs.path.spacing", ebs_path_spacing_);

  RCLCPP_INFO(
    get_logger(), "Map origin declared at (%.3f, %.3f, yaw=%.3f).",
    map_origin_.x, map_origin_.y, map_origin_.yaw);

  mission_sub_ = create_subscription<State>(
    "/system/mission_state", 10,
    std::bind(&PathGeneratorNode::onMissionState, this, std::placeholders::_1));

  centerline_sub_ = create_subscription<autoware_msgs::msg::Lane>(
    "/planning/centerline", 10,
    std::bind(&PathGeneratorNode::onCenterline, this, std::placeholders::_1));

  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/localization/pose", 10,
    std::bind(&PathGeneratorNode::onPose, this, std::placeholders::_1));

  const auto status_qos = rclcpp::QoS(1).reliable().transient_local();
  global_centerline_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/planning/global_centerline_ready", status_qos,
    std::bind(
      &PathGeneratorNode::onGlobalCenterlineReady, this, std::placeholders::_1));
  path_confidence_sub_ = create_subscription<std_msgs::msg::Float32>(
    "/planning/path_confidence", status_qos,
    std::bind(&PathGeneratorNode::onPathConfidence, this, std::placeholders::_1));
  localization_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/localization_ready", 10,
    std::bind(&PathGeneratorNode::onLocalizationReady, this, std::placeholders::_1));
  localization_confidence_sub_ = create_subscription<std_msgs::msg::Float32>(
    "/system/localization_confidence", 10,
    std::bind(
      &PathGeneratorNode::onLocalizationConfidence, this, std::placeholders::_1));
  lap_count_sub_ = create_subscription<std_msgs::msg::UInt32>(
    "/system/lap_count", status_qos,
    std::bind(&PathGeneratorNode::onLapCount, this, std::placeholders::_1));

  waypoints_pub_ = create_publisher<autoware_msgs::msg::Lane>("/planning/final_waypoints", 10);

  trajectory_viz_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/planning/driven_trajectory_viz",
    rclcpp::QoS(1).reliable().transient_local());

  RCLCPP_INFO(get_logger(), "PathGeneratorNode ready.");
}

void PathGeneratorNode::onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const auto t = now();
  const auto & p = msg->pose.position;
  const auto & q = msg->pose.orientation;
  const auto & stamp = msg->header.stamp;
  const bool continuous = referenceReady();
  pose_ready_ = msg->header.frame_id == "map" && std::isfinite(p.x) &&
    std::isfinite(p.y) && std::isfinite(p.z) &&
    std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01 &&
    stamp.sec >= 0 && stamp.nanosec < 1000000000u && pose_time_.accept(rclcpp::Time(stamp), t);
  if (!continuous || !pose_ready_) {
    global_progress_ready_ = false;
    cached_global_horizon_ready_ = false;
    trackdrive_launch_pose_ready_ = false;
  }
  if (!pose_ready_ || system_state_ == State::FINISH) return;

  current_pose_ = *msg;
  if (referenceReady()) updateTrackdriveLaunchDistance(*msg);

  geometry_msgs::msg::Point pt;
  pt.x = msg->pose.position.x;
  pt.y = msg->pose.position.y;
  pt.z = msg->pose.position.z;

  const bool trajectory_jump = trajectory_filter_ready_ &&
      std::hypot(pt.x - filtered_trajectory_point_.x,
        pt.y - filtered_trajectory_point_.y) >
        std::max(0.1, driven_trajectory_max_step_);
  if (trajectory_jump)
  {
    filtered_trajectory_point_ = pt;
    last_trajectory_point_ = pt;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring localization jump in driven-trajectory visualization.");
  }

  if (!trajectory_jump) {
    const double alpha = std::clamp(driven_trajectory_smoothing_alpha_, 0.0, 1.0);
    if (!trajectory_filter_ready_)
    {
      filtered_trajectory_point_ = pt;
      trajectory_filter_ready_ = true;
    }
    else
    {
      filtered_trajectory_point_.x += alpha * (pt.x - filtered_trajectory_point_.x);
      filtered_trajectory_point_.y += alpha * (pt.y - filtered_trajectory_point_.y);
      filtered_trajectory_point_.z += alpha * (pt.z - filtered_trajectory_point_.z);
    }

    const double min_distance = std::max(0.0, driven_trajectory_min_distance_);
    if (trajectory_.empty() || std::hypot(
          filtered_trajectory_point_.x - last_trajectory_point_.x,
          filtered_trajectory_point_.y - last_trajectory_point_.y) >= min_distance)
    {
      trajectory_.push_back(filtered_trajectory_point_);
      last_trajectory_point_ = filtered_trajectory_point_;

      const double window = std::max(0.0, driven_trajectory_display_window_m_);
      if (window > 0.0 && trajectory_.size() > 2) {
        double total = 0.0;
        std::size_t keep_from = trajectory_.size();
        for (std::size_t i = trajectory_.size(); i-- > 1; ) {
          total += std::hypot(
            trajectory_[i].x - trajectory_[i - 1].x,
            trajectory_[i].y - trajectory_[i - 1].y);
          keep_from = i - 1;
          if (total >= window) break;
        }
        if (keep_from > 0) {
          trajectory_.erase(trajectory_.begin(), trajectory_.begin() + keep_from);
        }
      }

      if (trajectory_.size() % 3 == 0)
      {
        publishTrajectory();
      }
    }
  }

  if (trackdriveFinishRequired()) {
    publishFinishPath();
    return;
  }

  if (global_trackdrive_lane_ready_ && referenceReady() &&
      !global_publish_time_.alive(std::max(0.02, trackdrive_global_publish_period_sec_))) {
    publishGlobalTrackdriveHorizon();
    global_publish_time_.touch();
  }
}

void PathGeneratorNode::onGlobalCenterlineReady(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  global_centerline_ready_ = msg->data;
  if (!global_centerline_ready_) {
    global_trackdrive_lane_ready_ = false;
    global_progress_ready_ = false;
    cached_global_horizon_ready_ = false;
  }
}

void PathGeneratorNode::onPathConfidence(
  const std_msgs::msg::Float32::SharedPtr msg)
{
  path_confidence_ = std::clamp(static_cast<double>(msg->data), 0.0, 1.0);
}

void PathGeneratorNode::onLocalizationReady(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  localization_ready_ = msg->data;
  if (localization_ready_) ready_time_.touch();
  else pose_ready_ = false;
}

void PathGeneratorNode::onLocalizationConfidence(
  const std_msgs::msg::Float32::SharedPtr msg)
{
  localization_confidence_ = std::clamp(
    static_cast<double>(msg->data), 0.0, 1.0);
}

void PathGeneratorNode::onLapCount(
  const std_msgs::msg::UInt32::SharedPtr msg)
{
  lap_count_ = msg->data;
  if (trackdriveFinishRequired()) publishFinishPath();
}

void PathGeneratorNode::onMissionState(const State::SharedPtr msg)
{
  const auto & stamp = msg->header.stamp;
  mission_valid_ = stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
    mission_time_.accept(rclcpp::Time(stamp), now());
  if (!mission_valid_) return;
  const bool was_active = trackdriveStateActive();
  const bool entering_idle = msg->state == State::IDLE && system_state_ != State::IDLE;
  const bool mission_changed = msg->mission_mode != mission_mode_;
  mission_mode_  = msg->mission_mode;
  system_state_  = msg->state;
  trackdrive_finish_laps_ = msg->trackdrive_finish_laps;
  if (!was_active && trackdriveStateActive()) {
    skidpad_path_ready_ = false;
    acceleration_path_ready_ = false;
    ebs_path_ready_ = false;
  }

  if (mission_changed || entering_idle) {
    acceleration_direction_.waypoints.clear();
    finish_origin_ = geometry_msgs::msg::PoseStamped{};
    trackdrive_finish_path_ = autoware_msgs::msg::Lane{};
    local_trackdrive_lane_ = autoware_msgs::msg::Lane{};
    local_line_time_.reset();
    lap_count_ = 0;
    skidpad_path_ready_ = false;
    acceleration_path_ready_ = false;
    ebs_path_ready_ = false;
    global_publish_time_.reset();
    global_trackdrive_lane_ready_ = false;
    global_progress_ready_ = false;
    cached_global_horizon_ready_ = false;
  }

  if (!referenceReady()) return;

  if (mission_mode_ == State::MISSION_SKIDPAD) {
    if (!skidpad_path_ready_) {
      Anchor reference;
      if (!resolvePathReference(skidpad_anchor_frame_, reference)) return;
      skidpad_path_ = skidpad_u_turn_enabled_
        ? generateUTurnTestPath() : generateSkidpadPath();
      transformFixedPath(skidpad_path_, reference);
      assignCurvature(skidpad_path_);
      skidpad_path_ready_ = true;
    }
    auto lane = skidpad_path_;
    lane.header.stamp    = now();
    lane.header.frame_id = "map";
    waypoints_pub_->publish(lane);
  } else if (mission_mode_ == State::MISSION_ACCELERATION) {
    if (!acceleration_path_ready_) {
      if (acceleration_use_cone_direction_) {
        autoware_msgs::msg::Lane pending;
        pending.header.frame_id = "map";
        pending.header.stamp = now();
        waypoints_pub_->publish(pending);
      }
      Anchor reference;
      if (!resolvePathReference(acceleration_anchor_frame_, reference)) return;
      if (acceleration_use_cone_direction_) {
        if (acceleration_direction_.waypoints.size() != 2 || !direction_time_.fresh(now(), 1.0)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Acceleration: waiting for stable bilateral cone direction; no heading-only fallback.");
          return;
        }
        const auto & a = acceleration_direction_.waypoints.front().pose.pose.position;
        const auto & b = acceleration_direction_.waypoints.back().pose.pose.position;
        const double yaw = std::atan2(b.y-a.y, b.x-a.x);
        const double delta = std::atan2(std::sin(yaw-reference.yaw), std::cos(yaw-reference.yaw));
        const double lateral = -std::sin(yaw)*(reference.x-a.x) + std::cos(yaw)*(reference.y-a.y);
        if (!std::isfinite(reference.x) || !std::isfinite(reference.y) ||
          !std::isfinite(lateral) || std::abs(delta) > 0.60 || std::abs(lateral) > 1.0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Acceleration direction rejected: heading delta=%.3f rad, start offset=%.3f m.", delta, lateral);
          return;
        }
        reference.x += std::sin(yaw)*lateral;
        reference.y -= std::cos(yaw)*lateral;
        reference.yaw = yaw;
      }
      acceleration_path_ = generateAccelerationPath();
      transformFixedPath(acceleration_path_, reference);
      assignCurvature(acceleration_path_);
      acceleration_path_ready_ = true;
    }
    auto lane = acceleration_path_;
    lane.header.stamp    = now();
    lane.header.frame_id = "map";
    waypoints_pub_->publish(lane);
  } else if (mission_mode_ == State::MISSION_EBS_TEST) {
    if (!ebs_path_ready_) {
      Anchor reference;
      if (!resolvePathReference(ebs_anchor_frame_, reference)) return;
      ebs_path_ = generateEbsTestPath();
      transformFixedPath(ebs_path_, reference);
      assignCurvature(ebs_path_);
      ebs_path_ready_ = true;
    }
    auto lane = ebs_path_;
    lane.header.stamp    = now();
    lane.header.frame_id = "map";
    waypoints_pub_->publish(lane);
  }
}

void PathGeneratorNode::onCenterline(const autoware_msgs::msg::Lane::SharedPtr msg)
{
  if (mission_mode_ == State::MISSION_ACCELERATION) {
    acceleration_direction_.waypoints.clear();
    if (msg->header.frame_id != "map" || msg->waypoints.size() != 2) return;
    const auto & a = msg->waypoints.front().pose.pose.position;
    const auto & b = msg->waypoints.back().pose.pose.position;
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
      std::hypot(b.x-a.x, b.y-a.y) < 1.0) return;
    acceleration_direction_ = *msg;
    const auto & stamp = msg->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
        !direction_time_.accept(rclcpp::Time(stamp), now(), 1.0)) {
      acceleration_direction_.waypoints.clear();
    }
    return;
  }
  if (mission_mode_ != State::MISSION_TRACKDRIVE) return;
  if (!trackdrive_finish_path_.waypoints.empty()) return;
  if (!trackdriveStateActive() || msg->header.frame_id != "map" || msg->waypoints.size() < 2) return;
  for (const auto & waypoint : msg->waypoints) {
    const auto & p = waypoint.pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
  }

  const bool short_centerline = msg->waypoints.size() <=
    static_cast<std::size_t>(std::max(2, trackdrive_short_centerline_points_));
  const bool closed_map_lane =
    system_state_ != State::EXPLORE &&
    msg->waypoints.size() >=
      static_cast<std::size_t>(std::max(3, trackdrive_global_min_points_));
  if (global_centerline_ready_ || closed_map_lane) {
    if (!sameLaneGeometry(global_trackdrive_lane_, *msg)) {
      cached_global_horizon_ready_ = false;
      global_progress_ready_ = false;
    }
    global_trackdrive_lane_ = *msg;
    global_trackdrive_lane_ready_ = msg->waypoints.size() >= 3;
    if (trackdriveFinishRequired()) {
      publishFinishPath();
      return;
    }
    if (global_trackdrive_lane_ready_ && referenceReady()) {
      publishGlobalTrackdriveHorizon();
    }
    return;
  }

  const auto & stamp = msg->header.stamp;
  if (!referenceReady() || stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
      !local_line_time_.accept(rclcpp::Time(stamp), now())) return;
  local_trackdrive_lane_ = *msg;
  if (trackdriveFinishRequired()) {
    publishFinishPath();
    return;
  }
  publishTrackdriveLane(*msg, short_centerline);
}

bool PathGeneratorNode::trackdriveFinishRequired() const
{
  return mission_mode_ == State::MISSION_TRACKDRIVE && trackdriveStateActive() &&
    trackdrive_finish_laps_ != 0 && lap_count_ >= trackdrive_finish_laps_;
}

void PathGeneratorNode::publishFinishPath()
{
  if (!referenceReady()) return;
  if (finish_origin_.header.frame_id.empty()) finish_origin_ = current_pose_;
  if (trackdrive_finish_path_.waypoints.empty()) {
    if (global_trackdrive_lane_ready_) {
      trackdrive_finish_path_ = buildTrackdriveFinishPath(global_trackdrive_lane_, true);
    } else if (local_line_time_.fresh(now())) {
      trackdrive_finish_path_ = buildTrackdriveFinishPath(local_trackdrive_lane_, false);
    }
  }
  auto lane = trackdrive_finish_path_;
  const double cap = trackdriveConfidenceCap();
  for (auto & wp : lane.waypoints) {
    wp.twist.twist.linear.x = std::min(cap, wp.twist.twist.linear.x);
  }
  lane.header.stamp = now();
  waypoints_pub_->publish(lane);
}

autoware_msgs::msg::Lane PathGeneratorNode::buildTrackdriveFinishPath(
  const autoware_msgs::msg::Lane & source, bool closed) const
{
  autoware_msgs::msg::Lane output;
  output.header.frame_id = "map";
  // 从冲线前几个顶点展开闭环，避免在接缝处截断或重置曲率。
  auto geometry = source;
  if (closed) {
    auto & ring = geometry.waypoints;
    const auto distance = [this](const auto & wp) {
      const auto & p = wp.pose.pose.position;
      return std::hypot(p.x - finish_origin_.pose.position.x, p.y - finish_origin_.pose.position.y);
    };
    const auto nearest = std::min_element(ring.begin(), ring.end(),
      [&](const auto & a, const auto & b) {return distance(a) < distance(b);});
    const auto start = (nearest - ring.begin() + ring.size() - std::min<std::size_t>(4, ring.size()/2)) % ring.size();
    std::rotate(ring.begin(), ring.begin() + start, ring.end());
    ring.push_back(ring.front());
  }
  auto lane = resampleTrackdriveLane(geometry);
  smoothTrackdriveLane(lane);
  applyTrackdriveSpeedProfile(lane);
  const auto & points = lane.waypoints;
  if (points.size() < 2) return output;
  const auto & position = finish_origin_.pose.position;
  const double yaw = yawFromPose(finish_origin_);
  std::size_t best = 0;
  double best_distance = std::numeric_limits<double>::max();
  double best_ratio = 0.0;
  const std::size_t segments = points.size() - 1;
  for (std::size_t i = 0; i < segments; ++i) {
    const auto & a = points[i].pose.pose.position;
    const auto & b = points[i + 1].pose.pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length2 = dx * dx + dy * dy;
    if (length2 < 1e-9 || dx * std::cos(yaw) + dy * std::sin(yaw) <= 0.0) continue;
    const double ratio = std::clamp(
      ((position.x - a.x) * dx + (position.y - a.y) * dy) / length2, 0.0, 1.0);
    const double x = a.x + ratio * dx, y = a.y + ratio * dy;
    const double distance = std::hypot(position.x-x, position.y-y);
    if (distance < best_distance) { best_distance = distance; best = i; best_ratio = ratio; }
  }
  if (best_distance > 2.0) return output;
  const double brake = trackdrive_finish_brake_, stop = trackdrive_finish_stop_;
  const double cap = trackdriveConfidenceCap();
  double brake_speed = 0.0;
  double walked = 0.0;
  for (std::size_t i = best; i < segments; ++i) {
    const auto & a = points[i].pose.pose.position;
    const auto & b = points[i + 1].pose.pose.position;
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < 1e-6) continue;
    if (i == best) walked = -best_ratio * length;
    const double end = walked + length;
    const auto append = [&](double s) {
      const double t = std::clamp((s - walked) / length, 0.0, 1.0);
      auto wp = points[i];
      wp.pose.pose.position.x += t * (b.x - a.x);
      wp.pose.pose.position.y += t * (b.y - a.y);
      double & v = wp.twist.twist.linear.x;
      v = std::min(cap, v + t * (points[i + 1].twist.twist.linear.x - v));
      if (s <= brake) {
        brake_speed = v;
      } else {
        const double limit = brake_speed * std::sqrt((stop - s) / (stop - brake));
        v = std::min({v, limit, output.waypoints.back().twist.twist.linear.x});
      }
      output.waypoints.push_back(wp);
    };
    if (i == best) append(0.0);
    if (brake > std::max(0.0, walked) && brake < end) append(brake);
    if (end >= stop - 1e-6) {
      append(stop);
      assignCurvature(output);
      return output;
    }
    if (end > 1e-6) append(end);
    walked = end;
  }
  return autoware_msgs::msg::Lane{};
}

void PathGeneratorNode::publishTrackdriveLane(
  const autoware_msgs::msg::Lane & source, bool short_source)
{
  auto lane = resampleTrackdriveLane(source);
  smoothTrackdriveLane(lane);
  applyTrackdriveSpeedProfile(lane);
  const double max_velocity = activeTrackdriveMaxVelocity();
  if (short_source) {
    const double velocity_cap = std::clamp(
      trackdrive_degraded_velocity_, 0.0, std::max(0.0, max_velocity));
    for (auto & waypoint : lane.waypoints) {
      waypoint.twist.twist.linear.x = std::min(waypoint.twist.twist.linear.x, velocity_cap);
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "Short Trackdrive centerline (%zu source waypoints); capping speed to %.2f m/s",
      source.waypoints.size(), velocity_cap);
  }

  double path_length = 0.0;
  for (std::size_t i = 1; i < lane.waypoints.size(); ++i) {
    const auto & previous = lane.waypoints[i - 1].pose.pose.position;
    const auto & current = lane.waypoints[i].pose.pose.position;
    path_length += std::hypot(current.x - previous.x, current.y - previous.y);
  }
  const double distance_ratio = std::clamp(
    path_length / std::max(1.0, trackdrive_full_speed_forward_distance_), 0.0, 1.0);
  const double distance_cap =
    activeTrackdriveMinVelocity() +
    distance_ratio * (max_velocity - activeTrackdriveMinVelocity());

  double effective_cap = std::min(distance_cap, trackdriveConfidenceCap());
  if (trackdrive_launch_active_ &&
      trackdrive_launch_traveled_ < std::max(0.0, trackdrive_launch_distance_) &&
      trackdrive_launch_velocity_ > 0.0)
  {
    effective_cap = std::min(effective_cap, trackdrive_launch_velocity_);
  }
  for (auto & waypoint : lane.waypoints) {
    waypoint.twist.twist.linear.x =
      std::min(waypoint.twist.twist.linear.x, effective_cap);
  }

  if (!lane.waypoints.empty() && lane.waypoints.back().twist.twist.linear.x <= 0.0) {
    waypoints_pub_->publish(autoware_msgs::msg::Lane{});
    return;
  }
  if (!trackdriveLaneHasForwardTarget(lane)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "Rejected reverse/no-forward Trackdrive lane (%zu waypoints)", lane.waypoints.size());
    return;
  }
  waypoints_pub_->publish(lane);
}

bool PathGeneratorNode::updateGlobalTrackdriveProgress()
{
  const auto & waypoints = global_trackdrive_lane_.waypoints;
  if (!pose_ready_ || waypoints.size() < 3) return false;
  const double yaw = yawFromPose(current_pose_);
  const double heading_x = std::cos(yaw);
  const double heading_y = std::sin(yaw);
  const auto candidate_score = [this, &waypoints, heading_x, heading_y](
      std::size_t index) {
      const auto & point = waypoints[index].pose.pose.position;
      const auto & next = waypoints[(index + 1) % waypoints.size()].pose.pose.position;
      const double distance = std::hypot(
        point.x - current_pose_.pose.position.x,
        point.y - current_pose_.pose.position.y);
      const double segment_length = std::hypot(next.x - point.x, next.y - point.y);
      const double alignment = segment_length < 1e-6
        ? -1.0
        : ((next.x - point.x) * heading_x + (next.y - point.y) * heading_y) /
          segment_length;
      return distance + 3.0 * (1.0 - alignment);
    };

  std::size_t best_index = 0;
  double best_score = std::numeric_limits<double>::max();
  if (!global_progress_ready_) {
    for (std::size_t index = 0; index < waypoints.size(); ++index) {
      const double score = candidate_score(index);
      if (score < best_score) {
        best_score = score;
        best_index = index;
      }
    }
  } else {
    const int backwards = 3;
    const int forwards = std::max(3, trackdrive_global_search_points_);
    const int count = static_cast<int>(waypoints.size());
    for (int offset = -backwards; offset <= forwards; ++offset) {
      const int wrapped =
        (static_cast<int>(global_progress_index_) + offset + count) % count;
      const auto index = static_cast<std::size_t>(wrapped);
      const double score = candidate_score(index);
      if (score < best_score) {
        best_score = score;
        best_index = index;
      }
    }
  }
  global_progress_index_ = best_index;
  global_progress_ready_ = true;
  return true;
}

double PathGeneratorNode::distanceToCachedHorizonEnd() const
{
  const auto & waypoints = global_trackdrive_lane_.waypoints;
  if (!cached_global_horizon_ready_ || waypoints.size() < 3) return 0.0;
  double distance = 0.0;
  std::size_t index = global_progress_index_;
  for (std::size_t step = 0; step < waypoints.size(); ++step) {
    if (index == cached_global_horizon_end_index_) return distance;
    const std::size_t next_index = (index + 1) % waypoints.size();
    const auto & current = waypoints[index].pose.pose.position;
    const auto & next = waypoints[next_index].pose.pose.position;
    distance += std::hypot(next.x - current.x, next.y - current.y);
    index = next_index;
  }
  return distance;
}

autoware_msgs::msg::Lane PathGeneratorNode::sliceGlobalTrackdriveHorizon()
{
  autoware_msgs::msg::Lane horizon;
  horizon.header = global_trackdrive_lane_.header;
  horizon.header.stamp = now();
  horizon.header.frame_id = "map";
  const auto & waypoints = global_trackdrive_lane_.waypoints;
  const std::size_t start_index = global_progress_index_;
  horizon.waypoints.push_back(waypoints[start_index]);
  double accumulated_distance = 0.0;
  std::size_t index = start_index;
  const double horizon_distance = std::max(5.0, trackdrive_global_horizon_distance_);
  for (std::size_t step = 1; step < waypoints.size(); ++step) {
    const std::size_t next_index = (index + 1) % waypoints.size();
    const auto & previous = waypoints[index].pose.pose.position;
    const auto & next = waypoints[next_index].pose.pose.position;
    accumulated_distance += std::hypot(next.x - previous.x, next.y - previous.y);
    horizon.waypoints.push_back(waypoints[next_index]);
    index = next_index;
    if (accumulated_distance >= horizon_distance && horizon.waypoints.size() >= 3) {
      break;
    }
  }
  cached_global_horizon_end_index_ = index;
  return horizon;
}

void PathGeneratorNode::publishGlobalTrackdriveHorizon()
{
  if (!updateGlobalTrackdriveProgress()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Frozen global centerline has no usable local horizon.");
    return;
  }
  const double remaining = distanceToCachedHorizonEnd();
  if (!cached_global_horizon_ready_ ||
      remaining < std::max(0.0, trackdrive_global_reslice_remaining_distance_)) {
    cached_global_horizon_ = sliceGlobalTrackdriveHorizon();
    cached_global_horizon_ready_ = true;
  } else {
    cached_global_horizon_.header = global_trackdrive_lane_.header;
    cached_global_horizon_.header.stamp = now();
    cached_global_horizon_.header.frame_id = "map";
  }
  if (cached_global_horizon_.waypoints.size() < 3) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Frozen global centerline has no usable local horizon.");
    return;
  }
  publishTrackdriveLane(cached_global_horizon_, false);
}

bool PathGeneratorNode::referenceReady() const
{
  const auto t = now();
  return trackdriveStateActive() && mission_valid_ && mission_time_.fresh(t) &&
    pose_ready_ && pose_time_.fresh(t) && localization_ready_ && ready_time_.alive();
}

bool PathGeneratorNode::trackdriveStateActive() const
{
  return system_state_ == State::EXPLORE ||
         system_state_ == State::MAPPING_DONE ||
         system_state_ == State::RACE;
}

double PathGeneratorNode::activeTrackdriveMaxVelocity() const
{
  if (system_state_ != State::RACE) {
    return std::max(0.0, trackdrive_explore_max_velocity_);
  }
  return std::max(
    0.0,
    lap_count_ <= 1 ? trackdrive_race_lap2_max_velocity_ : trackdrive_race_lap3_max_velocity_);
}

double PathGeneratorNode::activeTrackdriveMinVelocity() const
{
  const double max_velocity = activeTrackdriveMaxVelocity();
  const double requested = system_state_ == State::RACE
    ? trackdrive_race_min_velocity_
    : trackdrive_explore_min_velocity_;
  return std::clamp(requested, 0.0, max_velocity);
}

double PathGeneratorNode::activeTrackdriveLateralAccelLimit() const
{
  return system_state_ == State::RACE
    ? std::max(0.1, trackdrive_race_lateral_accel_limit_)
    : std::max(0.1, trackdrive_explore_lateral_accel_limit_);
}

double PathGeneratorNode::trackdriveConfidenceCap() const
{
  const double slow = std::clamp(trackdrive_confidence_slow_threshold_, 0.0, 1.0);
  const double full = std::max(slow + 1e-3,
    std::clamp(trackdrive_confidence_full_threshold_, 0.0, 1.0));
  const double scale = std::clamp((currentTrackdriveConfidence() - slow) / (full - slow), 0.0, 1.0);
  const double maximum = activeTrackdriveMaxVelocity();
  const double minimum = std::clamp(trackdrive_degraded_velocity_, 0.0, maximum);
  return minimum + scale * (maximum - minimum);
}

double PathGeneratorNode::currentTrackdriveConfidence() const
{
  if (!referenceReady() || !pose_time_.fresh(now(), std::max(0.05, trackdrive_confidence_timeout_sec_))) {
    return 0.0;
  }
  return std::min(
    std::clamp(path_confidence_, 0.0, 1.0),
    std::clamp(localization_confidence_, 0.0, 1.0));
}

void PathGeneratorNode::updateTrackdriveLaunchDistance(
  const geometry_msgs::msg::PoseStamped & pose)
{
  const bool launch_phase =
    mission_mode_ == State::MISSION_TRACKDRIVE && trackdriveStateActive();

  if (launch_phase && !trackdrive_launch_active_) {
    trackdrive_launch_active_ = true;
    trackdrive_launch_traveled_ = 0.0;
    trackdrive_launch_pose_ready_ = false;
  } else if (!launch_phase) {
    trackdrive_launch_active_ = false;
    trackdrive_launch_pose_ready_ = false;
  }
  if (!trackdrive_launch_active_) return;

  const auto & point = pose.pose.position;
  if (!trackdrive_launch_pose_ready_) {
    trackdrive_launch_last_point_ = point;
    trackdrive_launch_pose_ready_ = true;
    return;
  }

  const double step = std::hypot(
    point.x - trackdrive_launch_last_point_.x,
    point.y - trackdrive_launch_last_point_.y);
  trackdrive_launch_last_point_ = point;
  if (step > 5.0) return;
  trackdrive_launch_traveled_ += step;
}

autoware_msgs::msg::Lane PathGeneratorNode::resampleTrackdriveLane(
  const autoware_msgs::msg::Lane & input) const
{
  if (input.waypoints.size() < 2 || trackdrive_resample_spacing_ <= 0.05) {
    return input;
  }

  autoware_msgs::msg::Lane output;
  output.header = input.header;
  const double spacing = std::max(0.2, trackdrive_resample_spacing_);

  const auto append_point = [&output, this](
      const autoware_msgs::msg::Waypoint & source,
      double x, double y, double z, double yaw) {
    autoware_msgs::msg::Waypoint wp = source;
    wp.pose.pose.position.x = x;
    wp.pose.pose.position.y = y;
    wp.pose.pose.position.z = z;
    wp.pose.pose.orientation.x = 0.0;
    wp.pose.pose.orientation.y = 0.0;
    wp.pose.pose.orientation.z = std::sin(yaw * 0.5);
    wp.pose.pose.orientation.w = std::cos(yaw * 0.5);
    wp.twist.twist.linear.x = trackdrive_explore_max_velocity_;
    output.waypoints.push_back(wp);
  };

  for (std::size_t i = 0; i + 1 < input.waypoints.size(); ++i) {
    const auto & from = input.waypoints[i];
    const auto & to = input.waypoints[i + 1];
    const double x0 = from.pose.pose.position.x;
    const double y0 = from.pose.pose.position.y;
    const double z0 = from.pose.pose.position.z;
    const double x1 = to.pose.pose.position.x;
    const double y1 = to.pose.pose.position.y;
    const double z1 = to.pose.pose.position.z;
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    const double dz = z1 - z0;
    const double length = std::hypot(dx, dy);
    if (length < 1e-3) continue;

    const double yaw = std::atan2(dy, dx);
    const int segments = std::max(1, static_cast<int>(std::ceil(length / spacing)));
    for (int step = 0; step <= segments; ++step) {
      if (!output.waypoints.empty() && step == 0) continue;
      const double ratio = static_cast<double>(step) / segments;
      append_point(from, x0 + dx * ratio, y0 + dy * ratio, z0 + dz * ratio, yaw);
    }
  }
  return output;
}

void PathGeneratorNode::smoothTrackdriveLane(autoware_msgs::msg::Lane & lane) const
{
  auto & waypoints = lane.waypoints;
  if (waypoints.size() < 3) return;
  for (int pass = 0; pass < 3; ++pass) {
    for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
      const auto & previous = waypoints[i - 1].pose.pose.position;
      const auto & current = waypoints[i].pose.pose.position;
      const auto & next = waypoints[i + 1].pose.pose.position;
      waypoints[i].pose.pose.position.x =
        0.25 * previous.x + 0.50 * current.x + 0.25 * next.x;
      waypoints[i].pose.pose.position.y =
        0.25 * previous.y + 0.50 * current.y + 0.25 * next.y;
    }
  }
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const std::size_t prev_index = i == 0 ? 0 : i - 1;
    const std::size_t next_index = i + 1 >= waypoints.size() ? i : i + 1;
    const auto & previous = waypoints[prev_index].pose.pose.position;
    const auto & next = waypoints[next_index].pose.pose.position;
    const double yaw = std::atan2(next.y - previous.y, next.x - previous.x);
    waypoints[i].pose.pose.orientation.x = 0.0;
    waypoints[i].pose.pose.orientation.y = 0.0;
    waypoints[i].pose.pose.orientation.z = std::sin(yaw * 0.5);
    waypoints[i].pose.pose.orientation.w = std::cos(yaw * 0.5);
  }
}

void PathGeneratorNode::assignCurvature(autoware_msgs::msg::Lane & lane) const
{
  const auto & waypoints = lane.waypoints;
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const std::size_t prev_index = i == 0 ? 0 : i - 1;
    const std::size_t next_index = i + 1 >= waypoints.size() ? i : i + 1;
    const auto & prev = waypoints[prev_index].pose.pose.position;
    const auto & curr = waypoints[i].pose.pose.position;
    const auto & next = waypoints[next_index].pose.pose.position;
    const double ax = curr.x - prev.x;
    const double ay = curr.y - prev.y;
    const double bx = next.x - curr.x;
    const double by = next.y - curr.y;
    const double cx = next.x - prev.x;
    const double cy = next.y - prev.y;
    const double a = std::hypot(ax, ay);
    const double b = std::hypot(bx, by);
    const double c = std::hypot(cx, cy);
    double curvature = 0.0;
    if (a > 1e-3 && b > 1e-3 && c > 1e-3) {
      curvature = 2.0 * (ax * cy - ay * cx) / (a * b * c);
    }
    // 这里的 angular.z 是曲率 κ（1/m），不是横摆角速度 ω（rad/s）；左转为正。
    lane.waypoints[i].twist.twist.angular.z = curvature;
  }
}

void PathGeneratorNode::applyTrackdriveSpeedProfile(autoware_msgs::msg::Lane & lane) const
{
  if (lane.waypoints.empty()) return;

  const double max_velocity = activeTrackdriveMaxVelocity();
  const double min_velocity = activeTrackdriveMinVelocity();
  const double lateral_accel = activeTrackdriveLateralAccelLimit();

  if (lane.waypoints.size() < 3 || max_velocity <= 0.0) {
    for (auto & wp : lane.waypoints) {
      wp.twist.twist.linear.x = max_velocity;
      wp.twist.twist.angular.z = 0.0;
    }
    return;
  }

  for (std::size_t i = 0; i < lane.waypoints.size(); ++i) {
    const std::size_t prev_index = (i == 0) ? 0 : i - 1;
    const std::size_t next_index = (i + 1 >= lane.waypoints.size())
      ? lane.waypoints.size() - 1
      : i + 1;

    const auto & prev = lane.waypoints[prev_index].pose.pose.position;
    const auto & curr = lane.waypoints[i].pose.pose.position;
    const auto & next = lane.waypoints[next_index].pose.pose.position;

    const double ax = curr.x - prev.x;
    const double ay = curr.y - prev.y;
    const double bx = next.x - curr.x;
    const double by = next.y - curr.y;
    const double cx = next.x - prev.x;
    const double cy = next.y - prev.y;

    const double a = std::hypot(ax, ay);
    const double b = std::hypot(bx, by);
    const double c = std::hypot(cx, cy);
    double target_velocity = max_velocity;
    double signed_curvature = 0.0;

    if (a > 1e-3 && b > 1e-3 && c > 1e-3) {
      signed_curvature = 2.0 * (ax * cy - ay * cx) / (a * b * c);
      const double curvature = std::abs(signed_curvature);
      if (curvature > 1e-4) {
        target_velocity = std::sqrt(lateral_accel / curvature);
      }
    }

    // 这里的 angular.z 是曲率 κ（1/m），不是横摆角速度 ω（rad/s）；左转为正。
    lane.waypoints[i].twist.twist.angular.z = signed_curvature;
    lane.waypoints[i].twist.twist.linear.x =
      std::clamp(target_velocity, min_velocity, max_velocity);
  }
}

bool PathGeneratorNode::trackdriveLaneHasForwardTarget(
  const autoware_msgs::msg::Lane & lane) const
{
  if (!referenceReady() || lane.waypoints.empty()) {
    return false;
  }

  const double yaw = yawFromPose(current_pose_);
  const double min_forward = std::max(0.0, trackdrive_min_forward_target_);
  for (const auto & wp : lane.waypoints) {
    if (longitudinalOffset(current_pose_, yaw, wp.pose.pose.position) > min_forward) {
      return true;
    }
  }
  return false;
}

std::string PathGeneratorNode::missionName() const
{
  switch (mission_mode_) {
    case State::MISSION_TRACKDRIVE:   return "trackdrive";
    case State::MISSION_SKIDPAD:      return "skidpad";
    case State::MISSION_ACCELERATION: return "acceleration";
    case State::MISSION_INSPECTION:   return "inspection";
    case State::MISSION_EBS_TEST:     return "ebs_test";
    default:                          return "unknown";
  }
}

autoware_msgs::msg::Lane PathGeneratorNode::generateUTurnTestPath() const
{
  autoware_msgs::msg::Lane lane;
  const double c = std::cos(skidpad_entry_.yaw);
  const double s = std::sin(skidpad_entry_.yaw);
  const auto to_map = [this, c, s](double x, double y, double yaw) {
      return Anchor{skidpad_entry_.x + x*c - y*s,
        skidpad_entry_.y + x*s + y*c, skidpad_entry_.yaw + yaw};
    };
  const double length = skidpad_u_turn_straight_;
  const double radius = skidpad_u_turn_radius_;
  const double speed = skidpad_u_turn_velocity_;
  const Anchor turn_start = to_map(length, 0.0, 0.0);
  const Anchor turn_end = to_map(length, 2.0*radius, M_PI);
  const Anchor brake = to_map(skidpad_u_turn_brake_distance_, 2.0*radius, M_PI);
  const Anchor stop = to_map(0.0, 2.0*radius, M_PI);
  appendSegment(lane, skidpad_entry_, turn_start, speed, speed,
    skidpad_path_spacing_);

  const int arc_segments = std::max(8,
    static_cast<int>(std::ceil(M_PI * radius / skidpad_path_spacing_)));
  for (int i = 1; i <= arc_segments; ++i) {
    const double angle = -M_PI_2 + M_PI*i/arc_segments;
    const Anchor point = i == arc_segments ? turn_end :
      to_map(length + radius*std::cos(angle), radius + radius*std::sin(angle),
        angle + M_PI_2);
    autoware_msgs::msg::Waypoint wp;
    wp.pose.pose.position.x = point.x;
    wp.pose.pose.position.y = point.y;
    wp.pose.pose.orientation.z = std::sin(point.yaw*0.5);
    wp.pose.pose.orientation.w = std::cos(point.yaw*0.5);
    wp.twist.twist.linear.x = speed;
    lane.waypoints.push_back(wp);
  }
  appendSegment(lane, turn_end, brake, speed, speed, skidpad_path_spacing_, true);
  appendSegment(lane, brake, stop, speed, 0.0, skidpad_path_spacing_, true);
  RCLCPP_INFO(get_logger(),
    "Fixed left U-turn test: straight=%.2fm radius=%.2fm speed=%.2fm/s "
    "stop=(%.2f, %.2f), %zu waypoints", length, radius, speed,
    stop.x, stop.y, lane.waypoints.size());
  return lane;
}

autoware_msgs::msg::Lane PathGeneratorNode::generateSkidpadPath() const
{
  autoware_msgs::msg::Lane lane;

  const double c = std::cos(skidpad_crossing_.yaw);
  const double s = std::sin(skidpad_crossing_.yaw);
  const auto to_map = [this, c, s](double local_x, double local_y, double local_yaw,
                                    autoware_msgs::msg::Waypoint & wp) {
    wp.pose.pose.position.x = skidpad_crossing_.x + local_x * c - local_y * s;
    wp.pose.pose.position.y = skidpad_crossing_.y + local_x * s + local_y * c;
    wp.pose.pose.position.z = 0.0;
    const double yaw = skidpad_crossing_.yaw + local_yaw;
    wp.pose.pose.orientation.z = std::sin(yaw * 0.5);
    wp.pose.pose.orientation.w = std::cos(yaw * 0.5);
  };

  const auto append_waypoint = [&lane, &to_map](
    double local_x, double local_y, double local_yaw, double velocity) {
      autoware_msgs::msg::Waypoint wp;
      to_map(local_x, local_y, local_yaw, wp);
      wp.twist.twist.linear.x = velocity;
      lane.waypoints.push_back(wp);
    };

  const int circle_points = std::max(8, skidpad_points_);
  const double d_theta = 2.0 * M_PI / circle_points;

  appendSegment(lane, skidpad_entry_, skidpad_crossing_,
    skidpad_velocity_, skidpad_velocity_, skidpad_path_spacing_);

  for (int lap = 0; lap < 2; ++lap) {
    for (int i = 1; i <= circle_points; ++i) {
      const double theta = M_PI_2 - i * d_theta;  // 顺时针，起点为交叉点
      append_waypoint(skidpad_radius_ * std::cos(theta),
        -skidpad_radius_ + skidpad_radius_ * std::sin(theta),
        std::atan2(-std::cos(theta), std::sin(theta)),
        skidpad_velocity_);
    }
  }

  for (int lap = 0; lap < 2; ++lap) {
    for (int i = 1; i <= circle_points; ++i) {
      const double theta = -M_PI_2 + i * d_theta;  // 逆时针
      append_waypoint(skidpad_radius_ * std::cos(theta),
        skidpad_radius_ + skidpad_radius_ * std::sin(theta),
        std::atan2(std::cos(theta), -std::sin(theta)),
        skidpad_velocity_);
    }
  }

  appendSegment(lane, skidpad_crossing_, skidpad_brake_,
    skidpad_velocity_, skidpad_velocity_, skidpad_path_spacing_, true);
  appendSegment(lane, skidpad_brake_, skidpad_stop_,
    skidpad_velocity_, 0.0, skidpad_path_spacing_, true);

  RCLCPP_INFO(get_logger(),
    "Fixed skidpad path generated: entry->crossing, right lap 1/2, left lap 3/4, "
    "brake->stop exit (%zu waypoints)", lane.waypoints.size());
  return lane;
}

void PathGeneratorNode::appendSegment(
  autoware_msgs::msg::Lane & lane, const Anchor & from, const Anchor & to,
  double v_start, double v_end, double spacing, bool skip_first) const
{
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double length = std::hypot(dx, dy);
  if (length < 1e-6) {
    return;
  }

  const double heading = std::atan2(dy, dx);
  const auto yaw_delta = [](double a, double b) {
      double d = a - b;
      while (d > M_PI) d -= 2.0 * M_PI;
      while (d < -M_PI) d += 2.0 * M_PI;
      return d;
    };
  constexpr double kYawTolerance = 0.175;  // ~10°
  if (std::abs(yaw_delta(heading, from.yaw)) > kYawTolerance ||
      std::abs(yaw_delta(heading, to.yaw)) > kYawTolerance)
  {
    RCLCPP_WARN(get_logger(),
      "锚点朝向与线段方向不一致：heading=%.3f rad, from=(%.2f, %.2f, yaw=%.3f), "
      "to=(%.2f, %.2f, yaw=%.3f)（以线段方向为准）",
      heading, from.x, from.y, from.yaw, to.x, to.y, to.yaw);
  }

  const int segments = std::max(1, static_cast<int>(std::ceil(length / spacing)));
  for (int i = skip_first ? 1 : 0; i <= segments; ++i) {
    const double ratio = static_cast<double>(i) / segments;
    const double v_sq = v_start * v_start +
      (v_end * v_end - v_start * v_start) * ratio;

    autoware_msgs::msg::Waypoint wp;
    wp.pose.pose.position.x = from.x + dx * ratio;
    wp.pose.pose.position.y = from.y + dy * ratio;
    wp.pose.pose.position.z = 0.0;
    wp.pose.pose.orientation.z = std::sin(heading * 0.5);
    wp.pose.pose.orientation.w = std::cos(heading * 0.5);
    wp.twist.twist.linear.x = std::sqrt(std::max(0.0, v_sq));
    lane.waypoints.push_back(wp);
  }
}

bool PathGeneratorNode::resolvePathReference(const std::string & frame, Anchor & reference)
{
  reference = {};
  if (frame == "map") return true;
  const auto & q = current_pose_.pose.orientation;
  const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!referenceReady()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Waiting for fresh valid map localization before anchoring %s path.",
      missionName().c_str());
    return false;
  }
  auto rotation = q;
  const double norm = std::sqrt(norm2);
  rotation.x /= norm; rotation.y /= norm; rotation.z /= norm; rotation.w /= norm;
  reference = {current_pose_.pose.position.x, current_pose_.pose.position.y,
    yawFromQuaternion(rotation)};
  return true;
}

void PathGeneratorNode::transformFixedPath(autoware_msgs::msg::Lane & lane,
  const Anchor & reference) const
{
  const double c = std::cos(reference.yaw);
  const double s = std::sin(reference.yaw);
  for (auto & waypoint : lane.waypoints) {
    auto & pose = waypoint.pose.pose;
    const double x = pose.position.x;
    const double y = pose.position.y;
    pose.position.x = reference.x + c*x - s*y;
    pose.position.y = reference.y + s*x + c*y;
    const double yaw = yawFromQuaternion(pose.orientation) + reference.yaw;
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = std::sin(yaw*0.5);
    pose.orientation.w = std::cos(yaw*0.5);
  }
  RCLCPP_INFO(get_logger(),
    "Fixed %s path anchored: reference=(%.3f, %.3f, yaw=%.3f rad), %zu map waypoints",
    missionName().c_str(), reference.x, reference.y, reference.yaw, lane.waypoints.size());
}

autoware_msgs::msg::Lane PathGeneratorNode::generateAccelerationPath() const
{
  autoware_msgs::msg::Lane lane;
  const Anchor & entry = acceleration_entry_;
  const Anchor & brake = acceleration_brake_;
  const Anchor & stop = acceleration_stop_;
  appendSegment(lane, entry, brake,
    acceleration_velocity_, acceleration_velocity_, acceleration_path_spacing_);
  appendSegment(lane, brake, stop,
    acceleration_velocity_, 0.0, acceleration_path_spacing_, true);

  RCLCPP_INFO(get_logger(),
    "Acceleration path generated in %s coordinates: "
    "entry=(%.2f, %.2f) brake=(%.2f, %.2f) stop=(%.2f, %.2f) (%zu waypoints)",
    acceleration_anchor_frame_.c_str(),
    entry.x, entry.y, brake.x, brake.y, stop.x, stop.y, lane.waypoints.size());
  return lane;
}

autoware_msgs::msg::Lane PathGeneratorNode::generateEbsTestPath() const
{
  autoware_msgs::msg::Lane lane;
  appendSegment(lane, ebs_entry_, ebs_brake_,
    ebs_velocity_, ebs_velocity_, ebs_path_spacing_);
  appendSegment(lane, ebs_brake_, ebs_stop_,
    ebs_velocity_, 0.0, ebs_path_spacing_, true);

  RCLCPP_INFO(get_logger(),
    "Fixed EBS path generated: entry=(%.2f, %.2f) brake=(%.2f, %.2f) stop=(%.2f, %.2f) (%zu waypoints)",
    ebs_entry_.x, ebs_entry_.y, ebs_brake_.x, ebs_brake_.y,
    ebs_stop_.x, ebs_stop_.y, lane.waypoints.size());
  return lane;
}

void PathGeneratorNode::publishTrajectory()
{
  if (trajectory_.size() < 2) return;

  visualization_msgs::msg::MarkerArray arr;

  visualization_msgs::msg::Marker line;
  line.header.frame_id = "map";
  line.header.stamp    = now();
  line.ns     = "driven_trajectory";
  line.id     = 0;
  line.type   = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.06;
  line.color.r = 1.0f;
  line.color.g = 0.85f;
  line.color.b = 0.0f;
  line.color.a = 0.9f;
  line.points = trajectory_;

  arr.markers.push_back(line);
  trajectory_viz_pub_->publish(arr);
}

}  // namespace path_generator

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<path_generator::PathGeneratorNode>());
  rclcpp::shutdown();
  return 0;
}
