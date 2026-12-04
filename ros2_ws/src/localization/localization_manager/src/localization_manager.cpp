#include "localization_manager/localization_manager.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace localization_manager
{

using MissionState = wuta_msgs::msg::MissionState;

namespace
{

bool poseIsFinite(const geometry_msgs::msg::Pose & pose)
{
  return std::isfinite(pose.position.x) &&
         std::isfinite(pose.position.y) &&
         std::isfinite(pose.position.z) &&
         std::isfinite(pose.orientation.x) &&
         std::isfinite(pose.orientation.y) &&
         std::isfinite(pose.orientation.z) &&
         std::isfinite(pose.orientation.w);
}

}  // namespace

LocalizationManager::LocalizationManager(const rclcpp::NodeOptions & options)
: Node("localization_manager", options)
{
  min_localization_confidence_ = declare_parameter(
    "min_localization_confidence", min_localization_confidence_);
  localization_timeout_sec_ = declare_parameter(
    "localization_timeout_sec", localization_timeout_sec_);
  prefer_ndt_in_race_ = declare_parameter(
    "prefer_ndt_in_race", prefer_ndt_in_race_);
  lap_min_duration_sec_ = declare_parameter(
    "lap_min_duration_sec", lap_min_duration_sec_);
  lap_min_distance_ = declare_parameter("lap_min_distance", lap_min_distance_);
  lap_arm_distance_ = declare_parameter("lap_arm_distance", lap_arm_distance_);
  lap_line_half_width_ = declare_parameter(
    "lap_line_half_width", lap_line_half_width_);
  lap_heading_tolerance_deg_ = declare_parameter(
    "lap_heading_tolerance_deg", lap_heading_tolerance_deg_);

  // Subscriptions
  mission_sub_ = create_subscription<MissionState>(
    "/system/mission_state", 10,
    std::bind(&LocalizationManager::onMissionState, this, std::placeholders::_1));

  // EKF output (robot_localization) — active in EXPLORE mode
  ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 10,
    std::bind(&LocalizationManager::onEkfOdom, this, std::placeholders::_1));

  // NDT output — active in RACE mode
  ndt_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/ndt/pose", 10,
    std::bind(&LocalizationManager::onNdtPose, this, std::placeholders::_1));

  // Prior-map availability only matters when NDT is selected.
  map_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ndt/map_ready", 10,
    std::bind(&LocalizationManager::onNdtMapReady, this, std::placeholders::_1));

  // Publishers
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  pose_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 10);
  ready_pub_ = create_publisher<std_msgs::msg::Bool>("/system/localization_ready", 10);
  confidence_pub_ = create_publisher<std_msgs::msg::Float32>(
    "/system/localization_confidence", 10);
  lap_count_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/system/lap_count", latched_qos);
  mode_pub_ = create_publisher<std_msgs::msg::UInt8>(
    "/system/localization_mode", latched_qos);

  // Pose sources are event-driven; this timer only expires a stale conclusion.
  ready_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&LocalizationManager::onReadyTimer, this));

  std_msgs::msg::UInt8 mode_msg;
  mode_msg.data = active_mode_;
  mode_pub_->publish(mode_msg);
  publishLapCount();

  RCLCPP_INFO(get_logger(), "LocalizationManager ready. Default mode: KISS-ICP + EKF");
}

void LocalizationManager::onMissionState(const MissionState::SharedPtr msg)
{
  const uint8_t previous_state = system_state_;
  mission_mode_ = msg->mission_mode;
  system_state_ = msg->state;

  updateLocalizationMode();

  if (system_state_ == MissionState::FINISH ||
      system_state_ == MissionState::EMERGENCY)
  {
    publishLocalizationStatus(false, 0.0);
  }

  // Entering EXPLORE starts a fresh formal lap count for Trackdrive.
  if (system_state_ == MissionState::EXPLORE &&
      previous_state != MissionState::EXPLORE &&
      mission_mode_ == MissionState::MISSION_TRACKDRIVE)
  {
    resetLapCounter();
  }
}

void LocalizationManager::updateLocalizationMode()
{
  const bool use_ndt =
    prefer_ndt_in_race_ &&
    system_state_ == MissionState::RACE &&
    ndt_map_ready_;
  const uint8_t desired_mode = use_ndt
    ? MissionState::LOC_NDT
    : MissionState::LOC_KISS_ICP;
  if (desired_mode == active_mode_) return;

  active_mode_ = desired_mode;
  std_msgs::msg::UInt8 mode_msg;
  mode_msg.data = active_mode_;
  mode_pub_->publish(mode_msg);

  if (active_mode_ == MissionState::LOC_KISS_ICP) {
    RCLCPP_INFO(get_logger(), "Localization mode: KISS-ICP + EKF");
  } else {
    RCLCPP_INFO(get_logger(), "Localization mode: NDT map matching");
  }
}

void LocalizationManager::onEkfOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (active_mode_ != MissionState::LOC_KISS_ICP) return;
  if (system_state_ == MissionState::FINISH) return;
  // 急停后车辆仍在制动滑行：继续转发位姿供 driven trajectory 绘制，
  // 但定位不重新标记为可用（进入 EMERGENCY 时已置为不可用）。
  const bool emergency = system_state_ == MissionState::EMERGENCY;

  const bool covariance_is_finite =
    std::isfinite(msg->pose.covariance[0]) &&
    std::isfinite(msg->pose.covariance[7]) &&
    std::isfinite(msg->pose.covariance[35]);
  if (!poseIsFinite(msg->pose.pose) || !covariance_is_finite) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Rejecting non-finite EKF output; localization marked unavailable.");
    publishLocalizationStatus(false, 0.0);
    return;
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header = msg->header;
  pose.header.frame_id = "map";
  pose.pose = msg->pose.pose;

  const double position_variance = std::max(
    0.0, msg->pose.covariance[0] + msg->pose.covariance[7]);
  const double yaw_variance = std::max(0.0, msg->pose.covariance[35]);
  const double confidence = std::clamp(
    std::exp(-0.5 * position_variance - 2.0 * yaw_variance), 0.0, 1.0);

  pose_seen_ = true;
  last_pose_received_at_ = now();
  localization_confidence_ = confidence;
  updateLapCounter(pose);
  pose_pub_->publish(pose);

  if (emergency) {
    updateLocalizationStatus();
    return;
  }
  updateLocalizationStatus(true);
}

void LocalizationManager::onNdtPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (active_mode_ != MissionState::LOC_NDT) return;
  if (system_state_ == MissionState::FINISH) return;
  // 急停后仍转发位姿供 driven trajectory 绘制，定位保持不可用
  const bool emergency = system_state_ == MissionState::EMERGENCY;
  if (!poseIsFinite(msg->pose)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Rejecting non-finite NDT pose; localization marked unavailable.");
    publishLocalizationStatus(false, 0.0);
    return;
  }

  pose_seen_ = true;
  last_pose_received_at_ = now();
  // PoseStamped carries no covariance. NDT convergence gating remains inside
  // ndt_localization; a published pose is treated as accepted here.
  localization_confidence_ = 1.0;
  updateLapCounter(*msg);
  pose_pub_->publish(*msg);

  if (emergency) {
    updateLocalizationStatus();
    return;
  }
  updateLocalizationStatus(true);
}

void LocalizationManager::onNdtMapReady(const std_msgs::msg::Bool::SharedPtr msg)
{
  ndt_map_ready_ = msg->data;
  updateLocalizationMode();
  updateLocalizationStatus();
}

void LocalizationManager::onReadyTimer()
{
  updateLocalizationStatus();
}

void LocalizationManager::updateLocalizationStatus(bool force)
{
  const double age = pose_seen_
    ? (now() - last_pose_received_at_).seconds()
    : -1.0;
  const bool fresh = age >= 0.0 &&
    age <= std::max(0.05, localization_timeout_sec_);
  const bool confidence_ok = localization_confidence_ >=
    std::clamp(min_localization_confidence_, 0.0, 1.0);
  // When NDT is preferred, RACE entry and RACE running require the prior map.
  const bool ndt_required = prefer_ndt_in_race_ &&
    (system_state_ == MissionState::MAPPING_DONE ||
     system_state_ == MissionState::RACE);
  const bool ndt_ok = !ndt_required || ndt_map_ready_;

  const bool active = pose_seen_ &&
    system_state_ != MissionState::FINISH &&
    system_state_ != MissionState::EMERGENCY;
  const bool ready = active && fresh && confidence_ok && ndt_ok;
  const double confidence = ready
    ? std::clamp(localization_confidence_, 0.0, 1.0)
    : 0.0;

  if (force || !published_ready_valid_ || ready != published_ready_ ||
      std::abs(confidence - published_confidence_) > 1e-6)
  {
    publishLocalizationStatus(ready, confidence);
  }
}

void LocalizationManager::publishLocalizationStatus(bool ready, double confidence)
{
  std_msgs::msg::Bool ready_msg;
  ready_msg.data = ready;
  ready_pub_->publish(ready_msg);

  const double clamped = ready ? std::clamp(confidence, 0.0, 1.0) : 0.0;
  std_msgs::msg::Float32 confidence_msg;
  confidence_msg.data = static_cast<float>(clamped);
  confidence_pub_->publish(confidence_msg);

  published_ready_ = ready;
  published_confidence_ = clamped;
  published_ready_valid_ = true;
}

void LocalizationManager::resetLapCounter()
{
  lap_reference_ready_ = false;
  previous_lap_pose_ready_ = false;
  lap_line_armed_ = false;
  lap_count_ = 0;
  lap_traveled_distance_ = 0.0;
  publishLapCount();
}

void LocalizationManager::updateLapCounter(
  const geometry_msgs::msg::PoseStamped & pose)
{
  const bool active_trackdrive =
    mission_mode_ == MissionState::MISSION_TRACKDRIVE &&
    (system_state_ == MissionState::EXPLORE ||
     system_state_ == MissionState::MAPPING_DONE ||
     system_state_ == MissionState::RACE);
  if (!active_trackdrive) {
    previous_lap_pose_ready_ = false;
    return;
  }

  if (!lap_reference_ready_) {
    lap_reference_pose_ = pose;
    previous_lap_pose_ = pose;
    lap_reference_ready_ = true;
    previous_lap_pose_ready_ = true;
    lap_line_armed_ = false;
    lap_traveled_distance_ = 0.0;
    lap_started_at_ = now();
    RCLCPP_INFO(
      get_logger(), "Trackdrive lap line initialized at (%.3f, %.3f).",
      pose.pose.position.x, pose.pose.position.y);
    return;
  }

  if (!previous_lap_pose_ready_) {
    previous_lap_pose_ = pose;
    previous_lap_pose_ready_ = true;
    return;
  }

  const double step = std::hypot(
    pose.pose.position.x - previous_lap_pose_.pose.position.x,
    pose.pose.position.y - previous_lap_pose_.pose.position.y);
  if (step <= 5.0) {
    lap_traveled_distance_ += step;
  }

  const auto & q = lap_reference_pose_.pose.orientation;
  const double reference_yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const double heading_x = std::cos(reference_yaw);
  const double heading_y = std::sin(reference_yaw);
  const auto signed_offsets = [this, heading_x, heading_y](
      const geometry_msgs::msg::PoseStamped & sample) {
      const double dx =
        sample.pose.position.x - lap_reference_pose_.pose.position.x;
      const double dy =
        sample.pose.position.y - lap_reference_pose_.pose.position.y;
      return std::pair<double, double>{
        dx * heading_x + dy * heading_y,
        -dx * heading_y + dy * heading_x};
    };

  const auto current_offsets = signed_offsets(pose);
  if (!lap_line_armed_) {
    const double distance_from_reference = std::hypot(
      pose.pose.position.x - lap_reference_pose_.pose.position.x,
      pose.pose.position.y - lap_reference_pose_.pose.position.y);
    if (distance_from_reference >= std::max(0.0, lap_arm_distance_)) {
      lap_line_armed_ = true;
      RCLCPP_INFO(get_logger(), "Trackdrive lap line armed.");
    }
  }

  if (lap_line_armed_) {
    const auto previous_offsets = signed_offsets(previous_lap_pose_);
    const bool crosses_line =
      previous_offsets.first < 0.0 && current_offsets.first >= 0.0;
    if (crosses_line) {
      const double denominator = current_offsets.first - previous_offsets.first;
      const double ratio = std::abs(denominator) < 1e-9
        ? 0.0
        : -previous_offsets.first / denominator;
      const double crossing_lateral = previous_offsets.second + ratio *
        (current_offsets.second - previous_offsets.second);
      const double elapsed = (now() - lap_started_at_).seconds();
      const auto & current_q = pose.pose.orientation;
      const double current_yaw = std::atan2(
        2.0 * (current_q.w * current_q.z + current_q.x * current_q.y),
        1.0 - 2.0 * (current_q.y * current_q.y + current_q.z * current_q.z));
      const double heading_error = std::abs(std::atan2(
        std::sin(current_yaw - reference_yaw),
        std::cos(current_yaw - reference_yaw)));
      const double heading_tolerance =
        std::clamp(lap_heading_tolerance_deg_, 1.0, 180.0) * M_PI / 180.0;
      if (std::abs(crossing_lateral) <= std::max(0.1, lap_line_half_width_) &&
          lap_traveled_distance_ >= std::max(0.0, lap_min_distance_) &&
          elapsed >= std::max(0.0, lap_min_duration_sec_) &&
          heading_error <= heading_tolerance)
      {
        ++lap_count_;
        publishLapCount();
        RCLCPP_INFO(
          get_logger(),
          "Trackdrive lap %u complete: %.2f s, %.1f m.",
          lap_count_, elapsed, lap_traveled_distance_);

        lap_line_armed_ = false;
        lap_traveled_distance_ = 0.0;
        lap_started_at_ = now();
      }
    }
  }

  previous_lap_pose_ = pose;
}

void LocalizationManager::publishLapCount()
{
  std_msgs::msg::UInt32 msg;
  msg.data = lap_count_;
  lap_count_pub_->publish(msg);
}

}  // namespace localization_manager

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<localization_manager::LocalizationManager>());
  rclcpp::shutdown();
  return 0;
}
