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
  const auto & q = pose.orientation;
  return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
         std::isfinite(pose.position.z) &&
         std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01;
}

bool validOdom(const nav_msgs::msg::Odometry & msg, bool allow_map)
{
  const auto & v = msg.twist.twist;
  const auto finite = [](double x) {return std::isfinite(x);};
  return (msg.header.frame_id == "odom" || (allow_map && msg.header.frame_id == "map")) &&
         (msg.child_frame_id.empty() || msg.child_frame_id == "base_link") &&
         poseIsFinite(msg.pose.pose) &&
         finite(v.linear.x) && finite(v.linear.y) && finite(v.linear.z) &&
         finite(v.angular.x) && finite(v.angular.y) && finite(v.angular.z) &&
         std::all_of(msg.pose.covariance.begin(), msg.pose.covariance.end(), finite) &&
         std::all_of(msg.twist.covariance.begin(), msg.twist.covariance.end(), finite);
}

bool acceptStamp(wuta_tools::Freshness & source, const builtin_interfaces::msg::Time & stamp,
                 const rclcpp::Time & now, double timeout = 0.5)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
         source.accept(rclcpp::Time(stamp), now, timeout);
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

  mission_sub_ = create_subscription<MissionState>(
    "/system/mission_state", 10,
    std::bind(&LocalizationManager::onMissionState, this, std::placeholders::_1));

  ins_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/chcnav/odometry", rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {
      const auto t = now();
      if (active_mode_ == MissionState::LOC_KISS_ICP &&
          !ins_time_.fresh(t, localization_timeout_sec_)) {
        pose_valid_ = false;
        previous_lap_pose_ready_ = false;
      }
      ins_valid_ = validOdom(*msg, false) &&
        acceptStamp(ins_time_, msg->header.stamp, t, localization_timeout_sec_);
      if (!ins_valid_ && active_mode_ == MissionState::LOC_KISS_ICP) {
        pose_valid_ = false;
        updateLocalizationStatus();
      }
    });

  ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 10,
    std::bind(&LocalizationManager::onEkfOdom, this, std::placeholders::_1));

  ndt_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/ndt/pose", 10,
    std::bind(&LocalizationManager::onNdtPose, this, std::placeholders::_1));

  map_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ndt/map_ready", 10,
    std::bind(&LocalizationManager::onNdtMapReady, this, std::placeholders::_1));

  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  pose_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 10);
  ready_pub_ = create_publisher<std_msgs::msg::Bool>("/system/localization_ready", 10);
  confidence_pub_ = create_publisher<std_msgs::msg::Float32>(
    "/system/localization_confidence", 10);
  lap_count_pub_ = create_publisher<std_msgs::msg::UInt32>(
    "/system/lap_count", latched_qos);
  mode_pub_ = create_publisher<std_msgs::msg::UInt8>(
    "/system/localization_mode", latched_qos);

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
  const auto t = now();
  if (!mission_time_.fresh(t)) previous_lap_pose_ready_ = false;
  mission_valid_ = acceptStamp(mission_time_, msg->header.stamp, t);
  if (!mission_valid_) {
    previous_lap_pose_ready_ = false;
    if (msg->state != MissionState::EMERGENCY && msg->state != MissionState::FINISH) return;
  }
  const uint8_t previous_state = system_state_;
  mission_mode_ = msg->mission_mode;
  system_state_ = msg->state;

  updateLocalizationMode();

  if (system_state_ == MissionState::FINISH ||
      system_state_ == MissionState::EMERGENCY)
  {
    publishLocalizationStatus(false, 0.0);
  }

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
  pose_valid_ = false;
  updateLocalizationStatus();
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
  const auto t = now();
  if (!ekf_time_.fresh(t, localization_timeout_sec_)) previous_lap_pose_ready_ = false;
  pose_valid_ = validOdom(*msg, true) &&
    acceptStamp(ekf_time_, msg->header.stamp, t, localization_timeout_sec_) &&
    ins_valid_ && ins_time_.fresh(t, localization_timeout_sec_);
  if (!pose_valid_) {
    updateLocalizationStatus();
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

  localization_confidence_ = confidence;
  updateLocalizationStatus();
  if (published_ready_) {
    updateLapCounter(pose);
    pose_pub_->publish(pose);
  }
}

void LocalizationManager::onNdtPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (active_mode_ != MissionState::LOC_NDT) return;
  if (system_state_ == MissionState::FINISH) return;
  const auto t = now();
  if (!ndt_time_.fresh(t, localization_timeout_sec_)) previous_lap_pose_ready_ = false;
  pose_valid_ = msg->header.frame_id == "map" && poseIsFinite(msg->pose) &&
    acceptStamp(ndt_time_, msg->header.stamp, t, localization_timeout_sec_);
  localization_confidence_ = 1.0;
  updateLocalizationStatus();
  if (published_ready_) {
    updateLapCounter(*msg);
    pose_pub_->publish(*msg);
  }
}

void LocalizationManager::onNdtMapReady(const std_msgs::msg::Bool::SharedPtr msg)
{
  ndt_map_ready_ = msg->data;
  updateLocalizationMode();
  updateLocalizationStatus();
}

void LocalizationManager::onReadyTimer()
{
  updateLocalizationStatus(true);
}

void LocalizationManager::updateLocalizationStatus(bool force)
{
  const auto t = now();
  const bool fresh = active_mode_ == MissionState::LOC_NDT
    ? ndt_time_.fresh(t, localization_timeout_sec_)
    : ekf_time_.fresh(t, localization_timeout_sec_) && ins_valid_ &&
      ins_time_.fresh(t, localization_timeout_sec_);
  if (!fresh) pose_valid_ = false;
  const bool confidence_ok = localization_confidence_ >=
    std::clamp(min_localization_confidence_, 0.0, 1.0);
  const bool ndt_required = prefer_ndt_in_race_ &&
    (system_state_ == MissionState::MAPPING_DONE ||
     system_state_ == MissionState::RACE);
  const bool ndt_ok = !ndt_required || ndt_map_ready_;

  const bool active = pose_valid_ &&
    system_state_ != MissionState::FINISH &&
    system_state_ != MissionState::EMERGENCY;
  const bool ready = active && confidence_ok && ndt_ok;
  if (!ready) previous_lap_pose_ready_ = false;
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
  const rclcpp::Time stamp(pose.header.stamp);
  const bool active_trackdrive = mission_valid_ && mission_time_.fresh(now()) &&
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
    lap_started_at_ = stamp;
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
      const double elapsed = (stamp - lap_started_at_).seconds();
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
        lap_started_at_ = stamp;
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
