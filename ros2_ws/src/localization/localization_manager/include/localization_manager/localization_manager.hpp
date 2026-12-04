#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "wuta_msgs/msg/mission_state.hpp"

namespace localization_manager
{

/**
 * Localization Manager
 *
 * Subscribes to two localization sources:
 *   - EXPLORE mode: EKF output (KISS-ICP + CG-410 fusion)
 *   - RACE mode:    NDT map matching output
 *
 * Publishes a single unified pose topic: /localization/pose
 * Downstream nodes (planning, control) only subscribe to /localization/pose.
 *
 * Owns the localization conclusions:
 *   - /system/localization_ready aggregates pose validity, freshness,
 *     confidence and (when NDT is selected) /ndt/map_ready.
 *   - /system/localization_mode selects KISS-ICP or NDT.
 *   - /system/lap_count counts formal Trackdrive laps from the accepted pose.
 */
class LocalizationManager : public rclcpp::Node
{
public:
  explicit LocalizationManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg);
  void onEkfOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onNdtPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onNdtMapReady(const std_msgs::msg::Bool::SharedPtr msg);
  void onReadyTimer();

  void updateLocalizationMode();
  void updateLocalizationStatus(bool force = false);
  void publishLocalizationStatus(bool ready, double confidence);
  void resetLapCounter();
  void updateLapCounter(const geometry_msgs::msg::PoseStamped & pose);
  void publishLapCount();

  uint8_t active_mode_{wuta_msgs::msg::MissionState::LOC_KISS_ICP};
  uint8_t system_state_{wuta_msgs::msg::MissionState::IDLE};
  uint8_t mission_mode_{wuta_msgs::msg::MissionState::MISSION_TRACKDRIVE};
  bool ndt_map_ready_{false};

  // Aggregated localization conclusion
  bool pose_seen_{false};
  rclcpp::Time last_pose_received_at_;
  double localization_confidence_{0.0};
  bool published_ready_{false};
  double published_confidence_{0.0};
  bool published_ready_valid_{false};

  // Trackdrive lap counter. The first active localization pose defines the
  // finite start/finish line; no simulator truth is consumed here.
  geometry_msgs::msg::PoseStamped lap_reference_pose_;
  geometry_msgs::msg::PoseStamped previous_lap_pose_;
  bool lap_reference_ready_{false};
  bool previous_lap_pose_ready_{false};
  bool lap_line_armed_{false};
  uint32_t lap_count_{0};
  double lap_traveled_distance_{0.0};
  rclcpp::Time lap_started_at_;

  // Parameters
  double min_localization_confidence_{0.45};
  double localization_timeout_sec_{0.50};
  bool prefer_ndt_in_race_{false};
  double lap_min_duration_sec_{10.0};
  double lap_min_distance_{30.0};
  double lap_arm_distance_{10.0};
  double lap_line_half_width_{4.0};
  double lap_heading_tolerance_deg_{75.0};

  // Subscriptions
  rclcpp::Subscription<wuta_msgs::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ndt_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr map_ready_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr confidence_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr lap_count_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;

  rclcpp::TimerBase::SharedPtr ready_timer_;
};

}  // namespace localization_manager
