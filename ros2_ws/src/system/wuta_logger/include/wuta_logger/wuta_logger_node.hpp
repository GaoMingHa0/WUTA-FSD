#pragma once

#include <rclcpp/rclcpp.hpp>
#include <autoware_msgs/msg/command.hpp>
#include <autoware_msgs/msg/lane.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>

#include "wuta_msgs/msg/mission_state.hpp"

namespace wuta_logger
{

class WutaLoggerNode : public rclcpp::Node
{
public:
  explicit WutaLoggerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg);
  void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onVelocity(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void onCommand(const autoware_msgs::msg::Command::SharedPtr msg);
  void onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg);
  void onLapCount(const std_msgs::msg::UInt32::SharedPtr msg);
  void onCenterline(const autoware_msgs::msg::Lane::SharedPtr msg);
  void onGlobalCenterlineReady(const std_msgs::msg::Bool::SharedPtr msg);

  void ensureRecordFiles();
  void writePlannedFrame(const autoware_msgs::msg::Lane & lane);
  void appendDrivenRecord(const geometry_msgs::msg::PoseStamped & pose);
  void writeCenterlineFrame(const autoware_msgs::msg::Lane & lane);
  void flushRecords();
  void closeRecordFiles();
  void writePlannedHeader();
  void writeDrivenHeader();
  void writeCenterlineHeader();
  bool openRecordStream(std::ofstream & stream, const std::string & filename);
  std::string missionName() const;
  static bool sameLane(
    const autoware_msgs::msg::Lane & first,
    const autoware_msgs::msg::Lane & second);

  bool mission_received_{false};
  uint8_t mission_mode_{wuta_msgs::msg::MissionState::MISSION_TRACKDRIVE};
  uint8_t system_state_{wuta_msgs::msg::MissionState::IDLE};
  uint32_t lap_count_{0};

  bool record_enabled_{true};
  std::string record_run_dir_;
  std::string record_dir_template_{"wuta_logs/{mission}/{stamp}/trajectory"};
  std::string record_planned_file_{"planned.csv"};
  std::string record_driven_file_{"driven.csv"};
  std::string record_centerline_file_{"centerline.csv"};
  double record_flush_interval_sec_{1.0};
  double record_max_mb_{50.0};
  bool record_attach_stamps_{true};

  std::ofstream planned_stream_;
  std::ofstream driven_stream_;
  std::ofstream centerline_stream_;
  std::string record_mission_;
  std::string record_stamp_;
  std::string record_dir_;
  std::size_t planned_bytes_{0};
  std::size_t driven_bytes_{0};
  std::size_t centerline_bytes_{0};
  int planned_part_{0};
  int driven_part_{0};
  int centerline_part_{0};
  std::size_t record_segment_{0};
  rclcpp::Time last_record_flush_;
  std::uint64_t planned_frame_id_{0};
  std::uint64_t centerline_frame_id_{0};

  bool has_last_run_{false};
  autoware_msgs::msg::Lane last_run_lane_;
  bool has_last_centerline_{false};
  autoware_msgs::msg::Lane last_centerline_lane_;
  bool global_centerline_ready_{false};

  double last_speed_mps_{std::numeric_limits<double>::quiet_NaN()};
  double last_vx_mps_{std::numeric_limits<double>::quiet_NaN()};
  double last_vy_mps_{std::numeric_limits<double>::quiet_NaN()};
  double last_yaw_rate_radps_{std::numeric_limits<double>::quiet_NaN()};
  double last_speed_stamp_{std::numeric_limits<double>::quiet_NaN()};
  double last_cmd_speed_{std::numeric_limits<double>::quiet_NaN()};
  double last_cmd_angle_{std::numeric_limits<double>::quiet_NaN()};
  double last_cmd_throttle_{std::numeric_limits<double>::quiet_NaN()};
  double last_cmd_stamp_{std::numeric_limits<double>::quiet_NaN()};

  rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr waypoints_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<autoware_msgs::msg::Command>::SharedPtr command_sub_;
  rclcpp::Subscription<wuta_msgs::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr lap_sub_;
  rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr centerline_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr centerline_ready_sub_;
};

}  // namespace wuta_logger
