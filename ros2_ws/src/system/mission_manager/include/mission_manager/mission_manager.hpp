#pragma once

#include <rclcpp/rclcpp.hpp>
#include <wuta_tools/freshness.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include "wuta_msgs/msg/cone_map.hpp"
#include "wuta_msgs/msg/devices_inspection.hpp"
#include "wuta_msgs/msg/mission_state.hpp"

namespace mission_manager
{

class MissionManager : public rclcpp::Node
{
public:
  explicit MissionManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using State = wuta_msgs::msg::MissionState;

  uint8_t current_state_{State::IDLE};
  uint8_t mission_mode_{State::MISSION_TRACKDRIVE};
  uint8_t localization_mode_{State::LOC_KISS_ICP};

  void transitionTo(uint8_t new_state);
  void publishState();

  void onConeMap(const wuta_msgs::msg::ConeMap::SharedPtr msg);
  void onEmergency(const std_msgs::msg::Bool::SharedPtr msg);
  void onMissionModeCmd(const std_msgs::msg::String::SharedPtr msg);
  void onStartCommand(const std_msgs::msg::Bool::SharedPtr msg);
  void onMissionComplete(const std_msgs::msg::Bool::SharedPtr msg);
  void onGlobalCenterlineReady(const std_msgs::msg::Bool::SharedPtr msg);
  void onLapCount(const std_msgs::msg::UInt32::SharedPtr msg);
  bool lidarReady() const;
  bool gnssReady() const;
  bool startupGnssReady() const;
  bool brake_bench_mode_{false};
  bool manual_record_mode_{false};
  void refreshLidarReady();
  struct RaceGates {
    bool first_lap_complete;
    bool passed;
  };
  RaceGates raceGates() const;
  std::string waitingReasons() const;
  void advanceWhenReady();
  void advanceRaceWhenReady();

  void onLidarData(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void onImuData(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onCameraData(const sensor_msgs::msg::Image::SharedPtr msg);  // 预留
  void selfCheckTick();
  void publishDevicesInspection(bool ok, const std::vector<std::string> & failures);

  bool lidar_ready_{false};
  bool localization_ready_{false};
  bool map_closed_{false};
  bool map_quality_ok_{false};
  bool global_centerline_ready_{false};
  bool global_path_ready_{false};
  bool mode_selected_{false};     // 已由 AMI 选过任务模式（0x501 模式字节到达过）
  uint32_t go_received_count_{0};  // Diagnostic counter; includes consumed GO events.
  bool start_requested_{false};   // RES GO 放行（0x1E4 Byte1=0x13 → /system/start_command）

  uint32_t lap_count_{0};
  int trackdrive_finish_laps_{3};

  bool check_lidar_{false};   // M1；关闭故障检查仍需点云心跳才能发车
  bool check_imu_{true};      // CGI-410
  bool check_camera_{false};  // 预留
  double sensor_timeout_sec_{2.0};
  double selfcheck_interval_sec_{1.0};
  double selfcheck_grace_sec_{4.0};   // 开机上线宽限期
  wuta_tools::Freshness lidar_, camera_, gnss_, localization_, startup_;
  wuta_tools::Freshness gnss_bad_since_, localization_bad_since_;
  int gnss_status_{-1};
  bool lidar_valid_{false}, camera_valid_{false};
  bool sensor_fault_{false};
  bool driving() const;
  bool localizationReady() const;
  void checkRuntime();
  void latchEmergency(const std::vector<std::string> & failures, bool report);

  rclcpp::Publisher<wuta_msgs::msg::MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<wuta_msgs::msg::DevicesInspection>::SharedPtr devices_inspection_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_pub_;

  rclcpp::Subscription<wuta_msgs::msg::ConeMap>::SharedPtr cone_map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localization_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mission_complete_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr global_centerline_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr global_path_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr lap_count_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_data_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr imu_data_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_data_sub_;

  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr selfcheck_timer_;
};

}  // namespace mission_manager
