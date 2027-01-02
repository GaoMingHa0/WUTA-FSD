#pragma once

#include <rclcpp/rclcpp.hpp>
#include <wuta_tools/freshness.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <autoware_msgs/msg/lane.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "wuta_msgs/msg/mission_state.hpp"

namespace path_generator
{

class PathGeneratorNode : public rclcpp::Node
{
public:
  explicit PathGeneratorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Anchor
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };

  void onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg);
  void onCenterline(const autoware_msgs::msg::Lane::SharedPtr msg);    // from boundary_detector
  void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onGlobalCenterlineReady(const std_msgs::msg::Bool::SharedPtr msg);
  void onPathConfidence(const std_msgs::msg::Float32::SharedPtr msg);
  void onLocalizationReady(const std_msgs::msg::Bool::SharedPtr msg);
  void onLocalizationConfidence(const std_msgs::msg::Float32::SharedPtr msg);
  void onLapCount(const std_msgs::msg::UInt32::SharedPtr msg);

  bool resolvePathReference(const std::string & frame, Anchor & reference);
  void transformFixedPath(autoware_msgs::msg::Lane & lane,
    const Anchor & reference) const;

  autoware_msgs::msg::Lane generateSkidpadPath() const;
  autoware_msgs::msg::Lane generateUTurnTestPath() const;
  void appendSegment(
    autoware_msgs::msg::Lane & lane, const Anchor & from, const Anchor & to,
    double v_start, double v_end, double spacing,
    bool skip_first = false) const;
  autoware_msgs::msg::Lane generateAccelerationPath() const;
  autoware_msgs::msg::Lane generateEbsTestPath() const;
  autoware_msgs::msg::Lane buildTrackdriveGeometry(
    const autoware_msgs::msg::Lane & source, bool & shortened) const;
  void assignCurvature(autoware_msgs::msg::Lane & lane) const;
  autoware_msgs::msg::Lane optimizeTrackdriveRing(
    const autoware_msgs::msg::Lane & source) const;
  void clearGlobalPath();
  bool updateGlobalTrackdriveProgress();
  double distanceToCachedHorizonEnd() const;
  autoware_msgs::msg::Lane sliceGlobalTrackdriveHorizon();
  void applyTrackdriveSpeedProfile(
    autoware_msgs::msg::Lane & lane, bool preserve_stop = false, bool from_ring = false) const;
  bool publishTrackdriveLane(autoware_msgs::msg::Lane lane, bool short_source);
  void publishGlobalTrackdriveHorizon();
  bool trackdriveLaneHasForwardTarget(const autoware_msgs::msg::Lane & lane) const;
  bool trackdriveStateActive() const;
  double activeTrackdriveMaxVelocity() const;
  double activeTrackdriveMinVelocity() const;
  double activeTrackdriveLateralAccelLimit() const;
  double currentTrackdriveConfidence() const;
  double trackdriveConfidenceCap() const;
  void updateTrackdriveLaunchDistance(const geometry_msgs::msg::PoseStamped & pose);
  void publishFinishPath();
  autoware_msgs::msg::Lane buildTrackdriveFinishPath(
    const autoware_msgs::msg::Lane & source, bool closed) const;
  bool trackdriveFinishRequired() const;

  std::string missionName() const;

  void publishTrajectory();

  uint8_t mission_mode_{wuta_msgs::msg::MissionState::MISSION_TRACKDRIVE};
  uint8_t system_state_{wuta_msgs::msg::MissionState::IDLE};
  geometry_msgs::msg::PoseStamped current_pose_;
  bool pose_ready_{false};
  autoware_msgs::msg::Lane skidpad_path_;
  bool skidpad_path_ready_{false};
  autoware_msgs::msg::Lane acceleration_path_;
  bool acceleration_path_ready_{false};
  bool acceleration_use_cone_direction_{true};
  autoware_msgs::msg::Lane acceleration_direction_;
  wuta_tools::Freshness direction_time_;

  autoware_msgs::msg::Lane ebs_path_;
  bool ebs_path_ready_{false};
  wuta_tools::Freshness local_line_time_;
  autoware_msgs::msg::Lane frozen_centerline_;
  autoware_msgs::msg::Lane global_trackdrive_lane_;
  autoware_msgs::msg::Lane local_trackdrive_lane_;
  autoware_msgs::msg::Lane trackdrive_finish_path_;
  uint32_t trackdrive_finish_laps_{0};
  geometry_msgs::msg::PoseStamped finish_origin_;
  bool global_centerline_ready_{false};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr global_path_ready_pub_;
  bool global_progress_ready_{false};
  std::size_t global_progress_index_{0};
  autoware_msgs::msg::Lane cached_global_horizon_;
  bool cached_global_horizon_ready_{false};
  std::size_t cached_global_horizon_start_index_{0};
  uint32_t lap_count_{0};
  double path_confidence_{0.0};
  bool localization_ready_{false};
  double localization_confidence_{0.0};
  bool referenceReady() const;
  bool mission_valid_{false};
  wuta_tools::Freshness mission_time_, pose_time_, ready_time_, global_publish_time_;

  std::vector<geometry_msgs::msg::Point> trajectory_;
  geometry_msgs::msg::Point last_trajectory_point_;
  geometry_msgs::msg::Point filtered_trajectory_point_;
  bool trajectory_filter_ready_{false};

  double trackdrive_explore_max_velocity_{7.0};        // m/s
  double trackdrive_explore_min_velocity_{3.0};        // m/s
  double trackdrive_explore_lateral_accel_limit_{4.0}; // m/s^2
  double trackdrive_race_lap2_max_velocity_{9.0};      // m/s 第2圈
  double trackdrive_race_lap3_max_velocity_{10.0};     // m/s 第3圈起
  double trackdrive_race_min_velocity_{4.0};           // m/s
  double trackdrive_race_lateral_accel_limit_{6.0};    // m/s^2
  double trackdrive_launch_velocity_{3.0};             // m/s，起步阶段速度上限
  double trackdrive_launch_distance_{12.0};            // m，起步限速持续距离
  double trackdrive_launch_traveled_{0.0};             // m，起步阶段已行驶距离
  bool trackdrive_launch_active_{false};               // 是否已进入起步限速阶段
  bool trackdrive_launch_pose_ready_{false};           // 起步距离累计的上一帧有效
  geometry_msgs::msg::Point trackdrive_launch_last_point_;
  double trackdrive_resample_spacing_{1.0};            // m
  double trackdrive_smoothing_sigma_{0.6};             // m
  double trackdrive_max_shift_{0.8};                   // m
  double trackdrive_max_curvature_;                    // 1/m
  double trackdrive_min_forward_target_{0.5};          // m
  double trackdrive_full_speed_forward_distance_{15.0}; // m
  double trackdrive_degraded_velocity_{3.0};           // m/s
  int trackdrive_short_centerline_points_{3};          // source centerline points
  double trackdrive_confidence_slow_threshold_{0.45};
  double trackdrive_confidence_full_threshold_{0.75};
  double trackdrive_confidence_timeout_sec_{0.50};     // s
  double trackdrive_global_horizon_distance_{120.0};   // m
  double trackdrive_global_reslice_remaining_distance_{15.0};  // m
  int trackdrive_global_search_points_{24};
  int trackdrive_global_min_points_{20};
  double trackdrive_global_publish_period_sec_{0.10};
  double trackdrive_finish_brake_{0.0};
  double trackdrive_finish_stop_{25.0};

  Anchor map_origin_{0.0, 0.0, 0.0};

  std::string skidpad_anchor_frame_{"start_pose"};
  double skidpad_radius_{9.125};       // m
  double skidpad_velocity_{5.0};       // m/s
  int    skidpad_points_{72};          // waypoints per circle (every 5 deg)
  Anchor skidpad_crossing_{15.0, 0.0, 0.0};  // 交叉点 / 进-出方向
  Anchor skidpad_entry_{0.0, 0.0, 0.0};   // 发车坐标
  Anchor skidpad_brake_{30.0, 0.0, 0.0};    // 出口减速点
  Anchor skidpad_stop_{40.0, 0.0, 0.0};     // 出口停止点
  double skidpad_path_spacing_{1.0};        // m，直线段路径点间距

  bool skidpad_u_turn_enabled_{false};
  double skidpad_u_turn_straight_{15.0};
  double skidpad_u_turn_radius_{9.125};
  double skidpad_u_turn_velocity_{1.0};
  double skidpad_u_turn_brake_distance_{5.0};

  double driven_trajectory_smoothing_alpha_{0.20};
  double driven_trajectory_min_distance_{0.10};
  double driven_trajectory_max_step_{2.0};
  double driven_trajectory_display_window_m_{0.0};  // 显示窗口，仅保留最近 N 米

  std::string acceleration_anchor_frame_{"start_pose"};
  Anchor acceleration_entry_{-0.30, 0.0, 0.0};  // 发车坐标
  Anchor acceleration_brake_{75.0, 0.0, 0.0};   // 赛道终点 / 开始制动点
  Anchor acceleration_stop_{175.0, 0.0, 0.0};   // 停止坐标
  double acceleration_velocity_{15.0};          // m/s
  double acceleration_path_spacing_{1.0};       // m，路径点间距

  std::string ebs_anchor_frame_{"start_pose"};
  Anchor ebs_entry_{0.3, 0.0, 0.0};             // 发车坐标
  Anchor ebs_brake_{25.0, 0.0, 0.0};            // 25m 测速/急停标记
  Anchor ebs_stop_{35.0, 0.0, 0.0};             // 停止坐标（制动段 ≤10m）
  double ebs_velocity_{12.0};                   // m/s, ≥40km/h(11.11)，留余量
  double ebs_path_spacing_{1.0};                // m，路径点间距

  rclcpp::Subscription<wuta_msgs::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr centerline_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr global_centerline_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr path_confidence_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localization_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr localization_confidence_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr lap_count_sub_;

  rclcpp::Publisher<autoware_msgs::msg::Lane>::SharedPtr waypoints_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr trajectory_viz_pub_;
};

}  // namespace path_generator
