#pragma once

#include <rclcpp/rclcpp.hpp>
#include <wuta_tools/freshness.hpp>
#include <chrono>
#include <set>
#include <string>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <autoware_msgs/msg/lane.hpp>
#include <autoware_msgs/msg/command.hpp>

#include "wuta_msgs/msg/mission_state.hpp"
#include "controller/vehicle_state.hpp"
#include "controller/twist_filter.hpp"
#include "controller/speed_pid.hpp"
#include "controller/MPC.hpp"
#include "controller/mpc_fallback.hpp"

namespace controller
{

class ControllerNode : public rclcpp::Node
{
public:
  explicit ControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct MissionConfig
  {
    MpcConfig mpc;
    double pid_kp{1.0};
    double pid_ki{0.05};
    double pid_kd{0.1};
    double pid_stop_clear_eps{0.05};
    double pid_stop_clear_speed{0.5};
    double throttle_max_opening{1.0};
    double brake_max_opening{1.0};
    double pid_integral_limit{1.0};
    bool   has_finish{false};
    double finish_position_tolerance{0.75};
    double finish_speed_threshold{0.2};
  };

  struct VisualizationConfig
  {
    bool enabled{true};
    double publish_rate_hz{10.0};
    bool arrow_enabled{true};
    bool prediction_enabled{true};
    double arrow_spacing{2.0};
    double arrow_max_distance{60.0};
    double arrow_length{0.70};
    double arrow_width{0.36};
    double arrow_z{0.05};
    double speed_color_min{0.0};
    double speed_color_max{15.0};
    double prediction_color[3]{1.0, 0.45, 0.0};
    double matched_radius{0.15};
  };

  void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onVelocity(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void onWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg);
  void onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg);
  void onEmergency(const std_msgs::msg::Bool::SharedPtr msg);
  void latchEmergency(const char * fault = nullptr);
  bool checkDeadlines(const rclcpp::Time & t);
  void controlLoop();
  void runMpc(const rclcpp::Time & loop_time);
  bool handleTrackdriveStop(const std::vector<MpcPathPoint> & path);
  void runInspection();
  void runBrakeBench();
  void publishBenchCommand(double throttle_brake = 0.0, uint8_t target = 0);
  void finishInspection();
  bool isSamePath(const std::vector<autoware_msgs::msg::Waypoint> & candidate) const;
  void publishMissionComplete();
  void publishZeroCommand(const char * tag = "");
  std::string controlLine(double raw_angle, double raw_vel,
                          double cmd_angle, double cmd_vel, double cmd_thr,
                          const char * tag);

  MpcConfig loadMpcConfig(const std::string & prefix, const MpcConfig & base,
                          double wheel_base, double max_steer_angle_rad,
                          double max_steer_rate_rad_s,
                          std::set<std::string> & declared_keys);
  void loadMissionConfig(MpcConfig base, double wheel_base, double max_steer_angle_rad,
                         double max_steer_rate_rad_s, std::set<std::string> & mpc_keys);
  void loadVisualizationConfig();
  void applyMissionConfig(uint8_t mission_mode);
  const MissionConfig & configFor(uint8_t mission_mode) const;

  void resetSpeedPid();
  void resetControlPipeline();

  double computeSpeedPid(double target_speed);
  double computeThrottleBrake(double target_speed);

  void publishVisualization(const MpcReferenceBuilder & builder,
                            const MpcReference & reference,
                            const MpcResult & result);
  void publishPredictionDeleteAll();
  void publishPathDeleteAll();

  std::unique_ptr<TwistFilter>  twist_filter_;

  MpcConfig mpc_config_;
  std::unique_ptr<MPC> mpc_;
  std::unique_ptr<MpcReferenceBuilder> mpc_reference_;
  MpcInput mpc_applied_{MpcInput::Zero()};
  double mpc_control_dt_{0.02};
  double mpc_speed_request_{0};
  bool mpc_speed_request_ready_{false};
  double mpc_speed_error_limit_{1.0};
  double mpc_path_timeout_{0.5};
  bool mpc_velocity_in_map_{false};
  double mpc_progress_{0.0};
  wuta_tools::Freshness path_time_, pose_time_, velocity_time_, mission_time_;
  wuta_tools::Freshness driving_started_;
  MpcFallback fallback_;
  bool mission_valid_{false};
  rclcpp::Time last_check_{0, 0, RCL_ROS_TIME};

  // 各赛项独立调参
  MissionConfig accel_cfg_;
  MissionConfig ebs_cfg_;
  MissionConfig skidpad_cfg_;
  MissionConfig trackdrive_cfg_;

  VisualizationConfig visualization_cfg_;
  rclcpp::Time last_visualization_time_;

  VehicleState vehicle_state_;
  std::vector<autoware_msgs::msg::Waypoint> waypoints_;
  bool pose_ready_{false};
  bool waypoints_ready_{false};
  bool enabled_{false};
  bool emergency_{false};
  uint8_t mission_mode_{wuta_msgs::msg::MissionState::MISSION_TRACKDRIVE};
  uint8_t state_{wuta_msgs::msg::MissionState::IDLE};
  bool mission_complete_{false};
  uint32_t lap_count_{0};
  uint32_t trackdrive_finish_laps_{0};
  int64_t velocity_stamp_ns_{0};
  int64_t stopped_since_ns_{0};
  bool brake_bench_mode_{false};
  bool bench_state_matches_{true};
  bool bench_armed_{false};
  bool bench_started_{false};
  bool bench_done_{false};
  bool bench_aborted_{false};
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
  bool bench_init_requested_{false};
  bool bench_initialized_{false};
  bool bench_motor_requested_{false};
  std::chrono::steady_clock::time_point bench_init_requested_at_;
  std::chrono::steady_clock::time_point bench_braking_at_;
#endif
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr bench_target_pub_;
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr bench_initialize_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr bench_initialized_sub_;
#endif
  double bench_delay_sec_{5.0};
  double bench_pre_drive_opening_{0.05};
  double bench_inter_stage_delay_sec_{3.0};
  double bench_hold_sec_{10.0};
  double bench_opening_{0.5};
  std::chrono::steady_clock::time_point bench_started_at_;
  std::chrono::steady_clock::time_point bench_state_received_at_;

  double inspection_throttle_{0.05};   // 车检恒定纵向开度[0,1]
  double inspection_steer_amp_{6.0};     // deg，前轮正弦转向幅值
  double inspection_steer_period_{9.0};  // s，正弦转向周期
  double inspection_steer_freq_{0.25};   // Hz，由周期与时长推出
  double inspection_duration_{27.0};     // s，车检时长
  rclcpp::Time inspection_start_time_;
  bool inspection_done_published_{false};

  bool speed_feedback_available_{false};
  double pid_speed_kp_{1.0};
  double pid_speed_ki_{0.05};
  double pid_speed_kd_{0.1};
  double pid_stop_clear_eps_{0.05};
  double pid_stop_clear_speed_{0.5};
  double throttle_max_opening_{1.0};
  double brake_max_opening_{1.0};
  double pid_integral_limit_{1.0};
  double pid_integral_{0.0};
  double pid_prev_err_{0.0};
  rclcpp::Time pid_last_time_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr waypoints_sub_;
  rclcpp::Subscription<wuta_msgs::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr lap_count_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_, drive_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_pub_;

  rclcpp::Publisher<autoware_msgs::msg::Command>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mission_complete_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr target_viz_pub_;

  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace controller
