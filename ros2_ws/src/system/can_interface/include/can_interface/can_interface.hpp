#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <autoware_msgs/msg/command.hpp>
#include <wuta_msgs/msg/devices_inspection.hpp>
#include <wuta_msgs/msg/mission_state.hpp>
#include <wuta_tools/freshness.hpp>

#include "can_interface/can_frame.hpp"
#include "can_interface/can_socket.hpp"
#include "can_interface/mode_cache.hpp"
#include <chrono>

namespace can_interface
{

class CANInterfaceNode : public rclcpp::Node
{
public:
  CANInterfaceNode(const rclcpp::NodeOptions & options);
  ~CANInterfaceNode() override;

private:
  void onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg);
  void onDevicesInspection(const wuta_msgs::msg::DevicesInspection::SharedPtr msg);
  void onControlCommand(const autoware_msgs::msg::Command::SharedPtr msg);
  void clearCommand();
  bool checkSafety();
  void latchEmergency(const char * reason, bool report);
  void pollReceiver();

  void sendControlFrame();
  CanFrame packControlFrame(double throttle_brake, double steer_deg,
    bool online, bool finished) const;

  void sendHeartbeatFrame();
  CanFrame packHeartbeatFrame() const;

  void parseVcuFrame(const CanFrame & frame);  // 测试模式 → mission_mode_cmd
  void repeatMissionMode();
  void applyMissionMode(uint8_t mode);
  void restoreModeCache();

  void parseVcuStateFrame(const CanFrame & frame);
  bool vcuGoGateOpen() const;

  void parseResFrame(const CanFrame & frame);  // 状态 → start_command / emergency
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
  void startBrakeBenchInitialization(const std_msgs::msg::Bool::SharedPtr msg);
  void tickBrakeBenchInitialization();
  void parseBrakeBenchSdo(const CanFrame & frame);
  void failBrakeBenchInitialization(const std::string & reason);
  void publishBrakeBenchInitialized(bool success);
  CanFrame brakeBenchInitFrame() const;
  void updateBrakeBenchMotor(double opening);
  void stopBrakeBenchMotorBestEffort();
#endif
  void publishStartCommand(bool start);
  void publishEmergency(bool emergency);

  std::string can_device_{"can0"};      // SocketCAN 接口名
  double poll_interval_sec_{0.02};      // 接收轮询周期

  int control_frame_id_{0x210};         // 工控机→VCU 控制帧
  int heartbeat_frame_id_{0x301};       // 工控机→VCU 上线心跳帧
  int vcu_frame_id_{0x501};             // VCU→工控机 模式帧（仅接收）
  int vcu_state_frame_id_{0x211};       // VCU→工控机 整车状态帧（仅接收）
  int res_frame_id_{0x1E4};             // RES→工控机 遥控器帧（仅接收）

  double control_period_sec_{0.1};      // 控制帧周期发送间隔，<=0 关闭周期发送
  double heartbeat_period_sec_{0.05};   // 心跳帧周期发送间隔，<=0 关闭

  double max_steer_angle_{28.0};

  double mode_repeat_period_sec_{1.0};  // mission_mode_cmd 保活重发周期，<=0 关闭

  bool go_gate_enabled_{true};          // false 关闭本层保险（台架无 0x211 时）
  double go_gate_wait_sec_{5.0};        // 7→8 跳变后的等待时间
  double go_gate_stale_sec_{1.0};       // 0x211 断流判定，<=0 关闭该检查

  double throttle_brake_{0.0};   // 纵向开度 [-1,1]（controller 速度 PID 输出）
  double cmd_angle_{0.0};        // 横向转向角（deg）
  bool can_online_{false};       // Signal3：设备自检通过
  bool can_finished_{false};     // Signal4：任务 FINISH
  bool tx_armed_{false};
  bool emergency_{false};
  bool driving_{false};
  bool inspecting_{false};
  bool mission_valid_{false};
  wuta_tools::Freshness mission_time_;
  wuta_tools::Freshness command_time_;
  wuta_tools::Freshness driving_since_;
  bool receive_only_{false};
  bool brake_bench_mode_{false};
  bool bench_mission_active_{false};
  uint8_t bench_target_{0};  // 0中性，1仅VCU制动，3仅VCU微驱动；2直接电机当前停用。
  bool bench_target_seen_{false};
  std::chrono::steady_clock::time_point bench_target_at_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr bench_target_sub_;
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
  bool bench_init_attempted_{false};
  bool bench_init_running_{false};
  bool bench_init_waiting_{false};
  bool bench_initialized_{false};
  bool bench_motor_active_{false};
  bool bench_motor_started_once_{false};
  bool bench_device_touched_{false};
  size_t bench_init_step_{0};
  std::chrono::steady_clock::time_point bench_init_deadline_;
  std::chrono::steady_clock::time_point bench_init_send_at_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr bench_initialize_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr bench_initialized_pub_;
#endif
  bool bench_command_seen_{false};
  std::chrono::steady_clock::time_point bench_command_at_;
  std::chrono::steady_clock::time_point bench_mission_at_;

  bool mode_cache_enabled_{true};
  bool mode_cache_done_{false};
  std::string mode_cache_directory_{"/run/zlgcan_bridge"};
  double mode_cache_wait_sec_{2.0};
  double mode_cache_max_age_sec_{0.0};
  std::chrono::steady_clock::time_point mode_cache_deadline_;
  std::string mode_cache_reason_;
  uint8_t last_vcu_mission_mode_{0xFF};   // 最近一次 VCU 任务模式（Byte1）

  uint8_t last_vcu_state_{0xFF};          // 最近一次整车状态（Byte1）
  bool vcu_selfcheck_seen_{false};        // 已观察到无人自检完成（7→8）
  std::chrono::steady_clock::time_point vcu_selfcheck_at_;
  std::chrono::steady_clock::time_point vcu_state_at_;

  uint8_t last_res_state_{0xFF};          // 最近一次 RES 状态（Byte1）

  CanSocket can_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
  rclcpp::Subscription<wuta_msgs::msg::MissionState>::SharedPtr mission_state_sub_;
  rclcpp::Subscription<wuta_msgs::msg::DevicesInspection>::SharedPtr devices_inspection_sub_;
  rclcpp::Subscription<autoware_msgs::msg::Command>::SharedPtr control_command_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_mode_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr start_command_pub_;  // RES GO 放行
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_pub_;      // RES 急停（锁存）
  rclcpp::TimerBase::SharedPtr receive_timer_;      // 接收轮询
  rclcpp::TimerBase::SharedPtr keepalive_timer_;    // 控制帧周期发送
  rclcpp::TimerBase::SharedPtr mode_repeat_timer_;  // 模式保活重发
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;    // 上线心跳周期发送
};

}  // namespace can_interface
