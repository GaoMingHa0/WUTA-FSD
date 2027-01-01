#include "can_interface/can_interface.hpp"
#include <algorithm>
#include <cmath>

namespace can_interface
{

namespace
{
using State = wuta_msgs::msg::MissionState;

bool acceptStamp(wuta_tools::Freshness & input, const std_msgs::msg::Header & header,
  const rclcpp::Time & now)
{
  const auto & stamp = header.stamp;
  return stamp.sec >= 0 && stamp.nanosec < 1000000000U &&
    input.accept(rclcpp::Time(stamp, now.get_clock_type()), now);
}

constexpr double kLongitudinalCenter = 32767.0;
constexpr double kLongitudinalBrakeSpan = kLongitudinalCenter;            // 32767 → 0
constexpr double kLongitudinalDriveSpan = 65535.0 - kLongitudinalCenter;  // 32767 → 65535
constexpr double kBenchPreDriveLimit = 0.05;  // Target 3 only: at most 5% drive.

uint16_t scaleLongitudinal(double x)
{
  const double span = x >= 0.0 ? kLongitudinalDriveSpan : kLongitudinalBrakeSpan;
  const double value = kLongitudinalCenter + x * span;
  return static_cast<uint16_t>(std::clamp(value, 0.0, 65535.0));
}

constexpr double kLateralCenter = 32767.0;
constexpr double kLateralLeftSpan = kLateralCenter;                  // 32767 → 0
constexpr double kLateralRightSpan = 65535.0 - kLateralCenter;       // 32767 → 65535

uint16_t scaleLateral(double steer_deg, double max_steer_angle)
{
  const double x = max_steer_angle > 0.0 ? steer_deg / max_steer_angle : 0.0;
  const double span = x >= 0.0 ? kLateralLeftSpan : kLateralRightSpan;
  const double value = kLateralCenter - x * span;
  return static_cast<uint16_t>(std::clamp(value, 0.0, 65535.0));
}

std::string missionModeName(uint8_t vcu_mission_mode)
{
  switch (vcu_mission_mode) {
    case 2:  return "acceleration";
    case 3:  return "trackdrive";
    case 4:  return "skidpad";
    case 5:  return "ebs_test";
    case 6:  return "inspection";
    default: return {};
  }
}

constexpr uint8_t kResEmergency   = 0x10;  // 按下急停
constexpr uint8_t kResRemoteOnline = 0x11;  // 遥控器上线
constexpr uint8_t kResStartButton = 0x13;  // 发车按钮被按下

constexpr uint8_t kHeartbeatOnline  = 0x01;  // 心跳正常/在线
constexpr uint8_t kHeartbeatOffline = 0x00;  // 异常/离线
}  // namespace

CANInterfaceNode::CANInterfaceNode(const rclcpp::NodeOptions & options)
: Node("can_interface", options)
{
  brake_bench_mode_ = declare_parameter("brake_bench_mode", false);
  receive_only_ = declare_parameter("receive_only", false);
  if (receive_only_ && brake_bench_mode_) throw std::invalid_argument("receive_only conflicts with brake_bench_mode");
  can_device_ = declare_parameter<std::string>("can.device", can_device_);
  poll_interval_sec_ = declare_parameter<double>("can.poll_interval_sec", poll_interval_sec_);

  control_frame_id_ = declare_parameter<int>("frames.control.id", control_frame_id_);
  heartbeat_frame_id_ = declare_parameter<int>("frames.heartbeat.id", heartbeat_frame_id_);
  vcu_frame_id_ = declare_parameter<int>("frames.vcu.id", vcu_frame_id_);
  vcu_state_frame_id_ = declare_parameter<int>(
    "frames.vcu_state.id", vcu_state_frame_id_);
  res_frame_id_ = declare_parameter<int>("frames.res.id", res_frame_id_);

  go_gate_enabled_ = declare_parameter<bool>("go_gate.enabled", go_gate_enabled_);
  go_gate_wait_sec_ = declare_parameter<double>("go_gate.wait_sec", go_gate_wait_sec_);
  go_gate_stale_sec_ = declare_parameter<double>("go_gate.stale_sec", go_gate_stale_sec_);
  if (!std::isfinite(go_gate_wait_sec_) || go_gate_wait_sec_ < 0.0 ||
      !std::isfinite(go_gate_stale_sec_) || go_gate_stale_sec_ < 0.0) {
    throw std::invalid_argument("go_gate timing parameters must be finite and nonnegative");
  }

  control_period_sec_ = declare_parameter<double>(
    "frames.control.period_sec", control_period_sec_);
  if (brake_bench_mode_) {
    control_period_sec_ = 0.1;
  }
  heartbeat_period_sec_ = declare_parameter<double>(
    "frames.heartbeat.period_sec", heartbeat_period_sec_);

  max_steer_angle_ = declare_parameter<double>("steer.max_steer_angle", max_steer_angle_);

  mode_repeat_period_sec_ = declare_parameter<double>(
    "mode_repeat_period_sec", mode_repeat_period_sec_);

  mode_cache_enabled_ = declare_parameter<bool>("mode_cache.enabled", true);
  mode_cache_directory_ = declare_parameter<std::string>(
    "mode_cache.directory", "/run/zlgcan_bridge");
  mode_cache_wait_sec_ = declare_parameter<double>("mode_cache.bootstrap_wait_sec", 2.0);
  mode_cache_max_age_sec_ = declare_parameter<double>("mode_cache.max_age_sec", 0.0);
  if (!std::isfinite(mode_cache_wait_sec_) || mode_cache_wait_sec_ < 0 ||
      !std::isfinite(mode_cache_max_age_sec_) || mode_cache_max_age_sec_ < 0) {
    throw std::invalid_argument("mode_cache timing parameters must be finite and nonnegative");
  }
  mode_cache_deadline_ = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(static_cast<int64_t>(
      std::clamp(mode_cache_wait_sec_, 0.0, 60.0) * 1000));

  const bool opened = can_.open(can_device_);
  if (!opened) {
    RCLCPP_WARN(get_logger(), "CAN device '%s' unavailable, run in degraded mode.",
      can_device_.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "CAN interface opened on '%s'.", can_device_.c_str());
  }

  mode_cache_done_ = !mode_cache_enabled_ || !opened;

  mission_state_sub_ = create_subscription<wuta_msgs::msg::MissionState>(
    "/system/mission_state", 10,
    std::bind(&CANInterfaceNode::onMissionState, this, std::placeholders::_1));

  devices_inspection_sub_ = create_subscription<wuta_msgs::msg::DevicesInspection>(
    "/system/devices_inspection", 10,
    std::bind(&CANInterfaceNode::onDevicesInspection, this, std::placeholders::_1));

  control_command_sub_ = create_subscription<autoware_msgs::msg::Command>(
    "/control/command", 10,
    std::bind(&CANInterfaceNode::onControlCommand, this, std::placeholders::_1));

  if (brake_bench_mode_) {
    bench_target_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "/control/brake_bench/target", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        const uint8_t target = (msg->data == 1 || msg->data == 3) ? msg->data : 0;
        if (target != bench_target_) {
          throttle_brake_ = 0.0;
          bench_command_seen_ = false;
        }
        bench_target_ = target;
        bench_target_seen_ = true;
        bench_target_at_ = std::chrono::steady_clock::now();
        sendControlFrame();
      });
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
    bench_initialized_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/can/brake_bench/initialized", 10);
    bench_initialize_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/control/brake_bench/initialize", 10,
      std::bind(&CANInterfaceNode::startBrakeBenchInitialization, this, std::placeholders::_1));
#endif

  }

  if (!receive_only_ && control_period_sec_ > 0.0) {
    keepalive_timer_ = create_wall_timer(
      std::chrono::milliseconds(
        static_cast<int64_t>(std::max(0.001, control_period_sec_) * 1000.0)),
      std::bind(&CANInterfaceNode::sendControlFrame, this));
  }

  if (!receive_only_ && heartbeat_period_sec_ > 0.0) {
    heartbeat_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int64_t>(
        std::max(0.001, heartbeat_period_sec_) * 1000.0)),
      [this]() {
        if (emergency_ || checkSafety()) sendHeartbeatFrame();
      });
  }

  receive_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int64_t>(poll_interval_sec_ * 1000.0)),
    std::bind(&CANInterfaceNode::pollReceiver, this));

  mission_mode_cmd_pub_ = create_publisher<std_msgs::msg::String>(
    "/system/mission_mode_cmd", 10);
  start_command_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/start_command", 10);
  emergency_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/emergency", rclcpp::QoS(1).reliable().transient_local());

  if (!receive_only_ && !brake_bench_mode_) {
    emergency_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/system/emergency", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) latchEmergency("/system/emergency", false);
      });
  }

  if (mode_repeat_period_sec_ > 0.0) {
    mode_repeat_timer_ = create_wall_timer(
      std::chrono::milliseconds(
        static_cast<int64_t>(mode_repeat_period_sec_ * 1000.0)),
      std::bind(&CANInterfaceNode::repeatMissionMode, this));
  }


  if (receive_only_) {
    RCLCPP_WARN(get_logger(), "RECEIVE ONLY: control, heartbeat and shutdown transmission disabled.");
    return;
  }
  RCLCPP_INFO(get_logger(), "CAN Interface initialized (tx/rx separated).");
  RCLCPP_INFO(get_logger(),
    "Tx control frame 0x%X gated until first /system/devices_inspection; "
    "Rx mode frame 0x%X + state frame 0x%X + RES frame 0x%X.",
    static_cast<unsigned>(control_frame_id_),
    static_cast<unsigned>(vcu_frame_id_),
    static_cast<unsigned>(vcu_state_frame_id_),
    static_cast<unsigned>(res_frame_id_));
  RCLCPP_INFO(get_logger(),
    "GO gate %s: requires 0x%X[0] 7->8 then %.1fs (stale %.1fs).",
    go_gate_enabled_ ? "enabled" : "DISABLED",
    static_cast<unsigned>(vcu_state_frame_id_), go_gate_wait_sec_, go_gate_stale_sec_);
  RCLCPP_INFO(get_logger(),
    "Tx heartbeat 0x%X: dlc=1, %.0f ms, ungated from startup.",
    static_cast<unsigned>(heartbeat_frame_id_), heartbeat_period_sec_ * 1000.0);
}

void CANInterfaceNode::clearCommand()
{
  throttle_brake_ = 0.0;
  cmd_angle_ = 0.0;
}

void CANInterfaceNode::latchEmergency(const char * reason, bool report)
{
  if (emergency_) return;
  emergency_ = true;
  can_online_ = false;
  can_finished_ = false;
  clearCommand();
  sendHeartbeatFrame();
  if (tx_armed_ && !can_.send(packControlFrame(0.0, 0.0, false, false))) {
    RCLCPP_ERROR(get_logger(), "Failed to send final neutral control frame.");
  }
  if (report) publishEmergency(true);
  RCLCPP_ERROR(get_logger(), "CAN emergency latched: %s", reason);
}

bool CANInterfaceNode::checkSafety()
{
  if (receive_only_ || emergency_) return false;
  if (brake_bench_mode_) return true;
  const auto t = now();
  const bool mission_fresh = mission_time_.fresh(t);
  const bool command_fresh = command_time_.fresh(t);
  if (driving_) {
    // 只为尚未出现的输入留首帧宽限；迟到回调不能覆盖已到期的基线。
    if (!mission_fresh) {
      latchEmergency("mission state timeout", true);
    } else if (!(command_time_.seen() ? command_fresh : driving_since_.alive())) {
      latchEmergency("control command timeout", true);
    }
    if (emergency_) return false;
  }
  if (!mission_fresh || !mission_valid_ || !command_fresh || !can_online_ ||
    last_vcu_mission_mode_ == 1 ||
    (!driving_ && !inspecting_ && !can_finished_)) {
    clearCommand();
  } else if (!inspecting_ && !driving_) {
    throttle_brake_ = std::min(0.0, throttle_brake_);
  }
  return true;
}

void CANInterfaceNode::onMissionState(const wuta_msgs::msg::MissionState::SharedPtr msg)
{
  if (receive_only_ || emergency_) return;
  if (brake_bench_mode_) {
    bench_mission_active_ = msg->brake_bench_mode &&
      msg->mission_mode == State::MISSION_ACCELERATION && msg->state == State::EXPLORE;
    bench_mission_at_ = std::chrono::steady_clock::now();
    can_finished_ = msg->state == State::FINISH;
  } else {
    if (msg->state == State::EMERGENCY) {
      latchEmergency("EMERGENCY state", false);
      return;
    }
    if (!checkSafety()) return;
    mission_valid_ = !msg->brake_bench_mode && msg->state <= State::FINISH &&
      msg->mission_mode <= State::MISSION_EBS_TEST && acceptStamp(mission_time_, msg->header, now());
    if (mission_valid_) {
      const bool driving = msg->state == State::EXPLORE || msg->state == State::MAPPING_DONE ||
        msg->state == State::RACE;
      const bool inspecting = msg->state == State::INSPECTION &&
        msg->mission_mode == State::MISSION_INSPECTION;
      if (driving && !driving_) driving_since_.touch();
      if (driving != driving_ || inspecting != inspecting_) clearCommand();
      driving_ = driving;
      inspecting_ = inspecting;
      can_finished_ = msg->state == State::FINISH;
    }
  }
  sendControlFrame();
}

void CANInterfaceNode::onDevicesInspection(
  const wuta_msgs::msg::DevicesInspection::SharedPtr msg)
{
  if (!checkSafety()) return;
  if (!brake_bench_mode_ && !msg->ok) {
    latchEmergency("devices inspection failed", true);
    return;
  }
  can_online_ = msg->ok;
  if (!tx_armed_) {
    tx_armed_ = true;
    RCLCPP_INFO(get_logger(),
      "First devices inspection verdict received (ok=%d); 0x%X transmission enabled.",
      msg->ok, static_cast<unsigned>(control_frame_id_));
  }
  if (msg->ok) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "Devices inspection: ok=%d online=%d", msg->ok, can_online_);
  } else {
    RCLCPP_ERROR(get_logger(), "Devices inspection: ok=%d online=%d",
      msg->ok, can_online_);
  }
  sendControlFrame();
}

void CANInterfaceNode::onControlCommand(const autoware_msgs::msg::Command::SharedPtr msg)
{
  if (!checkSafety()) return;
  if (brake_bench_mode_) {
    bench_command_seen_ = true;
    bench_command_at_ = std::chrono::steady_clock::now();
  } else if (!std::isfinite(msg->speed) || !std::isfinite(msg->angle) ||
    !std::isfinite(msg->throttle_brake) || std::abs(msg->throttle_brake) > 1.0 ||
    !acceptStamp(command_time_, msg->header, now())) {
    clearCommand();
    sendControlFrame();
    return;
  }
  throttle_brake_ = msg->throttle_brake;  // 纵向开度 [-1,1]，Signal1 数据源
  cmd_angle_ = msg->angle;                // 转向角（deg），Signal2 数据源
  sendControlFrame();
}

void CANInterfaceNode::pollReceiver()
{
  checkSafety();
  CanFrame frame;
  while (can_.receive(frame)) {
    if (frame.can_id == static_cast<uint32_t>(vcu_frame_id_)) {
      parseVcuFrame(frame);
    } else if (frame.can_id == static_cast<uint32_t>(vcu_state_frame_id_)) {
      parseVcuStateFrame(frame);
    } else if (frame.can_id == static_cast<uint32_t>(res_frame_id_)) {
      parseResFrame(frame);
    }
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 停用SDO应答解析。
    else if (brake_bench_mode_ && frame.can_id == 0x583) {
      parseBrakeBenchSdo(frame);
    }
#endif
  }
  restoreModeCache();
}

void CANInterfaceNode::sendControlFrame()
{
  if (!checkSafety() || !tx_armed_) return;
  if (brake_bench_mode_) {
    const auto t = std::chrono::steady_clock::now();
    if (!bench_target_seen_ || bench_target_ == 0 ||
      std::chrono::duration<double>(t - bench_target_at_).count() > 0.5 ||
      last_res_state_ == kResEmergency || !can_online_ || !bench_command_seen_ || !bench_mission_active_ ||
      std::chrono::duration<double>(t - bench_command_at_).count() > 0.5 ||
      std::chrono::duration<double>(t - bench_mission_at_).count() > 0.5 ||
      !std::isfinite(throttle_brake_)) throttle_brake_ = 0.0;
    throttle_brake_ = bench_target_ == 3 ?
      std::clamp(throttle_brake_, 0.0, kBenchPreDriveLimit) :
      std::clamp(throttle_brake_, -1.0, 0.0);
    cmd_angle_ = 0.0;
  }
  const CanFrame frame = packControlFrame(
    brake_bench_mode_ && bench_target_ != 1 && bench_target_ != 3 ? 0.0 : throttle_brake_,
    cmd_angle_, can_online_, can_finished_);
  if (!can_.send(frame)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Failed to send control frame to the VCU on CAN bus.");
  }
}

CANInterfaceNode::~CANInterfaceNode()
{
  if (!receive_only_ && brake_bench_mode_ && tx_armed_) {
    can_.send(packControlFrame(0.0, 0.0, can_online_, can_finished_));
  }
}

CanFrame CANInterfaceNode::packControlFrame(
  double throttle_brake, double steer_deg, bool online, bool finished) const
{
  CanFrame frame;
  frame.can_id = static_cast<uint32_t>(control_frame_id_);  // 工控机→VCU 控制帧
  frame.dlc = 8;

  const uint16_t s1 = scaleLongitudinal(throttle_brake);   // 纵向：驱动/制动
  const uint16_t s2 = scaleLateral(steer_deg, max_steer_angle_);
  frame.data[0] = static_cast<uint8_t>((s1 >> 8) & 0xFF);
  frame.data[1] = static_cast<uint8_t>(s1 & 0xFF);
  frame.data[2] = static_cast<uint8_t>((s2 >> 8) & 0xFF);
  frame.data[3] = static_cast<uint8_t>(s2 & 0xFF);
  frame.data[4] = online ? 0x01 : 0x00;      // Signal3 工控机上线
  frame.data[5] = finished ? 0x01 : 0x00;    // Signal4 任务已完成
  frame.data[6] = 0x00;                      // Signal5 空
  frame.data[7] = 0x00;
  return frame;
}

void CANInterfaceNode::sendHeartbeatFrame()
{
  if (receive_only_) return;
  const CanFrame frame = packHeartbeatFrame();
  if (!can_.send(frame)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Failed to send heartbeat frame 0x%X on CAN bus.",
      static_cast<unsigned>(heartbeat_frame_id_));
  }
}

CanFrame CANInterfaceNode::packHeartbeatFrame() const
{
  CanFrame frame;
  frame.can_id = static_cast<uint32_t>(heartbeat_frame_id_);  // 标准帧
  frame.dlc = 1;                                              // DLC=1，只发 1 字节
  frame.data[0] = can_online_ ? kHeartbeatOnline : kHeartbeatOffline;
  return frame;  // 其余字节不参与 DLC，保持 0
}

void CANInterfaceNode::parseVcuFrame(const CanFrame & frame)
{
  if (frame.can_id != static_cast<uint32_t>(vcu_frame_id_)) return;

  if (frame.dlc < 1 || frame.dlc > 8) return;
  mode_cache_done_ = true;  // 启动以来已收到实时模式，禁止历史缓存覆盖。
  applyMissionMode(frame.data[0]);
}

void CANInterfaceNode::applyMissionMode(uint8_t vcu_mission_mode)
{

  if (vcu_mission_mode != last_vcu_mission_mode_) {
    const std::string mode = missionModeName(vcu_mission_mode);
    if (!mode.empty()) {
      std_msgs::msg::String msg;
      msg.data = mode;
      mission_mode_cmd_pub_->publish(msg);
      RCLCPP_INFO(get_logger(), "VCU mission mode %u -> mission mode '%s'.",
        vcu_mission_mode, mode.c_str());
    } else if (vcu_mission_mode == 1) {
      if (!receive_only_ && !brake_bench_mode_) {
        clearCommand();
        sendControlFrame();
      }
      RCLCPP_INFO(get_logger(), "Driving by human,FSD is ignored.");
    } else {
      RCLCPP_WARN(get_logger(), "Unknown VCU mission mode %u.", vcu_mission_mode);
    }
    last_vcu_mission_mode_ = vcu_mission_mode;
  }
}

void CANInterfaceNode::restoreModeCache()
{
  if (mode_cache_done_) return;
  ModeSnapshot snapshot;
  if (readModeCache(mode_cache_directory_, can_device_,
      static_cast<uint32_t>(vcu_frame_id_), mode_cache_max_age_sec_, snapshot,
      mode_cache_reason_)) {
    CanFrame frame;
    while (can_.receive(frame)) {
      if (frame.can_id == static_cast<uint32_t>(vcu_frame_id_)) parseVcuFrame(frame);
      else if (frame.can_id == static_cast<uint32_t>(vcu_state_frame_id_)) {
        parseVcuStateFrame(frame);
      } else if (frame.can_id == static_cast<uint32_t>(res_frame_id_)) parseResFrame(frame);
    }
    if (mode_cache_done_) return;
    mode_cache_done_ = true;
    RCLCPP_INFO(get_logger(),
      "Restored VCU mode %u from bridge cache (session=%s sequence=%llu age=%.3fs).",
      static_cast<unsigned>(snapshot.mode), snapshot.session.c_str(),
      static_cast<unsigned long long>(snapshot.sequence), snapshot.age_sec);
    applyMissionMode(snapshot.mode);
  } else if (std::chrono::steady_clock::now() >= mode_cache_deadline_) {
    mode_cache_done_ = true;
    RCLCPP_INFO(get_logger(), "Mode cache bootstrap skipped: %s; waiting for live CAN.",
      mode_cache_reason_.c_str());
  }
}

void CANInterfaceNode::repeatMissionMode()
{
  const std::string mode = missionModeName(last_vcu_mission_mode_);
  if (mode.empty()) return;
  std_msgs::msg::String msg;
  msg.data = mode;
  mission_mode_cmd_pub_->publish(msg);
}

void CANInterfaceNode::parseVcuStateFrame(const CanFrame & frame)
{
  if (frame.dlc < 1) return;
  vcu_state_at_ = std::chrono::steady_clock::now();
  const uint8_t state = frame.data[0];
  if (state == last_vcu_state_) return;

  if (last_vcu_state_ == 7 && state == 8) {
    vcu_selfcheck_seen_ = true;
    vcu_selfcheck_at_ = vcu_state_at_;
    RCLCPP_INFO(get_logger(),
      "VCU self-check complete (7->8); GO gate opens in %.1fs.", go_gate_wait_sec_);
  } else if (last_vcu_state_ == 0xFF && state == 8) {
    vcu_selfcheck_seen_ = true;
    vcu_selfcheck_at_ = vcu_state_at_;
    RCLCPP_WARN(get_logger(),
      "VCU already in state 8 at startup; GO gate waits %.1fs from now.",
      go_gate_wait_sec_);
  } else if (state != 8) {
    vcu_selfcheck_seen_ = false;
  }
  last_vcu_state_ = state;
  RCLCPP_INFO(get_logger(), "VCU vehicle state %u.", static_cast<unsigned>(state));
}

bool CANInterfaceNode::vcuGoGateOpen() const
{
  if (!go_gate_enabled_) return true;
  if (last_vcu_state_ != 8 || !vcu_selfcheck_seen_) return false;
  const auto t = std::chrono::steady_clock::now();
  if (go_gate_stale_sec_ > 0.0 &&
      std::chrono::duration<double>(t - vcu_state_at_).count() > go_gate_stale_sec_) {
    return false;
  }
  return std::chrono::duration<double>(t - vcu_selfcheck_at_).count() >= go_gate_wait_sec_;
}

void CANInterfaceNode::parseResFrame(const CanFrame & frame)
{
  if (frame.dlc < 1) return;
  const uint8_t res_state = frame.data[0];
  const bool changed = (res_state != last_res_state_);

  switch (res_state) {
    case kResStartButton:
      if (changed) {
        if (!receive_only_ && (!checkSafety() || !can_online_ || last_vcu_mission_mode_ == 1)) break;
        if (!vcuGoGateOpen()) {
          RCLCPP_WARN(get_logger(),
            "RES GO ignored: VCU self-check gate closed (vcu_state=%u, seen=%d).",
            static_cast<unsigned>(last_vcu_state_), vcu_selfcheck_seen_);
          break;
        }
        publishStartCommand(true);
        RCLCPP_INFO(get_logger(), "RES start button pressed -> start command.");
      }
      break;
    case kResEmergency:
      if (!receive_only_ && !brake_bench_mode_) {
        latchEmergency("RES EMERGENCY", true);
      } else if (changed) {
        publishEmergency(true);
        RCLCPP_ERROR(get_logger(), "RES EMERGENCY pressed!");
      }
      break;
    case kResRemoteOnline:
      if (changed) {
        RCLCPP_INFO(get_logger(), "RES remote online.");
      }
      break;
    default:
      if (changed) {
        RCLCPP_WARN(get_logger(), "Unknown RES state 0x%02X on 0x%X.",
          res_state, static_cast<unsigned>(frame.can_id));
      }
      break;
  }

  last_res_state_ = res_state;
}

#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
void CANInterfaceNode::publishBrakeBenchInitialized(bool success)
{
  if (!bench_initialized_pub_) return;
  std_msgs::msg::Bool result;
  result.data = success;
  bench_initialized_pub_->publish(result);
}

void CANInterfaceNode::failBrakeBenchInitialization(const std::string & reason)
{
  bench_init_running_ = false;
  bench_init_waiting_ = false;
  bench_initialized_ = false;
  stopBrakeBenchMotorBestEffort();
  throttle_brake_ = 0.0;
  publishBrakeBenchInitialized(false);
  sendControlFrame();
  publishEmergency(true);
  RCLCPP_ERROR(get_logger(), "Brake motor initialization failed: %s; neutral and EMERGENCY.",
    reason.c_str());
}

void CANInterfaceNode::startBrakeBenchInitialization(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!brake_bench_mode_ || receive_only_ || !msg->data) return;
  if (bench_init_attempted_) {
    if (!bench_init_running_) publishBrakeBenchInitialized(bench_initialized_);
    return;
  }
  bench_init_attempted_ = true;
  const auto t = std::chrono::steady_clock::now();
  if (!bench_mission_active_ || !can_online_ || !tx_armed_ ||
    !bench_command_seen_ || std::chrono::duration<double>(t - bench_mission_at_).count() > 0.5 ||
    std::chrono::duration<double>(t - bench_command_at_).count() > 0.5 ||
    last_res_state_ == kResEmergency) {
    failBrakeBenchInitialization("missing fresh active bench state/command or inspection");
    return;
  }
  throttle_brake_ = 0.0;
  sendControlFrame();
  CanFrame nmt;
  nmt.can_id = 0x000;
  nmt.dlc = 2;
  nmt.data[0] = 0x01;
  nmt.data[1] = 0x00;  // 严格保留最小代码的01 00广播。
  if (!can_.send(nmt)) {
    failBrakeBenchInitialization("NMT 01 00 write failed");
    return;
  }
  bench_device_touched_ = true;
  bench_init_step_ = 0;
  bench_init_running_ = true;
  bench_init_waiting_ = false;
  bench_init_send_at_ = t + std::chrono::milliseconds(20);
  RCLCPP_INFO(get_logger(), "Brake motor setup started: exact minimal-code sequence; final EF deferred to controller request.");
}

CanFrame CANInterfaceNode::brakeBenchInitFrame() const
{
  static const std::array<uint8_t, 8> steps[] = {
    {0x2B, 0x40, 0x60, 0x00, 0x01, 0x00, 0x00, 0x00},
    {0x2B, 0x40, 0x60, 0x00, 0x03, 0x00, 0x00, 0x00},
    {0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00},
    {0x2F, 0x60, 0x60, 0x00, 0x04, 0x00, 0x00, 0x00},
    {0x23, 0x81, 0x60, 0x00, 0x02, 0x00, 0x00, 0x00},
    {0x2B, 0x71, 0x60, 0x00, 0xE8, 0x03, 0x00, 0x00},
    {0x2B, 0x87, 0x60, 0x00, 0xE8, 0x03, 0x00, 0x00},
    {0x2B, 0x40, 0x60, 0x00, 0xEF, 0x00, 0x00, 0x00},
    {0x2B, 0x71, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x2B, 0x40, 0x60, 0x00, 0x1F, 0x01, 0x00, 0x00}};
  CanFrame frame;
  frame.can_id = 0x603;
  frame.dlc = 8;
  frame.data = steps[bench_init_step_];
  return frame;
}

void CANInterfaceNode::tickBrakeBenchInitialization()
{
  if (!bench_init_running_) return;
  const auto t = std::chrono::steady_clock::now();
  if (bench_init_step_ < 8 && (!bench_target_seen_ ||
    std::chrono::duration<double>(t - bench_target_at_).count() > 0.5 ||
    !bench_mission_active_ || !can_online_ || last_res_state_ == kResEmergency ||
    std::chrono::duration<double>(t - bench_mission_at_).count() > 0.5 ||
    std::chrono::duration<double>(t - bench_command_at_).count() > 0.5)) {
    failBrakeBenchInitialization("bench state/input lost or emergency during initialization");
    return;
  }
  if (bench_init_waiting_) {
    if (t > bench_init_deadline_) failBrakeBenchInitialization("SDO response timeout");
    return;
  }
  if (t < bench_init_send_at_) return;
  const auto frame = brakeBenchInitFrame();
  if (!can_.send(frame)) {
    failBrakeBenchInitialization("SDO request write failed");
    return;
  }
  bench_init_send_at_ = t + std::chrono::milliseconds(bench_init_step_ == 3 ? 2 : 20);
  bench_init_waiting_ = true;
  bench_init_deadline_ = t + std::chrono::milliseconds(500);
  RCLCPP_INFO(get_logger(), "Brake motor SDO step %zu: index=0x%02X%02X cmd=0x%02X",
    bench_init_step_ + 1, frame.data[2], frame.data[1], frame.data[0]);
}

void CANInterfaceNode::parseBrakeBenchSdo(const CanFrame & frame)
{
  if (!bench_init_running_ || !bench_init_waiting_ || frame.dlc < 4) return;
  const auto request = brakeBenchInitFrame();
  if (frame.data[1] != request.data[1] || frame.data[2] != request.data[2] ||
    frame.data[3] != request.data[3]) return;
  if (frame.dlc != 8 || frame.data[0] == 0x80) {
    failBrakeBenchInitialization("SDO abort or invalid response length");
    return;
  }
  if (frame.data[0] != 0x60) {
    failBrakeBenchInitialization("unexpected SDO write response");
    return;
  }
  bench_init_waiting_ = false;
  ++bench_init_step_;
  if (bench_init_step_ == 7) {
    bench_init_running_ = false;
    bench_initialized_ = true;
    publishBrakeBenchInitialized(true);
    RCLCPP_INFO(get_logger(), "Brake motor setup acknowledged: waiting for controller delay before final EF start.");
  } else if (bench_init_step_ == 8 || bench_init_step_ == 10) {
    bench_init_running_ = false;
    RCLCPP_INFO(get_logger(), "Brake motor %s acknowledged.",
      bench_init_step_ == 8 ? "EF start" : "zero torque/pause");
  }
}

void CANInterfaceNode::updateBrakeBenchMotor(double opening)
{
  if (!brake_bench_mode_ || receive_only_ || !bench_initialized_) return;
  if (last_res_state_ == kResEmergency) opening = 0.0;
  if (opening <= 0.0) {
    if (!bench_motor_active_) return;
    bench_motor_active_ = false;
    bench_init_step_ = 8;  // 立即覆盖未完成的制动事务，清零后暂停。
  } else {
    if (bench_init_running_ || bench_motor_active_ || bench_motor_started_once_) return;
    bench_motor_started_once_ = true;
    bench_motor_active_ = true;
    bench_init_step_ = 7;
  }
  bench_init_running_ = true;
  bench_init_waiting_ = false;
  bench_init_send_at_ = std::chrono::steady_clock::now();
}

void CANInterfaceNode::stopBrakeBenchMotorBestEffort()
{
  if (receive_only_ || !brake_bench_mode_ || !bench_device_touched_) return;
  CanFrame zero;
  zero.can_id = 0x603; zero.dlc = 8;
  zero.data = {0x2B, 0x71, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00};
  const bool zero_ok = can_.send(zero);
  zero.data = {0x2B, 0x40, 0x60, 0x00, 0x1F, 0x01, 0x00, 0x00};
  const bool pause_ok = can_.send(zero);
  bench_motor_active_ = false;
  if (!zero_ok || !pause_ok) RCLCPP_ERROR(get_logger(), "Brake motor stop write failed.");
}

#endif
void CANInterfaceNode::publishStartCommand(bool start)
{
  std_msgs::msg::Bool msg;
  msg.data = start;
  start_command_pub_->publish(msg);
}

void CANInterfaceNode::publishEmergency(bool emergency)
{
  std_msgs::msg::Bool msg;
  msg.data = emergency;
  emergency_pub_->publish(msg);
}

}  // namespace can_interface

#ifndef CAN_INTERFACE_NO_MAIN
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<can_interface::CANInterfaceNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
#endif
