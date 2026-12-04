#include "mission_manager/mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace mission_manager
{

using State = wuta_msgs::msg::MissionState;

MissionManager::MissionManager(const rclcpp::NodeOptions & options)
: Node("mission_manager", options)
{
  // 任务模式由上游 /system/mission_mode_cmd 派发（见 onMissionModeCmd），此处无参数默认值
  brake_bench_mode_ = declare_parameter("brake_bench_mode", false);
  manual_record_mode_ = declare_parameter("manual_record_mode", false);
  if (manual_record_mode_ && brake_bench_mode_) throw std::invalid_argument("manual record conflicts with brake bench");
  trackdrive_finish_laps_ = declare_parameter(
    "trackdrive_finish_laps", trackdrive_finish_laps_);

  // 开机传感器自检（心跳监控）
  check_lidar_ = declare_parameter("check_lidar", check_lidar_);
  check_imu_ = declare_parameter("check_imu", check_imu_);
  check_camera_ = declare_parameter("check_camera", check_camera_);
  sensor_timeout_sec_ = declare_parameter(
    "sensor_timeout_sec", sensor_timeout_sec_);
  selfcheck_interval_sec_ = declare_parameter(
    "selfcheck_interval_sec", selfcheck_interval_sec_);
  selfcheck_grace_sec_ = declare_parameter(
    "selfcheck_grace_sec", selfcheck_grace_sec_);
  startup_time_ = now();

  // Publishers
  state_pub_ = create_publisher<State>("/system/mission_state", 10);
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  devices_inspection_pub_ = create_publisher<wuta_msgs::msg::DevicesInspection>(
    "/system/devices_inspection", 10);
  emergency_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/emergency", latched_qos);

  // Subscribers — normal mission
  cone_map_sub_ = create_subscription<wuta_msgs::msg::ConeMap>(
    "/mapping/cone_map", 10,
    std::bind(&MissionManager::onConeMap, this, std::placeholders::_1));

  // 急停：latched 订阅（transient_local）——can_interface 收到 RES 急停（0x1E4 Byte1=0x10）
  // 后锁存发布，本节点晚启动/重启也要能立即拿到已置位的急停态（volatile 收不到历史）。
  // 注意本节点自检失败时也会向同一话题发布，会收到自己发的消息；EMERGENCY 幂等，无害。
  emergency_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/emergency", latched_qos,
    std::bind(&MissionManager::onEmergency, this, std::placeholders::_1));

  mission_mode_sub_ = create_subscription<std_msgs::msg::String>(
    "/system/mission_mode_cmd", 10,
    std::bind(&MissionManager::onMissionModeCmd, this, std::placeholders::_1));

  // RES 发车放行：AMI 选完模式后仍需 0x1E4 Byte1=0x13 才启动（见 advanceWhenReady）
  start_command_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/start_command", 10,
    std::bind(&MissionManager::onStartCommand, this, std::placeholders::_1));

  mission_complete_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/mission_complete", 10,
    std::bind(&MissionManager::onMissionComplete, this, std::placeholders::_1));

  lap_count_sub_ = create_subscription<std_msgs::msg::UInt32>(
    "/system/lap_count", latched_qos,
    std::bind(&MissionManager::onLapCount, this, std::placeholders::_1));

  global_centerline_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/planning/global_centerline_ready", latched_qos,
    std::bind(
      &MissionManager::onGlobalCenterlineReady, this, std::placeholders::_1));

  localization_status_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/localization_ready", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      localization_ready_ = msg->data;
      advanceWhenReady();
      advanceRaceWhenReady();
    });

  // ---------------------------------------------------------------------------
  // 开机传感器自检：订阅设备数据流，心跳超时即判故障
  // ---------------------------------------------------------------------------
  lidar_data_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    declare_parameter("lidar_topic", "/rslidar_points"),
    rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      (void)msg;
      lidar_last_seen_ = now();
      advanceWhenReady();
    });
  declare_parameter("imu_topic", "/chcnav/odometry");  // 保留部署输出配置
  imu_data_sub_ = create_subscription<msg_interfaces::msg::Hcinspvatzcb>(
    declare_parameter("ins_heartbeat_topic", "/chcnav/devpvt"), rclcpp::SensorDataQoS(),
    [this](const msg_interfaces::msg::Hcinspvatzcb::SharedPtr msg) {
      imu_last_seen_ = now();
      gnss_status_ = static_cast<int>(msg->stat[1]);
      advanceWhenReady();
      advanceRaceWhenReady();
    });
  camera_data_sub_ = create_subscription<sensor_msgs::msg::Image>(
    declare_parameter("camera_topic", "/zed/zed_node/rgb/image_rect_color"),
    rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      (void)msg;
      camera_last_seen_ = now();
    });

  // Periodic state broadcast at 10 Hz
  state_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&MissionManager::publishState, this));

  // 开机自检定时器
  selfcheck_timer_ = create_wall_timer(
    std::chrono::milliseconds(
      static_cast<int64_t>(std::max(0.1, selfcheck_interval_sec_) * 1000.0)),
    std::bind(&MissionManager::selfCheckTick, this));

  RCLCPP_INFO(get_logger(), "Mission Manager initialized. mode=%u state=IDLE",
    static_cast<unsigned>(mission_mode_));
}

bool MissionManager::lidarReady() const
{
  const double age = lidar_last_seen_.nanoseconds() == 0
    ? -1.0 : (now() - lidar_last_seen_).seconds();
  return !sensor_fault_ && age >= 0.0 && age <= sensor_timeout_sec_;
}

bool MissionManager::gnssReady() const
{
  return gnss_status_ == 4 && imu_last_seen_.nanoseconds() != 0 &&
    (now() - imu_last_seen_).seconds() >= 0.0 &&
    (now() - imu_last_seen_).seconds() <= sensor_timeout_sec_;
}

bool MissionManager::startupGnssReady() const
{
  // 车检不设GNSS门槛；设备在线仍由selfCheckTick独立检查。
  // 其他模式的启动及RACE继续要求新鲜状态4。
  return mission_mode_ == State::MISSION_INSPECTION || gnssReady();
}

void MissionManager::refreshLidarReady()
{
  lidar_ready_ = lidarReady();
}

MissionManager::RaceGates MissionManager::raceGates() const
{
  RaceGates gates{};
  gates.first_lap_complete = lap_count_ >= 1;
  // /system/localization_ready already aggregates freshness, confidence and
  // the NDT map gate; mission only consumes that conclusion.
  gates.passed = map_closed_ && map_quality_ok_ && global_centerline_ready_ &&
    localization_ready_ && gates.first_lap_complete && gnssReady();
  return gates;
}

std::string MissionManager::waitingReasons() const
{
  if (manual_record_mode_ && current_state_ != State::EMERGENCY) return "manual_record";
  std::vector<std::string> reasons;
  const auto require = [&reasons](bool passed, const char *name) {
      if (!passed) reasons.emplace_back(name);
    };
  if (current_state_ == State::IDLE || current_state_ == State::READY) {
    if (brake_bench_mode_) {
      require(mode_selected_ && mission_mode_ == State::MISSION_ACCELERATION, "acceleration_mode");
      require(start_requested_, "go");
    } else {
      require(startupGnssReady(), "gnss");
      if (mission_mode_ != State::MISSION_INSPECTION) {
        require(lidarReady(), "lidar");
        require(localization_ready_, "localization");
      }
      require(mode_selected_, "mode");
      require(start_requested_, "go");
    }
  } else if (current_state_ == State::MAPPING_DONE) {
    require(gnssReady(), "gnss");
    const auto gates = raceGates();
    require(map_closed_, "map_closed");
    require(map_quality_ok_, "map_quality");
    require(global_centerline_ready_, "centerline");
    require(localization_ready_, "localization");
    require(gates.first_lap_complete, "lap");
  } else if (current_state_ == State::EMERGENCY) {
    reasons.emplace_back("emergency");
  } else if (current_state_ == State::FINISH) {
    reasons.emplace_back("finished");
  }
  std::string result;
  for (const auto &reason : reasons) {
    if (!result.empty()) result += ',';
    result += reason;
  }
  return result.empty() ? "none" : result;
}

void MissionManager::advanceWhenReady()
{
  if (manual_record_mode_) return;
  if (brake_bench_mode_) {
    if (current_state_ != State::IDLE && current_state_ != State::READY) return;
    if (!mode_selected_ || mission_mode_ != State::MISSION_ACCELERATION) return;
    if (current_state_ == State::IDLE) transitionTo(State::READY);
    if (start_requested_) {
      start_requested_ = false;
      transitionTo(State::EXPLORE);
    }
    return;
  }
  refreshLidarReady();
  if (!startupGnssReady()) return;
  if (lidar_ready_ && localization_ready_ && current_state_ == State::IDLE) {
    transitionTo(State::READY);
  }

  // 启动条件 = 已选模式（0x501）+ 已收到 RES GO 放行（0x1E4 Byte1=0x13），
  // 且 GO 必须是本次档位选择之后按下的（见 onMissionModeCmd 对 start_requested_ 的清除）。
  // mode_selected_ 必不可少：mission_mode_ 有默认值（MISSION_TRACKDRIVE），
  // 若只看 GO，一个早到的 GO 会把状态推成 EXPLORE(trackdrive)。
  if (!start_requested_ || !mode_selected_) return;

  // 车检：台架演示，选完模式按下 GO 即进 INSPECTION（IDLE 也放行，保持旧行为）
  if (mission_mode_ == State::MISSION_INSPECTION &&
      (current_state_ == State::IDLE || current_state_ == State::READY))
  {
    start_requested_ = false;  // 用后即清，避免 GO 重放再次触发
    RCLCPP_INFO(get_logger(), "Inspection triggered by RES start command.");
    transitionTo(State::INSPECTION);
    return;
  }

  if (current_state_ == State::READY && lidar_ready_ && localization_ready_) {
    start_requested_ = false;  // 用后即清，避免 GO 重放再次触发
    RCLCPP_INFO(
      get_logger(), "RES start command accepted (mission_mode=%u).",
      static_cast<unsigned>(mission_mode_));
    transitionTo(State::EXPLORE);
  }
}

void MissionManager::advanceRaceWhenReady()
{
  if (manual_record_mode_) return;
  if (!gnssReady()) return;
  if (current_state_ != State::MAPPING_DONE) return;

  if (raceGates().passed)
  {
    RCLCPP_INFO(
      get_logger(),
      "Race gates passed: map_closed=true map_quality=true "
      "localization=true global_centerline=true first_lap=true.");
    transitionTo(State::RACE);
  }
}

void MissionManager::transitionTo(uint8_t new_state)
{
  if (new_state == current_state_) return;

  const auto state_name = [](uint8_t s) -> std::string {
    switch (s) {
      case State::IDLE:         return "IDLE";
      case State::READY:        return "READY";
      case State::INSPECTION:   return "INSPECTION";
      case State::EXPLORE:      return "EXPLORE";
      case State::MAPPING_DONE: return "MAPPING_DONE";
      case State::RACE:         return "RACE";
      case State::FINISH:       return "FINISH";
      case State::EMERGENCY:    return "EMERGENCY";
      default:                  return "UNKNOWN";
    }
  };

  RCLCPP_INFO(get_logger(), "State: %s → %s",
    state_name(current_state_).c_str(), state_name(new_state).c_str());

  current_state_ = new_state;

  // Localization mode and the formal lap counter are owned by
  // localization_manager; mission only broadcasts the task phase.
  publishState();
}

void MissionManager::publishState()
{
  State msg;
  msg.header.stamp    = now();
  msg.state           = current_state_;
  msg.mission_mode    = mission_mode_;
  msg.localization_mode = localization_mode_;
  msg.brake_bench_mode = brake_bench_mode_;
  msg.description = "lap=" + std::to_string(lap_count_) +
    " mode_selected=" + std::to_string(mode_selected_) +
    " go_count=" + std::to_string(go_received_count_) +
    " go_pending=" + std::to_string(start_requested_) +
    " lidar_ready=" + std::to_string(lidarReady()) +
    " gnss_status=" + std::to_string(gnss_status_) +
    " gnss_ready=" + std::to_string(startupGnssReady()) +
    " localization_ready=" + std::to_string(localization_ready_) +
    " map_closed=" + std::to_string(map_closed_) +
    " map_quality=" + std::to_string(map_quality_ok_) +
    " centerline_ready=" + std::to_string(global_centerline_ready_) +
    " manual_record=" + std::to_string(manual_record_mode_) +
    " brake_bench=" + std::to_string(brake_bench_mode_) +
    " sensor_checks_exempt=" + std::to_string(brake_bench_mode_) +
    " diag_version=2 wait=" + waitingReasons();
  state_pub_->publish(msg);
}

void MissionManager::onConeMap(const wuta_msgs::msg::ConeMap::SharedPtr msg)
{
  if (mission_mode_ != State::MISSION_TRACKDRIVE || !msg->is_closed) return;

  map_closed_ = true;
  // Quality is calculated by cone_map_builder; mission only consumes it.
  map_quality_ok_ = msg->quality_ok;
  if (current_state_ == State::EXPLORE) {
    RCLCPP_INFO(
      get_logger(),
      "Cone map closed. red=%zu blue=%zu quality=%s",
      msg->red_cones.size(), msg->blue_cones.size(),
      map_quality_ok_ ? "PASS" : "FAIL");
    transitionTo(State::MAPPING_DONE);
  }
  advanceRaceWhenReady();
}

void MissionManager::onGlobalCenterlineReady(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  global_centerline_ready_ = msg->data;
  advanceRaceWhenReady();
}

void MissionManager::onLapCount(const std_msgs::msg::UInt32::SharedPtr msg)
{
  lap_count_ = msg->data;
  advanceRaceWhenReady();

  if (mission_mode_ != State::MISSION_TRACKDRIVE) return;
  if (current_state_ != State::EXPLORE &&
      current_state_ != State::MAPPING_DONE &&
      current_state_ != State::RACE)
  {
    return;
  }
  if (lap_count_ >= static_cast<uint32_t>(std::max(1, trackdrive_finish_laps_)))
  {
    RCLCPP_INFO(
      get_logger(), "Trackdrive finish: %u laps reached.", lap_count_);
    transitionTo(State::FINISH);
  }
}

void MissionManager::onEmergency(const std_msgs::msg::Bool::SharedPtr msg)
{
  // 仅负责 mission_state 状态切换；刹车动作（控制输出归零）由 controller_node 负责
  if (msg->data) {
    // 急停是安全事件而非程序错误，按 WARN 记录（可见但不误报为故障）
    RCLCPP_WARN(get_logger(), "EMERGENCY triggered!");
    transitionTo(State::EMERGENCY);
  }
}

void MissionManager::onStartCommand(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (manual_record_mode_) return;
  if (!msg->data) return;
  ++go_received_count_;
  start_requested_ = true;
  advanceWhenReady();
}

void MissionManager::onMissionModeCmd(const std_msgs::msg::String::SharedPtr msg)
{
  if (manual_record_mode_) return;
  if (current_state_ != State::IDLE && current_state_ != State::READY) {
    // 节流：can_interface 会对当前档位做保活重发（默认 1Hz），非 IDLE/READY 期间
    // 每次重发都会走到这里，不节流会按 1Hz 刷屏。
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Cannot change mission mode in state %d", current_state_);
    return;
  }
  const uint8_t prev_mission_mode = mission_mode_;
  if (msg->data == "trackdrive")    mission_mode_ = State::MISSION_TRACKDRIVE;
  else if (msg->data == "skidpad")  mission_mode_ = State::MISSION_SKIDPAD;
  else if (msg->data == "acceleration") mission_mode_ = State::MISSION_ACCELERATION;
  else if (msg->data == "inspection")   mission_mode_ = State::MISSION_INSPECTION;
  else if (msg->data == "ebs_test")     mission_mode_ = State::MISSION_EBS_TEST;
  else {
    RCLCPP_WARN(get_logger(), "Unknown mission mode: %s", msg->data.c_str());
    return;
  }
  // can_interface 会周期性保活重发当前档位（默认 1Hz），仅在档位真正变化时记录
  if (mission_mode_ != prev_mission_mode) {
    RCLCPP_INFO(get_logger(), "Mission mode set to: %s", msg->data.c_str());
    // 档位变化 = 重新开始一次发车授权：丢弃此前按下的 GO。否则 start_requested_
    // 会无限期挂着，之后任何时候选模式都会直接发车（vcan0 实测：先按 GO、6.8s
    // 后再选模式同样进 EXPLORE）。保活重发的同值档位不清除。
    start_requested_ = false;
  }
  // 选模式 ≠ 启动：仍需 RES GO 放行（0x1E4 Byte1=0x13 → /system/start_command）。
  // 末尾仍补一次 advanceWhenReady：同一回调内条件可能已齐备。
  mode_selected_ = true;
  publishState();
  advanceWhenReady();
}

void MissionManager::onMissionComplete(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (manual_record_mode_) return;
  if (!msg->data) return;
  // 车检动作演示完成 → FINISH（与正常项目一致，由 controller 回报）
  if (current_state_ == State::INSPECTION) {
    RCLCPP_INFO(get_logger(), "Inspection complete, FINISH.");
    transitionTo(State::FINISH);
    return;
  }
  if (mission_mode_ == State::MISSION_TRACKDRIVE) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring external Trackdrive completion; /system/lap_count owns the finish.");
    return;
  }
  if (current_state_ == State::EXPLORE || current_state_ == State::MAPPING_DONE ||
      current_state_ == State::RACE) {
    transitionTo(State::FINISH);
  }
}

void MissionManager::selfCheckTick()
{
  if (brake_bench_mode_) {
    // 这是台架运行检查结论，不代表真实传感器在线；实际状态由原诊断保留。
    publishDevicesInspection(current_state_ != State::EMERGENCY, {});
    return;
  }
  refreshLidarReady();
  if (sensor_fault_) return;  // 故障已锁存，保持 EMERGENCY
  const bool any_checked = check_lidar_ || check_imu_ || check_camera_;
  if (!any_checked) return;  
  const double up = (now() - startup_time_).seconds();

  // 宽限期内允许陆续上线；过期后：从未上线 或 中途断开 均判故障
  const auto offline = [&](const rclcpp::Time & last, bool enabled) {
    if (!enabled) return false;
    if (last.nanoseconds() == 0) return up > selfcheck_grace_sec_;
    return (now() - last).seconds() > sensor_timeout_sec_;
  };
  const bool lidar_off = offline(lidar_last_seen_, check_lidar_);
  const bool imu_off   = offline(imu_last_seen_,   check_imu_);
  const bool cam_off   = offline(camera_last_seen_, check_camera_);

  if (lidar_off || imu_off || cam_off) {
    sensor_fault_ = true;
    RCLCPP_ERROR(get_logger(), "Sensor self-check FAILED. EMERGENCY.");
    transitionTo(State::EMERGENCY);
    std::vector<std::string> failures;
    if (lidar_off) failures.push_back("lidar");
    if (imu_off)   failures.push_back("imu");
    if (cam_off)   failures.push_back("camera");
    publishDevicesInspection(false, failures);  // 通知 can_interface → Signal3=0 → VCU 切 EMERGENCY
    // 急停总线：自检失败与 VCU 侧急停同一通道，controller 收到后归零控制
    std_msgs::msg::Bool emergency;
    emergency.data = true;
    emergency_pub_->publish(emergency);
    return;
  }

  // 全部已上线且在线：持续上报 ok（can_interface → Signal3=1）；宽限期内未全上线则不发布
  const bool all_seen =
    (!check_lidar_  || lidar_last_seen_.nanoseconds() != 0) &&
    (!check_imu_    || imu_last_seen_.nanoseconds() != 0) &&
    (!check_camera_ || camera_last_seen_.nanoseconds() != 0);
  if (all_seen) {
    publishDevicesInspection(true, {});
  }
}

void MissionManager::publishDevicesInspection(
  bool ok, const std::vector<std::string> & failures)
{
  wuta_msgs::msg::DevicesInspection msg;
  msg.ok = ok;
  msg.failures = failures;
  devices_inspection_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "Devices inspection published: ok=%d", ok);
}

}  // namespace mission_manager

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mission_manager::MissionManager>());
  rclcpp::shutdown();
  return 0;
}
