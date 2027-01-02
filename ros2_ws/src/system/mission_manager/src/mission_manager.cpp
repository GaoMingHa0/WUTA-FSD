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
  brake_bench_mode_ = declare_parameter("brake_bench_mode", false);
  manual_record_mode_ = declare_parameter("manual_record_mode", false);
  if (manual_record_mode_ && brake_bench_mode_) throw std::invalid_argument("manual record conflicts with brake bench");
  trackdrive_finish_laps_ = std::max<int64_t>(1, declare_parameter(
    "trackdrive_finish_laps", trackdrive_finish_laps_));

  check_lidar_ = declare_parameter("check_lidar", check_lidar_);
  check_imu_ = declare_parameter("check_imu", check_imu_);
  check_camera_ = declare_parameter("check_camera", check_camera_);
  sensor_timeout_sec_ = declare_parameter(
    "sensor_timeout_sec", sensor_timeout_sec_);
  selfcheck_interval_sec_ = declare_parameter(
    "selfcheck_interval_sec", selfcheck_interval_sec_);
  selfcheck_grace_sec_ = declare_parameter(
    "selfcheck_grace_sec", selfcheck_grace_sec_);
  startup_.touch();

  state_pub_ = create_publisher<State>("/system/mission_state", 10);
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  devices_inspection_pub_ = create_publisher<wuta_msgs::msg::DevicesInspection>(
    "/system/devices_inspection", 10);
  emergency_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/emergency", latched_qos);

  cone_map_sub_ = create_subscription<wuta_msgs::msg::ConeMap>(
    "/mapping/cone_map", 10,
    std::bind(&MissionManager::onConeMap, this, std::placeholders::_1));

  emergency_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/emergency", latched_qos,
    std::bind(&MissionManager::onEmergency, this, std::placeholders::_1));

  mission_mode_sub_ = create_subscription<std_msgs::msg::String>(
    "/system/mission_mode_cmd", 10,
    std::bind(&MissionManager::onMissionModeCmd, this, std::placeholders::_1));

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

  global_path_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/planning/global_path_ready", latched_qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      // 只接受本次闭图后由规划节点确认的比赛路径，忽略上一次任务的锁存值。
      global_path_ready_ = msg->data &&
        (current_state_ == State::MAPPING_DONE || current_state_ == State::RACE);
      advanceRaceWhenReady();
    });

  localization_status_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/localization_ready", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      checkRuntime();
      localization_.touch();
      localization_ready_ = msg->data;
      if (msg->data) localization_bad_since_.reset();
      else if (!localization_bad_since_.seen()) localization_bad_since_.touch();
      advanceWhenReady();
      advanceRaceWhenReady();
    });

  lidar_data_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    declare_parameter("lidar_topic", "/rslidar_points"),
    rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      checkRuntime();
      const auto & stamp = msg->header.stamp;
      lidar_valid_ = stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
        lidar_.accept(rclcpp::Time(stamp), now(), sensor_timeout_sec_);
      advanceWhenReady();
    });
  declare_parameter("imu_topic", "/chcnav/odometry");  // 保留部署输出配置
  imu_data_sub_ = create_subscription<std_msgs::msg::UInt8>(
    declare_parameter("ins_heartbeat_topic", "/chcnav/gnss_status"), rclcpp::SensorDataQoS(),
    [this](const std_msgs::msg::UInt8::SharedPtr msg) {
      checkRuntime();
      gnss_.touch();
      gnss_status_ = static_cast<int>(msg->data);
      if (gnss_status_ == 4) gnss_bad_since_.reset();
      else if (!gnss_bad_since_.seen()) gnss_bad_since_.touch();
      advanceWhenReady();
      advanceRaceWhenReady();
    });
  camera_data_sub_ = create_subscription<sensor_msgs::msg::Image>(
    declare_parameter("camera_topic", "/zed/zed_node/rgb/image_rect_color"),
    rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      checkRuntime();
      const auto & stamp = msg->header.stamp;
      camera_valid_ = stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
        camera_.accept(rclcpp::Time(stamp), now(), sensor_timeout_sec_);
    });

  state_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this]() {checkRuntime(); publishState();});

  selfcheck_timer_ = create_wall_timer(
    std::chrono::milliseconds(
      static_cast<int64_t>(std::max(0.1, selfcheck_interval_sec_) * 1000.0)),
    std::bind(&MissionManager::selfCheckTick, this));

  RCLCPP_INFO(get_logger(), "Mission Manager initialized. mode=%u state=IDLE",
    static_cast<unsigned>(mission_mode_));
}

bool MissionManager::lidarReady() const
{
  return !sensor_fault_ && lidar_valid_ && lidar_.fresh(now(), sensor_timeout_sec_);
}

bool MissionManager::gnssReady() const
{
  return gnss_status_ == 4 && gnss_.alive(sensor_timeout_sec_);
}

bool MissionManager::localizationReady() const
{
  return localization_ready_ && localization_.alive();
}

void MissionManager::checkRuntime()
{
  if (!driving()) return;
  if (!localization_.alive() || (localization_bad_since_.seen() && !localization_bad_since_.alive())) {
    latchEmergency({"localization"}, true);
  } else if (!gnss_.alive(sensor_timeout_sec_) ||
    (gnss_bad_since_.seen() && !gnss_bad_since_.alive(sensor_timeout_sec_))) {
    latchEmergency({"gnss"}, true);
  } else if (check_lidar_ && !lidar_.fresh(now(), sensor_timeout_sec_)) {
    latchEmergency({"lidar"}, true);
  } else if (check_camera_ && !camera_.fresh(now(), sensor_timeout_sec_) &&
    (camera_.seen() || !startup_.alive(selfcheck_grace_sec_))) {
    latchEmergency({"camera"}, true);
  }
}

bool MissionManager::driving() const
{
  return !brake_bench_mode_ && !manual_record_mode_ &&
    (current_state_ == State::EXPLORE || current_state_ == State::MAPPING_DONE ||
    current_state_ == State::RACE);
}

bool MissionManager::startupGnssReady() const
{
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
  gates.passed = map_closed_ && map_quality_ok_ && global_centerline_ready_ && global_path_ready_ &&
    localizationReady() && gates.first_lap_complete && gnssReady();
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
        require(localizationReady(), "localization");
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
    require(global_path_ready_, "global_path");
    require(localizationReady(), "localization");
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
  if (lidar_ready_ && localizationReady() && current_state_ == State::IDLE) {
    transitionTo(State::READY);
  }

  if (!start_requested_ || !mode_selected_) return;

  if (mission_mode_ == State::MISSION_INSPECTION &&
      (current_state_ == State::IDLE || current_state_ == State::READY))
  {
    start_requested_ = false;  // 用后即清，避免 GO 重放再次触发
    RCLCPP_INFO(get_logger(), "Inspection triggered by RES start command.");
    transitionTo(State::INSPECTION);
    return;
  }

  if (current_state_ == State::READY && lidar_ready_ && localizationReady()) {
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
      "localization=true global_centerline=true global_path=true first_lap=true.");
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
  msg.trackdrive_finish_laps = trackdrive_finish_laps_;
  msg.description = "lap=" + std::to_string(lap_count_) +
    " mode_selected=" + std::to_string(mode_selected_) +
    " go_count=" + std::to_string(go_received_count_) +
    " go_pending=" + std::to_string(start_requested_) +
    " lidar_ready=" + std::to_string(lidarReady()) +
    " gnss_status=" + std::to_string(gnss_status_) +
    " gnss_ready=" + std::to_string(startupGnssReady()) +
    " localization_ready=" + std::to_string(localizationReady()) +
    " map_closed=" + std::to_string(map_closed_) +
    " map_quality=" + std::to_string(map_quality_ok_) +
    " centerline_ready=" + std::to_string(global_centerline_ready_) +
    " global_path_ready=" + std::to_string(global_path_ready_) +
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
  map_quality_ok_ = msg->quality_ok;
  if (current_state_ == State::EXPLORE) {
    RCLCPP_INFO(
      get_logger(),
      "Cone map closed. blue=%zu yellow=%zu quality=%s",
      msg->blue_cones.size(), msg->yellow_cones.size(),
      map_quality_ok_ ? "PASS" : "FAIL");
    transitionTo(State::MAPPING_DONE);
  }
  advanceRaceWhenReady();
}

void MissionManager::onGlobalCenterlineReady(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  global_centerline_ready_ = msg->data;
  if (!global_centerline_ready_) global_path_ready_ = false;
  advanceRaceWhenReady();
}

void MissionManager::onLapCount(const std_msgs::msg::UInt32::SharedPtr msg)
{
  lap_count_ = msg->data;
  advanceRaceWhenReady();
}

void MissionManager::onEmergency(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) latchEmergency({"external"}, false);
}

void MissionManager::latchEmergency(const std::vector<std::string> & failures, bool report)
{
  if (current_state_ == State::EMERGENCY) return;
  sensor_fault_ = true;
  start_requested_ = false;
  RCLCPP_ERROR(get_logger(), "Emergency latched: %s", failures.front().c_str());
  transitionTo(State::EMERGENCY);
  publishDevicesInspection(false, failures);
  if (report) {
    std_msgs::msg::Bool emergency;
    emergency.data = true;
    emergency_pub_->publish(emergency);
  }
}

void MissionManager::onStartCommand(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (manual_record_mode_ || !msg->data ||
    (current_state_ != State::IDLE && current_state_ != State::READY)) return;
  ++go_received_count_;
  start_requested_ = true;
  advanceWhenReady();
}

void MissionManager::onMissionModeCmd(const std_msgs::msg::String::SharedPtr msg)
{
  if (manual_record_mode_) return;
  if (current_state_ != State::IDLE && current_state_ != State::READY) {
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
  if (mission_mode_ != prev_mission_mode) {
    RCLCPP_INFO(get_logger(), "Mission mode set to: %s", msg->data.c_str());
    start_requested_ = false;
  }
  mode_selected_ = true;
  publishState();
  advanceWhenReady();
}

void MissionManager::onMissionComplete(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (manual_record_mode_) return;
  if (!msg->data) return;
  if (current_state_ == State::INSPECTION) {
    RCLCPP_INFO(get_logger(), "Inspection complete, FINISH.");
    transitionTo(State::FINISH);
    return;
  }
  if (mission_mode_ == State::MISSION_TRACKDRIVE) {
    if (!driving() || lap_count_ < static_cast<uint32_t>(trackdrive_finish_laps_)) return;
    checkRuntime();
  }
  if (current_state_ == State::EXPLORE || current_state_ == State::MAPPING_DONE ||
      current_state_ == State::RACE) {
    transitionTo(State::FINISH);
  }
}

void MissionManager::selfCheckTick()
{
  if (sensor_fault_) return;
  if (brake_bench_mode_) {
    publishDevicesInspection(true, {});
    return;
  }
  refreshLidarReady();
  if (!check_lidar_ && !check_imu_ && !check_camera_) return;
  const bool grace = startup_.alive(selfcheck_grace_sec_);
  const auto t = now();
  const bool lidar_off = check_lidar_ && (lidar_.seen() ? !lidar_.fresh(t, sensor_timeout_sec_) : !grace);
  const bool imu_off = check_imu_ && (gnss_.seen() ? !gnss_.alive(sensor_timeout_sec_) : !grace);
  const bool cam_off = check_camera_ && (camera_.seen() ? !camera_.fresh(t, sensor_timeout_sec_) : !grace);

  if (lidar_off || imu_off || cam_off) {
    std::vector<std::string> failures;
    if (lidar_off) failures.push_back("lidar");
    if (imu_off)   failures.push_back("imu");
    if (cam_off)   failures.push_back("camera");
    latchEmergency(failures, true);
    return;
  }

  const bool all_seen =
    (!check_lidar_ || lidar_valid_) && (!check_imu_ || gnss_.seen()) &&
    (!check_camera_ || camera_valid_);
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
