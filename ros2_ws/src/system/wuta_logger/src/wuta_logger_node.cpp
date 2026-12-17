#include "wuta_logger/wuta_logger_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <builtin_interfaces/msg/time.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>

using State = wuta_msgs::msg::MissionState;

namespace wuta_logger
{
namespace
{
double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double yawFromPose(const geometry_msgs::msg::PoseStamped & pose)
{
  return yawFromQuaternion(pose.pose.orientation);
}

bool stampValid(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec != 0 || stamp.nanosec != 0;
}

double stampToSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

bool finitePose(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & position = pose.pose.position;
  const auto & orientation = pose.pose.orientation;
  return std::isfinite(position.x) && std::isfinite(position.y) &&
         std::isfinite(position.z) && std::isfinite(orientation.x) &&
         std::isfinite(orientation.y) && std::isfinite(orientation.z) &&
         std::isfinite(orientation.w);
}
}  // namespace

WutaLoggerNode::WutaLoggerNode(const rclcpp::NodeOptions & options)
: Node("wuta_logger", options)
{
  record_enabled_ = declare_parameter("record.enabled", record_enabled_);
  record_run_dir_ = declare_parameter("record.run_dir", record_run_dir_);
  record_dir_template_ = declare_parameter(
    "record.dir", record_dir_template_);
  record_planned_file_ = declare_parameter(
    "record.planned_file", record_planned_file_);
  record_driven_file_ = declare_parameter(
    "record.driven_file", record_driven_file_);
  record_centerline_file_ = declare_parameter(
    "record.centerline_file", record_centerline_file_);
  record_flush_interval_sec_ = declare_parameter(
    "record.flush_interval_sec", record_flush_interval_sec_);
  record_max_mb_ = declare_parameter("record.max_mb", record_max_mb_);
  record_attach_stamps_ = declare_parameter(
    "record.attach_stamps", record_attach_stamps_);

  const std::string waypoints_topic = declare_parameter(
    "topics.waypoints", std::string("/planning/final_waypoints"));
  const std::string pose_topic = declare_parameter(
    "topics.pose", std::string("/localization/pose"));
  const std::string velocity_topic = declare_parameter(
    "topics.velocity", std::string("/chcnav/velocity"));
  const std::string command_topic = declare_parameter(
    "topics.command", std::string("/control/command"));
  const std::string mission_topic = declare_parameter(
    "topics.mission_state", std::string("/system/mission_state"));
  const std::string lap_topic = declare_parameter(
    "topics.lap_count", std::string("/system/lap_count"));
  const std::string centerline_topic = declare_parameter(
    "topics.centerline", std::string("/planning/centerline"));
  const std::string centerline_ready_topic = declare_parameter(
    "topics.centerline_ready", std::string("/planning/global_centerline_ready"));

  const auto data_qos = rclcpp::QoS(rclcpp::KeepLast(200)).reliable();
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();

  waypoints_sub_ = create_subscription<autoware_msgs::msg::Lane>(
    waypoints_topic, data_qos,
    std::bind(&WutaLoggerNode::onWaypoints, this, std::placeholders::_1));
  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    pose_topic, data_qos,
    std::bind(&WutaLoggerNode::onPose, this, std::placeholders::_1));
  velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    velocity_topic, data_qos,
    std::bind(&WutaLoggerNode::onVelocity, this, std::placeholders::_1));
  command_sub_ = create_subscription<autoware_msgs::msg::Command>(
    command_topic, data_qos,
    std::bind(&WutaLoggerNode::onCommand, this, std::placeholders::_1));
  mission_sub_ = create_subscription<wuta_msgs::msg::MissionState>(
    mission_topic, data_qos,
    std::bind(&WutaLoggerNode::onMissionState, this, std::placeholders::_1));
  lap_sub_ = create_subscription<std_msgs::msg::UInt32>(
    lap_topic, latched_qos,
    std::bind(&WutaLoggerNode::onLapCount, this, std::placeholders::_1));
  centerline_sub_ = create_subscription<autoware_msgs::msg::Lane>(
    centerline_topic, data_qos,
    std::bind(&WutaLoggerNode::onCenterline, this, std::placeholders::_1));
  centerline_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
    centerline_ready_topic, latched_qos,
    std::bind(
      &WutaLoggerNode::onGlobalCenterlineReady, this, std::placeholders::_1));

  if (!record_enabled_) {
    RCLCPP_WARN(
      get_logger(), "wuta_logger disabled by record.enabled=false");
  }
  RCLCPP_INFO(
    get_logger(), "wuta_logger ready: waypoints=%s, pose=%s, velocity=%s, "
    "command=%s, centerline=%s", waypoints_topic.c_str(), pose_topic.c_str(),
    velocity_topic.c_str(), command_topic.c_str(), centerline_topic.c_str());
}

void WutaLoggerNode::onWaypoints(
  const autoware_msgs::msg::Lane::SharedPtr msg)
{
  if (!record_enabled_ || system_state_ == State::FINISH ||
    msg->waypoints.empty())
  {
    return;
  }
  writePlannedFrame(*msg);
}

void WutaLoggerNode::onPose(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!record_enabled_ || !finitePose(*msg) ||
    system_state_ == State::FINISH)
  {
    return;
  }
  appendDrivenRecord(*msg);
}

void WutaLoggerNode::onVelocity(
  const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  last_vx_mps_ = msg->twist.linear.x;
  last_vy_mps_ = msg->twist.linear.y;
  last_yaw_rate_radps_ = msg->twist.angular.z;
  last_speed_mps_ = std::hypot(last_vx_mps_, last_vy_mps_);
  last_speed_stamp_ = stampValid(msg->header.stamp)
    ? stampToSeconds(msg->header.stamp)
    : std::numeric_limits<double>::quiet_NaN();
}

void WutaLoggerNode::onCommand(
  const autoware_msgs::msg::Command::SharedPtr msg)
{
  last_cmd_speed_ = msg->speed;
  last_cmd_angle_ = msg->angle;
  last_cmd_throttle_ = msg->throttle_brake;
  last_cmd_stamp_ = stampValid(msg->header.stamp)
    ? stampToSeconds(msg->header.stamp)
    : std::numeric_limits<double>::quiet_NaN();
}

void WutaLoggerNode::onMissionState(
  const wuta_msgs::msg::MissionState::SharedPtr msg)
{
  mission_received_ = true;
  const bool mission_changed = msg->mission_mode != mission_mode_;
  mission_mode_ = msg->mission_mode;
  system_state_ = msg->state;

  if (mission_changed) {
    closeRecordFiles();
  }
  if (system_state_ == State::FINISH) {
    closeRecordFiles();
  }
}

void WutaLoggerNode::onLapCount(const std_msgs::msg::UInt32::SharedPtr msg)
{
  lap_count_ = msg->data;
}

void WutaLoggerNode::onCenterline(
  const autoware_msgs::msg::Lane::SharedPtr msg)
{
  if (!record_enabled_ || system_state_ == State::FINISH ||
    msg->waypoints.empty())
  {
    return;
  }
  writeCenterlineFrame(*msg);
}

void WutaLoggerNode::onGlobalCenterlineReady(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  global_centerline_ready_ = msg->data;
}

void WutaLoggerNode::writePlannedFrame(
  const autoware_msgs::msg::Lane & lane)
{
  if (!record_enabled_ || lane.waypoints.empty()) {
    return;
  }
  if (has_last_run_ && sameLane(last_run_lane_, lane)) {
    return;
  }

  ensureRecordFiles();
  if (!planned_stream_.is_open()) {
    return;
  }

  const double t_sec = now().seconds();
  const std::uint64_t frame_id = planned_frame_id_++;
  planned_stream_ << std::fixed << std::setprecision(6);
  for (std::size_t index = 0; index < lane.waypoints.size(); ++index) {
    const auto & waypoint = lane.waypoints[index];
    const auto & position = waypoint.pose.pose.position;
    planned_stream_ << index << ',' << lap_count_ << ','
                    << position.x << ',' << position.y << ','
                    << yawFromQuaternion(waypoint.pose.pose.orientation) << ','
                    << waypoint.twist.twist.linear.x << ','
                    << t_sec << ',' << frame_id << '\n';
  }
  planned_stream_.flush();
  const std::streamoff position = planned_stream_.tellp();
  planned_bytes_ = position > 0 ?
    static_cast<std::size_t>(position) : 0;

  has_last_run_ = true;
  last_run_lane_ = lane;
}

void WutaLoggerNode::appendDrivenRecord(
  const geometry_msgs::msg::PoseStamped & pose)
{
  ensureRecordFiles();
  if (!driven_stream_.is_open()) {
    return;
  }

  const double t_sec = stampValid(pose.header.stamp)
    ? stampToSeconds(pose.header.stamp)
    : now().seconds();
  const auto & position = pose.pose.position;

  driven_stream_ << std::fixed << std::setprecision(6)
                 << t_sec << ',' << position.x << ',' << position.y << ','
                 << position.z << ',' << yawFromPose(pose) << ',';
  const auto write_value = [this](double value) {
      if (std::isfinite(value)) {
        driven_stream_ << std::fixed << std::setprecision(6) << value;
      } else {
        driven_stream_ << "nan";
      }
    };
  write_value(last_speed_mps_);          driven_stream_ << ',';
  write_value(last_cmd_speed_);          driven_stream_ << ',';
  write_value(last_cmd_angle_);          driven_stream_ << ',';
  write_value(last_cmd_throttle_);       driven_stream_ << ',';
  write_value(last_vx_mps_);             driven_stream_ << ',';
  write_value(last_vy_mps_);             driven_stream_ << ',';
  write_value(last_yaw_rate_radps_);     driven_stream_ << ',';
  driven_stream_ << lap_count_;
  if (record_attach_stamps_) {
    driven_stream_ << ',';
    write_value(last_speed_stamp_);      driven_stream_ << ',';
    write_value(last_cmd_stamp_);
  }
  driven_stream_ << '\n';
  const std::streamoff stream_position = driven_stream_.tellp();
  driven_bytes_ = stream_position > 0 ?
    static_cast<std::size_t>(stream_position) : 0;

  flushRecords();
}

void WutaLoggerNode::writeCenterlineFrame(
  const autoware_msgs::msg::Lane & lane)
{
  if (!record_enabled_ || lane.waypoints.empty()) {
    return;
  }
  if (has_last_centerline_ && sameLane(last_centerline_lane_, lane)) {
    return;
  }

  ensureRecordFiles();
  if (!centerline_stream_.is_open()) {
    return;
  }

  const double t_sec = now().seconds();
  const double msg_stamp_sec = stampValid(lane.header.stamp)
    ? stampToSeconds(lane.header.stamp)
    : std::numeric_limits<double>::quiet_NaN();
  const std::uint64_t frame_id = centerline_frame_id_++;
  const int closed = global_centerline_ready_ ? 1 : 0;
  const auto & waypoints = lane.waypoints;
  double s_m = 0.0;

  centerline_stream_ << std::fixed << std::setprecision(6);
  for (std::size_t index = 0; index < waypoints.size(); ++index) {
    const auto & waypoint = waypoints[index];
    const auto & position = waypoint.pose.pose.position;
    double ds_m = 0.0;
    if (index > 0) {
      const auto & previous = waypoints[index - 1].pose.pose.position;
      ds_m = std::hypot(position.x - previous.x, position.y - previous.y);
    }
    s_m += ds_m;

    const std::size_t prev_index = index == 0 ? 0 : index - 1;
    const std::size_t next_index =
      index + 1 >= waypoints.size() ? index : index + 1;
    const auto & prev = waypoints[prev_index].pose.pose.position;
    const auto & next = waypoints[next_index].pose.pose.position;
    const double ax = position.x - prev.x;
    const double ay = position.y - prev.y;
    const double bx = next.x - position.x;
    const double by = next.y - position.y;
    const double cx = next.x - prev.x;
    const double cy = next.y - prev.y;
    const double a = std::hypot(ax, ay);
    const double b = std::hypot(bx, by);
    const double c = std::hypot(cx, cy);
    const double kappa = (a > 1e-3 && b > 1e-3 && c > 1e-3)
      ? 2.0 * (ax * cy - ay * cx) / (a * b * c) : 0.0;

    centerline_stream_ << msg_stamp_sec << ',' << t_sec << ','
                       << frame_id << ',' << index << ','
                       << lap_count_ << ',' << closed << ','
                       << position.x << ',' << position.y << ','
                       << yawFromQuaternion(waypoint.pose.pose.orientation) << ','
                       << ds_m << ',' << s_m << ',' << kappa << '\n';
  }
  centerline_stream_.flush();
  const std::streamoff position = centerline_stream_.tellp();
  centerline_bytes_ = position > 0 ?
    static_cast<std::size_t>(position) : 0;

  has_last_centerline_ = true;
  last_centerline_lane_ = lane;
}

void WutaLoggerNode::ensureRecordFiles()
{
  if (!record_enabled_ || !mission_received_) {
    return;
  }
  // IDLE/READY 阶段赛项可能尚未选定，不能先按默认 trackdrive 建文件。
  if (system_state_ == State::IDLE || system_state_ == State::READY) {
    return;
  }

  const std::string mission = missionName();
  if (record_mission_ == mission &&
    (planned_stream_.is_open() || driven_stream_.is_open() ||
    centerline_stream_.is_open()))
  {
    return;
  }

  closeRecordFiles();
  record_mission_ = mission;

  const std::time_t now_t = std::time(nullptr);
  std::tm tm_buf{};
  localtime_r(&now_t, &tm_buf);
  std::ostringstream stamp;
  stamp << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
  record_stamp_ = stamp.str();

  const auto replace_all = [](std::string text, const std::string & from,
                                const std::string & to) {
      for (std::size_t pos = text.find(from); pos != std::string::npos;
        pos = text.find(from, pos + to.size()))
      {
        text.replace(pos, from.size(), to);
      }
      return text;
    };
  std::string dir = replace_all(record_dir_template_, "{mission}", mission);
  dir = replace_all(dir, "{stamp}", record_stamp_);

  std::filesystem::path path(dir);
  std::string run_dir = record_run_dir_;
  const char * env_run_dir = std::getenv("WUTA_RUN_DIR");
  if (env_run_dir != nullptr && env_run_dir[0] != '\0') {
    run_dir = env_run_dir;
  }

  if (!run_dir.empty()) {
    path = std::filesystem::path(run_dir) / "trajectory";
    if (record_segment_ > 0) {
      path /= "segments";
      path /= mission;
      path /= record_stamp_ + "_" + std::to_string(record_segment_);
    }
  } else if (path.is_relative()) {
    try {
      auto root = std::filesystem::path(
        ament_index_cpp::get_package_share_directory("wuta_logger"));
      while (!root.empty() && root != root.root_path() &&
        !std::filesystem::exists(root / "WUTA-FSD" / "ros2_ws"))
      {
        root = root.parent_path();
      }
      if (root.empty() || root == root.root_path()) {
        throw std::runtime_error(
          "Cannot find project root; set record.run_dir or absolute record.dir");
      }
      path = root / path;
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(
        get_logger(), "Cannot resolve record directory: %s",
        exception.what());
      record_mission_.clear();
      return;
    }
  }

  std::error_code error;
  const bool planned_exists = std::filesystem::exists(
    path / record_planned_file_, error);
  if (!error) {
    const bool driven_exists = std::filesystem::exists(
      path / record_driven_file_, error);
    const bool centerline_exists = std::filesystem::exists(
      path / record_centerline_file_, error);
    if (planned_exists || driven_exists || centerline_exists) {
      path /= "segments";
      path /= mission;
      path /= record_stamp_ + "_" + std::to_string(record_segment_);
    }
  }
  if (error) {
    RCLCPP_ERROR(
      get_logger(), "Unable to inspect record dir %s: %s",
      path.c_str(), error.message().c_str());
    record_mission_.clear();
    return;
  }

  std::filesystem::create_directories(path, error);
  if (error) {
    RCLCPP_ERROR(
      get_logger(), "Unable to create record dir %s: %s",
      path.c_str(), error.message().c_str());
    record_mission_.clear();
    return;
  }

  record_dir_ = path.string();
  ++record_segment_;
  planned_part_ = 0;
  driven_part_ = 0;
  centerline_part_ = 0;
  planned_bytes_ = 0;
  driven_bytes_ = 0;
  centerline_bytes_ = 0;

  if (openRecordStream(planned_stream_, record_planned_file_)) {
    writePlannedHeader();
    planned_stream_.flush();
  }
  if (openRecordStream(driven_stream_, record_driven_file_)) {
    writeDrivenHeader();
    driven_stream_.flush();
  }
  if (openRecordStream(centerline_stream_, record_centerline_file_)) {
    writeCenterlineHeader();
    centerline_stream_.flush();
  }
  RCLCPP_INFO(
    get_logger(), "Recording %s to %s", mission.c_str(), record_dir_.c_str());
}

void WutaLoggerNode::writePlannedHeader()
{
  planned_stream_
    << "index,lap,x_m,y_m,yaw_rad,target_speed_mps,t_sec,frame_id\n";
}

void WutaLoggerNode::writeDrivenHeader()
{
  driven_stream_
    << "t_sec,x_m,y_m,z_m,yaw_rad,speed_mps,cmd_speed_mps,"
    << "cmd_angle_deg,cmd_throttle_brake,vx_mps,vy_mps,"
    << "yaw_rate_radps,lap";
  if (record_attach_stamps_) {
    driven_stream_ << ",speed_t_sec,cmd_t_sec";
  }
  driven_stream_ << '\n';
}

void WutaLoggerNode::writeCenterlineHeader()
{
  centerline_stream_
    << "msg_stamp_sec,t_sec,frame_id,index,lap,closed,x_m,y_m,"
       "yaw_rad,ds_m,s_m,kappa_1pm\n";
}

bool WutaLoggerNode::openRecordStream(
  std::ofstream & stream, const std::string & filename)
{
  stream.open(
    std::filesystem::path(record_dir_) / filename,
    std::ios::out | std::ios::trunc);
  if (!stream.is_open()) {
    RCLCPP_ERROR(
      get_logger(), "Unable to open record file: %s", filename.c_str());
    return false;
  }
  return true;
}

void WutaLoggerNode::flushRecords()
{
  if (!record_enabled_) {
    return;
  }

  const rclcpp::Time now_t = now();
  if (last_record_flush_.nanoseconds() != 0 &&
    (now_t - last_record_flush_).seconds() <
    std::max(0.1, record_flush_interval_sec_))
  {
    return;
  }
  last_record_flush_ = now_t;

  const std::size_t max_bytes = static_cast<std::size_t>(
    std::max(1.0, record_max_mb_) * 1024.0 * 1024.0);
  const auto rotate_filename = [](const std::string & base, int part) {
      const std::filesystem::path path(base);
      return path.stem().string() + "_part" + std::to_string(part) +
             path.extension().string();
    };

  if (planned_stream_.is_open()) {
    planned_stream_.flush();
    if (planned_bytes_ >= max_bytes) {
      planned_stream_.close();
      ++planned_part_;
      if (openRecordStream(
          planned_stream_,
          rotate_filename(record_planned_file_, planned_part_)))
      {
        planned_bytes_ = 0;
        writePlannedHeader();
        planned_stream_.flush();
      }
    }
  }
  if (driven_stream_.is_open()) {
    driven_stream_.flush();
    if (driven_bytes_ >= max_bytes) {
      driven_stream_.close();
      ++driven_part_;
      if (openRecordStream(
          driven_stream_,
          rotate_filename(record_driven_file_, driven_part_)))
      {
        driven_bytes_ = 0;
        writeDrivenHeader();
        driven_stream_.flush();
      }
    }
  }
  if (centerline_stream_.is_open()) {
    centerline_stream_.flush();
    if (centerline_bytes_ >= max_bytes) {
      centerline_stream_.close();
      ++centerline_part_;
      if (openRecordStream(
          centerline_stream_,
          rotate_filename(record_centerline_file_, centerline_part_)))
      {
        centerline_bytes_ = 0;
        writeCenterlineHeader();
        centerline_stream_.flush();
      }
    }
  }
}

void WutaLoggerNode::closeRecordFiles()
{
  if (planned_stream_.is_open()) {
    planned_stream_.flush();
    planned_stream_.close();
  }
  if (driven_stream_.is_open()) {
    driven_stream_.flush();
    driven_stream_.close();
  }
  if (centerline_stream_.is_open()) {
    centerline_stream_.flush();
    centerline_stream_.close();
  }
  record_mission_.clear();
  has_last_run_ = false;
  has_last_centerline_ = false;
}

std::string WutaLoggerNode::missionName() const
{
  switch (mission_mode_) {
    case State::MISSION_TRACKDRIVE:   return "trackdrive";
    case State::MISSION_SKIDPAD:      return "skidpad";
    case State::MISSION_ACCELERATION: return "acceleration";
    case State::MISSION_INSPECTION:   return "inspection";
    case State::MISSION_EBS_TEST:     return "ebs_test";
    default:                          return "unknown";
  }
}

bool WutaLoggerNode::sameLane(
  const autoware_msgs::msg::Lane & first,
  const autoware_msgs::msg::Lane & second)
{
  if (first.waypoints.size() != second.waypoints.size()) {
    return false;
  }
  constexpr double kTolerance = 1e-9;
  for (std::size_t index = 0; index < first.waypoints.size(); ++index) {
    const auto & first_position =
      first.waypoints[index].pose.pose.position;
    const auto & second_position =
      second.waypoints[index].pose.pose.position;
    if (std::abs(first_position.x - second_position.x) > kTolerance ||
      std::abs(first_position.y - second_position.y) > kTolerance ||
      std::abs(first_position.z - second_position.z) > kTolerance)
    {
      return false;
    }
    const auto & first_orientation =
      first.waypoints[index].pose.pose.orientation;
    const auto & second_orientation =
      second.waypoints[index].pose.pose.orientation;
    if (std::abs(first_orientation.x - second_orientation.x) > kTolerance ||
      std::abs(first_orientation.y - second_orientation.y) > kTolerance ||
      std::abs(first_orientation.z - second_orientation.z) > kTolerance ||
      std::abs(first_orientation.w - second_orientation.w) > kTolerance)
    {
      return false;
    }
    if (std::abs(
        first.waypoints[index].twist.twist.linear.x -
        second.waypoints[index].twist.twist.linear.x) > kTolerance)
    {
      return false;
    }
  }
  return true;
}

}  // namespace wuta_logger

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<wuta_logger::WutaLoggerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
