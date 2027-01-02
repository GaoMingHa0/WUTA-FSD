#include "controller/controller_node.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <stdexcept>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

namespace controller
{

using MissionState = wuta_msgs::msg::MissionState;

namespace
{
bool validStamp(const std_msgs::msg::Header & header)
{
  return header.stamp.sec >= 0 && header.stamp.nanosec < 1000000000u;
}
}  // namespace

ControllerNode::ControllerNode(const rclcpp::NodeOptions & options)
: Node("controller_node", options)
{
  VehicleParams vp;
  vp.wheel_base      = declare_parameter("vehicle.wheel_base",       vp.wheel_base);
  vp.max_steer_angle = declare_parameter("vehicle.max_steer_angle",  vp.max_steer_angle);
  if (!std::isfinite(vp.wheel_base) || vp.wheel_base <= 0 ||
    !std::isfinite(vp.max_steer_angle) || vp.max_steer_angle <= 0) {
    throw std::invalid_argument("Vehicle wheel_base and max_steer_angle must be finite and positive");
  }

  const int rate_hz = declare_parameter("control.rate_hz", 50);
  const double max_steering_rate_deg_s = declare_parameter(
    "control.max_steering_rate_deg_s", 180.0);
  TwistFilter::Config filter_cfg;
  filter_cfg.accel_alpha = declare_parameter("control.accel_alpha", filter_cfg.accel_alpha);
  filter_cfg.decel_alpha = declare_parameter("control.decel_alpha", filter_cfg.decel_alpha);
  if (rate_hz <= 0 || !std::isfinite(max_steering_rate_deg_s) || max_steering_rate_deg_s < 0 ||
    !std::isfinite(filter_cfg.accel_alpha) || filter_cfg.accel_alpha < 0 || filter_cfg.accel_alpha > 1 ||
    !std::isfinite(filter_cfg.decel_alpha) || filter_cfg.decel_alpha < 0 || filter_cfg.decel_alpha > 1) {
    throw std::invalid_argument("Invalid control rate, steering rate or smoothing alpha");
  }

  const double max_steer_angle_rad = vp.max_steer_angle * M_PI / 180.0;
  const double max_steer_rate_rad_s = max_steering_rate_deg_s * M_PI / 180.0;
  std::set<std::string> mpc_keys;
  const MpcConfig base_mpc = loadMpcConfig(
    "mpc", MpcConfig{}, vp.wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  mpc_speed_error_limit_ = declare_parameter("mpc.actuation.speed_error_limit", 1.0);
  mpc_path_timeout_ = declare_parameter("mpc.reference.path_timeout", mpc_path_timeout_);
  mpc_velocity_in_map_ = declare_parameter("mpc.velocity_in_map_frame", false);
  mpc_keys.insert("mpc.actuation.speed_error_limit");
  mpc_keys.insert("mpc.reference.path_timeout");
  mpc_keys.insert("mpc.velocity_in_map_frame");
  auto & limits = fallback_.limits;
  const auto fallback_limit = [&](const std::string & name, double & value) {
    const auto key = "mpc.fallback." + name;
    mpc_keys.insert(key);
    value = declare_parameter(key, value);
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(key);
  };
  fallback_limit("hold_sec", limits.hold_sec);
  fallback_limit("timeout_sec", limits.timeout_sec);
  fallback_limit("decel", limits.decel);
  fallback_limit("opening_rate", limits.opening_rate);
  fallback_limit("max_age_sec", limits.max_age_sec);
  fallback_limit("max_position_error", limits.position);
  fallback_limit("max_yaw_error", limits.yaw);
  fallback_limit("max_velocity_error", limits.velocity);
  if (limits.hold_sec >= limits.timeout_sec)
    throw std::invalid_argument("mpc.fallback.hold_sec must be below timeout_sec");
  mpc_control_dt_ = 1.0 / rate_hz;
  if (!std::isfinite(mpc_speed_error_limit_) || mpc_speed_error_limit_<=0 ||
      !std::isfinite(mpc_path_timeout_) || mpc_path_timeout_<=0 ||
      base_mpc.max_solve_time>=mpc_control_dt_)
    throw std::invalid_argument("MPC path timeout must be positive; solver budget must be below control period");

  // 各赛项独立调参
  loadMissionConfig(base_mpc, vp.wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  loadVisualizationConfig();
  brake_bench_mode_ = declare_parameter("brake_bench_mode", false);
  bench_delay_sec_ = declare_parameter("acceleration.bench_brake.delay_sec", 5.0);
  bench_pre_drive_opening_ = declare_parameter("acceleration.bench_brake.pre_drive_opening", 0.05);
  bench_inter_stage_delay_sec_ = declare_parameter("acceleration.bench_brake.inter_stage_delay_sec", 3.0);
  bench_hold_sec_ = declare_parameter("acceleration.bench_brake.hold_sec", 10.0);
  bench_opening_ = declare_parameter("acceleration.bench_brake.opening", 0.5);
  if (!std::isfinite(bench_delay_sec_) || bench_delay_sec_ < 0 ||
    !std::isfinite(bench_pre_drive_opening_) || bench_pre_drive_opening_ < 0 ||
    bench_pre_drive_opening_ > 0.05 ||
    !std::isfinite(bench_inter_stage_delay_sec_) || bench_inter_stage_delay_sec_ < 0 ||
    !std::isfinite(bench_hold_sec_) || bench_hold_sec_ <= 0 ||
    !std::isfinite(bench_opening_) || bench_opening_ <= 0 || bench_opening_ > 1 ||
    (brake_bench_mode_ && bench_opening_ > accel_cfg_.brake_max_opening)) {
    throw std::invalid_argument("Invalid acceleration.bench_brake timing/opening or brake limit");
  }

  inspection_throttle_ = std::clamp(
    declare_parameter<double>("inspection.throttle", inspection_throttle_), 0.0, 1.0);
  inspection_steer_amp_ = declare_parameter("inspection.steer_amplitude", inspection_steer_amp_);
  inspection_steer_period_ = declare_parameter("inspection.steer_period", inspection_steer_period_);
  inspection_duration_ = declare_parameter("inspection.duration", inspection_duration_);
  if (inspection_steer_period_ > 0.0 && inspection_duration_ > 0.0) {
    const double half_cycles = std::max(
      1.0, std::round(2.0 * inspection_duration_ / inspection_steer_period_));
    inspection_steer_freq_ = half_cycles / (2.0 * inspection_duration_);
  }

  twist_filter_ = std::make_unique<TwistFilter>(
    vp, rate_hz, max_steering_rate_deg_s, filter_cfg);
  applyMissionConfig(mission_mode_);

  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/localization/pose", 10,
    std::bind(&ControllerNode::onPose, this, std::placeholders::_1));
  vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/chcnav/velocity", 10,
    std::bind(&ControllerNode::onVelocity, this, std::placeholders::_1));
  waypoints_sub_ = create_subscription<autoware_msgs::msg::Lane>(
    "/planning/final_waypoints", 10,
    std::bind(&ControllerNode::onWaypoints, this, std::placeholders::_1));
  mission_sub_ = create_subscription<MissionState>(
    "/system/mission_state", 10,
    std::bind(&ControllerNode::onMissionState, this, std::placeholders::_1));
  lap_count_sub_ = create_subscription<std_msgs::msg::UInt32>(
    "/system/lap_count", rclcpp::QoS(1).transient_local().reliable(),
    [this](const std_msgs::msg::UInt32::SharedPtr msg) {
      lap_count_ = msg->data;
      if (lap_count_ < trackdrive_finish_laps_) stopped_since_ns_ = 0;
    });
  emergency_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/emergency", rclcpp::QoS(1).reliable().transient_local());
  emergency_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/system/emergency", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&ControllerNode::onEmergency, this, std::placeholders::_1));

  cmd_pub_ = create_publisher<autoware_msgs::msg::Command>("/control/command", 10);
  if (brake_bench_mode_) {
    bench_target_pub_ = create_publisher<std_msgs::msg::UInt8>("/control/brake_bench/target", 10);
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 按用户要求停用工控机直发，保留源码供恢复。
    bench_initialize_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/control/brake_bench/initialize", 10);
    bench_initialized_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/can/brake_bench/initialized", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (!bench_init_requested_ || bench_aborted_ || bench_done_ || bench_initialized_) return;
        if (!msg->data) {
          bench_aborted_ = true;
          RCLCPP_ERROR(get_logger(), "Brake bench initialization failed; holding neutral.");
          publishBenchCommand();
          return;
        }
        bench_initialized_ = true;
        RCLCPP_INFO(get_logger(), "Brake motor setup acknowledged; final EF gated by %.2fs gap from VCU release, then %.2fs hold.",
          bench_inter_stage_delay_sec_, bench_hold_sec_);
      });
#endif

  }
  mission_complete_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/system/mission_complete", 10);
  target_viz_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/control/target_viz", 10);

  control_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int64_t>(1000.0 / rate_hz)),
    std::bind(&ControllerNode::controlLoop, this));

  RCLCPP_INFO(get_logger(), "ControllerNode ready. rate=%dHz", rate_hz);

}

MpcConfig ControllerNode::loadMpcConfig(
  const std::string & prefix, const MpcConfig & base,
  double wheel_base, double max_steer_angle_rad, double max_steer_rate_rad_s,
  std::set<std::string> & declared_keys)
{
  MpcConfig cfg = base;
  auto declare_value = [this, &prefix, &declared_keys](
      const std::string & suffix, auto & field) {
      const std::string key = prefix + "." + suffix;
      field = declare_parameter(key, field);
      declared_keys.insert(key);
    };
  declare_value("rear_length", cfg.rear_length);
  declare_value("prediction.horizon", cfg.horizon);
  declare_value("prediction.min_horizon", cfg.min_horizon);
  declare_value("prediction.dt", cfg.dt);
  auto load_weights = [&](const std::string & suffix, auto & weights) {
    const std::string key = prefix + "." + suffix;
    std::vector<double> defaults(weights.data(), weights.data() + weights.size());
    auto values = declare_parameter<std::vector<double>>(key, defaults);
    declared_keys.insert(key);
    if (values.size() != static_cast<size_t>(weights.size()))
      throw std::invalid_argument(key + ": wrong number of weights");
    for (size_t i = 0; i < values.size(); ++i) weights[i] = values[i];
  };
  load_weights("weights.state", cfg.q);
  load_weights("weights.input", cfg.r);
  load_weights("weights.increment", cfg.s);
  declare_value("limits.min_accel", cfg.min_accel);
  declare_value("limits.max_accel", cfg.max_accel);
  declare_value("limits.max_jerk", cfg.max_jerk);
  declare_value("limits.max_speed", cfg.max_speed);
  declare_value("max_lateral_correction", cfg.max_lateral_correction);
  declare_value("reference.projection_window", cfg.projection_window);
  declare_value("reference.heading_gate", cfg.heading_gate);
  declare_value("reference.curvature_window", cfg.curvature_window);
  declare_value("solver.max_iterations", cfg.max_iterations);
  declare_value("solver.tolerance", cfg.tolerance);
  declare_value("solver.rho", cfg.rho);
  declare_value("solver.max_solve_time", cfg.max_solve_time);
  cfg.wheel_base = wheel_base;
  cfg.max_steer = max_steer_angle_rad;
  cfg.max_steer_rate = max_steer_rate_rad_s;
  cfg.validate();
  return cfg;
}

void ControllerNode::loadVisualizationConfig()
{
  auto & v = visualization_cfg_;
  v.enabled = declare_parameter("visualization.enabled", v.enabled);
  v.publish_rate_hz = declare_parameter("visualization.publish_rate_hz", v.publish_rate_hz);
  v.arrow_enabled = declare_parameter("visualization.arrow.enabled", v.arrow_enabled);
  v.prediction_enabled = declare_parameter(
    "visualization.prediction.enabled", v.prediction_enabled);
  v.arrow_spacing = declare_parameter("visualization.arrow.spacing", v.arrow_spacing);
  v.arrow_max_distance = declare_parameter(
    "visualization.arrow.max_distance", v.arrow_max_distance);
  v.arrow_length = declare_parameter("visualization.arrow.length", v.arrow_length);
  v.arrow_width = declare_parameter("visualization.arrow.width", v.arrow_width);
  v.arrow_z = declare_parameter("visualization.arrow.z", v.arrow_z);
  v.speed_color_min = declare_parameter(
    "visualization.speed_color.min", v.speed_color_min);
  v.speed_color_max = declare_parameter(
    "visualization.speed_color.max", v.speed_color_max);
  std::vector<double> prediction_color{
    v.prediction_color[0], v.prediction_color[1], v.prediction_color[2]};
  prediction_color = declare_parameter<std::vector<double>>(
    "visualization.prediction.color", prediction_color);
  if (prediction_color.size() != 3) {
    throw std::invalid_argument("visualization.prediction.color must have 3 elements");
  }
  for (int i = 0; i < 3; ++i) v.prediction_color[i] = prediction_color[i];
  v.matched_radius = declare_parameter("visualization.matched.radius", v.matched_radius);
  if (!std::isfinite(v.publish_rate_hz) || v.publish_rate_hz <= 0 ||
      !std::isfinite(v.arrow_spacing) || v.arrow_spacing <= 0 ||
      !std::isfinite(v.arrow_max_distance) || v.arrow_max_distance <= 0 ||
      !std::isfinite(v.arrow_length) || v.arrow_length <= 0 ||
      !std::isfinite(v.arrow_width) || v.arrow_width <= 0 ||
      !std::isfinite(v.arrow_z) ||
      !std::isfinite(v.speed_color_min) || !std::isfinite(v.speed_color_max) ||
      v.speed_color_max <= v.speed_color_min ||
      !std::isfinite(v.matched_radius) || v.matched_radius <= 0) {
    throw std::invalid_argument("Invalid visualization parameters");
  }
}

void ControllerNode::loadMissionConfig(
  MpcConfig base, double wheel_base, double max_steer_angle_rad,
  double max_steer_rate_rad_s, std::set<std::string> & mpc_keys)
{
  auto load_pid = [this](const std::string & ns, MissionConfig & m) {
    m.pid_kp = declare_parameter(ns + ".pid.kp", m.pid_kp);
    m.pid_ki = declare_parameter(ns + ".pid.ki", m.pid_ki);
    m.pid_kd = declare_parameter(ns + ".pid.kd", m.pid_kd);
    m.pid_stop_clear_eps = declare_parameter(
      ns + ".pid.stop_clear_eps", m.pid_stop_clear_eps);
    m.pid_stop_clear_speed = declare_parameter(
      ns + ".pid.stop_clear_speed", m.pid_stop_clear_speed);
    if (get_node_parameters_interface()->get_parameter_overrides().count(ns + ".pid.output_limit")) {
      throw std::invalid_argument(ns + ": 旧pid.output_limit已移除，请将原值分别迁移到throttle.max_opening和brake.max_opening");
    }
    m.throttle_max_opening = declare_parameter(
      ns + ".throttle.max_opening", m.throttle_max_opening);
    m.brake_max_opening = declare_parameter(
      ns + ".brake.max_opening", m.brake_max_opening);
    m.pid_integral_limit = declare_parameter(
      ns + ".pid.integral_limit", m.pid_integral_limit);
    for (double value : {m.pid_kp, m.pid_ki, m.pid_kd, m.pid_stop_clear_eps,
      m.pid_stop_clear_speed, m.pid_integral_limit}) {
      if (!std::isfinite(value) || value < 0) {
        throw std::invalid_argument(ns + ": PID参数必须为非负有限值");
      }
    }
    for (double opening : {m.throttle_max_opening, m.brake_max_opening}) {
      if (!std::isfinite(opening) || opening < 0 || opening > 1) {
        throw std::invalid_argument(ns + ": throttle/brake.max_opening必须为[0,1]内的有限值");
      }
    }
  };
  auto load_finish = [this](const std::string & ns, MissionConfig & m) {
    m.has_finish = ns != "trackdrive";
    m.finish_position_tolerance = declare_parameter(
      ns + ".finish.position_tolerance", m.finish_position_tolerance);
    m.finish_speed_threshold = declare_parameter(
      ns + ".finish.speed_threshold", m.finish_speed_threshold);
  };

  accel_cfg_.mpc = loadMpcConfig(
    "acceleration.mpc", base, wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  load_pid("acceleration", accel_cfg_);
  load_finish("acceleration", accel_cfg_);

  ebs_cfg_.mpc = loadMpcConfig(
    "ebs.mpc", base, wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  load_pid("ebs", ebs_cfg_);
  load_finish("ebs", ebs_cfg_);

  skidpad_cfg_.mpc = loadMpcConfig(
    "skidpad.mpc", base, wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  load_pid("skidpad", skidpad_cfg_);
  load_finish("skidpad", skidpad_cfg_);

  trackdrive_cfg_.mpc = loadMpcConfig(
    "trackdrive.mpc", base, wheel_base, max_steer_angle_rad, max_steer_rate_rad_s, mpc_keys);
  load_pid("trackdrive", trackdrive_cfg_);
  trackdrive_cfg_.finish_position_tolerance = 1.0;
  trackdrive_cfg_.finish_speed_threshold = 0.1;
  load_finish("trackdrive", trackdrive_cfg_);

  const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & entry : overrides) {
    const std::string & key = entry.first;
    if (key.find("pure_pursuit") != std::string::npos) {
      throw std::invalid_argument("已移除 Pure Pursuit 参数: " + key);
    }
    const bool mpc_scoped =
      key.rfind("mpc.", 0) == 0 || key.find(".mpc.") != std::string::npos;
    if (mpc_scoped && mpc_keys.find(key) == mpc_keys.end()) {
      throw std::invalid_argument("未知 MPC 参数: " + key);
    }
  }
  for (const auto * cfg : {&accel_cfg_, &ebs_cfg_, &skidpad_cfg_, &trackdrive_cfg_}) {
    RCLCPP_INFO(
      get_logger(),
      "MPC mission config: max_speed=%.2f min_accel=%.2f max_accel=%.2f horizon=%d",
      cfg->mpc.max_speed, cfg->mpc.min_accel, cfg->mpc.max_accel, cfg->mpc.horizon);
  }
}

const ControllerNode::MissionConfig & ControllerNode::configFor(uint8_t mission_mode) const
{
  switch (mission_mode) {
    case MissionState::MISSION_SKIDPAD:      return skidpad_cfg_;
    case MissionState::MISSION_ACCELERATION: return accel_cfg_;
    case MissionState::MISSION_EBS_TEST:     return ebs_cfg_;
    case MissionState::MISSION_TRACKDRIVE:
    default:                                 return trackdrive_cfg_;
  }
}

void ControllerNode::applyMissionConfig(uint8_t mission_mode)
{
  const MissionConfig & cfg = configFor(mission_mode);
  mpc_config_ = cfg.mpc;
  mpc_ = std::make_unique<MPC>(cfg.mpc);
  mpc_reference_ = std::make_unique<MpcReferenceBuilder>(cfg.mpc);
  pid_speed_kp_ = cfg.pid_kp;
  pid_speed_ki_ = cfg.pid_ki;
  pid_speed_kd_ = cfg.pid_kd;
  pid_stop_clear_eps_ = cfg.pid_stop_clear_eps;
  pid_stop_clear_speed_ = cfg.pid_stop_clear_speed;
  throttle_max_opening_ = cfg.throttle_max_opening;
  brake_max_opening_ = cfg.brake_max_opening;
  pid_integral_limit_ = cfg.pid_integral_limit;
}

void ControllerNode::resetSpeedPid()
{
  pid_integral_ = 0.0;
  pid_prev_err_ = 0.0;
  pid_last_time_ = rclcpp::Time();
}

void ControllerNode::resetControlPipeline()
{
  twist_filter_->reset();
  fallback_.invalidateHistory();
  mpc_applied_.setZero();
  mpc_speed_request_ = 0;
  mpc_speed_request_ready_ = false;
  if (mpc_reference_) mpc_reference_->reset();
}

void ControllerNode::onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const auto t = now();
  if (!checkDeadlines(t)) return;
  const auto & p = msg->pose.position;
  const auto & rotation = msg->pose.orientation;
  const double norm2 = rotation.x * rotation.x + rotation.y * rotation.y +
    rotation.z * rotation.z + rotation.w * rotation.w;
  if (msg->header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y) ||
    !std::isfinite(p.z) || !std::isfinite(norm2) || norm2 < 1e-12 ||
    !validStamp(msg->header) || !pose_time_.accept(msg->header.stamp, t)) {
    pose_ready_ = false;
    return;
  }
  vehicle_state_.x = msg->pose.position.x;
  vehicle_state_.y = msg->pose.position.y;

  const auto & q = msg->pose.orientation;
  vehicle_state_.yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    norm2 - 2.0 * (q.y * q.y + q.z * q.z));

  pose_ready_ = true;
}

void ControllerNode::onVelocity(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  const auto t = now();
  if (!checkDeadlines(t)) return;
  const double vx = msg->twist.linear.x;
  const double vy = msg->twist.linear.y;
  const double speed = std::hypot(vx, vy);
  if (!std::isfinite(speed) || (mpc_velocity_in_map_ && (!pose_ready_ || !pose_time_.fresh(t))) ||
    !validStamp(msg->header) || !velocity_time_.accept(msg->header.stamp, t)) {
    speed_feedback_available_ = false;
    stopped_since_ns_ = 0;
    return;
  }
  velocity_stamp_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (speed > trackdrive_cfg_.finish_speed_threshold) stopped_since_ns_ = 0;
  vehicle_state_.vx = mpc_velocity_in_map_
    ? std::cos(vehicle_state_.yaw)*vx + std::sin(vehicle_state_.yaw)*vy : vx;
  vehicle_state_.vy = mpc_velocity_in_map_
    ? -std::sin(vehicle_state_.yaw)*vx + std::cos(vehicle_state_.yaw)*vy : vy;
  vehicle_state_.velocity = speed;
  speed_feedback_available_ = true;
}

double ControllerNode::computeSpeedPid(double target_speed)
{
  const rclcpp::Time t = now();
  const double err = target_speed - vehicle_state_.velocity;
  if (pid_last_time_.nanoseconds() == 0) {
    pid_last_time_ = t;
    pid_prev_err_ = err;
    return 0.0;  // 首拍只初始化时间
  }
  const double dt = std::max(0.001, (t - pid_last_time_).seconds());

  if (target_speed <= pid_stop_clear_eps_ && vehicle_state_.velocity < pid_stop_clear_speed_) {
    pid_integral_ = 0.0;
  }

  const SpeedPidConfig cfg{
    pid_speed_kp_, pid_speed_ki_, pid_speed_kd_, pid_integral_limit_,
    throttle_max_opening_, brake_max_opening_};
  const double x = speedPidEffort(err, dt, pid_prev_err_, cfg, pid_integral_);

  pid_prev_err_ = err;
  pid_last_time_ = t;
  return x;
}

double ControllerNode::computeThrottleBrake(double target_speed)
{
  const bool feedback_fresh = speed_feedback_available_ && velocity_time_.fresh(now());
  if (emergency_ || !feedback_fresh ||
    !std::isfinite(target_speed) || target_speed < 0) {
    if (!emergency_ && !feedback_fresh) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "车速反馈未就绪、无效或超时，纵向开度归零（不代表主动急停）。");
    }
    resetSpeedPid();
    return 0.0;
  }
  const double effort = computeSpeedPid(target_speed);
  return target_speed <= pid_stop_clear_eps_ ? std::min(0.0, effort) : effort;
}

void ControllerNode::onWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg)
{
  const auto t = now();
  if (!checkDeadlines(t)) return;
  // 终点路径可能先于圈数到达，迟到的滚动路径不能覆盖或续期。
  if (mission_mode_ == MissionState::MISSION_TRACKDRIVE && trackdrive_finish_laps_ != 0 &&
      !waypoints_.empty() && waypoints_.back().twist.twist.linear.x == 0.0 &&
      path_time_.fresh(t, mpc_path_timeout_) && msg->waypoints.size() >= 2 &&
      msg->waypoints.back().twist.twist.linear.x > 0.0) return;
  waypoints_ready_ = false;
  if (msg->header.frame_id != "map" || !validStamp(msg->header) || msg->waypoints.size() < 2) return;
  const auto & first = msg->waypoints.front().pose.pose.position;
  bool distinct = false;
  for (const auto & wp : msg->waypoints) {
    const auto & p = wp.pose.pose.position;
    const auto & v = wp.twist.twist;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(v.linear.x) || v.linear.x < 0 || !std::isfinite(v.angular.z)) return;
    distinct = distinct || std::hypot(p.x - first.x, p.y - first.y) >= 1e-5;
  }
  if (!distinct || !path_time_.accept(msg->header.stamp, t, mpc_path_timeout_)) return;
  const bool changed = !isSamePath(msg->waypoints);
  waypoints_ = msg->waypoints;
  waypoints_ready_ = true;
  if (changed) {
    stopped_since_ns_ = 0;
    if (mission_mode_ != MissionState::MISSION_TRACKDRIVE) mission_complete_ = false;
  }
}

void ControllerNode::onMissionState(const MissionState::SharedPtr msg)
{
  if (emergency_) return;
  if (msg->state == MissionState::EMERGENCY) {
    latchEmergency();
    return;
  }
  const auto t = now();
  if (!checkDeadlines(t)) return;
  if (!brake_bench_mode_ && !msg->brake_bench_mode) {
    mission_valid_ = msg->state <= MissionState::FINISH &&
      msg->mission_mode <= MissionState::MISSION_EBS_TEST && validStamp(msg->header) &&
      mission_time_.accept(msg->header.stamp, t);
    if (!mission_valid_) return;
  }
  const uint8_t prev_state = state_;
  const uint8_t prev_mission = mission_mode_;
  state_ = msg->state;
  mission_mode_ = msg->mission_mode;
  bench_state_matches_ = msg->brake_bench_mode == brake_bench_mode_;
  bench_state_received_at_ = std::chrono::steady_clock::now();
  if (brake_bench_mode_ || msg->brake_bench_mode) {
    enabled_ = false;
    resetSpeedPid();
    resetControlPipeline();
    if (!bench_state_matches_) {
      bench_aborted_ = true;
      publishBenchCommand();
      return;
    }
    if (!bench_started_ && !bench_aborted_ &&
      (state_ == MissionState::IDLE || state_ == MissionState::READY)) {
      bench_armed_ = true;
    }
    if (state_ == MissionState::EXPLORE &&
      mission_mode_ == MissionState::MISSION_ACCELERATION && !bench_started_ &&
      !bench_aborted_ && bench_armed_ &&
      (prev_state == MissionState::IDLE || prev_state == MissionState::READY)) {
      bench_started_ = true;
      bench_started_at_ = std::chrono::steady_clock::now();
      RCLCPP_INFO(get_logger(), "Brake bench started: pre-drive=%.4f for %.2fs, brake=%.2f for %.2fs",
        bench_pre_drive_opening_, bench_delay_sec_, bench_opening_, bench_hold_sec_);
    }
    if (bench_started_ && (state_ != MissionState::EXPLORE ||
      mission_mode_ != MissionState::MISSION_ACCELERATION)) {
      bench_aborted_ = true;
    }
    if (state_ != MissionState::EXPLORE) publishBenchCommand();
    return;
  }
  const bool driving = state_ == MissionState::EXPLORE ||
    state_ == MissionState::MAPPING_DONE || state_ == MissionState::RACE;
  if (!driving || mission_mode_ != prev_mission ||
      trackdrive_finish_laps_ != msg->trackdrive_finish_laps) {
    stopped_since_ns_ = 0;
  }
  trackdrive_finish_laps_ = msg->trackdrive_finish_laps;
  if ((prev_mission == MissionState::MISSION_TRACKDRIVE ||
       mission_mode_ == MissionState::MISSION_TRACKDRIVE) &&
      (mission_mode_ != prev_mission || state_ == MissionState::IDLE || state_ == MissionState::READY)) {
    mission_complete_ = false;
  }
  if (driving && !enabled_) {
    driving_started_.touch();
    if (!pose_time_.fresh(t)) {pose_time_.reset(); pose_ready_ = false;}
    if (!velocity_time_.fresh(t)) {velocity_time_.reset(); speed_feedback_available_ = false;}
    if (!path_time_.fresh(t, mpc_path_timeout_)) {path_time_.reset(); waypoints_ready_ = false;}
  }
  if (!driving || mission_mode_ != prev_mission) fallback_.reset();
  enabled_ = driving;
  if (driving && mission_mode_ == MissionState::MISSION_TRACKDRIVE && mission_complete_) {
    // 任务机可能先收到完成反馈、后收到正式圈数。
    std_msgs::msg::Bool complete;
    complete.data = true;
    mission_complete_pub_->publish(complete);
  }

  if (mission_mode_ != prev_mission) {
    resetControlPipeline();
    applyMissionConfig(mission_mode_);
    resetSpeedPid();
  }

  if (!enabled_ && state_ != MissionState::INSPECTION) {
    resetControlPipeline();
    publishZeroCommand(" [inactive state]");
  }

  if (state_ == MissionState::INSPECTION &&
      prev_state != MissionState::INSPECTION) {
    resetControlPipeline();
    resetSpeedPid();
    inspection_start_time_ = now();
    inspection_done_published_ = false;
    const double steer_period = inspection_steer_freq_ > 0.0
      ? 1.0 / inspection_steer_freq_ : 0.0;
    RCLCPP_INFO(
      get_logger(),
      "Inspection started: throttle=%.2f steer=%.1f deg @%.2fs (%.3f Hz) for %.1f s",
      inspection_throttle_, inspection_steer_amp_,
      steer_period, inspection_steer_freq_, inspection_duration_);
  } else if (state_ != MissionState::INSPECTION &&
             prev_state == MissionState::INSPECTION) {
    inspection_done_published_ = false;
  }
}

void ControllerNode::onEmergency(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) latchEmergency();
}

void ControllerNode::latchEmergency(const char * fault)
{
  if (emergency_) return;
  emergency_ = true;
  enabled_ = false;
  resetSpeedPid();
  resetControlPipeline();
  if (brake_bench_mode_ || bench_aborted_) {
    bench_aborted_ = true;
    publishBenchCommand();
    return;
  }
  control_timer_->cancel();
  autoware_msgs::msg::Command cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";
  cmd.speed = cmd.angle = cmd.throttle_brake = 0.0;
  cmd_pub_->publish(cmd);
  if (fault) {
    RCLCPP_ERROR(get_logger(), "Controller emergency: %s", fault);
    std_msgs::msg::Bool event;
    event.data = true;
    emergency_pub_->publish(event);
  }
}

bool ControllerNode::checkDeadlines(const rclcpp::Time & t)
{
  if (emergency_) return false;
  if (t < last_check_) {
    resetControlPipeline();
    resetSpeedPid();
    pose_ready_ = speed_feedback_available_ = waypoints_ready_ = mission_valid_ = false;
    stopped_since_ns_ = 0;
    pose_time_.reset();
    velocity_time_.reset();
    path_time_.reset();
    mission_time_.reset();
  }
  last_check_ = t;
  if (!enabled_) return true;
  // Check before accepting a late sample as well as on the wall timer.
  const auto expired = [&](const wuta_tools::Freshness & input, double timeout = 0.5) {
    return input.seen() ? !input.fresh(t, timeout) : !driving_started_.alive(std::min(0.5, timeout));
  };
  if (expired(mission_time_)) latchEmergency("mission state timeout");
  else if (expired(pose_time_)) latchEmergency("pose timeout");
  else if (expired(velocity_time_)) latchEmergency("velocity timeout");
  else if (expired(path_time_, mpc_path_timeout_)) latchEmergency("path timeout");
  else if (fallback_.expired(MpcFallback::Clock::now())) latchEmergency("MPC timeout");
  return !emergency_;
}

void ControllerNode::controlLoop()
{
  if (brake_bench_mode_ || bench_aborted_) {
    runBrakeBench();
    return;
  }
  const auto t = now();
  if (!checkDeadlines(t)) return;
  if (state_ == MissionState::INSPECTION && mission_valid_ && mission_time_.fresh(t)) {
    runInspection();
    return;
  }
  if (!enabled_ || mission_complete_ || !mission_valid_ || !pose_ready_ ||
    !speed_feedback_available_ || !waypoints_ready_) {
    resetControlPipeline();
    stopped_since_ns_ = 0;
    publishZeroCommand(" [inactive/missing/stale input]");
    return;
  }
  runMpc(t);
}

bool ControllerNode::handleTrackdriveStop(const std::vector<MpcPathPoint> & path)
{
  const double tolerance = trackdrive_cfg_.finish_position_tolerance;
  const double x = vehicle_state_.x, y = vehicle_state_.y;
  // 弯道按最近线段判断停车区，不能只看终点切线。
  double distance = std::hypot(x - path.front().x, y - path.front().y);
  bool inside = false;
  double overshoot = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    const auto & a = path[i - 1];
    const auto & b = path[i];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-5) continue;
    const double s = ((x - a.x) * dx + (y - a.y) * dy) / length;
    const double u = std::clamp(s / length, 0.0, 1.0);
    const double d = std::hypot(x - a.x - u * dx, y - a.y - u * dy);
    if (d > distance) continue;
    distance = d;
    const bool first = std::hypot(a.x - path.front().x, a.y - path.front().y) < 1e-5;
    const bool last = std::hypot(b.x - path.back().x, b.y - path.back().y) < 1e-5;
    inside = (!first || s >= 0.0) && (!last || s <= length);
    overshoot = last ? s - length : 0.0;
  }
  if (overshoot > tolerance) {
    latchEmergency("Trackdrive stop point overrun");
    return true;
  }
  const bool at_stop = std::hypot(x - path.back().x, y - path.back().y) <= tolerance;
  if (vehicle_state_.velocity > trackdrive_cfg_.finish_speed_threshold ||
      (!at_stop && (!inside || distance > tolerance))) {
    stopped_since_ns_ = 0;
    return false;
  }
  // 提前停稳须由连续速度样本确认，等待期间不再给油。
  if (!stopped_since_ns_) stopped_since_ns_ = std::max(velocity_stamp_ns_, now().nanoseconds());
  fallback_.reset();
  if (at_stop || velocity_stamp_ns_ - stopped_since_ns_ >= 500000000LL) {
    publishMissionComplete();
  } else {
    resetControlPipeline();
    publishZeroCommand(" [confirming Trackdrive stop]");
  }
  return true;
}

void ControllerNode::runMpc(const rclcpp::Time &loop_time) {
  const auto cycle_start = MpcFallback::Clock::now();
  const auto &mission = configFor(mission_mode_);
  std::vector<MpcPathPoint> path;
  path.reserve(waypoints_.size());
  for (const auto &wp : waypoints_) {
    path.push_back({wp.pose.pose.position.x, wp.pose.pose.position.y,
                    wp.twist.twist.linear.x, wp.twist.twist.angular.z});
  }
  const bool trackdrive = mission_mode_ == MissionState::MISSION_TRACKDRIVE;
  const bool terminal = mission.has_finish || (trackdrive && trackdrive_finish_laps_ != 0 &&
    lap_count_ >= trackdrive_finish_laps_ && path.back().speed == 0.0 &&
    path_time_.fresh(loop_time, mpc_path_timeout_));
  mpc_reference_->setPath(path, terminal);
  MpcState measured;
  measured << vehicle_state_.x, vehicle_state_.y, vehicle_state_.yaw, vehicle_state_.vy,
      vehicle_state_.vx;
  auto reference = mpc_reference_->build(measured);
  mpc_progress_ = reference.progress;
  if (trackdrive && terminal && handleTrackdriveStop(path)) return;
  if (!trackdrive && terminal && reference.terminal &&
      std::hypot(path.back().x - measured[0], path.back().y - measured[1]) <=
          mission.finish_position_tolerance &&
      vehicle_state_.velocity <= mission.finish_speed_threshold) {
    publishMissionComplete();
    return;
  }
  auto result = mpc_->solve(measured, reference, mpc_applied_, mpc_control_dt_);
  if (!checkDeadlines(now()) || !mission_valid_) return;
  using Phase = MpcFallback::Phase;
  const auto decision_time = MpcFallback::Clock::now();
  const bool valid = result.success && result.input.allFinite();
  const auto previous = fallback_.phase();
  fallback_.observe(valid, decision_time, vehicle_state_.velocity);
  const auto phase = fallback_.phase();
  if (valid) fallback_.remember(cycle_start, measured, reference, result);
  if (phase != previous) {
    resetSpeedPid();
    if (phase == Phase::Normal) {
      pid_last_time_ = now() - rclcpp::Duration::from_seconds(mpc_control_dt_);
      RCLCPP_INFO(get_logger(), "MPC recovered");
    } else {
      RCLCPP_WARN(get_logger(), "MPC %s: %s", phase == Phase::Hold ? "hold" : "braking",
                  result.status.c_str());
    }
  }
  if (phase != Phase::Normal) {
    double target = vehicle_state_.velocity;
    double effort = 0.0;
    if (valid) {
      mpc_applied_[0] = result.input[0];
    } else if (phase == Phase::Braking) {
      std::string rejection;
      const auto angle = fallback_.historicalSteer(decision_time, measured, reference,
          mpc_config_, mpc_applied_[0], mpc_control_dt_, rejection);
      if (!angle) {
        const auto fault = "MPC fallback: unsafe steering history: " + rejection + "; " + result.status;
        latchEmergency(fault.c_str());
        return;
      }
      mpc_applied_[0] = *angle;
    }
    if (phase == Phase::Braking) {
      target = fallback_.targetSpeed(decision_time, mpc_control_dt_);
      // 从零速度误差启动降级 PID，避免首拍只初始化而不制动。
      if (previous != Phase::Braking)
        pid_last_time_ = now() - rclcpp::Duration::from_seconds(mpc_control_dt_);
      effort = computeThrottleBrake(target);
    }
    mpc_applied_[1] = phase == Phase::Braking ?
      std::max(mpc_config_.min_accel, -fallback_.limits.decel) : 0.0;
    mpc_speed_request_ready_ = false;
    autoware_msgs::msg::Command cmd;
    cmd.header.stamp = loop_time;
    cmd.header.frame_id = "base_link";
    cmd.speed = target;
    cmd.angle = mpc_applied_[0] * 180.0 / M_PI;
    cmd.throttle_brake = fallback_.opening(effort, mpc_control_dt_);
    cmd_pub_->publish(cmd);
    publishPredictionDeleteAll();
    if (mpc_reference_->finalPath().empty()) publishPathDeleteAll();
    return;
  }
  // Integrate the acceleration request across control ticks. Re-anchoring it to
  // measured speed every tick would leave only a tiny PID error and no acceleration.
  if (!mpc_speed_request_ready_) {
    mpc_speed_request_ = std::max(0.0, measured[4]);
    mpc_speed_request_ready_ = true;
  }
  mpc_speed_request_ = std::clamp(
      mpc_speed_request_ + result.input[1] * mpc_control_dt_,
      std::min(mpc_config_.max_speed, std::max(0.0, measured[4] - mpc_speed_error_limit_)),
      std::min(mpc_config_.max_speed, std::max(0.0, measured[4]) + mpc_speed_error_limit_));
  const double vx_target = mpc_speed_request_;
  const double vy_target =
      mpc_config_.rear_length / mpc_config_.wheel_base * vx_target * std::tan(result.input[0]);
  const double speed_target = std::hypot(vx_target, vy_target);
  // Existing speed PID converts the accumulated velocity request to signed opening.
  const double effort = computeThrottleBrake(speed_target);
  autoware_msgs::msg::Command cmd;
  cmd.header.stamp = loop_time;
  cmd.header.frame_id = "base_link";
  cmd.speed = speed_target;
  cmd.angle = result.input[0] * 180.0 / M_PI;
  cmd.throttle_brake = fallback_.opening(effort, mpc_control_dt_);
  mpc_applied_ = result.input; // applied steering and requested acceleration, not pedal opening
  cmd_pub_->publish(cmd);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                       "MPC s=%.2f delta=%.2f deg ax=%.3f m/s2 target=%.2f m/s opening=%.3f horizon=%zu/%d",
                       reference.progress, cmd.angle, result.input[1], cmd.speed,
                       cmd.throttle_brake, reference.inputs.size(), mpc_config_.horizon);
  if (target_viz_pub_->get_subscription_count() > 0 && reference.states.size() > 1) {
    const double viz_period = 1.0 / visualization_cfg_.publish_rate_hz;
    if (last_visualization_time_.nanoseconds() == 0 ||
        (loop_time - last_visualization_time_).seconds() >= viz_period) {
      publishVisualization(*mpc_reference_, reference, result);
      last_visualization_time_ = loop_time;
    }
  }
}

void ControllerNode::publishBenchCommand(double throttle_brake, uint8_t target)
{
  if (bench_target_pub_) {
    std_msgs::msg::UInt8 route;
    route.data = target;
    bench_target_pub_->publish(route);
  }
  autoware_msgs::msg::Command cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";
  cmd.speed = 0.0;
  cmd.angle = 0.0;
  cmd.throttle_brake = throttle_brake;
  cmd_pub_->publish(cmd);
}

void ControllerNode::runBrakeBench()
{
  const auto t = std::chrono::steady_clock::now();
  const double state_age = std::chrono::duration<double>(t - bench_state_received_at_).count();
  if (emergency_ || state_ == MissionState::EMERGENCY || !bench_state_matches_ ||
    (bench_started_ && state_age > 0.5)) bench_aborted_ = true;
  if (!bench_started_ || bench_aborted_ || bench_done_ ||
    state_ != MissionState::EXPLORE || mission_mode_ != MissionState::MISSION_ACCELERATION) {
    publishBenchCommand();
    return;
  }
  const double elapsed = std::chrono::duration<double>(t - bench_started_at_).count();
  if (elapsed < bench_delay_sec_) {
    publishBenchCommand(bench_pre_drive_opening_, 3);
    return;
  }
  if (elapsed - bench_delay_sec_ < bench_hold_sec_) {
    publishBenchCommand(-bench_opening_, 1);
    return;
  }
#if 0  // WUTA_DIRECT_BRAKE_PAUSED: 停用初始化、3秒间隔及直接电机阶段，VCU释放后直接完成。
  if (!bench_init_requested_) {
    publishBenchCommand();
    bench_init_requested_ = true;
    bench_init_requested_at_ = t;
    std_msgs::msg::Bool request;
    request.data = true;
    bench_initialize_pub_->publish(request);
    RCLCPP_INFO(get_logger(), "Brake bench delay complete; requesting brake motor initialization.");
    return;
  }
  if (!bench_initialized_) {
    publishBenchCommand();
    if (std::chrono::duration<double>(t - bench_init_requested_at_).count() > 8.0) {
      bench_aborted_ = true;
      RCLCPP_ERROR(get_logger(), "Brake motor initialization result timed out; holding neutral.");
    }
    return;
  }
  const double since_release = std::chrono::duration<double>(t - bench_init_requested_at_).count();
  if (since_release < bench_inter_stage_delay_sec_) {
    publishBenchCommand();
    return;
  }
  if (!bench_motor_requested_) {
    bench_motor_requested_ = true;
    bench_braking_at_ = t;
  }
  if (std::chrono::duration<double>(t - bench_braking_at_).count() < bench_hold_sec_) {
    publishBenchCommand(-bench_opening_, 2);
  } else {
    bench_done_ = true;
    publishBenchCommand();
    std_msgs::msg::Bool complete;
    complete.data = true;
    mission_complete_pub_->publish(complete);
    RCLCPP_INFO(get_logger(), "Brake bench complete: neutral hold, mission_complete published.");
  }
#else
  bench_done_ = true;
  publishBenchCommand();
  std_msgs::msg::Bool complete;
  complete.data = true;
  mission_complete_pub_->publish(complete);
  RCLCPP_INFO(get_logger(), "VCU-only brake bench complete: neutral hold, direct motor transmission disabled.");
#endif
}

bool ControllerNode::isSamePath(
  const std::vector<autoware_msgs::msg::Waypoint> & candidate) const
{
  if (candidate.size() != waypoints_.size()) return false;
  for (size_t i = 0; i < candidate.size(); ++i) {
    const auto & lhs = candidate[i].pose.pose.position;
    const auto & rhs = waypoints_[i].pose.pose.position;
    if (std::abs(lhs.x - rhs.x) > 1e-6 || std::abs(lhs.y - rhs.y) > 1e-6 ||
        std::abs(lhs.z - rhs.z) > 1e-6) {
      return false;
    }
  }
  return true;
}

void ControllerNode::runInspection()
{
  if (inspection_done_published_) return;
  const double t = (now() - inspection_start_time_).seconds();

  if (t >= inspection_duration_) {
    finishInspection();
    return;
  }

  const double steer_deg = inspection_steer_amp_ *
    std::sin(2.0 * M_PI * inspection_steer_freq_ * t);
  const auto filtered = twist_filter_->filter(steer_deg, 0.0);

  autoware_msgs::msg::Command cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";
  cmd.speed = 0.0;
  cmd.angle = filtered.steering_angle;
  cmd.throttle_brake = inspection_throttle_;  // 恒定开度，不走 PID
  cmd_pub_->publish(cmd);
}

void ControllerNode::finishInspection()
{
  inspection_done_published_ = true;
  resetSpeedPid();
  publishZeroCommand();

  std_msgs::msg::Bool complete;
  complete.data = true;
  mission_complete_pub_->publish(complete);
  RCLCPP_INFO(get_logger(), "Inspection complete.");
}

void ControllerNode::publishMissionComplete()
{
  mission_complete_ = true;
  fallback_.reset();
  resetControlPipeline();

  publishZeroCommand();

  std_msgs::msg::Bool complete;
  complete.data = true;
  mission_complete_pub_->publish(complete);
  RCLCPP_INFO(
    get_logger(),
    "Mission complete: mode=%u progress=%.2f/%zu pose=(%.3f, %.3f) speed=%.3f m/s",
    mission_mode_,
    mpc_progress_, waypoints_.size() - 1,
    vehicle_state_.x, vehicle_state_.y, vehicle_state_.velocity);
}

void ControllerNode::publishPredictionDeleteAll()
{
  if (!visualization_cfg_.enabled || target_viz_pub_->get_subscription_count() == 0) return;
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.header.stamp = now();
  m.ns = "prediction";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  target_viz_pub_->publish(arr);
}

void ControllerNode::publishPathDeleteAll()
{
  if (!visualization_cfg_.enabled || target_viz_pub_->get_subscription_count() == 0) return;
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.header.stamp = now();
  m.ns = "path";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  target_viz_pub_->publish(arr);
}

void ControllerNode::publishVisualization(
  const MpcReferenceBuilder & builder,
  const MpcReference & reference,
  const MpcResult & result)
{
  if (!visualization_cfg_.enabled) return;
  const auto & vcfg = visualization_cfg_;
  const auto now_t = now();

  visualization_msgs::msg::MarkerArray arr;
  const auto make_header = [&now_t]() {
      std_msgs::msg::Header header;
      header.frame_id = "map";
      header.stamp = now_t;
      return header;
    };

  const auto & path = builder.finalPath();
  const auto & arc = builder.arcLength();
  const auto & headings = builder.headings();
  const auto & speeds = builder.finalSpeed();
  if (!vcfg.arrow_enabled || path.size() < 2 || arc.size() != path.size() ||
      headings.size() != path.size() || speeds.size() != path.size()) {
    visualization_msgs::msg::Marker del;
    del.header = make_header();
    del.ns = "path";
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);
  } else {
    struct ColorStop { double t; float r, g, b; };
    const ColorStop stops[] = {
      {0.0, 0.0f, 0.0f, 1.0f},
      {0.25, 0.0f, 1.0f, 1.0f},
      {0.5, 0.0f, 1.0f, 0.0f},
      {0.75, 1.0f, 1.0f, 0.0f},
      {1.0, 1.0f, 0.0f, 0.0f}};
    const auto speed_color = [&vcfg, &stops](double speed, std_msgs::msg::ColorRGBA & color) {
        const double t = std::clamp(
          (speed - vcfg.speed_color_min) /
            (vcfg.speed_color_max - vcfg.speed_color_min),
          0.0, 1.0);
        size_t index = 0;
        while (index + 1 < sizeof(stops) / sizeof(stops[0]) &&
               t > stops[index + 1].t) {
          ++index;
        }
        const auto & a = stops[index];
        const auto & b = stops[std::min(index + 1, sizeof(stops) / sizeof(stops[0]) - 1)];
        const double span = b.t - a.t;
        const double ratio = span > 1e-9 ? (t - a.t) / span : 0.0;
        color.r = static_cast<float>(a.r + ratio * (b.r - a.r));
        color.g = static_cast<float>(a.g + ratio * (b.g - a.g));
        color.b = static_cast<float>(a.b + ratio * (b.b - a.b));
        color.a = 1.0f;
      };
    const auto sample_at = [&path, &arc, &headings, &speeds](
        double s, double & x, double & y, double & yaw, double & speed) {
        s = std::clamp(s, 0.0, arc.back());
        const auto it = std::upper_bound(arc.begin(), arc.end(), s);
        size_t b = std::min<size_t>(
          static_cast<size_t>(it - arc.begin()), arc.size() - 1);
        b = std::max<size_t>(1, b);
        const size_t a = b - 1;
        const double span = arc[b] - arc[a];
        const double t = span > 1e-9 ? (s - arc[a]) / span : 0.0;
        const auto lerp = [t](double lhs, double rhs) { return lhs + t * (rhs - lhs); };
        x = lerp(path[a].x, path[b].x);
        y = lerp(path[a].y, path[b].y);
        yaw = lerp(headings[a], headings[b]);
        speed = lerp(speeds[a], speeds[b]);
      };

    visualization_msgs::msg::Marker arrows;
    arrows.header = make_header();
    arrows.ns = "path";
    arrows.id = 0;
    arrows.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    arrows.action = visualization_msgs::msg::Marker::ADD;
    arrows.pose.orientation.w = 1.0;
    arrows.scale.x = 1.0;
    arrows.scale.y = 1.0;
    arrows.scale.z = 1.0;
    const double start_s = reference.progress;
    const double end_s = std::min(
      arc.back(), reference.progress + vcfg.arrow_max_distance);
    const double half_length = 0.5 * vcfg.arrow_length;
    const double half_width = 0.5 * vcfg.arrow_width;
    const auto append_arrow = [&](double s) {
        double x = 0.0, y = 0.0, yaw = 0.0, speed = 0.0;
        sample_at(s, x, y, yaw, speed);
        const double dx = std::cos(yaw), dy = std::sin(yaw);
        const double nx = -dy, ny = dx;
        const double z = vcfg.arrow_z;
        const auto point = [](double px, double py, double pz) {
            geometry_msgs::msg::Point p;
            p.x = px; p.y = py; p.z = pz;
            return p;
          };
        const auto tip = point(x + half_length * dx, y + half_length * dy, z);
        const auto left = point(
          x - half_length * dx + half_width * nx,
          y - half_length * dy + half_width * ny, z);
        const auto right = point(
          x - half_length * dx - half_width * nx,
          y - half_length * dy - half_width * ny, z);
        const auto notch = point(
          x - 0.5 * half_length * dx, y - 0.5 * half_length * dy, z);
        std_msgs::msg::ColorRGBA color;
        speed_color(speed, color);
        const geometry_msgs::msg::Point vertices[] = {
          tip, left, notch, tip, notch, right};
        for (const auto & vertex : vertices) {
          arrows.points.push_back(vertex);
          arrows.colors.push_back(color);
        }
      };
    for (double s = start_s; s <= end_s + 1e-9; s += vcfg.arrow_spacing) {
      append_arrow(s);
    }
    arr.markers.push_back(arrows);
  }

  if (!vcfg.prediction_enabled) {
    visualization_msgs::msg::Marker del;
    del.header = make_header();
    del.ns = "prediction";
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);
  } else {
    visualization_msgs::msg::Marker prediction;
    prediction.header = make_header();
    prediction.ns = "prediction";
    prediction.id = 0;
    prediction.type = visualization_msgs::msg::Marker::LINE_STRIP;
    prediction.action = visualization_msgs::msg::Marker::ADD;
    prediction.pose.orientation.w = 1.0;
    prediction.scale.x = 0.08;
    prediction.color.r = static_cast<float>(vcfg.prediction_color[0]);
    prediction.color.g = static_cast<float>(vcfg.prediction_color[1]);
    prediction.color.b = static_cast<float>(vcfg.prediction_color[2]);
    prediction.color.a = 1.0f;
    for (const auto & state : result.prediction) {
      geometry_msgs::msg::Point p;
      p.x = state[0];
      p.y = state[1];
      p.z = 0.10;
      prediction.points.push_back(p);
    }
    arr.markers.push_back(prediction);
  }

  if (!reference.states.empty()) {
    const auto & matched_state = reference.states.front();
    visualization_msgs::msg::Marker matched;
    matched.header = make_header();
    matched.ns = "matched";
    matched.id = 0;
    matched.type = visualization_msgs::msg::Marker::SPHERE;
    matched.action = visualization_msgs::msg::Marker::ADD;
    matched.pose.position.x = matched_state[0];
    matched.pose.position.y = matched_state[1];
    matched.pose.position.z = vcfg.arrow_z;
    matched.pose.orientation.w = 1.0;
    matched.scale.x = 2.0 * vcfg.matched_radius;
    matched.scale.y = 2.0 * vcfg.matched_radius;
    matched.scale.z = 2.0 * vcfg.matched_radius;
    matched.color.r = 1.0f;
    matched.color.g = 1.0f;
    matched.color.b = 1.0f;
    matched.color.a = 1.0f;
    arr.markers.push_back(matched);
  }

  target_viz_pub_->publish(arr);
}

void ControllerNode::publishZeroCommand(const char * tag)
{
  if (brake_bench_mode_ || bench_aborted_) {
    publishBenchCommand();
    return;
  }
  autoware_msgs::msg::Command cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";
  cmd.speed = 0.0;
  cmd.angle = 0.0;
  cmd.throttle_brake = computeThrottleBrake(0.0);
  cmd_pub_->publish(cmd);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "%s",
    controlLine(0.0, 0.0, cmd.angle, cmd.speed, cmd.throttle_brake, tag).c_str());
}

std::string ControllerNode::controlLine(
  double raw_angle, double raw_vel,
  double cmd_angle, double cmd_vel, double cmd_thr,
  const char * tag)
{
  char buf[256];
  std::snprintf(buf, sizeof(buf),
    "state=(%.2f,%.2f) yaw=%.2f° v=%.2f | waypoints=%zu "
    "| raw(angle=%.1f° vel=%.1f) | cmd(angle=%.1f° vel=%.1f thr=%.2f)%s",
    vehicle_state_.x, vehicle_state_.y, vehicle_state_.yaw * 180.0 / M_PI,
    vehicle_state_.velocity, waypoints_.size(),
    raw_angle, raw_vel, cmd_angle, cmd_vel, cmd_thr, tag);
  return std::string(buf);
}

}  // namespace controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<controller::ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
