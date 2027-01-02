#pragma once
#include <Eigen/Core>
#include <string>
#include <vector>

namespace controller {
// Public state order: map X,Y, body yaw, body lateral velocity, body longitudinal velocity.
using MpcState = Eigen::Matrix<double, 5, 1>;
using MpcInput = Eigen::Vector2d; // front wheel radians, longitudinal acceleration m/s^2
struct MpcConfig {
  int horizon{15}, min_horizon{5};
  double dt{0.1}, wheel_base{1.614}, rear_length{0.807};
  Eigen::Matrix<double, 5, 1> q{(Eigen::Matrix<double, 5, 1>() << 8, 8, 12, 1, 4).finished()};
  Eigen::Vector2d r{0.5, 0.2}, s{20, 1};
  double max_steer{0.4886921906}, max_steer_rate{2.0943951024};
  double min_accel{-2}, max_accel{1}, max_jerk{5}, max_speed{15};
  int max_iterations{1500};
  double tolerance{0.002}, rho{10}, max_solve_time{0.015};
  double projection_window{8}, heading_gate{1.4}, curvature_window{1};
  double max_lateral_correction{1};
  void validate() const;
};
struct MpcPathPoint {
  double x, y, speed;
  double kappa{0.0};  // 有符号曲率(1/m)，左转为正；0 视为未提供，回退差分
};
struct MpcReference {
  std::vector<MpcState> states; // N+1, including reference at current time
  std::vector<MpcInput> inputs; // N
  double progress{0};
  bool terminal{false};
  std::string status{"uninitialized reference"};
};
class MpcReferenceBuilder {
public:
  explicit MpcReferenceBuilder(const MpcConfig &config);
  void setPath(const std::vector<MpcPathPoint> &path, bool terminal);
  MpcReference build(const MpcState &measured);
  void reset();
  const std::vector<MpcPathPoint> &finalPath() const { return path_; }
  const std::vector<double> &arcLength() const { return arc_; }
  const std::vector<double> &headings() const { return heading_; }
  const std::vector<double> &finalSpeed() const { return speed_; }

private:
  MpcConfig cfg_;
  std::vector<MpcPathPoint> path_;
  std::vector<double> arc_, heading_, curvature_, speed_;
  double progress_{0};
  std::string path_error_;
  bool matched_{false}, terminal_{false}, same_geometry_{false};
  MpcState sample(double arc, double &delta) const;
};
struct MpcResult {
  bool success{false};
  std::string status;
  MpcInput input{MpcInput::Zero()};
  std::vector<MpcState> prediction;
  std::vector<double> steering;  // 第 k 个预测区间的转角，不缓存纵向请求
};
class MPC {
public:
  explicit MPC(const MpcConfig &config);
  MpcResult solve(const MpcState &measured, const MpcReference &reference, const MpcInput &applied,
                  double control_dt) const;
  // Independent states z=[X,Y,psi,vx], algebraic output vy=lr/L*vx*tan(delta).
  Eigen::Vector4d step(const Eigen::Vector4d &z, const MpcInput &u,
                       double lateral_correction = 0) const;
  MpcState output(const Eigen::Vector4d &z, const MpcInput &u, double lateral_correction = 0) const;

private:
  MpcConfig cfg_;
};
} // namespace controller
