#include "controller/MPC.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace controller {
namespace {
double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;
} // namespace
void MpcConfig::validate() const {
  const std::vector<double> positive{
      dt,           wheel_base,      rear_length, max_steer, max_steer_rate, max_accel,
      max_jerk,     max_speed,       tolerance,   rho,       max_solve_time, projection_window,
      heading_gate, curvature_window};
  for (double v : positive)
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("MPC parameters must be finite and positive");
  if (horizon < 2 || horizon > 100 || min_horizon < 2 || min_horizon > horizon ||
      max_iterations < 1 || rear_length >= wheel_base || max_steer >= 1.4 ||
      !std::isfinite(min_accel) || min_accel >= 0 || !std::isfinite(max_lateral_correction) ||
      max_lateral_correction < 0 || !q.allFinite() || !r.allFinite() || !s.allFinite() ||
      (q.array() < 0).any() || (r.array() <= 0).any() || (s.array() < 0).any())
    throw std::invalid_argument("Invalid MPC dimensions, geometry, bounds or weights");
}
MPC::MPC(const MpcConfig &c) : cfg_(c) { cfg_.validate(); }
MpcState MPC::output(const Eigen::Vector4d &z, const MpcInput &u, double d) const {
  MpcState x;
  x << z[0], z[1], z[2], cfg_.rear_length / cfg_.wheel_base * z[3] * std::tan(u[0]) + d, z[3];
  return x;
}
Eigen::Vector4d MPC::step(const Eigen::Vector4d &z, const MpcInput &u, double d) const {
  auto next = z;
  const double vy = output(z, u, d)[3], c = std::cos(z[2]), s = std::sin(z[2]);
  next[0] += cfg_.dt * (z[3] * c - vy * s);
  next[1] += cfg_.dt * (z[3] * s + vy * c);
  next[2] += cfg_.dt * z[3] * std::tan(u[0]) / cfg_.wheel_base;
  next[3] += cfg_.dt * u[1];
  return next;
}
MpcReferenceBuilder::MpcReferenceBuilder(const MpcConfig &c) : cfg_(c) { cfg_.validate(); }
void MpcReferenceBuilder::reset() {
  matched_ = false;
  progress_ = 0;
}
void MpcReferenceBuilder::setPath(const std::vector<MpcPathPoint> &path, bool terminal) {
  same_geometry_ = path.size() == path_.size();
  if (same_geometry_)
    for (size_t i = 0; i < path.size(); ++i)
      if (std::hypot(path[i].x - path_[i].x, path[i].y - path_[i].y) > 1e-6) {
        same_geometry_ = false;
        break;
      }
  path_.clear();
  arc_.clear();
  heading_.clear();
  curvature_.clear();
  speed_.clear();
  terminal_ = terminal;
  path_error_.clear();
  for (const auto &p : path) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.speed) || p.speed < 0) {
      path_.clear();
      path_error_ = "non-finite path or negative reference speed";
      reset();
      return;
    }
    if (!path_.empty() && std::hypot(p.x - path_.back().x, p.y - path_.back().y) < 1e-5) {
      path_.back().speed = std::min(path_.back().speed, p.speed);
      if (std::abs(path_.back().kappa) <= 1e-6) path_.back().kappa = p.kappa;
      continue;
    }
    path_.push_back(p);
  }
  if (path_.size() < 2) {
    path_error_ = "fewer than two distinct path points";
    reset();
    return;
  }
  arc_.push_back(0);
  for (size_t i = 1; i < path_.size(); ++i)
    arc_.push_back(arc_.back() +
                   std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y));
  heading_.resize(path_.size());
  curvature_.resize(path_.size(), 0);
  for (size_t i = 0; i < path_.size(); ++i) {
    size_t a = i == 0 ? 0 : i - 1, b = std::min(i + 1, path_.size() - 1);
    double h = std::atan2(path_[b].y - path_[a].y, path_[b].x - path_[a].x);
    heading_[i] = i ? heading_[i - 1] + wrap(h - heading_[i - 1]) : h;
  }
  for (size_t i = 0; i < path_.size(); ++i) {
    size_t a = i, b = i;
    while (a > 0 && arc_[i] - arc_[a] < cfg_.curvature_window)
      --a;
    while (b + 1 < path_.size() && arc_[b] - arc_[i] < cfg_.curvature_window)
      ++b;
    curvature_[i] = (heading_[b] - heading_[a]) / (arc_[b] - arc_[a]);
    if (std::abs(path_[i].kappa) > 1e-6) curvature_[i] = path_[i].kappa;
    // Keep the raw curvature: check only the portion used by the current
    // prediction, not unrelated distant path points. Never silently clip a bend.
    speed_.push_back(std::min(cfg_.max_speed, path_[i].speed));
  }
  if (terminal_)
    speed_.back() = 0;
  // Spatial acceleration/deceleration feasibility. Preserve a terminal stop.
  for (size_t i = speed_.size() - 1; i > 0; --i)
    speed_[i - 1] =
        std::min(speed_[i - 1], std::sqrt(speed_[i] * speed_[i] +
                                          2 * (-cfg_.min_accel) * (arc_[i] - arc_[i - 1])));
  for (size_t i = 1; i < speed_.size(); ++i)
    speed_[i] = std::min(speed_[i], std::sqrt(speed_[i - 1] * speed_[i - 1] +
                                              2 * cfg_.max_accel * (arc_[i] - arc_[i - 1])));
  if (!same_geometry_)
    reset();
}
MpcState MpcReferenceBuilder::sample(double s, double &delta) const {
  // Online planners may only publish points ahead of the CG. Anchor time zero
  // on the backward tangent instead of chasing a moving first waypoint.
  // This is only a backward extension; an unseen forward endpoint stays invalid.
  if (s < 0) {
    MpcState first = sample(0, delta);
    first[0] += s * std::cos(heading_.front());
    first[1] += s * std::sin(heading_.front());
    return first;
  }
  s = std::clamp(s, 0.0, arc_.back());
  size_t b = std::min<size_t>(std::upper_bound(arc_.begin(), arc_.end(), s) - arc_.begin(),
                              arc_.size() - 1);
  b = std::max<size_t>(1, b);
  const size_t a = b - 1;
  const double t = (s - arc_[a]) / (arc_[b] - arc_[a]);
  const auto lerp = [t](double x, double y) { return x + t * (y - x); };
  double k = lerp(curvature_[a], curvature_[b]);
  double beta = std::asin(std::clamp(cfg_.rear_length * k, -0.999, 0.999));
  delta = std::atan(cfg_.wheel_base * k / std::cos(beta));
  double v = std::sqrt(std::max(0.0, lerp(speed_[a] * speed_[a], speed_[b] * speed_[b])));
  MpcState x;
  x << lerp(path_[a].x, path_[b].x), lerp(path_[a].y, path_[b].y),
      lerp(heading_[a], heading_[b]) - beta, v * std::sin(beta), v * std::cos(beta);
  return x;
}
MpcReference MpcReferenceBuilder::build(const MpcState &measured) {
  MpcReference out;
  if (path_.size() < 2 || !measured.allFinite()) {
    out.status = !measured.allFinite() ? "non-finite measured state" : path_error_;
    return out;
  }
  double best = 1e100, found = 0;
  const double course =
      measured[2] +
      (std::hypot(measured[3], measured[4]) > 0.3 ? std::atan2(measured[3], measured[4]) : 0);
  for (size_t i = 0; i + 1 < path_.size(); ++i) {
    if (matched_ &&
        (arc_[i + 1] < progress_ - 0.25 || arc_[i] > progress_ + cfg_.projection_window))
      continue;
    Eigen::Vector2d a(path_[i].x, path_[i].y), d(path_[i + 1].x - a.x(), path_[i + 1].y - a.y());
    const double error = wrap(std::atan2(d.y(), d.x()) - course);
    if (std::abs(error) > cfg_.heading_gate)
      continue;
    const double min_t = (!terminal_ && i == 0) ? -cfg_.projection_window / d.norm() : 0.0;
    double t = std::clamp((Eigen::Vector2d(measured[0], measured[1]) - a).dot(d) / d.squaredNorm(),
                          min_t, 1.0);
    double s = arc_[i] + t * (arc_[i + 1] - arc_[i]);
    double cost =
        (a + t * d - Eigen::Vector2d(measured[0], measured[1])).squaredNorm() + 0.1 * error * error;
    if (cost < best - 1e-8) {
      best = cost;
      found = s;
    }
  }
  if (best == 1e100 || best > cfg_.projection_window * cfg_.projection_window) {
    out.status = "path match failed: heading, distance or progress gate";
    return out;
  }
  progress_ = matched_ ? std::max(progress_, found) : found;
  matched_ = true;
  out.progress = progress_;
  out.terminal = terminal_ && arc_.back() - progress_ < 0.5;
  double s = progress_, delta = 0;
  MpcState first = sample(s, delta);
  if (!first.allFinite() || !std::isfinite(delta) || std::abs(delta) > cfg_.max_steer) {
    out.status = "curvature exceeds steering limit at current reference";
    return out;
  }
  first[2] = measured[2] + wrap(first[2] - measured[2]);
  double speed = std::hypot(measured[3], measured[4]);
  const double initial_beta = std::atan(cfg_.rear_length / cfg_.wheel_base * std::tan(delta));
  first[3] = speed * std::sin(initial_beta);
  first[4] = speed * std::cos(initial_beta);
  out.states.push_back(first);
  std::string boundary;
  const double steer_tangent = std::tan(cfg_.max_steer);
  const double max_curvature = steer_tangent / std::sqrt(
      cfg_.wheel_base * cfg_.wheel_base +
      cfg_.rear_length * cfg_.rear_length * steer_tangent * steer_tangent);
  for (int k = 0; k < cfg_.horizon; ++k) {
    double unused_delta = 0;
    const auto path_target = sample(s, unused_delta);
    double target = std::hypot(path_target[3], path_target[4]);
    double next_speed = std::clamp(target, std::max(0.0, speed + cfg_.min_accel * cfg_.dt),
                                   speed + cfg_.max_accel * cfg_.dt);
    double advance = 0.5 * (speed + next_speed) * cfg_.dt;
    // Zero measured speed must still allow launch toward a positive path target.
    double next_s = std::min(arc_.back(), s + advance);
    if (!terminal_ && next_s >= arc_.back() - 1e-6) {
      boundary = "local path end";
      break; // Use only complete known time intervals; do not extrapolate ahead.
    }
    // Check vertices crossed between time samples too, so a narrow infeasible
    // bend cannot be skipped merely because the vehicle is travelling faster.
    const auto begin = std::lower_bound(arc_.begin(), arc_.end(), std::max(0.0, s));
    const auto end = std::upper_bound(arc_.begin(), arc_.end(), next_s);
    bool crossed_infeasible_bend = false;
    for (auto it = begin; it != end; ++it) {
      if (std::abs(curvature_[static_cast<size_t>(it - arc_.begin())]) > max_curvature) {
        crossed_infeasible_bend = true;
        break;
      }
    }
    if (crossed_infeasible_bend) {
      boundary = "curvature exceeds steering limit";
      break;
    }
    double next_delta = 0;
    auto next = sample(next_s, next_delta);
    if (!next.allFinite() || !std::isfinite(next_delta) || std::abs(next_delta) > cfg_.max_steer) {
      boundary = "curvature exceeds steering limit";
      break;
    }
    next[2] = out.states.back()[2] + wrap(next[2] - out.states.back()[2]);
    const double beta = std::atan(cfg_.rear_length / cfg_.wheel_base * std::tan(next_delta));
    if (terminal_ && next_s >= arc_.back() - 1e-6)
      next_speed = 0;
    next[3] = next_speed * std::sin(beta);
    next[4] = next_speed * std::cos(beta);
    out.inputs.emplace_back(delta, std::clamp((next[4] - out.states.back()[4]) / cfg_.dt,
                                              cfg_.min_accel, cfg_.max_accel));
    out.states.push_back(next);
    s = next_s;
    speed = next_speed;
    delta = next_delta;
  }
  if (out.inputs.size() < static_cast<size_t>(cfg_.min_horizon)) {
    out.status = "reference shorter than minimum horizon: " + boundary;
    out.states.clear();
    out.inputs.clear();
    return out;
  }
  out.status = boundary.empty() ? "ready" : "shortened horizon: " + boundary;
  return out;
}

MpcResult MPC::solve(const MpcState &measured, const MpcReference &ref, const MpcInput &applied,
                     double control_dt) const {
  MpcResult result;
  const auto start = std::chrono::steady_clock::now();
  const int n = static_cast<int>(ref.inputs.size()), m = 2 * n;
  if (!measured.allFinite() || !applied.allFinite() || !std::isfinite(control_dt) ||
      control_dt <= 0) {
    result.status = "invalid measured state, applied control or control period";
    return result;
  }
  if (n < cfg_.min_horizon || n > cfg_.horizon || ref.states.size() != static_cast<size_t>(n + 1)) {
    result.status = "reference unavailable: " + ref.status;
    return result;
  }
  for (const auto &x : ref.states)
    if (!x.allFinite()) {
      result.status = "invalid reference";
      return result;
    }
  for (const auto &u : ref.inputs)
    if (!u.allFinite()) {
      result.status = "invalid reference";
      return result;
    }
  // Measured lateral residual is a bounded constant disturbance over this horizon.
  const double disturbance = std::clamp(measured[3] - cfg_.rear_length / cfg_.wheel_base *
                                                          measured[4] * std::tan(applied[0]),
                                        -cfg_.max_lateral_correction, cfg_.max_lateral_correction);
  Matrix H = Matrix::Zero(m, m);
  Vector g = Vector::Zero(m);
  Matrix F = Matrix::Zero(4, m);
  Eigen::Vector4d f(measured[0], measured[1], measured[2], measured[4]);
  Matrix G = Matrix::Zero(5 * n, m);
  Vector lower = Vector::Zero(5 * n), upper = lower;
  std::vector<Matrix> predictions;
  std::vector<Eigen::Vector4d> offsets;
  const Matrix Q = cfg_.q.asDiagonal();
  for (int k = 0; k < n; ++k) {
    Eigen::Vector4d z(ref.states[k][0], ref.states[k][1], ref.states[k][2], ref.states[k][4]);
    MpcInput u = ref.inputs[k];
    const double v = z[3], p = z[2], t = std::tan(u[0]), sec = 1 + t * t,
                 h = cfg_.rear_length / cfg_.wheel_base;
    const double vy = h * v * t + disturbance, c = std::cos(p), s = std::sin(p), dt = cfg_.dt;
    Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
    Eigen::Matrix<double, 4, 2> B = Eigen::Matrix<double, 4, 2>::Zero();
    A(0, 2) = dt * (-v * s - vy * c);
    A(1, 2) = dt * (v * c - vy * s);
    A(0, 3) = dt * (c - h * t * s);
    A(1, 3) = dt * (s + h * t * c);
    A(2, 3) = dt * t / cfg_.wheel_base;
    B(0, 0) = -dt * h * v * sec * s;
    B(1, 0) = dt * h * v * sec * c;
    B(2, 0) = dt * v * sec / cfg_.wheel_base;
    B(3, 1) = dt;
    f = A * f + step(z, u, disturbance) - A * z - B * u;
    F = A * F;
    F.block(0, 2 * k, 4, 2) += B;
    predictions.push_back(F);
    offsets.push_back(f);
    // Output at k+1, with the interval's steering input (no fictitious terminal input).
    const auto &rz = ref.states[k + 1];
    Eigen::Matrix<double, 5, 4> C = Eigen::Matrix<double, 5, 4>::Zero();
    C(0, 0) = C(1, 1) = C(2, 2) = C(4, 3) = 1;
    C(3, 3) = h * t;
    Eigen::Matrix<double, 5, 2> D = Eigen::Matrix<double, 5, 2>::Zero();
    D(3, 0) = h * rz[4] * sec;
    Eigen::Vector4d z1(rz[0], rz[1], rz[2], rz[4]);
    MpcState d = output(z1, u, disturbance) - C * z1 - D * u;
    Matrix E = C * F;
    E.block(0, 2 * k, 5, 2) += D;
    Vector e = C * f + d - rz;
    H.noalias() += 2 * E.transpose() * Q * E;
    g.noalias() += 2 * E.transpose() * Q * e;
    H.block<2, 2>(2 * k, 2 * k) += 2 * cfg_.r.asDiagonal().toDenseMatrix();
    g.segment<2>(2 * k) -= 2 * cfg_.r.cwiseProduct(ref.inputs[k]);
    Matrix diff = Matrix::Zero(2, m);
    diff.block<2, 2>(0, 2 * k).setIdentity();
    MpcInput offset = MpcInput::Zero();
    if (k)
      diff.block<2, 2>(0, 2 * k - 2) = -Eigen::Matrix2d::Identity();
    else
      offset = applied;
    H.noalias() += 2 * diff.transpose() * cfg_.s.asDiagonal() * diff;
    g.noalias() -= 2 * diff.transpose() * cfg_.s.asDiagonal() * offset;
    G.block<2, 2>(5 * k, 2 * k).setIdentity();
    lower.segment<2>(5 * k) << -cfg_.max_steer, cfg_.min_accel;
    upper.segment<2>(5 * k) << cfg_.max_steer, cfg_.max_accel;
    G.block(5 * k + 2, 0, 2, m) = diff;
    double interval = k ? dt : control_dt;
    MpcInput limit(cfg_.max_steer_rate * interval, cfg_.max_jerk * interval);
    lower.segment<2>(5 * k + 2) = offset - limit;
    upper.segment<2>(5 * k + 2) = offset + limit;
    G.row(5 * k + 4) = F.row(3);
    lower[5 * k + 4] = -f[3];
    upper[5 * k + 4] = cfg_.max_speed - f[3];
  }
  // Convex QP: min .5 U'HU+g'U, lower<=GU<=upper. Scaled ADMM, Eigen LDLT.
  H.diagonal().array() += 1e-8;
  Eigen::LDLT<Matrix> factor(H + cfg_.rho * G.transpose() * G);
  if (factor.info() != Eigen::Success) {
    result.status = "QP factorization failed";
    return result;
  }
  Vector U = Vector::Zero(m);
  for (int k = 0; k < n; ++k)
    U.segment<2>(2 * k) = applied;
  Vector w = (G * U).cwiseMax(lower).cwiseMin(upper), dual = Vector::Zero(5 * n);
  bool converged = false, timed_out = false;
  double primal = 0, residual = 0;
  int iterations = 0;
  while (iterations < cfg_.max_iterations) {
    ++iterations;
    U = factor.solve(-g + cfg_.rho * G.transpose() * (w - dual));
    Vector gu = G * U, old = w;
    w = (gu + dual).cwiseMax(lower).cwiseMin(upper);
    dual += gu - w;
    primal = (gu - w).lpNorm<Eigen::Infinity>();
    residual = (cfg_.rho * G.transpose() * (w - old)).lpNorm<Eigen::Infinity>();
    if (primal < cfg_.tolerance && residual < cfg_.tolerance) {
      converged = true;
      break;
    }
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >
        cfg_.max_solve_time) {
      timed_out = true;
      break;
    }
  }
  Vector gu = G * U;
  if (!converged || !U.allFinite() || (gu - lower).minCoeff() < -cfg_.tolerance ||
      (upper - gu).minCoeff() < -cfg_.tolerance) {
    const auto elapsed = std::chrono::steady_clock::now() - start;
    const char *reason = !U.allFinite() ? "nonfinite_solution" :
        converged ? "constraint_violation" : timed_out ? "time_limit" : "iteration_limit";
    std::ostringstream out;
    out << "QP failed: reason=" << reason
        << " elapsed_ms=" << std::chrono::duration<double, std::milli>(elapsed).count()
        << " budget_ms=" << cfg_.max_solve_time * 1000
        << " iterations=" << iterations << '/' << cfg_.max_iterations
        << " primal_residual=" << primal << " dual_residual=" << residual
        << " tolerance=" << cfg_.tolerance << " horizon=" << n << '/' << cfg_.horizon;
    result.status = out.str();
    return result;
  }
  result.input = U.head<2>();
  // Apply exact first-step actuator bounds despite numerical QP tolerance.
  for (int j = 0; j < 2; ++j)
    result.input[j] = std::clamp(result.input[j], std::max(lower[j], lower[2 + j]),
                                 std::min(upper[j], upper[2 + j]));
  result.success = true;
  result.status = "solved";
  result.steering.reserve(n);
  for (int k = 0; k < n; ++k) {
    result.steering.push_back(k == 0 ? result.input[0] : U[2 * k]);
    result.prediction.push_back(
        output(predictions[k] * U + offsets[k], U.segment<2>(2 * k), disturbance));
  }
  return result;
}
} // namespace controller
