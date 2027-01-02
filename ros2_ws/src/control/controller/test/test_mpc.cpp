#include "controller/MPC.hpp"
#include "controller/mpc_fallback.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace controller;
void check(bool value, const char *message) {
  if (!value)
    throw std::runtime_error(message);
}
void testFallback() {
  using namespace std::chrono_literals;
  using Phase = MpcFallback::Phase;
  const MpcFallback::Time t{};
  MpcFallback f;
  f.opening(-0.4, 0.02);
  f.observe(false, t, 5);
  check(f.phase() == Phase::Hold && f.opening(1, 0.02) == -0.4, "retain brake on failure");
  f.observe(true, t + 20ms, 5);
  f.observe(false, t + 59ms, 5);
  check(f.phase() == Phase::Hold, "short hold");
  f.observe(false, t + 60ms, 5);
  check(f.phase() == Phase::Braking, "brake after 60 ms");
  check(std::abs(f.targetSpeed(t + 100ms, 0.02) - 4.88) < 1e-9, "decreasing speed target");
  check(std::abs(f.opening(-1, 0.02) + 0.46) < 1e-9, "brake slew");
  f.observe(true, t + 160ms, 5);
  f.observe(true, t + 180ms, 5);
  check(!f.expired(t + 199ms) && f.expired(t + 200ms), "partial recovery cannot reset deadline");
  f.reset();
  f.opening(0.8, 0.02);
  f.observe(false, t, 5);
  check(f.opening(0.8, 0.02) == 0, "immediate drive inhibit");
  for (int i = 1; i <= 3; ++i) {
    f.observe(true, t + i * 20ms, 5);
    check((f.phase() == Phase::Normal) == (i == 3), "three successes to recover");
  }
  check(f.opening(0.8, 0.02) == 0.06 && !f.expired(t + 300ms), "smooth recovery");
  f.reset();
  for (int i = 0; i < 9; ++i) f.observe(i % 2 != 0, t + i * 5ms, 5);
  check(f.phase() == Phase::Braking && f.opening(1, 0.02) == 0, "frequent failure");
  for (int i = 9; i < 12; ++i) f.observe(true, t + i * 5ms, 5);
  check(f.phase() == Phase::Normal, "window clears old failures");

  MpcConfig cfg;
  MpcReference ref;
  MpcResult result;
  MpcState x = MpcState::Zero();
  x[4] = 5;
  ref.states.push_back(x);
  for (int i = 1; i <= 5; ++i) {
    x[0] = i * 0.5;
    ref.inputs.push_back(MpcInput::Zero());
    ref.states.push_back(x);
    result.prediction.push_back(x);
    result.steering.push_back(i == 1 ? 0.01 : 0.30);
  }
  x[0] = 0;
  std::string rejection;
  const auto sample = [&](int ms) {
    return f.historicalSteer(t + ms * 1ms, x, ref, cfg, 0, 0.02, rejection);
  };
  check(!sample(80), "no history");
  f.remember(t, x, ref, result);
  x[0] = 0.4;
  for (auto &state : ref.states) state[0] += 0.4;
  check(sample(80) == 0.01, "first prediction interval");
  check(sample(120) == cfg.max_steer_rate * 0.02, "second interval and slew limit");
  x[1] = 0.6;
  check(!sample(120), "position divergence");
  x[1] = 0;
  x[2] = 0.16;
  check(!sample(120) && rejection.find("prediction.yaw_rad=") == 0, "yaw divergence");
  x[2] = 0;
  x[4] = 8;
  check(!sample(120), "speed divergence");
  x[4] = 5;
  ref.states[1][1] = 1;
  check(!sample(120) && rejection.find("reference_next.position_m=") == 0 &&
        rejection.find("age_ms=") != std::string::npos, "changed reference");
  ref.states[1][1] = 0;
  x[0] = 1.21;
  for (auto &state : ref.states) state[0] += 0.81;
  check(sample(240) && !sample(241), "stale history");
  ref.inputs.clear();
  check(!sample(240), "missing reference");
}

int main() {
  testFallback();
  MpcConfig cfg;
  cfg.max_solve_time = 1;
  cfg.max_iterations = 12000;
  MPC mpc(cfg);
  Eigen::Vector4d z(0, 0, 0, 2);
  MpcInput u(0.1, 0.5);
  auto next = mpc.step(z, u);
  auto out = mpc.output(z, u);
  check(std::abs(out[3] - cfg.rear_length / cfg.wheel_base * 2 * std::tan(0.1)) < 1e-9,
        "CG lateral velocity");
  check(next[1] > 0 && next[2] > 0 && next[3] > 2, "left turn and acceleration");
  std::vector<MpcPathPoint> line;
  for (int i = 0; i <= 100; ++i)
    line.push_back({i * 0.5, 0, 3});
  MpcReferenceBuilder builder(cfg);
  builder.setPath(line, false);
  MpcState x;
  x << 0, 0, 0, 0, 0;
  auto ref = builder.build(x);
  check(ref.states.size() == size_t(cfg.horizon + 1), "reference length");
  check(ref.states[1][0] > 0 && ref.states[1][4] > 0 && ref.inputs[0][1] > 0, "launch from rest");
  auto result = mpc.solve(x, ref, MpcInput::Zero(), 0.02);
  std::cout << "launch: " << result.status << " " << result.input.transpose() << "\n";
  check(result.success && result.input[1] > 0, "launch QP");
  check(result.steering.size() == ref.inputs.size() && result.steering.front() == result.input[0],
        "steering history matches executed first input");
  check(std::abs(result.input[0]) <= cfg.max_steer_rate * 0.02 + 1e-9, "first steering slew");
  check(std::abs(result.input[1]) <= cfg.max_jerk * 0.02 + 1e-9, "first acceleration slew");
  x << 0, 0.5, 0, 0, 2;
  builder.reset();
  ref = builder.build(x);
  result = mpc.solve(x, ref, MpcInput::Zero(), 0.02);
  std::cout << "lateral: " << result.status << " " << result.input.transpose() << "\n";
  check(result.success && result.input[0] < 0, "correct positive lateral offset");
  auto limited = cfg;
  limited.max_iterations = 1;
  auto failure = MPC(limited).solve(x, ref, MpcInput::Zero(), 0.02);
  check(!failure.success && failure.status.find("reason=iteration_limit") != std::string::npos &&
        failure.status.find("iterations=1/1") != std::string::npos, "QP iteration limit");
  limited.max_solve_time = 1e-9;
  failure = MPC(limited).solve(x, ref, MpcInput::Zero(), 0.02);
  check(!failure.success && failure.status.find("reason=time_limit") != std::string::npos &&
        failure.status.find("dual_residual=") != std::string::npos, "QP time limit");
  std::vector<MpcPathPoint> circle;
  for (int i = 0; i <= 120; ++i) {
    double theta = i * 0.01;
    circle.push_back({10 * std::sin(theta), 10 * (1 - std::cos(theta)), 2});
  }
  builder.setPath(circle, false);
  x << 0, 0, -std::asin(cfg.rear_length / 10), 0, 2;
  ref = builder.build(x);
  check(!ref.inputs.empty() && ref.inputs[0][0] > 0 && ref.states[1][3] > 0,
        "signed left curve reference");
  for (auto &p : circle)
    p.y = -p.y;
  builder.setPath(circle, false);
  x << 0, 0, std::asin(cfg.rear_length / 10), 0, 2;
  ref = builder.build(x);
  check(!ref.inputs.empty() && ref.inputs[0][0] < 0 && ref.states[1][3] < 0,
        "signed right curve reference");
  // Same geometry with an updated speed must update references without losing progress.
  builder.setPath(line, false);
  x << 8, 0, 0, 0, 2;
  ref = builder.build(x);
  double progress = ref.progress;
  for (auto &p : line)
    p.speed = 1;
  builder.setPath(line, false);
  ref = builder.build(x);
  check(ref.progress >= progress && ref.inputs[0][1] < 0, "speed-only replan");
  std::vector<MpcPathPoint> stop{{0, 0, 2}, {1, 0, 1.5}, {2, 0, 0}};
  builder.setPath(stop, true);
  x << 2, 0, 0, 0, 0;
  ref = builder.build(x);
  check(ref.terminal && ref.states.back()[4] == 0 && ref.states.back()[0] == 2, "terminal hold");
  builder.setPath(stop, false);
  check(builder.build(x).states.empty(), "do not extend local path");
  x[0] = NAN;
  check(!mpc.solve(x, ref, MpcInput::Zero(), 0.02).success, "reject NaN");
  bool invalid = false;
  try {
    auto bad = cfg;
    bad.q[0] = -1;
    MPC rejected(bad);
  } catch (const std::invalid_argument &) {
    invalid = true;
  }
  check(invalid, "reject bad weights");
  // Crossings/repeated laps must stay on the current ordered branch.
  std::vector<MpcPathPoint> repeated;
  for (int lap = 0; lap < 2; ++lap)
    for (int i = 0; i < 100; ++i) {
      double t = 2 * M_PI * i / 100;
      repeated.push_back({10 * std::sin(t), 10 * (1 - std::cos(t)), 2});
    }
  builder.setPath(repeated, true);
  x << 0, 0, 0, 0, 1;
  ref = builder.build(x);
  check(ref.progress < 1, "first visit starts on first lap");
  // Local paths often start ahead of the car: do not accelerate to chase the
  // moving path origin when measured speed already matches planned speed.
  std::vector<MpcPathPoint> ahead{{3, 0, 2}, {6, 0, 2}, {12, 0, 2}};
  builder.setPath(ahead, false);
  x << 0, 0, 0, 0, 2;
  ref = builder.build(x);
  check(std::abs(ref.states.front()[0]) < 1e-9, "anchor ahead-only local path");
  result = mpc.solve(x, ref, MpcInput::Zero(), 0.02);
  check(result.success && std::abs(result.input[1]) < 0.01, "do not chase local path origin");

  // A local visibility endpoint is not a stop target. Use complete known
  // intervals rather than rejecting the entire prediction at higher speeds.
  builder.setPath({{0, 0, 8}, {3, 0, 8}, {6, 0, 8}}, false);
  x << 0, 0, 0, 0, 8;
  ref = builder.build(x);
  check(ref.inputs.size() >= size_t(cfg.min_horizon) && ref.inputs.size() < size_t(cfg.horizon),
        "adaptive local horizon");
  check(ref.states.back()[0] < 6 && ref.states.back()[4] == 8,
        "no forward extrapolation or fictitious local stop");
  result = mpc.solve(x, ref, MpcInput::Zero(), 0.02);
  check(result.success && std::abs(result.input[1]) < 0.01, "variable-size horizon QP");

  // An unusable bend outside the active prediction must not invalidate the
  // straight, known road currently being tracked.
  std::vector<MpcPathPoint> distant_bend;
  for (int i = 0; i <= 20; ++i)
    distant_bend.push_back({double(i), 0, 2});
  distant_bend.push_back({20.2, 0.1, 2});
  distant_bend.push_back({20.2, 1, 2});
  distant_bend.push_back({20.2, 2, 2});
  builder.setPath(distant_bend, false);
  x << 0, 0, 0, 0, 2;
  ref = builder.build(x);
  check(ref.inputs.size() == size_t(cfg.horizon), "ignore curvature beyond prediction");
  check(mpc.solve(x, ref, MpcInput::Zero(), .02).success, "track usable prefix before bend");

  // Truncate before an approaching infeasible bend, keeping raw geometry and
  // enforcing steering feasibility on every reference actually supplied.
  std::vector<MpcPathPoint> approaching_bend;
  for (int i = 0; i <= 13; ++i)
    approaching_bend.push_back({i * .5, 0, 4});
  approaching_bend.push_back({6.6, .1, 4});
  approaching_bend.push_back({6.6, 1, 4});
  approaching_bend.push_back({6.6, 2, 4});
  builder.setPath(approaching_bend, false);
  x << 0, 0, 0, 0, 4;
  ref = builder.build(x);
  check(ref.inputs.size() >= size_t(cfg.min_horizon) && ref.inputs.size() < size_t(cfg.horizon),
        "truncate before infeasible bend");
  for (const auto &input : ref.inputs)
    check(std::abs(input[0]) <= cfg.max_steer, "reference steering remains feasible");

  builder.setPath({{0, 0, 8}, {1, 0, 8}}, false);
  x << 0, 0, 0, 0, 8;
  ref = builder.build(x);
  check(ref.states.empty() && ref.status.find("minimum horizon") != std::string::npos,
        "retain protection for genuinely insufficient preview");
  check(mpc.solve(x, ref, MpcInput::Zero(), .02).status.find("minimum horizon") !=
            std::string::npos,
        "report exact reference failure reason");
  builder.setPath({{0, 0, 1}, {.1, 0, 1}, {.1, .1, 1}}, false);
  x << 0, 0, 0, 0, 0;
  ref = builder.build(x);
  check(ref.states.empty() && ref.status.find("curvature") != std::string::npos,
        "retain current-curvature protection");

  // Signed curvature passthrough: left positive, right negative, zero falls back.
  std::vector<MpcPathPoint> kappa_path;
  for (int i = 0; i <= 20; ++i)
    kappa_path.push_back({i * 0.5, 0, 2, 0.1});
  builder.setPath(kappa_path, false);
  builder.reset();
  x << 0, 0, 0, 0, 2;
  ref = builder.build(x);
  check(!ref.inputs.empty() && ref.inputs[0][0] > 0 && ref.states[1][3] > 0,
        "left kappa passthrough");
  for (auto &p : kappa_path)
    p.kappa = -0.1;
  builder.setPath(kappa_path, false);
  builder.reset();
  x << 0, 0, 0, 0, 2;
  ref = builder.build(x);
  check(!ref.inputs.empty() && ref.inputs[0][0] < 0 && ref.states[1][3] < 0,
        "right kappa passthrough");
  for (auto &p : kappa_path)
    p.kappa = 0.0;
  builder.setPath(kappa_path, false);
  builder.reset();
  x << 0, 0, 0, 0, 2;
  ref = builder.build(x);
  check(!ref.inputs.empty() && std::abs(ref.inputs[0][0]) < 1e-9,
        "zero kappa falls back to differential curvature");

  // Receding-horizon circle tracking with the production solver budget.
  MpcConfig realtime;
  MPC realtime_mpc(realtime);
  auto plant_config = realtime;
  plant_config.dt = 0.02;
  MPC plant(plant_config);
  MpcReferenceBuilder circular(realtime);
  std::vector<MpcPathPoint> arc;
  for (int i = 0; i < 300; ++i) {
    double t = i * 0.01;
    arc.push_back({10 * std::sin(t), 10 * (1 - std::cos(t)), 2});
  }
  circular.setPath(arc, false);
  Eigen::Vector4d actual(0, 0, -std::asin(realtime.rear_length / 10), 2);
  MpcInput previous = MpcInput::Zero();
  int solved = 0;
  for (int tick = 0; tick < 200; ++tick) {
    auto observed = plant.output(actual, previous);
    auto references = circular.build(observed);
    auto command = realtime_mpc.solve(observed, references, previous, .02);
    check(command.success, "production-budget curve QP convergence");
    actual = plant.step(actual, command.input);
    previous = command.input;
    ++solved;
  }
  double radius = std::hypot(actual[0], actual[1] - 10);
  check(std::abs(radius - 10) < 0.3, "circle tracking radial error");
  std::cout << "closed-loop curve: " << solved << " solves, radial error=" << radius - 10 << " m\n";
  std::cout << "MPC model, references and QP checks passed\n";
}
