#include "can_interface/can_interface.hpp"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <limits>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Frame = can_interface::CanFrame;
using State = wuta_msgs::msg::MissionState;
using Command = autoware_msgs::msg::Command;
using Bool = std_msgs::msg::Bool;
using Inspection = wuta_msgs::msg::DevicesInspection;
static std::deque<Frame> incoming;
static std::vector<Frame> sent;
static bool fail_neutral;

namespace can_interface {
CanSocket::~CanSocket() = default;
bool CanSocket::open(const std::string &) {return true;}
void CanSocket::close() {}
bool CanSocket::receive(Frame & frame) {
  if (incoming.empty()) return false;
  frame = incoming.front(); incoming.pop_front(); return true;
}
bool CanSocket::send(const Frame & frame) {
  sent.push_back(frame);
  return !(fail_neutral && frame.can_id == 0x210 && frame.data[4] == 0);
}
}

static void res(uint8_t value)
{
  Frame frame;
  frame.can_id = 0x1E4;
  frame.dlc = 8;
  frame.data[0] = value;
  incoming.push_back(frame);
}

static int longitudinal()
{
  for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
    if (it->can_id == 0x210) return (it->data[0] << 8) | it->data[1];
  }
  return -1;
}

enum class Case {Startup, Finish, Res, Inspection, Emergency, StateStop, CommandLost,
  MissionLost, Invalid, Frozen};

static int run(Case scenario)
{
  incoming.clear();
  sent.clear();
  fail_neutral = scenario == Case::Res;
  int failures = 0, starts = 0, reports = 0;
  auto check = [&](bool ok, const char * reason) {
    if (!ok) {
      std::cerr << "FAIL case " << static_cast<int>(scenario) << ": " << reason << '\n';
      ++failures;
    }
  };
  auto device = std::make_shared<can_interface::CANInterfaceNode>(
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("mode_cache.enabled", false),
      rclcpp::Parameter("go_gate.enabled", false)}));
  auto probe = std::make_shared<rclcpp::Node>("driving_can_probe");
  const auto sticky = rclcpp::QoS(1).reliable().transient_local();
  auto emergencies = probe->create_publisher<Bool>("/system/emergency", sticky);
  auto inspection = probe->create_publisher<Inspection>("/system/devices_inspection", 10);
  auto commands = probe->create_publisher<Command>("/control/command", 10);
  auto missions = probe->create_publisher<State>("/system/mission_state", 10);
  auto go = probe->create_subscription<Bool>("/system/start_command", 10,
    [&](Bool::SharedPtr msg) {if (msg->data) ++starts;});
  auto stop = probe->create_subscription<Bool>("/system/emergency", sticky,
    [&](Bool::SharedPtr msg) {if (msg->data) ++reports;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(device);
  executor.add_node(probe);
  auto spin = [&](std::chrono::milliseconds duration) {
    auto end = std::chrono::steady_clock::now() + duration;
    do {
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < end);
  };
  auto inspect = [&](bool ok) {Inspection msg; msg.ok = ok; inspection->publish(msg);};
  auto mission = [&](uint8_t state) {
    State msg;
    msg.state = state;
    if (state != State::EMERGENCY) msg.header.stamp = probe->now();
    missions->publish(msg);
  };
  Command cmd;
  auto command = [&](double opening) {
    cmd.header.stamp = probe->now();
    cmd.angle = 4.0;
    cmd.throttle_brake = opening;
    commands->publish(cmd);
  };
  spin(220ms);
  res(0x13);
  spin(50ms);
  check(starts == 0 && !sent.empty() && std::all_of(sent.begin(), sent.end(), [](const Frame & f) {
    return f.can_id == 0x301 && f.dlc == 1 && f.data[0] == 0;
  }), "startup heartbeat or GO gate");
  if (scenario == Case::Startup) {
    inspect(false); spin(50ms); inspect(true); spin(120ms);
    check(reports == 1 && longitudinal() == -1 && !sent.empty() && sent.back().data[0] == 0,
      "failure before arming opened control gate");
    return failures;
  }
  inspect(true); mission(State::READY); spin(80ms);
  check(std::any_of(sent.begin(), sent.end(), [](const Frame & f) {
    return f.can_id == 0x301 && f.dlc == 1 && f.data[0] == 1;
  }), "missing online heartbeat");
  command(0.5); spin(20ms);
  check(longitudinal() == 32767, "positive drive before GO");
  res(0x11); res(0x13); spin(50ms);
  check(starts == 1, "GO not forwarded after inspection");
  mission(State::EXPLORE); spin(20ms);
  command(0.5); spin(20ms);
  mission(State::RACE); spin(20ms);
  command(0.5); spin(20ms);
  check(longitudinal() == 49151, "fresh request did not drive");

  if (scenario == Case::Finish) {
    for (int i = 0; i < 12; ++i) {
      mission(State::RACE); command(0.5); spin(55ms);
    }
    command(0.5); spin(20ms);
    mission(State::FINISH); spin(20ms);
    command(-0.5); spin(20ms);
    check(longitudinal() == 16383, "finish brake lost");
    spin(600ms);
    check(reports == 0 && longitudinal() == 32767 && std::any_of(sent.begin(), sent.end(),
      [](const Frame & f) {return f.can_id == 0x210 && f.data[4] == 1 && f.data[5] == 1;}),
      "normal finish escalated or missing completion bit");
    return failures;
  }
  sent.clear();
  if (scenario == Case::Res) {
    res(0x10);
  } else if (scenario == Case::Inspection) {
    inspect(false);
  } else if (scenario == Case::StateStop) {
    mission(State::EMERGENCY);
  } else if (scenario == Case::Emergency) {
    Bool msg; msg.data = true; emergencies->publish(msg);
  } else if (scenario == Case::Frozen) {
    // 冻结节点 ROS 时钟，恢复执行时迟到消息不能覆盖已超时的单调时钟基线。
    auto clock = device->get_clock()->get_clock_handle();
    const auto frozen = device->now().nanoseconds();
    check(rcl_set_ros_time_override(clock, frozen) == RCL_RET_OK &&
      rcl_enable_ros_time_override(clock) == RCL_RET_OK, "cannot freeze ROS time");
    std::this_thread::sleep_for(520ms);
    command(0.5); mission(State::RACE);
  } else {
    const auto start = std::chrono::steady_clock::now();
    int i = 0;
    while (!reports && std::chrono::steady_clock::now() - start < 560ms) {
      if (scenario != Case::MissionLost) mission(i % 2 ? State::MAPPING_DONE : State::RACE);
      if (scenario == Case::Invalid) {
        auto bad = cmd;
        switch (i % 6) {
          case 0: break;  // 重复
          case 1: bad.header.stamp = rclcpp::Time(0, 0); break;
          case 2: bad.header.stamp = probe->now() + rclcpp::Duration::from_seconds(1); break;
          case 3: bad.header.stamp = probe->now() - rclcpp::Duration::from_seconds(1); break;
          case 4: bad.header.stamp = rclcpp::Time(cmd.header.stamp) - rclcpp::Duration::from_seconds(0.01); break;
          default: bad.header.stamp = probe->now(); bad.angle = std::numeric_limits<double>::quiet_NaN();
        }
        commands->publish(bad);
      } else if (scenario != Case::CommandLost) {
        command(0.5);
      }
      spin(25ms);
      if (scenario == Case::Invalid) check(longitudinal() == 32767, "invalid control replayed drive");
      ++i;
    }
    check(reports == 1 && std::chrono::steady_clock::now() - start >= 350ms,
      "wrong timeout or missing local fault");
  }
  spin(60ms);
  auto offline = [](const Frame & f) {return f.can_id == 0x301 && f.dlc == 1 && f.data[0] == 0;};
  auto first = std::find_if(sent.begin(), sent.end(), offline);
  const std::array<uint8_t, 8> neutral{0x7F, 0xFF, 0x7F, 0xFF, 0, 0, 0, 0};
  check(sent.end() - first >= 2 && first[1].can_id == 0x210 && first[1].dlc == 8 &&
    first[1].data == neutral && std::all_of(first + 2, sent.end(), offline),
    "expected immediate offline heartbeat then exactly one neutral frame");
  sent.clear();
  res(0x11); res(0x13); res(0x10); res(0x10);
  inspect(true); mission(State::RACE); command(1.0); spin(170ms);
  check(starts == 1 && reports == (scenario == Case::StateStop ? 0 : 1),
    "GO after latch, repeated emergency or emergency loop");
  check(sent.size() >= 2 && std::all_of(sent.begin(), sent.end(), offline),
    "recovery traffic reopened control gate or stopped offline heartbeat");
  return failures;
}

int main(int argc, char ** argv)
{
  if (!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID")) == "0" ||
      !std::getenv("ROS_LOCALHOST_ONLY") || std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1") return 2;
  rclcpp::init(argc, argv);
  int failures = 0;
  for (auto scenario : {Case::Startup, Case::Finish, Case::Res, Case::Inspection, Case::Emergency,
      Case::StateStop, Case::CommandLost, Case::MissionLost, Case::Invalid,
      Case::Frozen}) {
    failures += run(scenario);
  }
  rclcpp::shutdown();
  return failures ? 1 : 0;
}
