#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "b601_hardware/dm_system.hpp"
#include "b601_hardware/motor_abi.hpp"
#include "b601_mit_controller/b601_mit_controller.hpp"

namespace hw = hardware_interface;
using Driver = b601_hardware::DmSystemHardware;
using Controller = b601_mit_controller::B601MitController;
using Result = hw::CallbackReturn;
using State = rclcpp_lifecycle::State;
const auto dt = rclcpp::Duration::from_seconds(0.005);
const auto now = rclcpp::Time(1, 0);
#define CHECK(expr)                                                                                    \
  do                                                                                                   \
  {                                                                                                    \
    if (!(expr))                                                                                       \
      throw std::runtime_error(#expr);                                                                 \
  } while (false)

struct Frame
{
  int id;
  float pos, vel, kp, kd, ff;
};
struct Bus
{
  std::array<DmMotorState, 7> motors{};
  std::vector<Frame> frames;
  int enables{}, disables{}, mode_changes{}, poll_error{}, fail_send{}, enable_error{};
} bus;

// There is no serial or CAN backend in this executable.
extern "C"
{
  void *motor_controller_new_dm_serial(const char *, uint32_t) { return &bus; }
  void motor_controller_free(void *) {}
  void *motor_controller_add_damiao_motor(void *, uint16_t id, uint16_t, const char *)
  {
    return &bus.motors.at(id - 1);
  }
  void motor_handle_free(void *) {}
  int motor_controller_enable_all(void *)
  {
    ++bus.enables;
    if (!bus.frames.empty())
    {
      throw std::runtime_error("write before enable");
    }
    return bus.enable_error;
  }
  int motor_controller_disable_all(void *)
  {
    ++bus.disables;
    return 0;
  }
  int motor_controller_poll_feedback_once(void *) { return bus.poll_error; }
  int motor_handle_request_feedback(void *) { return 0; }
  int motor_handle_set_can_timeout_ms(void *, uint32_t) { return 0; }
  int motor_handle_ensure_mode(void *, uint32_t, uint32_t)
  {
    ++bus.mode_changes;
    return 0;
  }
  int motor_handle_get_register_u32(void *, uint8_t, uint32_t, uint32_t *out)
  {
    *out = 1;
    return 0;
  }
  int motor_handle_get_state(void *m, DmMotorState *out)
  {
    *out = *static_cast<DmMotorState *>(m);
    return 0;
  }
  int motor_handle_send_mit(void *m, float pos, float vel, float kp, float kd, float ff)
  {
    const auto id = static_cast<DmMotorState *>(m)->can_id;
    bus.frames.push_back({id, pos, vel, kp, kd, ff});
    return bus.fail_send == id ? -1 : 0;
  }
  int motor_handle_send_pos_vel(void *, float, float) { throw std::runtime_error("wrong mode"); }
  const char *motor_last_error_message() { return "injected test failure"; }
}

hw::HardwareInfo fixture(int status, bool readonly = false)
{
  bus = Bus{};
  hw::HardwareInfo info;
  info.name = "b601";
  info.hardware_parameters = {{"device", "mock"},
                              {"command_mode", "mit_impedance"},
                              {"enable_motors", readonly ? "false" : "true"},
                              {"feedback_wait_ms", "10"}};
  for (int i = 1; i <= 7; ++i)
  {
    auto &motor = bus.motors[i - 1];
    motor.has_value = 1;
    motor.can_id = i;
    motor.arbitration_id = i + 16;
    motor.pos = i == 7 ? -2.0f : 0.1f * i;
    motor.status_code = status;
    motor.t_mos = motor.t_rotor = 30;
    hw::ComponentInfo j;
    j.name = i == 7 ? "finger_left" : "joint" + std::to_string(i);
    j.parameters = {{"motor_id", std::to_string(i)},
                    {"vel_limit", "5"},
                    {"motor_torque_limit_nm", "20"},
                    {"min_pos", "-3"},
                    {"max_pos", "3"}};
    if (i == 7)
    {
      j.parameters["direction"] = "-1";
      j.parameters["scale"] = j.parameters["effort_scale"] = "0.01";
      j.parameters["min_pos"] = "0";
      j.parameters["max_pos"] = "0.05";
    }
    for (auto name : {"position", "velocity", "effort", "kp", "kd", "low_stiffness"})
    {
      hw::InterfaceInfo iface;
      iface.name = name;
      if (iface.name == "low_stiffness" && i != 1)
      {
        continue;
      }
      j.command_interfaces.push_back(iface);
      if (iface.name == "position" || iface.name == "velocity")
      {
        j.state_interfaces.push_back(iface);
      }
    }
    info.joints.push_back(j);
  }
  hw::ComponentInfo mimic;
  mimic.name = "finger_right";
  info.joints.push_back(mimic);
  return info;
}

void activate(Controller &c, const std::string &name, const std::string &yaml,
              std::vector<hw::CommandInterface> &cmds, std::vector<hw::StateInterface> &states)
{
  auto opts = rclcpp::NodeOptions()
                  .allow_undeclared_parameters(true)
                  .automatically_declare_parameters_from_overrides(true)
                  .arguments({"--ros-args", "--params-file", yaml, "-p", "free_enabled:=false"});
  CHECK(c.init(name, "", opts) == controller_interface::return_type::OK);
  CHECK(c.on_configure(State{}) == Result::SUCCESS);
  std::vector<hw::LoanedCommandInterface> out;
  std::vector<hw::LoanedStateInterface> in;
  const auto commands = c.command_interface_configuration();
  for (auto &n : commands.names)
  {
    for (auto &h : cmds)
    {
      if (n == h.get_name())
      {
        out.emplace_back(h);
      }
    }
  }
  const auto inputs = c.state_interface_configuration();
  for (auto &n : inputs.names)
  {
    for (auto &h : states)
    {
      if (n == h.get_name())
      {
        in.emplace_back(h);
      }
    }
  }
  c.assign_interfaces(std::move(out), std::move(in));
  CHECK(c.on_activate(State{}) == Result::SUCCESS);
}

void start(Driver &d, int status, bool readonly = false)
{
  CHECK(d.on_init(fixture(status, readonly)) == Result::SUCCESS);
  CHECK(d.on_configure(State{}) == Result::SUCCESS);
  CHECK(d.on_activate(State{}) == Result::SUCCESS);
}

void sequence(const std::string &yaml, int status, bool readonly = false)
{
  Driver d;
  start(d, status, readonly);
  auto cmds = d.export_command_interfaces();
  auto states = d.export_state_interfaces();
  Controller arm, grip;
  CHECK(bus.mode_changes == ((status || readonly) ? 0 : 7));
  for (int tick = 0; tick < 100; ++tick)
  {
    CHECK(d.read(now, dt) == hw::return_type::OK);
    if (tick == 50) {bus.motors[2].pos += 0.001f;}
    if (tick == 75)
    {
      activate(arm, "b601_mit_arm", yaml, cmds, states);
    }
    CHECK(d.write(now, dt) == hw::return_type::OK);
    CHECK(bus.frames.empty() && !bus.enables && !bus.disables);
  }
  activate(grip, "b601_mit_gripper", yaml, cmds, states);
  CHECK(d.write(now, dt) == hw::return_type::OK);
  CHECK(arm.update(now, dt) == controller_interface::return_type::OK);
  CHECK(grip.update(now, dt) == controller_interface::return_type::OK);
  CHECK(d.write(now, dt) == hw::return_type::OK);
  if (readonly)
  {
    CHECK(bus.frames.empty() && !bus.enables);
  }
  else
  {
    CHECK(bus.frames.size() == 14 && bus.enables == 1 - status);
    for (int i = 0; i < 7; ++i)
    {
      const auto &a = bus.frames[i];
      const auto &b = bus.frames[i + 7];
      CHECK(a.id == i + 1 && a.pos == bus.motors[i].pos && a.vel == 0);
      CHECK(a.kp > 0 && a.kd > 0 && a.kp == b.kp && a.kd == b.kd);
      CHECK(std::isfinite(a.ff) && std::abs(a.ff - b.ff) < 1e-5);
    }
    CHECK(std::abs(bus.frames[2].ff) > 0.01);
    std::cout << "status=" << status << " enables=" << bus.enables
              << " J3 first/update ff=" << bus.frames[2].ff << "/" << bus.frames[9].ff << std::endl;
  }
  // Neither velocity nor task feedforward timeout may remove static gravity.
  auto stamp = arm.get_node()->now();
  for (int tick = 0; tick < 200; ++tick)
  {
    stamp = stamp + dt;
    CHECK(d.read(stamp, dt) == hw::return_type::OK);
    CHECK(arm.update(stamp, dt) == controller_interface::return_type::OK);
    CHECK(grip.update(stamp, dt) == controller_interface::return_type::OK);
    CHECK(d.write(stamp, dt) == hw::return_type::OK);
    if (!readonly)
    {
      const auto &j3 = bus.frames[bus.frames.size() - 5];
      CHECK(j3.id == 3 && j3.kp == bus.frames[2].kp && j3.ff == bus.frames[2].ff);
    }
  }
  CHECK(bus.frames.size() == (readonly ? 0u : 202u * 7));
  CHECK(d.on_deactivate(State{}) == Result::SUCCESS);
  CHECK(bus.disables == (readonly ? 0 : 1));
}

void faults()
{
  {
    Driver d;
    auto info = fixture(1);
    info.joints.erase(info.joints.begin());
    CHECK(d.on_init(info) == Result::SUCCESS);
    CHECK(d.on_configure(State{}) == Result::ERROR);
    CHECK(!bus.enables && !bus.disables && bus.frames.empty());
  }
  for (int fault : {0, 8, 9})
  {
    Driver d;
    CHECK(d.on_init(fixture(1)) == Result::SUCCESS);
    bus.motors[3].status_code = fault;
    CHECK(d.on_configure(State{}) == Result::ERROR);
    CHECK(!bus.enables && !bus.disables && !bus.mode_changes && bus.frames.empty());
  }
  for (int fault = 0; fault < 8; ++fault)
  {
    Driver d;
    start(d, 1);
    if (fault == 0)
    {
      bus.motors[3].status_code = 0;
    }
    if (fault == 1)
    {
      bus.motors[2].has_value = 0;
    }
    if (fault == 2)
    {
      bus.poll_error = -1;
    }
    if (fault == 3)
    {
      bus.motors[0].pos = NAN;
    }
    if (fault == 4)
    {
      bus.motors[1].status_code = 10;
    }
    if (fault == 5)
    {
      bus.motors[0].t_mos = 100;
    }
    if (fault == 6)
    {
      bus.motors[4].can_id = 3;
    }
    if (fault == 7)
    {
      bus.motors[4].arbitration_id = 17;
    }
    d.read(now, dt);
    CHECK(d.write(now, dt) == hw::return_type::ERROR);
    CHECK(d.write(now, dt) == hw::return_type::ERROR);
    d.on_deactivate(State{});
    CHECK(!bus.enables && bus.frames.empty() && bus.disables == (fault == 5 ? 1 : 0));
  }
  for (int fault = 0; fault < 2; ++fault)
  {
    Driver d;
    start(d, 0);
    auto cmds = d.export_command_interfaces();
    for (auto &c : cmds)
    {
      if (c.get_interface_name() == "kp" || c.get_interface_name() == "kd")
      {
        c.set_value(10);
      }
    }
    if (fault == 0)
    {
      bus.enable_error = -1;
    }
    else
    {
      bus.fail_send = 3;
    }
    CHECK(d.write(now, dt) == hw::return_type::ERROR);
    CHECK(d.write(now, dt) == hw::return_type::ERROR);
    CHECK(bus.enables == 1 && bus.frames.size() == (fault == 0 ? 0u : 7u));
  }
}

#include "trajectory_join.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    if (argc == 3 && std::string(argv[2]) == "--trajectory-join")
    {
      trajectory_join(argv[1]);
      rclcpp::shutdown();
      return 0;
    }
    sequence(argv[1], 1);
    sequence(argv[1], 0);
    sequence(argv[1], 1, true);
    faults();
  }
  catch (const std::exception &error)
  {
    std::cerr << "FAILED: " << error.what() << std::endl;
    return 1;
  }
  rclcpp::shutdown();
}
