// Copyright 2026 UKM. BSD-3-Clause.
//
// Runs Epos4SystemHardware through its lifecycle in mock mode and against the simulated EPOS
// Command Library (libEposCmdSim.so), which exercises the same code path as the real
// libEposCmd.so: open, configure motor, enable, PPM/CSP/current mode, read and write.

#include <gtest/gtest.h>

#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lle_hardware/epos4_system.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

using hardware_interface::return_type;
using lle_hardware::CallbackReturn;
using lle_hardware::Epos4SystemHardware;

namespace
{

hardware_interface::InterfaceInfo iface(const std::string & name, const std::string & min = "",
  const std::string & max = "")
{
  hardware_interface::InterfaceInfo i;
  i.name = name;
  i.min = min;
  i.max = max;
  return i;
}

hardware_interface::HardwareInfo make_info(
  bool mock, const std::string & library, const std::string & position_mode = "ppm",
  double gear_ratio = 1.0)
{
  hardware_interface::HardwareInfo info;
  info.name = "LLESystem";
  info.type = "system";
  info.hardware_parameters = {
    {"mock", mock ? "true" : "false"},
    {"library_path", library},
    {"device_name", "EPOS4"},
    {"protocol_stack_name", "MAXON SERIAL V2"},
    {"interface_name", "USB"},
    {"baudrate", "1000000"},
    {"timeout_ms", "500"},
    {"position_mode", position_mode},
    {"configure_motor", "true"},
    {"read_current", "true"},
  };
  const std::vector<std::pair<std::string, std::string>> joints = {
    {"j_hip_r", "USB1"}, {"j_knee_r", "USB0"}, {"j_hip_l", "USB2"}, {"j_knee_l", "USB3"}};
  int node = 1;
  for (const auto & [name, port] : joints) {
    hardware_interface::ComponentInfo j;
    j.name = name;
    j.type = "joint";
    j.command_interfaces = {
      iface(hardware_interface::HW_IF_POSITION, "-0.6", "1.3"),
      iface(hardware_interface::HW_IF_EFFORT, "-10", "10")};
    j.state_interfaces = {
      iface(hardware_interface::HW_IF_POSITION), iface(hardware_interface::HW_IF_VELOCITY),
      iface(hardware_interface::HW_IF_EFFORT)};
    j.parameters = {
      {"port_name", port}, {"node_id", std::to_string(node++)}, {"direction", "1"},
      {"position_offset", "0.0"}, {"max_velocity", "1.0"},
      {"gear_ratio", std::to_string(gear_ratio)}, {"encoder_counts_per_rev", "2048"},
      {"torque_constant", "0.0712"}, {"gear_efficiency", "1.0"},
      {"nominal_current_ma", "5000"}, {"max_output_current_ma", "15000"},
      {"thermal_time_constant_winding", "27.7"}, {"pole_pairs", "11"},
      {"profile_velocity_rpm", "1000"}, {"profile_acceleration_rpm_s", "10000"}};
    info.joints.push_back(j);
  }
  return info;
}

std::string sim_lib()
{
  const char * p = std::getenv("EPOS_SIM_LIB");
  return p ? p : "libEposCmdSim.so";
}

struct Rig
{
  Epos4SystemHardware hw;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  std::map<std::string, hardware_interface::CommandInterface *> cmd;
  std::map<std::string, hardware_interface::StateInterface *> st;

  CallbackReturn bring_up(const hardware_interface::HardwareInfo & info)
  {
    if (hw.on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
    states = hw.export_state_interfaces();
    commands = hw.export_command_interfaces();
    for (auto & c : commands) {cmd[c.get_name()] = &c;}
    for (auto & s : states) {st[s.get_name()] = &s;}
    const rclcpp_lifecycle::State state;
    if (hw.on_configure(state) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
    return hw.on_activate(state);
  }

  void run(double seconds, double rate = 100.0)
  {
    const rclcpp::Duration dt = rclcpp::Duration::from_seconds(1.0 / rate);
    const rclcpp::Time t(0, 0, RCL_STEADY_TIME);
    for (int i = 0; i < static_cast<int>(seconds * rate); ++i) {
      ASSERT_EQ(hw.read(t, dt), return_type::OK);
      ASSERT_EQ(hw.write(t, dt), return_type::OK);
      // the simulated library integrates in wall time
      if (!hw.is_mock()) {rclcpp::sleep_for(std::chrono::microseconds(static_cast<int>(1e6 / rate)));}
    }
  }

  double pos(const std::string & j) {return st[j + "/position"]->get_value();}
  double eff(const std::string & j) {return st[j + "/effort"]->get_value();}
  void set(const std::string & key, double v) {cmd[key]->set_value(v);}
};

std::vector<std::string> all(const std::string & iface_name)
{
  return {"j_hip_r/" + iface_name, "j_knee_r/" + iface_name, "j_hip_l/" + iface_name,
    "j_knee_l/" + iface_name};
}

}  // namespace

TEST(Epos4System, MockTracksPositionWithVelocityAndPositionLimits)
{
  Rig r;
  ASSERT_EQ(r.bring_up(make_info(true, "")), CallbackReturn::SUCCESS);
  EXPECT_TRUE(r.hw.is_mock());
  ASSERT_EQ(r.hw.prepare_command_mode_switch(all("position"), {}), return_type::OK);
  ASSERT_EQ(r.hw.perform_command_mode_switch(all("position"), {}), return_type::OK);

  r.set("j_hip_r/position", 0.5);
  r.set("j_knee_r/position", -3.0);  // beyond the -0.6 software limit
  r.run(0.25);
  // max_velocity 1 rad/s -> at most ~0.25 rad after 0.25 s
  EXPECT_LT(r.pos("j_hip_r"), 0.26);
  EXPECT_GT(r.pos("j_hip_r"), 0.15);
  r.run(1.5);
  EXPECT_NEAR(r.pos("j_hip_r"), 0.5, 1e-2);
  EXPECT_NEAR(r.pos("j_knee_r"), -0.6, 1e-2);
  EXPECT_NEAR(r.pos("j_hip_l"), 0.0, 1e-6);
  EXPECT_EQ(r.hw.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST(Epos4System, RejectsPositionAndEffortOnSameJoint)
{
  Rig r;
  ASSERT_EQ(r.bring_up(make_info(true, "")), CallbackReturn::SUCCESS);
  EXPECT_EQ(
    r.hw.prepare_command_mode_switch({"j_hip_r/position", "j_hip_r/effort"}, {}),
    return_type::ERROR);
}

TEST(Epos4System, MissingLibraryFailsConfigure)
{
  Epos4SystemHardware hw;
  ASSERT_EQ(hw.on_init(make_info(false, "/nonexistent/libEposCmd.so")), CallbackReturn::SUCCESS);
  // Only fails if no real maxon library is installed in a default location either.
  if (std::getenv("LLE_HAVE_EPOS_LIB") == nullptr) {
    EXPECT_EQ(hw.on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
  }
}

class SimLibrary : public ::testing::TestWithParam<std::string> {};

TEST_P(SimLibrary, PositionModeTracksThroughEposApi)
{
  Rig r;
  ASSERT_EQ(r.bring_up(make_info(false, sim_lib(), GetParam())), CallbackReturn::SUCCESS);
  ASSERT_FALSE(r.hw.is_mock());
  ASSERT_EQ(r.hw.perform_command_mode_switch(all("position"), {}), return_type::OK);
  r.set("j_hip_l/position", 0.4);
  r.set("j_knee_l/position", -0.5);
  r.run(1.5);
  // 2048 inc/rev -> 3 mrad resolution
  EXPECT_NEAR(r.pos("j_hip_l"), 0.4, 0.01);
  EXPECT_NEAR(r.pos("j_knee_l"), -0.5, 0.01);
  EXPECT_EQ(r.hw.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(r.hw.on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

INSTANTIATE_TEST_SUITE_P(PpmAndCsp, SimLibrary, ::testing::Values("ppm", "csp"));

TEST(Epos4System, EffortModeThroughEposApi)
{
  Rig r;
  ASSERT_EQ(r.bring_up(make_info(false, sim_lib())), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.hw.prepare_command_mode_switch({"j_hip_r/effort"}, {}), return_type::OK);
  ASSERT_EQ(r.hw.perform_command_mode_switch({"j_hip_r/effort"}, {}), return_type::OK);
  r.set("j_hip_r/effort", 0.1);  // Nm -> 1404 mA at kt = 0.0712 Nm/A
  r.run(0.3);
  EXPECT_GT(r.pos("j_hip_r"), 0.01);
  EXPECT_NEAR(r.eff("j_hip_r"), 0.1, 0.002);
  // switching back to position holds where the joint is
  ASSERT_EQ(
    r.hw.perform_command_mode_switch({"j_hip_r/position"}, {"j_hip_r/effort"}), return_type::OK);
  const double held = r.pos("j_hip_r");
  r.run(0.3);
  EXPECT_NEAR(r.pos("j_hip_r"), held, 0.02);
}

TEST(Epos4System, GearRatioScalesEncoder)
{
  Rig r;
  ASSERT_EQ(r.bring_up(make_info(false, sim_lib(), "csp", 50.0)), CallbackReturn::SUCCESS);
  ASSERT_EQ(r.hw.perform_command_mode_switch(all("position"), {}), return_type::OK);
  r.set("j_hip_r/position", 0.3);
  r.run(1.0);
  EXPECT_NEAR(r.pos("j_hip_r"), 0.3, 0.002);  // 50x finer resolution at the joint
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
