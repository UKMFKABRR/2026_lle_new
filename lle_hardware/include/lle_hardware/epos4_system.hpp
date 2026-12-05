// Copyright 2026 UKM. BSD-3-Clause.
//
// ros2_control SystemInterface for the LLE: one maxon EPOS4 per joint (EC 90 flat motor),
// driven through the maxon EPOS Command Library.

#ifndef LLE_HARDWARE__EPOS4_SYSTEM_HPP_
#define LLE_HARDWARE__EPOS4_SYSTEM_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "lle_hardware/conversions.hpp"
#include "lle_hardware/epos_library.hpp"

namespace lle_hardware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

enum class CommandMode {NONE, POSITION, EFFORT};
enum class PositionMode {PPM, CSP};

struct MotorConfig
{
  double nominal_current_ma = 5000.0;
  double max_output_current_ma = 15000.0;
  double thermal_time_constant_winding = 27.7;  // s
  int pole_pairs = 11;
  double terminal_resistance = 0.216;           // Ohm
  double terminal_inductance = 0.000232;        // H
  double rotor_inertia = 2.875e-4;              // kg m^2, datasheet
  double inertia = 2.875e-4;                    // kg m^2, identified (motor side)
  double viscous_friction = 1.41131e-4;         // N m s/rad, identified (motor side)
  double current_p_gain = 0.4277;               // V/A
  double current_i_gain = 824.005;              // V/(A s)
  double position_p_gain = 8.946315;            // A/rad
  double position_i_gain = 20.472968;           // A/(rad s)
  double position_d_gain = 0.325781;            // A s/rad
  double position_ff_velocity_gain = 0.001982;  // A s/rad
  double position_ff_acceleration_gain = 0.004037;  // A s^2/rad
  double profile_velocity_rpm = 1000.0;
  double profile_acceleration_rpm_s = 10000.0;
};

struct JointAxis
{
  std::string name;
  std::string port_name;
  uint16_t node_id = 0;
  AxisScaling scaling;
  MotorConfig motor;
  double min_position = -2.5;
  double max_position = 2.5;
  double max_velocity = 1.0;  // rad/s, command rate limit
  double max_effort = 10.0;   // Nm

  EposLibrary::Handle handle = nullptr;

  // ros2_control interfaces
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;
  double position_command = 0.0;
  double effort_command = 0.0;

  CommandMode mode = CommandMode::NONE;
  double last_position_setpoint = 0.0;  // after limits, joint rad
  int32_t last_sent_counts = 0;
  bool have_sent = false;

  // mock state
  double sim_position = 0.0;
  double sim_velocity = 0.0;
  double sim_current_ma = 0.0;
};

class Epos4SystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Epos4SystemHardware)

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // For tests
  const std::vector<JointAxis> & axes() const {return axes_;}
  bool is_mock() const {return mock_;}

private:
  bool open_devices();
  void close_devices();
  bool configure_drive(JointAxis & axis);
  bool enable_drive(JointAxis & axis);
  void disable_all();
  bool activate_mode(JointAxis & axis, CommandMode mode);
  bool read_axis(JointAxis & axis);
  bool write_axis(JointAxis & axis, double dt);
  void simulate_axis(JointAxis & axis, double dt);
  bool check(bool ok, const JointAxis & axis, const char * what, uint32_t error_code);
  bool set_object_u32(JointAxis & axis, uint16_t index, uint8_t sub, uint32_t value, const char * what);

  rclcpp::Logger logger_ = rclcpp::get_logger("Epos4SystemHardware");
  std::vector<JointAxis> axes_;
  EposLibrary lib_;
  std::map<std::string, EposLibrary::Handle> handles_;  // one per USB port / gateway

  bool mock_ = false;
  std::string library_path_;
  std::string device_name_ = "EPOS4";
  std::string protocol_stack_name_ = "MAXON SERIAL V2";
  std::string interface_name_ = "USB";
  uint32_t baudrate_ = 1000000;
  uint32_t timeout_ms_ = 500;
  PositionMode position_mode_ = PositionMode::PPM;
  bool configure_motor_ = true;
  std::string gain_set_;
  bool read_current_ = true;
  int consecutive_errors_ = 0;
};

}  // namespace lle_hardware

#endif  // LLE_HARDWARE__EPOS4_SYSTEM_HPP_
