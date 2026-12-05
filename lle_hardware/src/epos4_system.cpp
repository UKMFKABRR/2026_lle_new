// Copyright 2026 UKM. BSD-3-Clause.

#include "lle_hardware/epos4_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lle_hardware
{

namespace
{

bool to_bool(const std::string & s)
{
  std::string v = s;
  std::transform(v.begin(), v.end(), v.begin(), ::tolower);
  return v == "true" || v == "1" || v == "yes";
}

std::string get_param(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  const std::string & fallback)
{
  auto it = params.find(key);
  return it == params.end() ? fallback : it->second;
}

double get_double(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  double fallback)
{
  auto it = params.find(key);
  return it == params.end() ? fallback : std::stod(it->second);
}

constexpr int kMaxConsecutiveErrors = 3;

}  // namespace

CallbackReturn Epos4SystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger(info_.name);
  const auto & hp = info_.hardware_parameters;

  try {
    mock_ = to_bool(get_param(hp, "mock", "false"));
    library_path_ = get_param(hp, "library_path", "libEposCmd.so");
    device_name_ = get_param(hp, "device_name", device_name_);
    protocol_stack_name_ = get_param(hp, "protocol_stack_name", protocol_stack_name_);
    interface_name_ = get_param(hp, "interface_name", interface_name_);
    baudrate_ = static_cast<uint32_t>(get_double(hp, "baudrate", baudrate_));
    timeout_ms_ = static_cast<uint32_t>(get_double(hp, "timeout_ms", timeout_ms_));
    configure_motor_ = to_bool(get_param(hp, "configure_motor", "true"));
    gain_set_ = get_param(hp, "gain_set", "");
    read_current_ = to_bool(get_param(hp, "read_current", "true"));
    const std::string pm = get_param(hp, "position_mode", "ppm");
    if (pm == "ppm") {
      position_mode_ = PositionMode::PPM;
    } else if (pm == "csp") {
      position_mode_ = PositionMode::CSP;
    } else {
      RCLCPP_FATAL(logger_, "position_mode must be 'ppm' or 'csp', got '%s'", pm.c_str());
      return CallbackReturn::ERROR;
    }

    axes_.clear();
    std::set<std::pair<std::string, uint16_t>> seen;
    for (const auto & joint : info_.joints) {
      JointAxis a;
      a.name = joint.name;
      const auto & p = joint.parameters;

      bool has_pos_cmd = false, has_eff_cmd = false;
      for (const auto & ci : joint.command_interfaces) {
        if (ci.name == hardware_interface::HW_IF_POSITION) {
          has_pos_cmd = true;
          if (!ci.min.empty()) {a.min_position = std::stod(ci.min);}
          if (!ci.max.empty()) {a.max_position = std::stod(ci.max);}
        } else if (ci.name == hardware_interface::HW_IF_EFFORT) {
          has_eff_cmd = true;
          if (!ci.max.empty()) {a.max_effort = std::fabs(std::stod(ci.max));}
        } else {
          RCLCPP_FATAL(
            logger_, "Joint '%s': unsupported command interface '%s' (use position/effort)",
            a.name.c_str(), ci.name.c_str());
          return CallbackReturn::ERROR;
        }
      }
      if (!has_pos_cmd && !has_eff_cmd) {
        RCLCPP_FATAL(logger_, "Joint '%s' has no command interface", a.name.c_str());
        return CallbackReturn::ERROR;
      }
      for (const auto & si : joint.state_interfaces) {
        if (si.name != hardware_interface::HW_IF_POSITION &&
          si.name != hardware_interface::HW_IF_VELOCITY &&
          si.name != hardware_interface::HW_IF_EFFORT)
        {
          RCLCPP_FATAL(
            logger_, "Joint '%s': unsupported state interface '%s'", a.name.c_str(),
            si.name.c_str());
          return CallbackReturn::ERROR;
        }
        if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
          a.sim_position = std::stod(si.initial_value);
        }
      }

      a.port_name = get_param(p, "port_name", "USB0");
      a.node_id = static_cast<uint16_t>(get_double(p, "node_id", 1));
      if (!seen.insert({a.port_name, a.node_id}).second) {
        RCLCPP_FATAL(
          logger_, "Joint '%s': port %s node %u is used by another joint", a.name.c_str(),
          a.port_name.c_str(), a.node_id);
        return CallbackReturn::ERROR;
      }
      a.scaling.counts_per_rev = get_double(p, "encoder_counts_per_rev", 2048.0);
      a.scaling.gear_ratio = get_double(p, "gear_ratio", 1.0);
      a.scaling.direction = get_double(p, "direction", 1.0) < 0.0 ? -1.0 : 1.0;
      a.scaling.position_offset = get_double(p, "position_offset", 0.0);
      a.scaling.torque_constant = get_double(p, "torque_constant", 0.0712);
      a.scaling.gear_efficiency = get_double(p, "gear_efficiency", 1.0);
      a.max_velocity = get_double(p, "max_velocity", 1.0);
      if (a.scaling.counts_per_rev <= 0 || a.scaling.gear_ratio <= 0 ||
        a.scaling.torque_constant <= 0)
      {
        RCLCPP_FATAL(
          logger_, "Joint '%s': encoder_counts_per_rev, gear_ratio and torque_constant must be > 0",
          a.name.c_str());
        return CallbackReturn::ERROR;
      }
      if (a.min_position >= a.max_position) {
        RCLCPP_FATAL(logger_, "Joint '%s': min position >= max position", a.name.c_str());
        return CallbackReturn::ERROR;
      }

      auto & m = a.motor;
      m.nominal_current_ma = get_double(p, "nominal_current_ma", m.nominal_current_ma);
      m.max_output_current_ma = get_double(p, "max_output_current_ma", m.max_output_current_ma);
      m.thermal_time_constant_winding =
        get_double(p, "thermal_time_constant_winding", m.thermal_time_constant_winding);
      m.pole_pairs = static_cast<int>(get_double(p, "pole_pairs", m.pole_pairs));
      m.terminal_resistance = get_double(p, "terminal_resistance", m.terminal_resistance);
      m.terminal_inductance = get_double(p, "terminal_inductance", m.terminal_inductance);
      m.rotor_inertia = get_double(p, "rotor_inertia", m.rotor_inertia);
      m.inertia = get_double(p, "inertia", m.rotor_inertia);
      m.viscous_friction = get_double(p, "viscous_friction", m.viscous_friction);
      m.current_p_gain = get_double(p, "current_p_gain", m.current_p_gain);
      m.current_i_gain = get_double(p, "current_i_gain", m.current_i_gain);
      m.position_p_gain = get_double(p, "position_p_gain", m.position_p_gain);
      m.position_i_gain = get_double(p, "position_i_gain", m.position_i_gain);
      m.position_d_gain = get_double(p, "position_d_gain", m.position_d_gain);
      m.position_ff_velocity_gain =
        get_double(p, "position_ff_velocity_gain", m.position_ff_velocity_gain);
      m.position_ff_acceleration_gain =
        get_double(p, "position_ff_acceleration_gain", m.position_ff_acceleration_gain);
      m.profile_velocity_rpm = get_double(p, "profile_velocity_rpm", m.profile_velocity_rpm);
      m.profile_acceleration_rpm_s =
        get_double(p, "profile_acceleration_rpm_s", m.profile_acceleration_rpm_s);

      a.position = a.sim_position;
      axes_.push_back(a);
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Invalid hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    logger_, "%zu EPOS4 axes, %s, position mode %s, gain set '%s'", axes_.size(),
    mock_ ? "MOCK hardware (no EPOS4 is used)" : "real hardware",
    position_mode_ == PositionMode::PPM ? "PPM" : "CSP", gain_set_.c_str());
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Epos4SystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & a : axes_) {
    out.emplace_back(a.name, hardware_interface::HW_IF_POSITION, &a.position);
    out.emplace_back(a.name, hardware_interface::HW_IF_VELOCITY, &a.velocity);
    out.emplace_back(a.name, hardware_interface::HW_IF_EFFORT, &a.effort);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> Epos4SystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < axes_.size(); ++i) {
    auto & a = axes_[i];
    for (const auto & ci : info_.joints[i].command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_POSITION) {
        out.emplace_back(a.name, hardware_interface::HW_IF_POSITION, &a.position_command);
      } else if (ci.name == hardware_interface::HW_IF_EFFORT) {
        out.emplace_back(a.name, hardware_interface::HW_IF_EFFORT, &a.effort_command);
      }
    }
  }
  return out;
}

// ----------------------------------------------------------------------------------------------
// Lifecycle

CallbackReturn Epos4SystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  consecutive_errors_ = 0;
  if (mock_) {
    return CallbackReturn::SUCCESS;
  }
  std::string error;
  if (!lib_.loaded() && !lib_.load(library_path_, error)) {
    RCLCPP_FATAL(logger_, "%s", error.c_str());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Loaded %s", lib_.loaded_path().c_str());
  if (!open_devices()) {
    close_devices();
    return CallbackReturn::ERROR;
  }
  for (auto & a : axes_) {
    uint32_t err = 0;
    int in_fault = 0;
    if (lib_.GetFaultState(a.handle, a.node_id, &in_fault, &err) && in_fault) {
      RCLCPP_WARN(logger_, "%s: drive in fault state, clearing it", a.name.c_str());
      if (!check(lib_.ClearFault(a.handle, a.node_id, &err), a, "VCS_ClearFault", err)) {
        close_devices();
        return CallbackReturn::ERROR;
      }
    }
    if (configure_motor_ && !configure_drive(a)) {
      close_devices();
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Epos4SystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!mock_) {
    close_devices();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Epos4SystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  consecutive_errors_ = 0;
  for (auto & a : axes_) {
    a.sim_velocity = 0.0;
    a.sim_current_ma = 0.0;
    if (!read_axis(a)) {
      disable_all();
      return CallbackReturn::ERROR;
    }
    // Hold the current position until a controller writes a command.
    a.position_command = a.position;
    a.effort_command = 0.0;
    a.last_position_setpoint = a.position;
    a.have_sent = false;
    if (!mock_ && !enable_drive(a)) {
      disable_all();
      return CallbackReturn::ERROR;
    }
    if (!activate_mode(a, CommandMode::POSITION)) {
      disable_all();
      return CallbackReturn::ERROR;
    }
    a.mode = CommandMode::NONE;  // no controller has claimed the joint yet
    RCLCPP_INFO(
      logger_, "%s: enabled at %.4f rad (%s node %u)", a.name.c_str(), a.position,
      a.port_name.c_str(), a.node_id);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Epos4SystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  disable_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Epos4SystemHardware::on_shutdown(const rclcpp_lifecycle::State &)
{
  disable_all();
  if (!mock_) {
    close_devices();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Epos4SystemHardware::on_error(const rclcpp_lifecycle::State &)
{
  RCLCPP_ERROR(logger_, "Hardware error: disabling all EPOS4 power stages");
  disable_all();
  return CallbackReturn::SUCCESS;
}

// ----------------------------------------------------------------------------------------------
// Command mode switching: a joint is driven either by position or by effort.

hardware_interface::return_type Epos4SystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces, const std::vector<std::string> &)
{
  for (const auto & a : axes_) {
    int claims = 0;
    for (const auto & s : start_interfaces) {
      if (s == a.name + "/" + hardware_interface::HW_IF_POSITION ||
        s == a.name + "/" + hardware_interface::HW_IF_EFFORT)
      {
        ++claims;
      }
    }
    if (claims > 1) {
      RCLCPP_ERROR(
        logger_, "%s: position and effort cannot be commanded at the same time", a.name.c_str());
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Epos4SystemHardware::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (auto & a : axes_) {
    const std::string pos_if = a.name + "/" + hardware_interface::HW_IF_POSITION;
    const std::string eff_if = a.name + "/" + hardware_interface::HW_IF_EFFORT;
    CommandMode next = a.mode;
    for (const auto & s : stop_interfaces) {
      if (s == pos_if || s == eff_if) {
        next = CommandMode::NONE;
      }
    }
    for (const auto & s : start_interfaces) {
      if (s == pos_if) {
        next = CommandMode::POSITION;
      } else if (s == eff_if) {
        next = CommandMode::EFFORT;
      }
    }
    if (next == a.mode) {
      continue;
    }
    // Start from a safe command: hold the measured position, zero torque.
    a.position_command = a.position;
    a.last_position_setpoint = a.position;
    a.effort_command = 0.0;
    a.have_sent = false;
    // NONE -> hold position on the drive
    if (!activate_mode(a, next == CommandMode::EFFORT ? CommandMode::EFFORT : CommandMode::POSITION)) {
      return hardware_interface::return_type::ERROR;
    }
    a.mode = next;
    RCLCPP_INFO(
      logger_, "%s: command mode %s", a.name.c_str(),
      next == CommandMode::POSITION ? "position" : next == CommandMode::EFFORT ? "effort" : "hold");
  }
  return hardware_interface::return_type::OK;
}

// ----------------------------------------------------------------------------------------------
// Cyclic read / write

hardware_interface::return_type Epos4SystemHardware::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  const double dt = std::clamp(period.seconds(), 0.0, 0.1);
  bool ok = true;
  for (auto & a : axes_) {
    if (mock_) {
      simulate_axis(a, dt);
    }
    ok = read_axis(a) && ok;
  }
  if (!ok) {
    if (++consecutive_errors_ >= kMaxConsecutiveErrors) {
      RCLCPP_ERROR(logger_, "%d consecutive EPOS4 read errors", consecutive_errors_);
      return hardware_interface::return_type::ERROR;
    }
  } else {
    consecutive_errors_ = 0;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Epos4SystemHardware::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  const double dt = std::clamp(period.seconds(), 0.0, 0.1);
  bool ok = true;
  for (auto & a : axes_) {
    ok = write_axis(a, dt) && ok;
  }
  if (!ok && ++consecutive_errors_ >= kMaxConsecutiveErrors) {
    RCLCPP_ERROR(logger_, "%d consecutive EPOS4 write errors", consecutive_errors_);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

bool Epos4SystemHardware::read_axis(JointAxis & a)
{
  if (mock_) {
    a.position = a.sim_position;
    a.velocity = a.sim_velocity;
    a.effort = a.scaling.current_ma_to_joint_nm(static_cast<int32_t>(a.sim_current_ma));
    return true;
  }
  uint32_t err = 0;
  int32_t counts = 0, rpm = 0, ma = 0;
  if (!check(lib_.GetPositionIs(a.handle, a.node_id, &counts, &err), a, "VCS_GetPositionIs", err)) {
    return false;
  }
  if (!check(lib_.GetVelocityIs(a.handle, a.node_id, &rpm, &err), a, "VCS_GetVelocityIs", err)) {
    return false;
  }
  a.position = a.scaling.counts_to_joint_rad(counts);
  a.velocity = a.scaling.motor_rpm_to_joint_rad_s(rpm);
  if (read_current_) {
    if (!check(lib_.GetCurrentIsEx(a.handle, a.node_id, &ma, &err), a, "VCS_GetCurrentIsEx", err)) {
      return false;
    }
    a.effort = a.scaling.current_ma_to_joint_nm(ma);
  }
  return true;
}

bool Epos4SystemHardware::write_axis(JointAxis & a, double dt)
{
  uint32_t err = 0;
  if (a.mode == CommandMode::EFFORT) {
    double tau = a.effort_command;
    if (!std::isfinite(tau)) {
      tau = 0.0;
    }
    tau = std::clamp(tau, -a.max_effort, a.max_effort);
    // Stop pushing outside the software position limits.
    if ((a.position >= a.max_position && tau > 0.0) || (a.position <= a.min_position && tau < 0.0)) {
      tau = 0.0;
    }
    const int32_t ma = a.scaling.joint_nm_to_current_ma(tau, a.motor.max_output_current_ma);
    if (mock_) {
      a.sim_current_ma = ma;
      return true;
    }
    return check(lib_.SetCurrentMustEx(a.handle, a.node_id, ma, &err), a, "VCS_SetCurrentMustEx", err);
  }

  // POSITION or NONE (hold the last setpoint)
  double target = a.mode == CommandMode::POSITION ? a.position_command : a.last_position_setpoint;
  if (!std::isfinite(target)) {
    target = a.last_position_setpoint;
  }
  target = std::clamp(target, a.min_position, a.max_position);
  target = step_towards(a.last_position_setpoint, target, a.max_velocity * dt);
  a.last_position_setpoint = target;

  const int32_t counts = a.scaling.joint_rad_to_counts(target);
  if (a.have_sent && counts == a.last_sent_counts) {
    return true;  // nothing new to send, saves a USB transfer
  }
  if (mock_) {
    a.last_sent_counts = counts;
    a.have_sent = true;
    return true;
  }
  bool ok;
  if (position_mode_ == PositionMode::PPM) {
    ok = check(
      lib_.MoveToPosition(a.handle, a.node_id, counts, 1, 1, &err), a, "VCS_MoveToPosition", err);
  } else {
    ok = check(
      lib_.SetPositionMust(a.handle, a.node_id, counts, &err), a, "VCS_SetPositionMust", err);
  }
  if (ok) {
    a.last_sent_counts = counts;
    a.have_sent = true;
  }
  return ok;
}

// Simple model of an EC 90 flat axis for mock mode. Position modes track the setpoint like the
// EPOS4 position loop would (PPM limited by the profile velocity); effort mode integrates the
// motor torque on rotor + link inertia with viscous friction.
void Epos4SystemHardware::simulate_axis(JointAxis & a, double dt)
{
  if (dt <= 0.0) {
    return;
  }
  const double prev = a.sim_position;
  if (a.mode == CommandMode::EFFORT) {
    const double gr = a.scaling.gear_ratio;
    // identified motor-side J and B reflected through the gear, + thigh/shank
    const double inertia = a.motor.inertia * gr * gr + 0.02;          // kg m^2
    const double damping = a.motor.viscous_friction * gr * gr + 0.05;  // N m s/rad
    const double tau = a.scaling.current_ma_to_joint_nm(static_cast<int32_t>(a.sim_current_ma));
    a.sim_velocity += (tau - damping * a.sim_velocity) / inertia * dt;
    a.sim_position += a.sim_velocity * dt;
    if (a.sim_position > 2.5 || a.sim_position < -2.5) {  // URDF hard stops
      a.sim_position = std::clamp(a.sim_position, -2.5, 2.5);
      a.sim_velocity = 0.0;
    }
    return;
  }
  const double target = a.last_position_setpoint;
  double next = prev + (target - prev) * std::min(1.0, dt / 0.02);  // 20 ms tracking lag
  if (position_mode_ == PositionMode::PPM) {
    const double vmax = a.motor.profile_velocity_rpm * 2.0 * M_PI / 60.0 / a.scaling.gear_ratio;
    next = step_towards(prev, next, vmax * dt);
  }
  a.sim_position = next;
  a.sim_velocity = (next - prev) / dt;
  // Velocity feed-forward current, only so that the effort state is plausible
  a.sim_current_ma = a.scaling.direction * a.motor.position_ff_velocity_gain * a.sim_velocity *
    a.scaling.gear_ratio * 1e3;
}

// ----------------------------------------------------------------------------------------------
// EPOS4 helpers

bool Epos4SystemHardware::check(bool ok, const JointAxis & a, const char * what, uint32_t code)
{
  if (!ok) {
    RCLCPP_ERROR(
      logger_, "%s (%s node %u): %s failed: %s", a.name.c_str(), a.port_name.c_str(), a.node_id,
      what, lib_.error_info(code).c_str());
  }
  return ok;
}

bool Epos4SystemHardware::open_devices()
{
  for (auto & a : axes_) {
    auto it = handles_.find(a.port_name);
    if (it == handles_.end()) {
      uint32_t err = 0;
      std::string dev = device_name_, stack = protocol_stack_name_, iface = interface_name_,
        port = a.port_name;
      EposLibrary::Handle h = lib_.OpenDevice(dev.data(), stack.data(), iface.data(), port.data(), &err);
      if (!h) {
        RCLCPP_FATAL(
          logger_, "VCS_OpenDevice(%s, %s, %s, %s) failed: %s. Is the EPOS4 powered and connected, "
          "and are the udev rules (99-epos4.rules) installed?", dev.c_str(), stack.c_str(),
          iface.c_str(), port.c_str(), lib_.error_info(err).c_str());
        return false;
      }
      if (!lib_.SetProtocolStackSettings(h, baudrate_, timeout_ms_, &err)) {
        RCLCPP_FATAL(
          logger_, "VCS_SetProtocolStackSettings on %s failed: %s", port.c_str(),
          lib_.error_info(err).c_str());
        lib_.CloseDevice(h, &err);
        return false;
      }
      it = handles_.emplace(a.port_name, h).first;
      RCLCPP_INFO(logger_, "Opened %s on %s %s", device_name_.c_str(), interface_name_.c_str(), port.c_str());
    }
    a.handle = it->second;
  }
  return true;
}

void Epos4SystemHardware::close_devices()
{
  if (!lib_.loaded()) {
    return;
  }
  for (auto & [port, h] : handles_) {
    uint32_t err = 0;
    if (!lib_.CloseDevice(h, &err)) {
      RCLCPP_WARN(logger_, "VCS_CloseDevice(%s) failed: %s", port.c_str(), lib_.error_info(err).c_str());
    }
  }
  handles_.clear();
  for (auto & a : axes_) {
    a.handle = nullptr;
  }
}

bool Epos4SystemHardware::set_object_u32(
  JointAxis & a, uint16_t index, uint8_t sub, uint32_t value, const char * what)
{
  uint32_t err = 0, written = 0;
  return check(lib_.SetObject(a.handle, a.node_id, index, sub, &value, 4, &written, &err), a, what, err);
}

// Same motor data and gains the ROS 1 driver (epos_driver/motor_driver.py) wrote.
bool Epos4SystemHardware::configure_drive(JointAxis & a)
{
  const auto & m = a.motor;
  uint32_t err = 0;
  bool ok = true;
  ok = ok && check(lib_.SetDisableState(a.handle, a.node_id, &err), a, "VCS_SetDisableState", err);
  ok = ok && check(
    lib_.SetMotorType(a.handle, a.node_id, MT_EC_SINUS_COMMUTATED_MOTOR, &err), a,
    "VCS_SetMotorType", err);
  ok = ok && check(
    lib_.SetEcMotorParameterEx(
      a.handle, a.node_id, static_cast<uint32_t>(std::lround(m.nominal_current_ma)),
      static_cast<uint32_t>(std::lround(m.max_output_current_ma)),
      static_cast<uint16_t>(std::lround(m.thermal_time_constant_winding * 10.0)),  // 0.1 s units
      static_cast<uint8_t>(m.pole_pairs), &err), a, "VCS_SetEcMotorParameterEx", err);
  // 0x3001.05 torque constant [uNm/A], 0x3002.01 resistance [mOhm], 0x3002.02 inductance [uH]
  ok = ok && set_object_u32(a, 0x3001, 0x05,
      static_cast<uint32_t>(std::lround(a.scaling.torque_constant * 1e6)), "torque constant");
  ok = ok && set_object_u32(a, 0x3002, 0x01,
      static_cast<uint32_t>(std::lround(m.terminal_resistance * 1e3)), "terminal resistance");
  ok = ok && set_object_u32(a, 0x3002, 0x02,
      static_cast<uint32_t>(std::lround(m.terminal_inductance * 1e6)), "terminal inductance");
  // 0x30A0 current controller: P [uV/A], I [mV/(A s)]
  ok = ok && set_object_u32(a, 0x30A0, 0x01,
      static_cast<uint32_t>(std::lround(m.current_p_gain * 1e6)), "current P gain");
  ok = ok && set_object_u32(a, 0x30A0, 0x02,
      static_cast<uint32_t>(std::lround(m.current_i_gain * 1e3)), "current I gain");
  // 0x30A1 position controller: P [uA/rad], I [uA/(rad s)], D [uA s/rad], FF vel, FF acc
  ok = ok && set_object_u32(a, 0x30A1, 0x01,
      static_cast<uint32_t>(std::lround(m.position_p_gain * 1e6)), "position P gain");
  ok = ok && set_object_u32(a, 0x30A1, 0x02,
      static_cast<uint32_t>(std::lround(m.position_i_gain * 1e6)), "position I gain");
  ok = ok && set_object_u32(a, 0x30A1, 0x03,
      static_cast<uint32_t>(std::lround(m.position_d_gain * 1e6)), "position D gain");
  ok = ok && set_object_u32(a, 0x30A1, 0x04,
      static_cast<uint32_t>(std::lround(m.position_ff_velocity_gain * 1e6)), "position FF velocity gain");
  ok = ok && set_object_u32(a, 0x30A1, 0x05,
      static_cast<uint32_t>(std::lround(m.position_ff_acceleration_gain * 1e6)),
      "position FF acceleration gain");
  if (ok) {
    RCLCPP_INFO(
      logger_, "%s: wrote EC 90 flat motor data (Inom %.0f mA, Imax %.0f mA, %d pole pairs, "
      "kt %.4f Nm/A) and FPID gains '%s' (P %.4g A/rad, I %.4g, D %.4g, FFv %.4g, FFa %.4g)",
      a.name.c_str(), m.nominal_current_ma, m.max_output_current_ma, m.pole_pairs,
      a.scaling.torque_constant, gain_set_.c_str(), m.position_p_gain, m.position_i_gain,
      m.position_d_gain, m.position_ff_velocity_gain, m.position_ff_acceleration_gain);
  }
  return ok;
}

bool Epos4SystemHardware::enable_drive(JointAxis & a)
{
  uint32_t err = 0;
  int in_fault = 0;
  if (lib_.GetFaultState(a.handle, a.node_id, &in_fault, &err) && in_fault) {
    if (!check(lib_.ClearFault(a.handle, a.node_id, &err), a, "VCS_ClearFault", err)) {
      return false;
    }
  }
  return check(lib_.SetEnableState(a.handle, a.node_id, &err), a, "VCS_SetEnableState", err);
}

bool Epos4SystemHardware::activate_mode(JointAxis & a, CommandMode mode)
{
  if (mock_) {
    a.sim_current_ma = 0.0;
    return true;
  }
  uint32_t err = 0;
  if (mode == CommandMode::EFFORT) {
    if (!check(lib_.ActivateCurrentMode(a.handle, a.node_id, &err), a, "VCS_ActivateCurrentMode", err)) {
      return false;
    }
    return check(lib_.SetCurrentMustEx(a.handle, a.node_id, 0, &err), a, "VCS_SetCurrentMustEx", err);
  }
  const int32_t hold = a.scaling.joint_rad_to_counts(a.position);
  if (position_mode_ == PositionMode::PPM) {
    if (!check(
        lib_.ActivateProfilePositionMode(a.handle, a.node_id, &err), a,
        "VCS_ActivateProfilePositionMode", err))
    {
      return false;
    }
    const auto v = static_cast<uint32_t>(std::lround(a.motor.profile_velocity_rpm));
    const auto acc = static_cast<uint32_t>(std::lround(a.motor.profile_acceleration_rpm_s));
    if (!check(
        lib_.SetPositionProfile(a.handle, a.node_id, v, acc, acc, &err), a,
        "VCS_SetPositionProfile", err))
    {
      return false;
    }
    if (!check(lib_.MoveToPosition(a.handle, a.node_id, hold, 1, 1, &err), a, "VCS_MoveToPosition", err)) {
      return false;
    }
  } else {
    if (!check(lib_.ActivatePositionMode(a.handle, a.node_id, &err), a, "VCS_ActivatePositionMode", err)) {
      return false;
    }
    if (!check(lib_.SetPositionMust(a.handle, a.node_id, hold, &err), a, "VCS_SetPositionMust", err)) {
      return false;
    }
  }
  a.last_sent_counts = hold;
  a.have_sent = true;
  return true;
}

void Epos4SystemHardware::disable_all()
{
  for (auto & a : axes_) {
    a.mode = CommandMode::NONE;
    a.sim_current_ma = 0.0;
    a.sim_velocity = 0.0;
    if (mock_ || !a.handle) {
      continue;
    }
    uint32_t err = 0;
    if (!lib_.SetDisableState(a.handle, a.node_id, &err)) {
      RCLCPP_ERROR(
        logger_, "%s: VCS_SetDisableState failed: %s", a.name.c_str(), lib_.error_info(err).c_str());
    }
  }
}

}  // namespace lle_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(lle_hardware::Epos4SystemHardware, hardware_interface::SystemInterface)
