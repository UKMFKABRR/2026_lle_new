"""EPOS4 driver for one LLE joint, through the maxon EPOS Command Library (ctypes).

ROS 2 port of Karrar's ROS 1 ``epos_driver/motor_driver.py``. Same calls and units, with
these fixes:

* ``argtypes``/``restype`` are declared, so the 64-bit device handle returned by
  ``VCS_OpenDevice`` is no longer truncated to a 32-bit ``int`` (ctypes' default).
* The library path, encoder resolution, gear ratio and motor data are parameters instead of
  constants, and the library is loaded when the driver is created, not at import time.
* Every failed call is logged (throttled), not only the first one, and calls report success.
* ``mock=True`` loads the simulated library ``libEposCmdSim.so`` from ``lle_hardware``.
"""

import math
import os
import time
from ctypes import (CDLL, RTLD_GLOBAL, POINTER, byref, c_char_p, c_int, c_int8, c_int32,
                    c_long, c_uint8, c_uint16, c_uint32, c_void_p, create_string_buffer)

DEFAULT_LIBRARY_PATHS = (
    '/opt/EposCmdLib_6.8.1.0/lib/x86_64/libEposCmd.so.6.8.1.0',
    '/usr/lib/libEposCmd.so',
    'libEposCmd.so',
    '/opt/EposCmdLib_6.8.1.0/lib/v8/libEposCmd.so.6.8.1.0',
    '/opt/EposCmdLib_6.8.1.0/lib/v7/libEposCmd.so.6.8.1.0',
)

MT_EC_SINUS_COMMUTATED_MOTOR = 10

_H = c_void_p
_N = c_uint16
_E = POINTER(c_uint32)

# name -> (restype, argtypes), from Definitions.h of EPOS Command Library 6.8.1.0
_PROTOTYPES = {
    'VCS_OpenDevice': (c_void_p, [c_char_p, c_char_p, c_char_p, c_char_p, _E]),
    'VCS_SetProtocolStackSettings': (c_int, [_H, c_uint32, c_uint32, _E]),
    'VCS_CloseDevice': (c_int, [_H, _E]),
    'VCS_GetErrorInfo': (c_int, [c_uint32, c_char_p, c_uint16]),
    'VCS_SetObject': (c_int, [_H, _N, c_uint16, c_uint8, c_void_p, c_uint32, _E, _E]),
    'VCS_GetObject': (c_int, [_H, _N, c_uint16, c_uint8, c_void_p, c_uint32, _E, _E]),
    'VCS_SetMotorType': (c_int, [_H, _N, c_uint16, _E]),
    'VCS_SetEcMotorParameterEx': (c_int, [_H, _N, c_uint32, c_uint32, c_uint16, c_uint8, _E]),
    'VCS_SetOperationMode': (c_int, [_H, _N, c_int8, _E]),
    'VCS_SetEnableState': (c_int, [_H, _N, _E]),
    'VCS_SetDisableState': (c_int, [_H, _N, _E]),
    'VCS_ClearFault': (c_int, [_H, _N, _E]),
    'VCS_GetPositionIs': (c_int, [_H, _N, POINTER(c_int32), _E]),
    'VCS_GetVelocityIs': (c_int, [_H, _N, POINTER(c_int32), _E]),
    'VCS_GetCurrentIsEx': (c_int, [_H, _N, POINTER(c_int32), _E]),
    'VCS_ActivateProfilePositionMode': (c_int, [_H, _N, _E]),
    'VCS_SetPositionProfile': (c_int, [_H, _N, c_uint32, c_uint32, c_uint32, _E]),
    'VCS_MoveToPosition': (c_int, [_H, _N, c_long, c_int, c_int, _E]),
    'VCS_HaltPositionMovement': (c_int, [_H, _N, _E]),
}


def sim_library_path():
    """Path of libEposCmdSim.so installed by lle_hardware."""
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix('lle_hardware'), 'lib', 'libEposCmdSim.so')


def load_library(path=''):
    """Load the EPOS Command Library: ``path`` first, then the usual install locations."""
    errors = []
    for candidate in ([path] if path else []) + [p for p in DEFAULT_LIBRARY_PATHS if p != path]:
        try:
            lib = CDLL(candidate, mode=RTLD_GLOBAL)
        except OSError as exc:
            errors.append(f'  {candidate}: {exc}')
            continue
        for name, (restype, argtypes) in _PROTOTYPES.items():
            fn = getattr(lib, name)
            fn.restype = restype
            fn.argtypes = argtypes
        return lib, candidate
    raise OSError('Could not load the EPOS Command Library. Tried:\n' + '\n'.join(errors) +
                  '\nInstall it with the maxon EPOS_Linux_Library install.sh, set the '
                  "'library_path' parameter, or run with 'mock:=true'.")


class MotorDriver:
    """One EPOS4 axis (EC 90 flat motor), in Profile Position Mode like the ROS 1 driver."""

    def __init__(self, port_name, baud_rate, time_out, node_id, logger=None, *,
                 library_path='', mock=False, device_name='EPOS4',
                 protocol_stack_name='MAXON SERIAL V2', interface_name='USB',
                 encoder_counts_per_rev=2048, gear_ratio=1.0, motor=None, configure_motor=True):
        self.port_name = port_name
        self.baud_rate = int(baud_rate)
        self.time_out = int(time_out)
        self.node_id = int(node_id)
        self.device_name = device_name
        self.protocol_stack_name = protocol_stack_name
        self.interface_name = interface_name
        self.logger = logger
        # rad (joint) <-> increments (motor encoder): ROS 1 used 512 * 4 and no gearbox
        self.counts_per_rad = encoder_counts_per_rev * gear_ratio / (2 * math.pi)
        # rad/s (joint) <-> rpm (motor)
        self.rpm_per_rad_s = 60.0 * gear_ratio / (2 * math.pi)
        self.motor = dict(DEFAULT_MOTOR)
        self.motor.update(fpid_gains('baseline', 'knee', DEFAULT_MOTOR['torque_constant']))
        self.motor.update(motor or {})

        self.epos, self.library_path = load_library(sim_library_path() if mock else library_path)
        self.pKeyHandle = c_void_p()
        self.pErrorCode = c_uint32()
        self._last_error_log = {}
        self.open_device(configure_motor)

    # ------------------------------------------------------------------ logging helpers
    def _info(self, msg):
        if self.logger:
            self.logger.info(msg)
        else:
            print(msg)

    def log_error(self, function_name):
        """Log a failed call with the EPOS error text (at most once per second per call)."""
        now = time.monotonic()
        if now - self._last_error_log.get(function_name, 0.0) < 1.0:
            return
        self._last_error_log[function_name] = now
        error_info = create_string_buffer(256)
        self.epos.VCS_GetErrorInfo(self.pErrorCode.value, error_info, 256)
        msg = f'{function_name} failed: 0x{self.pErrorCode.value:08X} {error_info.value.decode()}'
        if self.logger:
            self.logger.error(msg)
        else:
            print(msg)

    def _call(self, name, *args):
        ok = getattr(self.epos, name)(*args, byref(self.pErrorCode))
        if not ok:
            self.log_error(name)
        return bool(ok)

    def _set_u32(self, index, sub, value, what):
        written = c_uint32()
        data = c_uint32(int(round(value)))
        ok = self.epos.VCS_SetObject(self.pKeyHandle, self.node_id, index, sub, byref(data), 4,
                                     byref(written), byref(self.pErrorCode))
        if not ok:
            self.log_error(what)
        return bool(ok)

    def _get_i32(self, index, sub, what):
        data = c_int32()
        read = c_uint32()
        ok = self.epos.VCS_GetObject(self.pKeyHandle, self.node_id, index, sub, byref(data), 4,
                                     byref(read), byref(self.pErrorCode))
        if not ok:
            self.log_error(what)
        return data.value

    # ------------------------------------------------------------------ setup
    def open_device(self, configure_motor=True):
        handle = self.epos.VCS_OpenDevice(self.device_name.encode(),
                                          self.protocol_stack_name.encode(),
                                          self.interface_name.encode(), self.port_name.encode(),
                                          byref(self.pErrorCode))
        if not handle:
            self.log_error('VCS_OpenDevice')
            raise RuntimeError(f'Could not open {self.device_name} on {self.interface_name} '
                               f'{self.port_name}. Is it powered, connected and are the udev rules '
                               'installed?')
        self.pKeyHandle = c_void_p(handle)
        self._call('VCS_SetProtocolStackSettings', self.pKeyHandle, self.baud_rate, self.time_out)
        self._call('VCS_ClearFault', self.pKeyHandle, self.node_id)
        if configure_motor:
            self.motor_data()
        self._call('VCS_SetEnableState', self.pKeyHandle, self.node_id)
        self._call('VCS_ActivateProfilePositionMode', self.pKeyHandle, self.node_id)
        m = self.motor
        self._call('VCS_SetPositionProfile', self.pKeyHandle, self.node_id,
                   int(m['profile_velocity_rpm']), int(m['profile_acceleration_rpm_s']),
                   int(m['profile_acceleration_rpm_s']))
        if configure_motor:
            self.set_pi_gains(m['current_p_gain'], m['current_i_gain'])
            self.set_fpid_gains(m['position_p_gain'], m['position_i_gain'], m['position_d_gain'],
                                m['position_ff_velocity_gain'], m['position_ff_acceleration_gain'])
        self._info(f'Communication initialized: {self.device_name} {self.interface_name} '
                   f'{self.port_name} node {self.node_id} ({self.library_path})')

    def motor_data(self):
        """Write the EC 90 flat motor data (same objects as the ROS 1 driver)."""
        m = self.motor
        self._call('VCS_SetDisableState', self.pKeyHandle, self.node_id)
        self._call('VCS_SetMotorType', self.pKeyHandle, self.node_id, MT_EC_SINUS_COMMUTATED_MOTOR)
        self._call('VCS_SetEcMotorParameterEx', self.pKeyHandle, self.node_id,
                   int(m['nominal_current_ma']), int(m['max_output_current_ma']),
                   int(round(m['thermal_time_constant_winding'] * 10)), int(m['pole_pairs']))
        self._set_u32(0x3001, 0x05, m['torque_constant'] * 1e6, 'Torque constant')       # uNm/A
        self._set_u32(0x3002, 0x01, m['terminal_resistance'] * 1e3, 'Electrical resistance')  # mOhm
        self._set_u32(0x3002, 0x02, m['terminal_inductance'] * 1e6, 'Electrical inductance')  # uH

    def close_device(self):
        if not self.pKeyHandle:
            return
        self._call('VCS_SetDisableState', self.pKeyHandle, self.node_id)
        self._call('VCS_CloseDevice', self.pKeyHandle)
        self.pKeyHandle = c_void_p()
        self._info('Device closed successfully.')

    def clear_faults(self):
        ok = self._call('VCS_ClearFault', self.pKeyHandle, self.node_id)
        return self._call('VCS_SetEnableState', self.pKeyHandle, self.node_id) and ok

    # ------------------------------------------------------------------ commands
    def rad_to_inc(self, rad):
        return int(round(rad * self.counts_per_rad))

    def inc_to_rad(self, inc):
        return inc / self.counts_per_rad

    def rad_s_to_rpm(self, rad_s):
        return int(round(abs(rad_s) * self.rpm_per_rad_s))

    def set_desired_trajectory(self, position, velocity, acceleration, deceleration):
        """Move to ``position`` (rad) with a trapezoidal profile (rad/s, rad/s^2)."""
        ok = self._call('VCS_SetPositionProfile', self.pKeyHandle, self.node_id,
                        self.rad_s_to_rpm(velocity), self.rad_s_to_rpm(acceleration),
                        self.rad_s_to_rpm(deceleration))
        return self._call('VCS_MoveToPosition', self.pKeyHandle, self.node_id,
                          self.rad_to_inc(position), 1, 0) and ok

    def set_desired_position(self, position):
        """Move to ``position`` (rad) immediately with the current profile."""
        return self._call('VCS_MoveToPosition', self.pKeyHandle, self.node_id,
                          self.rad_to_inc(position), 1, 1)

    def halt_movement(self, deceleration):
        """Stop the motor during trajectory tracking (deceleration in rad/s^2)."""
        ok = self._set_u32(0x6084, 0x00, self.rad_s_to_rpm(deceleration), 'Profile deceleration')
        return self._call('VCS_HaltPositionMovement', self.pKeyHandle, self.node_id) and ok

    # ------------------------------------------------------------------ feedback
    def get_target_position(self):
        return self.inc_to_rad(self._get_i32(0x607A, 0x00, 'Position target value'))

    def get_desired_position(self):
        return self.inc_to_rad(self._get_i32(0x6062, 0x00, 'Position demand value'))

    def get_actual_position(self):
        v = c_int32()
        self._call('VCS_GetPositionIs', self.pKeyHandle, self.node_id, byref(v))
        return self.inc_to_rad(v.value)

    def get_desired_current(self):
        return self._get_i32(0x30D0, 0x00, 'Current demand value') / 1000.0  # mA -> A

    def get_actual_current(self):
        v = c_int32()
        self._call('VCS_GetCurrentIsEx', self.pKeyHandle, self.node_id, byref(v))
        return v.value / 1000.0  # mA -> A

    def get_desired_velocity(self):
        return self._get_i32(0x606B, 0x00, 'Velocity demand value') / self.rpm_per_rad_s

    def get_actual_velocity(self):
        v = c_int32()
        self._call('VCS_GetVelocityIs', self.pKeyHandle, self.node_id, byref(v))
        return v.value / self.rpm_per_rad_s

    # ------------------------------------------------------------------ tuning
    def set_pi_gains(self, current_p, current_i):
        """Current controller: P [V/A], I [V/(A s)]."""
        ok = self._set_u32(0x30A0, 0x01, current_p * 1e6, 'Current controller P gain')
        ok = self._set_u32(0x30A0, 0x02, current_i * 1e3, 'Current controller I gain') and ok
        self._info('PI gains have been set.')
        return ok

    def set_fpid_gains(self, position_p, position_i, position_d, ff_omega, ff_alpha):
        """Position controller: P [A/rad], I [A/(rad s)], D [A s/rad], FF [A s/rad], [A s^2/rad]."""
        ok = True
        for sub, value, what in ((0x01, position_p, 'Position controller P gain'),
                                 (0x02, position_i, 'Position controller I gain'),
                                 (0x03, position_d, 'Position controller D gain'),
                                 (0x04, ff_omega, 'Position controller FF velocity gain'),
                                 (0x05, ff_alpha, 'Position controller FF acceleration gain')):
            ok = self._set_u32(0x30A1, sub, value * 1e6, what) and ok
        self._info('FPID gains have been set.')
        return ok


# maxon EC 90 flat 24 V 220 W and the ROS 1 tuning (see lle_description/config/lle_hardware.yaml)
DEFAULT_MOTOR = {
    'nominal_current_ma': 5000,
    'max_output_current_ma': 15000,
    'thermal_time_constant_winding': 27.7,
    'pole_pairs': 11,
    'torque_constant': 0.0712,
    'terminal_resistance': 0.216,
    'terminal_inductance': 0.000232,
    'current_p_gain': 427.700e-3,
    'current_i_gain': 824.005,
    'profile_velocity_rpm': 1000,
    'profile_acceleration_rpm_s': 10000,
}

# EPOS4 position-loop (FPID) gains per joint type, motor side. Same table as gain_sets in
# lle_description/config/lle_hardware.yaml: J [kg m^2], B [N m s/rad], P [A/rad],
# I [A/(rad s)], D [A s/rad]. identified_*: K. H. Al-Waeli, "Optimization of ANN-FPID hybrid
# controller for enhanced performance of lower limb exoskeleton" (neural-based Taguchi-Monte
# Carlo identification of J and B, ANN re-tuned gains). baseline: the ROS 1 driver values.
GAIN_SETS = {
    'identified_unloaded': {
        'hip': dict(inertia=3.6102e-4, viscous_friction=3.6097e-3, p=140.69, i=8.5495, d=3.4056),
        'knee': dict(inertia=3.9690e-4, viscous_friction=3.7675e-3, p=127.64, i=10.23, d=0.66763),
    },
    'identified_loaded': {
        'hip': dict(inertia=2.0741e-4, viscous_friction=4.4406e-3, p=114.54, i=5.5405, d=1.0234),
        'knee': dict(inertia=2.4986e-4, viscous_friction=4.0575e-3, p=124.52, i=9.9012, d=1.4048),
    },
    'baseline': {
        'hip': dict(inertia=2.875e-4, viscous_friction=1.41131e-4, p=8.946315, i=20.472968,
                    d=0.325781),
        'knee': dict(inertia=2.875e-4, viscous_friction=1.41131e-4, p=8.946315, i=20.472968,
                     d=0.325781),
    },
}


def fpid_gains(gain_set='identified_unloaded', joint_type='knee', torque_constant=0.0712):
    """EPOS4 position-loop gains; feed-forward as in model_motor.m (B/kt and J/kt)."""
    try:
        g = GAIN_SETS[gain_set][joint_type]
    except KeyError:
        raise ValueError(f"unknown gain set '{gain_set}' / joint type '{joint_type}'; "
                         f'gain sets: {list(GAIN_SETS)}, joint types: hip, knee') from None
    return {
        'position_p_gain': g['p'],
        'position_i_gain': g['i'],
        'position_d_gain': g['d'],
        'position_ff_velocity_gain': g['viscous_friction'] / torque_constant,
        'position_ff_acceleration_gain': g['inertia'] / torque_constant,
    }
