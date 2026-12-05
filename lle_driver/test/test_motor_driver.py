"""MotorDriver against the simulated EPOS Command Library (libEposCmdSim.so from lle_hardware)."""
import math
import time

import pytest

from lle_driver.motor_driver import MotorDriver, sim_library_path

try:
    SIM = sim_library_path()
except Exception:  # lle_hardware not built/sourced
    SIM = None

pytestmark = pytest.mark.skipif(SIM is None, reason='lle_hardware (libEposCmdSim.so) not found')


def wait_until(cond, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_position_command_and_feedback():
    drv = MotorDriver('USB0', 1000000, 500, 1, mock=True)
    assert drv.library_path.endswith('libEposCmdSim.so')
    assert drv.pKeyHandle.value  # 64-bit handle kept intact
    assert drv.set_desired_position(-0.4)
    assert wait_until(lambda: abs(drv.get_actual_position() + 0.4) < 0.01)
    assert drv.get_target_position() == pytest.approx(-0.4, abs=2 * math.pi / 2048)
    drv.close_device()


def test_trajectory_profile_limits_speed():
    drv = MotorDriver('USB1', 1000000, 500, 2, mock=True)
    # 0.5 rad/s profile -> about 0.25 rad after 0.5 s
    assert drv.set_desired_trajectory(1.0, 0.5, 20.0, 20.0)
    time.sleep(0.5)
    pos = drv.get_actual_position()
    assert 0.1 < pos < 0.4
    assert drv.halt_movement(20.0)
    assert drv.clear_faults()
    drv.close_device()


def test_gear_ratio_scaling():
    drv = MotorDriver('USB2', 1000000, 500, 3, mock=True, gear_ratio=100.0)
    assert drv.rad_to_inc(2 * math.pi) == 204800
    assert drv.rad_s_to_rpm(2 * math.pi) == 6000
    drv.close_device()
