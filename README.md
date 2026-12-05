# 2026_lle_new: UKM lower limb exoskeleton (LLE) on ROS 2 Humble

ROS 2 Humble port of Karrar's ROS 1 (Noetic) LLE workspace, with a ros2_control hardware
interface for the real rig: **4 x maxon EC 90 flat (24 V) motors driven by 4 x maxon EPOS4**
(hip and knee of each leg).

| Package | What it holds | ROS 1 origin |
|---|---|---|
| `lle_msgs` | `MotorEncoder.msg`, `AmountTrigger.srv`, `CountUntil.action` | `lle_msgs` |
| `lle_description` | URDF/xacro (geometry and inertias unchanged), ros2_control xacro, EPOS4/EC 90 flat parameters (`config/lle_hardware.yaml`), meshes, RViz | `lle_description` |
| `lle_hardware` | **new**: ros2_control plugin `lle_hardware/Epos4SystemHardware` (EPOS Command Library), mock mode, simulated EPOS library `libEposCmdSim.so` | (replaces the Simulink controller host) |
| `lle_driver` | per-joint EPOS4 node `motor_ros_wrapper` (same topics/services as ROS 1), joint test publishers, PPM identification sequence, rosbag2 to CSV | `lle_driver` |
| `lle_control` | CPG `walker`, sine `lle_walker`, `walker_demo`, `joint_commander`, `LLE` client class | `lle_control` |
| `lle_bringup` | launch files and controller/driver configuration | `lle_bringup` |

## Install and build

Ubuntu 22.04 with ROS 2 Humble.

```bash
sudo apt install ros-humble-desktop ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-rqt-plot
# Gazebo only: sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control

mkdir -p ~/lle_ws/src && cd ~/lle_ws/src
git clone https://github.com/UKMFKABRR/2026_lle_new.git
cd ~/lle_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

### maxon EPOS Command Library (real hardware only)

The thesis rig ran on a Raspberry Pi 4B (Ubuntu 22.04 arm64 works with Humble). On arm64 the
library is `/opt/EposCmdLib_6.8.1.0/lib/v8/libEposCmd.so.6.8.1.0`; the driver falls back to it
automatically if `library_path` (x86_64 by default) does not exist. A Pi 4B has 4 USB ports,
one per EPOS4.


Install the **EPOS Command Library for Linux** (EPOS_Linux_Library, tested layout 6.8.1.0) from
maxon with its `install.sh`. It installs to `/opt/EposCmdLib_6.8.1.0`, links
`/usr/lib/libEposCmd.so` and installs the udev rule `99-epos4.rules`. The library is loaded at
run time, so the workspace builds without it. Its path is `library_path` in
`lle_description/config/lle_hardware.yaml` (and `lle_bringup/config/lle_driver_params.yaml`).
Add your user to the group in the udev rule (`users`) and re-plug the drives.

## Run

### Whole exoskeleton through ros2_control

```bash
ros2 launch lle_bringup lle.launch.py                          # mock hardware, no rig needed
ros2 launch lle_bringup lle.launch.py hardware:=epos4          # the 4 EPOS4 drives
ros2 launch lle_bringup lle.launch.py walker:=lle_walker       # + sine walker
ros2 launch lle_bringup lle.launch.py walker:=walker rviz:=true
ros2 launch lle_bringup lle.launch.py controller:=trajectory_controller
```

Walk / stop:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Joint commands (rad, order `j_hip_r j_knee_r j_hip_l j_knee_l`):

```bash
ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2, -0.3, 0.0, 0.0]}"
ros2 run lle_control joint_commander --ros-args -p joint:=j_hip_l -p amplitude:=0.3
ros2 control list_controllers
ros2 control switch_controllers --activate trajectory_controller --deactivate position_controller
```

Controllers (`lle_bringup/config/lle_controllers.yaml`): `joint_state_broadcaster`,
`position_controller` (JointGroupPositionController, used by the walkers),
`trajectory_controller` (JointTrajectoryController) and `effort_controller`
(JointGroupEffortController, EPOS4 current mode). One of the last three is active, the others are
loaded inactive.

### Single joints with the EPOS4 driver node (as in ROS 1)

```bash
ros2 launch lle_bringup lle_joints.launch.py              # 4 driver nodes: right_knee, right_hip, left_hip, left_knee
ros2 launch lle_bringup single_joint.launch.py joint_name:=right_knee port_name:=USB0 node_id:=1
ros2 launch lle_bringup publish_position.launch.py joint:=right_knee duration:=20
ros2 launch lle_bringup publish_trajectory.launch.py joint:=right_hip bag_name:=right_hip
ros2 run lle_driver bag_to_csv.py right_hip -o csv_right_hip
```

Add `mock:=true` to `lle_joints.launch.py` / `single_joint.launch.py` to use the simulated EPOS
library. Do not run the driver nodes and `lle.launch.py hardware:=epos4` at the same time: both
open the EPOS4 USB ports.

### Visualisation and simulation

```bash
ros2 launch lle_description display.launch.py      # RViz + joint sliders
ros2 launch lle_bringup lle_gazebo.launch.py       # Gazebo Fortress + gz_ros2_control
```

## Hardware interface (`lle_hardware`)

* One EPOS4 per joint, each opened with `VCS_OpenDevice("EPOS4", "MAXON SERIAL V2", "USB", portName)`.
  Joints that share a port (CAN gateway) share the handle.
* On configure it writes the EC 90 flat motor data and the tuned current/position gains, the
  same objects the ROS 1 driver wrote (`configure_motor: false` to keep the values saved in the
  drives with EPOS Studio).
* Position commands use Profile Position Mode (`position_mode: ppm`, as ROS 1) or Position
  Mode, mapped by the library to CSP on EPOS4 (`position_mode: csp`). Effort commands use Current
  Mode (CST). The joint is held at its measured position whenever no controller owns it.
* Safety in the plugin: software position limits and a commanded-velocity limit per joint,
  torque and current limits, drives disabled on deactivate/shutdown/error, and three consecutive
  communication errors put the hardware in error.
* `hardware:=mock` runs the same plugin without any library or USB.

### Controller gains from the thesis (ANN-FPID)

The EPOS4 position loop is the feed-forward PID (FPID) of K. H. Al-Waeli, *Optimization of
ANN-FPID hybrid controller for enhanced performance of lower limb exoskeleton* (UKM). Rotor-side
inertia J and viscous friction B were identified per joint with the neural-based
Taguchi-Monte Carlo method, and the PID gains re-tuned with the ANN (GD, SCG, LM training). The
ANN runs offline in MATLAB; ROS uses its resulting gains. Feed-forward gains are B/kt
(velocity) and J/kt (acceleration), as in `model_motor.m`.

| Gain set | Joint | J (kg m2) | B (N m s/rad) | P (A/rad) | I (A/(rad s)) | D (A s/rad) |
|---|---|---|---|---|---|---|
| `identified_unloaded` (default) | hip | 3.6102e-4 | 3.6097e-3 | 140.69 | 8.5495 | 3.4056 |
| | knee | 3.9690e-4 | 3.7675e-3 | 127.64 | 10.23 | 0.66763 |
| `identified_loaded` (+1.8 kg) | hip | 2.0741e-4 | 4.4406e-3 | 114.54 | 5.5405 | 1.0234 |
| | knee | 2.4986e-4 | 4.0575e-3 | 124.52 | 9.9012 | 1.4048 |
| `baseline` (ROS 1 driver) | both | 2.875e-4 | 1.4113e-4 | 8.9463 | 20.473 | 0.32578 |

```bash
ros2 launch lle_bringup lle.launch.py hardware:=epos4 gain_set:=identified_loaded
ros2 launch lle_bringup single_joint.launch.py joint_type:=hip gain_set:=baseline
```

The table lives in `gain_sets` of `lle_description/config/lle_hardware.yaml` (and
`GAIN_SETS` in `lle_driver/motor_driver.py`). The mock hardware uses the same J and B. Gains can
still be changed live on a driver node through the `fpid_tuner` topic, as in ROS 1.

### EC 90 flat parameters (`lle_description/config/lle_hardware.yaml`)

EC 90 flat, 24 V, 220 W winding (maxon 607942/607946), as used in the ROS 1 driver and
`model_motor.m`: torque constant 71.2 mNm/A, 0.216 Ohm, 0.232 mH, 11 pole pairs, 27.7 s winding
thermal time constant, 2875 g cm2 rotor inertia; current limits 5 A continuous / 15 A peak,
set by the EPOS4 50/5 drives (motor datasheet nominal 9.5 A) (about 107 Nm at the joint through 100:1); encoder 512 CPT
(2048 inc/rev); gains from the Simulink tuning.

## Still to verify on the real rig

* **Gear ratio.** The joints use harmonic drives (50:1 to 100:1); `gear_ratio` is set to 100.
  Confirm the exact ratio. If the real one is smaller, the joints move less than commanded. The
  harmonic drives are not backdrivable, so a disabled drive holds the joint and it cannot be moved
  by hand.
* EPOS4 gains: the thesis gains (default `identified_unloaded`) are much stiffer than the ROS 1
  values (P 128-141 vs 8.9 A/rad) and were identified on the motor test rig. Start with the leg
  unloaded and low speeds, and fall back to `gain_set:=baseline` if the joint oscillates; retune
  with the harmonic drive and the leg attached.
* USB port order (`USB0`...`USB3` follow enumeration order), node IDs, `direction` and
  `position_offset` of every joint, and the software limits for the wearer.
* Encoder resolution (512 CPT assumed) and the 5 A / 15 A current limits.
* Loop timing: the EPOS Command Library is blocking over USB. `update_rate` is 50 Hz; check the
  controller_manager overrun warnings and set `read_current: false` if needed.
* CSP (`position_mode: csp`) and current mode on the EPOS4 firmware in use.
* Gazebo (`lle_gazebo.launch.py`) and the GUI tools (RViz, rqt) were not run in CI.

## Tests

```bash
colcon test && colcon test-result --verbose
```

Unit tests for unit conversions, the hardware plugin (mock and against `libEposCmdSim.so` in PPM,
CSP and current mode), the ctypes driver, the walking patterns, the URDF for every hardware
option, and an end-to-end test that starts `lle.launch.py` with mock hardware, moves the joints
with `position_controller`, switches to `trajectory_controller` and runs a trajectory goal.

## Changes from ROS 1 worth knowing

* ROS 1 used `effort_controllers/JointPositionController` (PID in ROS) or the Simulink-generated
  `sl_lle_controller`, which is not in the workspace. The EPOS4 closes the position loop, so ROS 2
  sends positions. `commanding.py`/`lle_controllers.py` became `joint_commander`;
  `auto_test.py` (it referenced packages that did not exist: `exo_gazebo`, `PID.cfg`) was dropped.
* Fixed in the driver: the 64-bit device handle was truncated by ctypes (no `restype`), only the
  first error was ever logged, and the library path was hard-coded at import.
* Fixed in the walkers: joint names (`joint_hip_l` vs URDF `j_hip_l`), the CPG phase never
  advancing, duplicate timers, and `interpolate` being called as an undefined function.
* Fixed in launch files: `publish_position.launch` used undefined arguments; `lle_joints.launch`
  did not set `timeout`.

Credit: ROS 1 packages, motor identification and tuning by Karrar.
