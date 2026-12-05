"""Client class for commanding the LLE joints (ROS 2 port of lle_control/exo.py).

ROS 1 published one std_msgs/Float64 per joint to ``<joint>_position_controller/command``.
In ROS 2 the four joints are driven by one forward_command_controller
(``position_controller``, see lle_bringup/config/lle_controllers.yaml), which takes a
std_msgs/Float64MultiArray with one value per joint in the controller's joint order.
"""

import time

from geometry_msgs.msg import Twist
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# Joint order of position_controller in lle_controllers.yaml
JOINTS = ['j_hip_r', 'j_knee_r', 'j_hip_l', 'j_knee_l']


def interpolate(angles_a, angles_b, coef_a):
    """Linear interpolation coef_a * a + (1 - coef_a) * b for every joint in a."""
    return {j: angles_a[j] * coef_a + angles_b[j] * (1 - coef_a) for j in angles_a}


class LLE:
    """Joint state cache and joint position command publisher, used by the walker nodes."""

    def __init__(self, node, ns='/', controller='position_controller', joints=None,
                 wait_timeout=10.0):
        self.node = node
        self.ns = ns if ns.endswith('/') else ns + '/'
        self.joints = list(joints or JOINTS)
        self.angles = None
        self._command = {j: 0.0 for j in self.joints}

        self._sub_joints = node.create_subscription(
            JointState, self.ns + 'joint_states', self._cb_joints, 1)
        self._pub_cmd = node.create_publisher(
            Float64MultiArray, f'{self.ns}{controller}/commands', 1)
        self._pub_cmd_vel = node.create_publisher(Twist, self.ns + 'cmd_vel', 1)

        node.get_logger().info('Waiting for joints to be populated...')
        deadline = time.monotonic() + wait_timeout
        while rclpy.ok() and self.angles is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if self.angles is None:
            raise RuntimeError(f'No {self.ns}joint_states received within {wait_timeout} s. '
                               'Is the joint_state_broadcaster running?')
        # start from the measured pose so unspecified joints do not jump
        self._command.update({j: self.angles[j] for j in self.joints if j in self.angles})
        node.get_logger().info('Joints populated successfully')

    def _cb_joints(self, msg):
        self.angles = dict(zip(msg.name, msg.position))

    def get_angles(self):
        """Current joint angles {name: rad} or None."""
        if self.angles is None:
            return None
        return {j: self.angles[j] for j in self.joints if j in self.angles}

    def set_angles(self, angles):
        """Command target angles {joint: rad}; joints not given keep their last command."""
        for j, v in angles.items():
            if j not in self._command:
                self.node.get_logger().error('Invalid joint name ' + j)
                continue
            self._command[j] = float(v)
        self._pub_cmd.publish(Float64MultiArray(data=[self._command[j] for j in self.joints]))

    def set_angles_slow(self, stop_angles, delay=2.0):
        """Interpolate from the current angles to stop_angles over delay seconds (100 Hz)."""
        start_angles = self.get_angles()
        start = time.monotonic()
        while rclpy.ok():
            ratio = (time.monotonic() - start) / delay
            if ratio >= 1.0:
                break
            self.set_angles(interpolate(stop_angles, start_angles, ratio))
            time.sleep(0.01)
        self.set_angles(stop_angles)

    def set_walk_velocity(self, x, y, t):
        msg = Twist()
        msg.linear.x = float(x)
        msg.linear.y = float(y)
        msg.angular.z = float(t)
        self._pub_cmd_vel.publish(msg)
