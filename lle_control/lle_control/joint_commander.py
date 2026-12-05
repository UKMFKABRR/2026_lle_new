"""Joint test commander (ROS 2 port of lle_controllers.py / commanding.py).

ROS 1 sent geometry_msgs/Point setpoints to the Simulink-generated controller
``sl_lle_controller`` (lle_controller/ControllerHost), which is not part of this workspace.
Here the same test motion (a half-wave sine on one joint, the others held at zero) goes to the
ros2_control ``position_controller``. On Ctrl+C all joints are sent back to zero.

    ros2 run lle_control joint_commander --ros-args -p joint:=j_hip_l -p amplitude:=0.5
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from lle_control.exo import JOINTS


class JointCommander(Node):

    def __init__(self):
        super().__init__('joint_controller_node')
        self.joint = self.declare_parameter('joint', 'j_hip_l').value
        # ROS 1 used sin(2 pi 10 t) sampled at 10 Hz, which aliases to ~0. 0.2 Hz is visible.
        self.frequency = self.declare_parameter('frequency', 0.2).value
        self.amplitude = self.declare_parameter('amplitude', 0.5).value
        self.sign = self.declare_parameter('sign', -1.0).value
        self.verbose = self.declare_parameter('print_joint_states', False).value
        if self.joint not in JOINTS:
            raise ValueError(f'joint must be one of {JOINTS}')
        self.pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 1)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.01, self.control_loop)

    def joint_state_callback(self, msg):
        if self.verbose:
            self.get_logger().info(''.join(f'\n{n}: {p:.4f}' for n, p in zip(msg.name, msg.position)))

    def control_loop(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        cmd = {j: 0.0 for j in JOINTS}
        cmd[self.joint] = self.sign * self.amplitude * max(math.sin(2 * math.pi * self.frequency * t), 0.0)
        self.pub.publish(Float64MultiArray(data=[cmd[j] for j in JOINTS]))

    def reset_joint_positions(self):
        self.pub.publish(Float64MultiArray(data=[0.0] * len(JOINTS)))


def main(args=None):
    rclpy.init(args=args)
    node = JointCommander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.reset_joint_positions()
            node.get_logger().info('Node interrupted. Joints reset to their original positions.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
