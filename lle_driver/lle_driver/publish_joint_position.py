"""Sine position setpoints for one joint (ROS 2 port of publish_joint_position.py).

    ros2 run lle_driver publish_joint_position --ros-args -p joint:=right_knee
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64


class JointPositionPublisher(Node):

    def __init__(self):
        super().__init__('joint_position_publisher')
        joint = self.declare_parameter('joint', 'right_knee').value
        self.rate = self.declare_parameter('rate', 10.0).value             # Hz
        self.frequency = self.declare_parameter('frequency', 0.05).value   # Hz of the sine wave
        self.amplitude = self.declare_parameter('amplitude', 0.5).value    # rad
        self.pub = self.create_publisher(Float64, f'/{joint}/command_position', 10)
        self.t = 0.0
        self.create_timer(1.0 / self.rate, self.tick)

    def tick(self):
        # Knee flexion only (negative half of the sine), as in ROS 1
        cmd = min(0.0, -self.amplitude * math.sin(2 * math.pi * self.frequency * self.t))
        self.pub.publish(Float64(data=cmd))
        self.t += 1.0 / self.rate


def main(args=None):
    rclpy.init(args=args)
    node = JointPositionPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
