"""Sine trajectory setpoints [pos, vmax, amax, dmax] for one joint (port of
publish_joint_trajectory.py).

    ros2 run lle_driver publish_joint_trajectory --ros-args -p joint:=right_knee
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class JointTrajectoryPublisher(Node):

    def __init__(self):
        super().__init__('joint_trajectory_publisher')
        joint = self.declare_parameter('joint', 'right_knee').value
        self.rate = self.declare_parameter('rate', 10.0).value
        self.frequency = self.declare_parameter('frequency', 0.05).value
        self.amplitude = self.declare_parameter('amplitude', 0.5).value
        # Joint side. ROS 1 used 5 rad/s and 20 rad/s^2 with no gearbox (motor side); with the
        # 100:1 harmonic drive those would be far too fast for a wearer.
        self.max_velocity = self.declare_parameter('max_velocity', 1.0).value          # rad/s
        self.max_acceleration = self.declare_parameter('max_acceleration', 5.0).value   # rad/s^2
        self.max_deceleration = self.declare_parameter('max_deceleration', 5.0).value   # rad/s^2
        self.pub = self.create_publisher(Float64MultiArray, f'/{joint}/command_trajectory', 10)
        self.t = 0.0
        self.create_timer(1.0 / self.rate, self.tick)

    def tick(self):
        cmd = min(0.0, -self.amplitude * math.sin(2 * math.pi * self.frequency * self.t))
        self.pub.publish(Float64MultiArray(
            data=[cmd, self.max_velocity, self.max_acceleration, self.max_deceleration]))
        self.t += 1.0 / self.rate


def main(args=None):
    rclpy.init(args=args)
    node = JointTrajectoryPublisher()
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
