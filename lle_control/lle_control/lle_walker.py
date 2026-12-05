"""Sine-wave walking node for the LLE (ROS 2 port of lle_walker.py).

A positive linear.x on ``cmd_vel`` walks forward, negative walks backward, zero returns to the
neutral standing pose. One leg swings per phase; ``phase_duration`` (s) sets the speed.
"""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from lle_control.exo import LLE


class WalkingNode(Node):

    def __init__(self):
        super().__init__('walking_node')
        self.phase_duration = self.declare_parameter('phase_duration', 5.0).value
        self.hip_amplitude = self.declare_parameter('hip_amplitude', 0.5).value    # rad
        self.knee_amplitude = self.declare_parameter('knee_amplitude', 0.5).value  # rad
        self.lle = LLE(self)
        self.start_time = self.now_s()
        self.walking = False
        self.v = 0.0
        self.current_phase = 'in-phase'
        self.create_subscription(Twist, self.lle.ns + 'cmd_vel', self.cmd_vel_callback, 1)
        self.timer = self.create_timer(0.1, self.walk_cycle)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd_vel_callback(self, msg):
        self.v = msg.linear.x
        if self.v != 0:
            if not self.walking:
                self.start_time = self.now_s()
                self.current_phase = 'in-phase'
            self.walking = True
        else:
            self.walking = False
            self.init_pose()

    def init_pose(self):
        """Neutral (standing) position."""
        self.get_logger().info('Going to standing position')
        self.lle.set_angles({'j_hip_l': 0.0, 'j_knee_l': 0.0, 'j_hip_r': 0.0, 'j_knee_r': 0.0})

    def walk_cycle(self):
        if not self.walking:
            return
        t = self.now_s() - self.start_time
        s = math.sin(math.pi * min(t, self.phase_duration) / self.phase_duration)
        direction = 1.0 if self.v > 0 else -1.0
        swing_hip = direction * self.hip_amplitude * s
        knee = -self.knee_amplitude * s  # knee flexion is negative
        if self.current_phase == 'in-phase':  # right leg swings, left hip in stance
            angles = {'j_hip_l': 0.0, 'j_hip_r': swing_hip, 'j_knee_l': knee, 'j_knee_r': knee}
        else:                                  # left leg swings, right hip in stance
            angles = {'j_hip_l': swing_hip, 'j_hip_r': 0.0, 'j_knee_l': knee, 'j_knee_r': knee}
        self.lle.set_angles(angles)
        if t >= self.phase_duration:
            self.current_phase = 'anti-phase' if self.current_phase == 'in-phase' else 'in-phase'
            self.start_time = self.now_s()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WalkingNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.get_logger().info('Shutting down walking node.')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
