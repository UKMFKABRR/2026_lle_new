"""CPG walking pattern for the LLE hip and knee joints (ROS 2 port of walker.py).

Starts when a geometry_msgs/Twist arrives on ``cmd_vel`` and stops (back to the ready pose)
when an all-zero Twist arrives. Fixes over ROS 1: the joint names now match the URDF
(j_hip_l, not joint_hip_l), the gait phase advances between timer calls (it was reset to 0 on
every call), only one walk timer runs, and stop is reachable.
"""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from lle_control.exo import LLE


class WJFunc:
    """Walk joint function: y = offset + scale * sin(in_offset + in_scale * x), x in [0, 1]."""

    def __init__(self):
        self.offset = 0.0
        self.scale = 1.0
        self.in_offset = 0.0
        self.in_scale = 1.0

    def get(self, x):
        return self.offset + self.scale * math.sin(self.in_offset + self.in_scale * x)

    def clone(self):
        z = WJFunc()
        z.offset, z.scale, z.in_offset, z.in_scale = (self.offset, self.scale, self.in_offset,
                                                      self.in_scale)
        return z

    def mirror(self):
        z = self.clone()
        z.offset *= -1
        z.scale *= -1
        return z

    def __str__(self):
        return 'y=%.4f + %.4f*sin(%.4f + %.4f*x)' % (self.offset, self.scale, self.in_offset,
                                                     self.in_scale)


class WFunc:
    """Multi-joint walk function for the LLE (hip and knee joints only)."""

    def __init__(self, **kwargs):
        self.parameters = {'step_scale': 0.5, 'step_offset': 0.0, 'vx_scale': 0.08,
                           'vt_scale': 0.5}
        self.parameters.update(kwargs)
        self.generate()

    def generate(self):
        """Walk on the spot: in-phase functions for the left leg, mirrored to the right."""
        self.pfn = {}  # phase joint functions
        self.afn = {}  # anti-phase joint functions

        f3 = WJFunc()
        f3.in_scale = math.pi
        f3.scale = self.parameters['step_scale']
        f3.offset = self.parameters['step_offset']
        self.pfn['j_hip_l'] = f3

        f4 = f3.mirror()
        f4.offset *= 2
        f4.scale *= 2
        self.pfn['j_knee_l'] = f4

        f5 = f3.clone()
        f5.in_scale *= 2
        f5.scale = 0
        self.afn['j_hip_l'] = f5

        f6 = f4.clone()
        f6.scale = 0
        self.afn['j_knee_l'] = f6

        for joint in list(self.pfn):
            base = joint[:-2]
            self.pfn[base + '_r'] = self.afn[base + '_l']
            self.afn[base + '_r'] = self.pfn[base + '_l']
        self.joints = list(self.pfn)

    def get(self, phase, x, velocity):
        """Joint angles for a phase (bool), position in cycle x in [0, 1] and velocity [vx, vy, vt]."""
        fns = self.pfn if phase else self.afn
        angles = {j: fns[j].get(x) for j in self.pfn}
        self.apply_velocity(angles, velocity, phase, x)
        return angles

    def show(self):
        lines = ['=' * 80]
        for j in self.pfn:
            lines += [f'{j} (In-phase): {self.pfn[j]}', f'{j} (Anti-phase): {self.afn[j]}',
                      '=' * 80]
        return '\n'.join(lines)

    def apply_velocity(self, angles, velocity, phase, x):
        """Shift the walk-on-the-spot angles to apply the forward velocity."""
        d = (1 - x) * velocity[0] * self.parameters['vx_scale']
        for j in angles:
            angles[j] += d if phase else -d


class Walker:
    """Makes the LLE walk (hip and knee joints only)."""

    def __init__(self, node, lle, rate=100.0, steps_per_phase=50):
        self.node = node
        self.lle = lle
        self.func = WFunc()
        self.n = steps_per_phase
        self.velocity = [0.0, 0.0, 0.0]
        self.current_velocity = [0.0, 0.0, 0.0]
        self.running = False
        self.walking = False
        self.phase = True
        self.i = 0
        self.ready_pos = self.func.get(True, 0, [0, 0, 0])
        node.get_logger().info('\n' + self.func.show())
        node.create_subscription(Twist, lle.ns + 'cmd_vel', self._cb_cmd_vel, 1)
        self.timer = node.create_timer(1.0 / rate, self._do_walk)

    def _cb_cmd_vel(self, msg):
        self.velocity = [msg.linear.x, msg.linear.y, msg.angular.z]
        if any(abs(v) > 1e-6 for v in self.velocity):
            self.start()
        else:
            self.stop()

    def init_walk(self):
        """Go to the initial walk position if not there yet."""
        self.node.get_logger().info('Going to walk position')
        if self.get_dist_to_ready() > 0.02:
            self.lle.set_angles_slow(self.ready_pos)

    def start(self):
        if not self.running:
            self.running = True
            self.init_walk()
            self.i, self.phase = 0, True
            self.walking = True
            self.node.get_logger().info('Walking')

    def stop(self):
        if self.running:
            self.walking = False
            self.node.get_logger().info('Stopping')

    def _do_walk(self):
        if not self.running:
            return
        if not self.walking:
            self.velocity = [0.0, 0.0, 0.0]
            # finish once the velocity has decayed and the phase is complete
            if not self.is_walking() and self.i == 0:
                self.running = False
                self.lle.set_angles(self.ready_pos)
                self.node.get_logger().info('Stopped')
                return
        x = float(self.i) / self.n
        self.lle.set_angles(self.func.get(self.phase, x, self.current_velocity))
        self.update_velocity(self.velocity, self.n)
        self.i += 1
        if self.i > self.n:
            self.i = 0
            self.phase = not self.phase

    def is_walking(self):
        return any(abs(v) > 0.02 for v in self.current_velocity)

    def update_velocity(self, target, n):
        a = 3 / float(n)
        b = 1 - a
        self.current_velocity = [a * t + b * v for (t, v) in zip(target, self.current_velocity)]

    def get_dist_to_ready(self):
        return self.get_distance(self.ready_pos, self.lle.get_angles())

    @staticmethod
    def get_distance(angles_a, angles_b):
        return sum(abs(angles_b[j] - angles_a[j]) for j in angles_a) / len(angles_a)


def main(args=None):
    rclpy.init(args=args)
    node = Node('walker')
    try:
        lle = LLE(node)
        Walker(node, lle)
        node.get_logger().info('The walker node is ready. Publish a Twist on /cmd_vel to walk.')
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
