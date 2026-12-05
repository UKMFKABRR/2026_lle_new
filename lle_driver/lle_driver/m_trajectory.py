"""EPOS4 Profile Position Mode test sequence for inertia identification (port of m_trajectory.py).

Sends [target, vmax, amax, dmax] bursts to /<joint>/command_trajectory: warm-up, slow creep,
then symmetric strokes of 20 and 30 deg with two profile strengths (Tier A and Tier B).

    ros2 run lle_driver m_trajectory --ros-args -p joint:=right_knee
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

DEG = math.pi / 180.0


def rad(deg):
    return deg * DEG


class PpmSequence(Node):

    def __init__(self):
        super().__init__('epos4_ppm_sequence')
        joint = self.declare_parameter('joint', 'right_knee').value
        self.pub = self.create_publisher(Float64MultiArray, f'/{joint}/command_trajectory', 10)

    def send_cmd(self, target, vmax, amax, dmax, burst_s=0.25, rate_hz=50):
        """Publish [target, vmax, amax, dmax] for burst_s seconds to ensure delivery."""
        msg = Float64MultiArray(data=[target, vmax, amax, dmax])
        t0 = time.monotonic()
        while time.monotonic() - t0 < burst_s and rclpy.ok():
            self.pub.publish(msg)
            time.sleep(1.0 / rate_hz)

    def run(self):
        guard = 0.5
        amp_small, amp_large = rad(20), rad(30)
        creep = [[amp_small, 0.25, 0.10, 0.10], [0.0, 0.25, 0.10, 0.10]]

        def strokes(v, a):
            return [[amp, v, a, a] for amp in (amp_small, 0.0, -amp_small, 0.0,
                                               amp_large, 0.0, -amp_large, 0.0)]

        time.sleep(guard)
        self.send_cmd(rad(3), rad(10), rad(10), rad(10))  # warm-up / sanity
        time.sleep(1.0)
        for prof in creep:                                 # slow creep (stick-slip)
            time.sleep(guard)
            self.send_cmd(*prof)
            time.sleep(4.0)
        for tier in (strokes(0.80, 0.36), strokes(1.00, 0.45)):  # Tier A, Tier B
            for prof in tier:
                time.sleep(guard)
                self.send_cmd(*prof)
                time.sleep(2.0)
            time.sleep(4.0)
        self.get_logger().info('Sequence completed.')


def main(args=None):
    rclpy.init(args=args)
    node = PpmSequence()
    try:
        time.sleep(0.5)  # allow discovery
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().info('Interrupted.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
