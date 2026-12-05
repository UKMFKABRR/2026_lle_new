"""Starts the walker by publishing a walk velocity (ROS 2 port of walker_demo.py)."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from lle_control.exo import LLE


def main(args=None):
    rclpy.init(args=args)
    node = Node('walker_demo')
    vx = node.declare_parameter('vx', 0.0).value
    vy = node.declare_parameter('vy', 1.0).value  # as in ROS 1: walk on the spot
    try:
        node.get_logger().info('Instantiating LLE client')
        lle = LLE(node)
        node.get_logger().info('LLE walker demo starting')
        # repeat so the walker gets it even if it subscribes late
        node.create_timer(3.0, lambda: lle.set_walk_velocity(vx, vy, 0.0))
        lle.set_walk_velocity(vx, vy, 0.0)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.get_logger().info('LLE walker demo finished')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
