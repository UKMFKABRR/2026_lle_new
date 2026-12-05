"""ROS 2 node for one EPOS4 axis. Port of the ROS 1 ``motor_ros_wrapper.py``.

Run one instance per joint in its own namespace (see lle_bringup/launch/lle_joints.launch.py).
Topics and services are relative, so in namespace ``right_knee`` they are e.g.
``/right_knee/command_position``, as in ROS 1.

Subscribed:  command_position (std_msgs/Float64, rad)
             command_trajectory (std_msgs/Float64MultiArray [pos rad, vel rad/s, acc, dec rad/s^2])
             pi_tuner (Float64MultiArray [P, I]), fpid_tuner (Float64MultiArray [P, I, D, FFv, FFa])
Published:   angular_position, angular_velocity, armature_current (lle_msgs/MotorEncoder)
Services:    stop_motor (lle_msgs/AmountTrigger, deceleration rad/s^2), clear_fault (std_srvs/Trigger)
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, Header
from std_srvs.srv import Trigger

from lle_msgs.msg import MotorEncoder
from lle_msgs.srv import AmountTrigger

from lle_driver.motor_driver import DEFAULT_MOTOR, fpid_gains, MotorDriver


class MotorDriverROSWrapper(Node):

    def __init__(self):
        super().__init__('epos_driver')
        port_name = self.declare_parameter('port_name', 'USB0').value
        baudrate = self.declare_parameter('baudrate', 1000000).value
        timeout = self.declare_parameter('timeout', 500).value
        node_id = self.declare_parameter('node_id', 1).value
        rate = self.declare_parameter('publish_rate', 20.0).value
        motor = {k: self.declare_parameter(f'motor.{k}', v).value for k, v in DEFAULT_MOTOR.items()}
        # EPOS4 position-loop gains: gain set x joint type, each value overridable as motor.<name>
        gain_set = self.declare_parameter('gain_set', 'identified_unloaded').value
        joint_type = self.declare_parameter('joint_type', 'knee').value
        for k, v in fpid_gains(gain_set, joint_type, motor['torque_constant']).items():
            motor[k] = self.declare_parameter(f'motor.{k}', v).value
        self.get_logger().info(
            f"FPID gain set '{gain_set}' ({joint_type}): P {motor['position_p_gain']:.4g} A/rad, "
            f"I {motor['position_i_gain']:.4g}, D {motor['position_d_gain']:.4g}, "
            f"FFv {motor['position_ff_velocity_gain']:.4g}, "
            f"FFa {motor['position_ff_acceleration_gain']:.4g}")

        self.motor = MotorDriver(
            port_name, baudrate, timeout, node_id, self.get_logger(),
            library_path=self.declare_parameter('library_path', '').value,
            mock=self.declare_parameter('mock', False).value,
            device_name=self.declare_parameter('device_name', 'EPOS4').value,
            protocol_stack_name=self.declare_parameter('protocol_stack_name', 'MAXON SERIAL V2').value,
            interface_name=self.declare_parameter('interface_name', 'USB').value,
            encoder_counts_per_rev=self.declare_parameter('encoder_counts_per_rev', 2048).value,
            gear_ratio=self.declare_parameter('gear_ratio', 100.0).value,
            motor=motor,
            configure_motor=self.declare_parameter('configure_motor', True).value)

        self.create_subscription(Float64, 'command_position', self.callback_position_command, 10)
        self.create_subscription(Float64MultiArray, 'command_trajectory',
                                 self.callback_trajectory_command, 10)
        self.create_subscription(Float64MultiArray, 'pi_tuner', self.callback_pi_tuner, 10)
        self.create_subscription(Float64MultiArray, 'fpid_tuner', self.callback_fpid_tuner, 10)

        self.create_service(AmountTrigger, 'stop_motor', self.callback_stop)
        self.create_service(Trigger, 'clear_fault', self.callback_clear_fault)

        self.joint_position_pub = self.create_publisher(MotorEncoder, 'angular_position', 10)
        self.joint_velocity_pub = self.create_publisher(MotorEncoder, 'angular_velocity', 10)
        self.joint_current_pub = self.create_publisher(MotorEncoder, 'armature_current', 10)

        # One timer for all three (ROS 1 used three timers at the same rate): one USB burst.
        self.create_timer(1.0 / rate, self.publish_feedback)

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='base_link')

    def publish_feedback(self):
        header = self._header()
        msg = MotorEncoder(header=header)
        msg.tar = self.motor.get_target_position()   # target position
        msg.des = self.motor.get_desired_position()  # demand position from the trajectory generator
        msg.act = self.motor.get_actual_position()   # actual position
        self.joint_position_pub.publish(msg)

        msg = MotorEncoder(header=header)
        msg.des = self.motor.get_desired_velocity()
        msg.act = self.motor.get_actual_velocity()
        self.joint_velocity_pub.publish(msg)

        msg = MotorEncoder(header=header)
        msg.des = self.motor.get_desired_current()
        msg.act = self.motor.get_actual_current()
        self.joint_current_pub.publish(msg)

    def stop_driver(self):
        self.motor.close_device()

    def callback_position_command(self, msg):
        self.motor.set_desired_position(msg.data)

    def callback_trajectory_command(self, msg):
        if len(msg.data) < 4:
            self.get_logger().error('command_trajectory needs [position, velocity, acceleration, '
                                    'deceleration]')
            return
        self.motor.set_desired_trajectory(*msg.data[:4])

    def callback_pi_tuner(self, msg):
        if len(msg.data) >= 2:
            self.motor.set_pi_gains(msg.data[0], msg.data[1])

    def callback_fpid_tuner(self, msg):
        if len(msg.data) >= 5:
            self.motor.set_fpid_gains(*msg.data[:5])

    def callback_stop(self, request, response):
        response.success = self.motor.halt_movement(request.data)
        response.message = 'Motor has been stopped' if response.success else 'Halt failed'
        return response

    def callback_clear_fault(self, request, response):
        response.success = self.motor.clear_faults()
        response.message = ("The device's fault has been cleared." if response.success
                            else 'Clearing the fault failed')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MotorDriverROSWrapper()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_driver()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
