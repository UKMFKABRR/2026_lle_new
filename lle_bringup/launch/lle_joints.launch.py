"""Four EPOS4 driver nodes (one per joint), ROS 2 version of lle_joints.launch / m_j.launch.

    ros2 launch lle_bringup lle_joints.launch.py              # real drives
    ros2 launch lle_bringup lle_joints.launch.py mock:=true   # simulated EPOS library

Each node runs in its joint namespace (right_knee, right_hip, left_hip, left_knee) with the
port/node mapping from config/lle_driver_params.yaml.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

JOINTS = ['right_knee', 'right_hip', 'left_hip', 'left_knee']


def generate_launch_description():
    params = LaunchConfiguration('params')
    mock = {'mock': ParameterValue(LaunchConfiguration('mock'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [FindPackageShare('lle_bringup'), 'config', 'lle_driver_params.yaml'])),
        DeclareLaunchArgument('mock', default_value='false',
                              description='Use the simulated EPOS Command Library'),
    ] + [
        Node(package='lle_driver', executable='motor_ros_wrapper', name='epos_driver',
             namespace=j, output='screen', parameters=[params, mock])
        for j in JOINTS
    ])
