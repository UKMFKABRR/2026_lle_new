"""One EPOS4 driver node plus rqt with the joint perspective (ROS 2 single_joint.launch).

    ros2 launch lle_bringup single_joint.launch.py joint_name:=right_knee
    ros2 launch lle_bringup single_joint.launch.py joint_name:=right_hip port_name:=USB0 node_id:=2
    ros2 launch lle_bringup single_joint.launch.py mock:=true rqt:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lle_bringup')
    joint = LaunchConfiguration('joint_name')
    return LaunchDescription([
        DeclareLaunchArgument('joint_name', default_value='right_knee'),
        DeclareLaunchArgument('port_name', default_value='USB0'),
        DeclareLaunchArgument('node_id', default_value='2'),
        DeclareLaunchArgument('timeout', default_value='500'),
        DeclareLaunchArgument('mock', default_value='false'),
        DeclareLaunchArgument('joint_type', default_value='knee', description='hip or knee'),
        DeclareLaunchArgument('gain_set', default_value='identified_unloaded',
                              description='identified_unloaded, identified_loaded or baseline'),
        DeclareLaunchArgument('rqt', default_value='true'),
        DeclareLaunchArgument('perspective', default_value=PathJoinSubstitution(
            [share, 'config', 'right_knee.perspective'])),
        Node(package='rqt_gui', executable='rqt_gui', namespace=joint,
             arguments=['--perspective-file', LaunchConfiguration('perspective')],
             condition=IfCondition(LaunchConfiguration('rqt'))),
        Node(package='lle_driver', executable='motor_ros_wrapper', name='epos_driver',
             namespace=joint, output='screen',
             parameters=[PathJoinSubstitution([share, 'config', 'lle_driver_params.yaml']), {
                 'port_name': LaunchConfiguration('port_name'),
                 'node_id': ParameterValue(LaunchConfiguration('node_id'), value_type=int),
                 'timeout': ParameterValue(LaunchConfiguration('timeout'), value_type=int),
                 'mock': ParameterValue(LaunchConfiguration('mock'), value_type=bool),
                 'joint_type': LaunchConfiguration('joint_type'),
                 'gain_set': LaunchConfiguration('gain_set')}]),
    ])
