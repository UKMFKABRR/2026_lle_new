"""Show the LLE model in RViz 2 with joint sliders.

    ros2 launch lle_description display.launch.py
    ros2 launch lle_description display.launch.py gui:=false rviz:=false   # headless check
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lle_description')
    robot_description = {'robot_description': ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', PathJoinSubstitution([share, 'urdf', 'lle.urdf.xacro'])]),
        value_type=str)}
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='joint_state_publisher_gui'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[robot_description]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'lle.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
