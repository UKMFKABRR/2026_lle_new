"""EPOS4 PPM identification sequence on one joint with rosbag2 recording
(ROS 2 publish_trajectory.launch).

    ros2 launch lle_bringup publish_trajectory.launch.py joint:=right_hip bag_name:=right_hip

Needs the joint's driver running (single_joint.launch.py or lle_joints.launch.py). Stops when
the sequence (m_trajectory) finishes.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = ['angular_position', 'armature_current', 'angular_velocity', 'command_trajectory']


def setup(context, *args, **kwargs):
    joint = LaunchConfiguration('joint').perform(context)
    seq = Node(package='lle_driver', executable='m_trajectory', output='screen',
               parameters=[{'joint': joint}])
    return [
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag_name')] +
                [f'/{joint}/{t}' for t in TOPICS],
            output='screen', condition=IfCondition(LaunchConfiguration('record'))),
        seq,
        RegisterEventHandler(OnProcessExit(target_action=seq, on_exit=[
            EmitEvent(event=Shutdown(reason='sequence finished'))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('joint', default_value='right_knee'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('bag_name', default_value='right_hip'),
        OpaqueFunction(function=setup),
    ])
