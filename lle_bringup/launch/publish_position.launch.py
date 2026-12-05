"""Sine position test on one joint with rosbag2 recording (ROS 2 publish_position.launch).

    ros2 launch lle_bringup publish_position.launch.py joint:=right_knee duration:=20

Needs the joint's driver running (single_joint.launch.py or lle_joints.launch.py).
The ROS 1 file referenced undefined arguments; here: joint, record, duration (s, 0 = until
Ctrl+C) and bag_name.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = ['angular_position', 'angular_velocity', 'armature_current', 'command_position']


def setup(context, *args, **kwargs):
    joint = LaunchConfiguration('joint').perform(context)
    duration = float(LaunchConfiguration('duration').perform(context))
    actions = [
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag_name')] +
                [f'/{joint}/{t}' for t in TOPICS],
            output='screen', condition=IfCondition(LaunchConfiguration('record'))),
        Node(package='lle_driver', executable='publish_joint_position', output='screen',
             parameters=[{'joint': joint}]),
    ]
    if duration > 0:
        actions.append(TimerAction(period=duration, actions=[
            EmitEvent(event=Shutdown(reason='recording duration reached'))]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('joint', default_value='right_knee'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('duration', default_value='20'),
        DeclareLaunchArgument('bag_name', default_value='right_knee'),
        OpaqueFunction(function=setup),
    ])
