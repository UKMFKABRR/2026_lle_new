"""Bring up the LLE with ros2_control: 4 x EPOS4 / EC 90 flat (or mock hardware).

    ros2 launch lle_bringup lle.launch.py                       # mock hardware (default)
    ros2 launch lle_bringup lle.launch.py hardware:=epos4       # real EPOS4 drives
    ros2 launch lle_bringup lle.launch.py walker:=lle_walker    # + sine walker
    ros2 launch lle_bringup lle.launch.py controller:=trajectory_controller rviz:=true

Replaces ROS 1 lle_control.launch (controllers + robot_state_publisher) and m_j.launch /
lle_joints.launch for whole-exoskeleton control. For single-joint tests with the EPOS4 driver
node, use lle_joints.launch.py or single_joint.launch.py instead (not at the same time: both
open the EPOS4 USB ports).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = ['position_controller', 'trajectory_controller', 'effort_controller']


def spawners(context, *args, **kwargs):
    active = LaunchConfiguration('controller').perform(context)
    if active not in CONTROLLERS:
        raise RuntimeError(f"controller must be one of {CONTROLLERS}, got '{active}'")
    timeout = ['--controller-manager', '/controller_manager',
               '--controller-manager-timeout', '30']
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster'] + timeout)
    main = Node(package='controller_manager', executable='spawner', output='screen',
                arguments=[active] + timeout)
    # One spawner for all inactive controllers: parallel spawners race in the controller manager
    others = [Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=[c for c in CONTROLLERS if c != active] + ['--inactive'] + timeout)]

    walker_name = LaunchConfiguration('walker').perform(context)
    after_main = list(others)
    if walker_name != 'none':
        if walker_name not in ('walker', 'lle_walker'):
            raise RuntimeError("walker must be none, walker or lle_walker")
        if active != 'position_controller':
            raise RuntimeError('the walkers need controller:=position_controller')
        after_main.append(Node(package='lle_control', executable=walker_name, output='screen'))

    return [
        jsb,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[main])),
        RegisterEventHandler(OnProcessExit(target_action=main, on_exit=after_main)),
    ]


def generate_launch_description():
    description_share = FindPackageShare('lle_description')
    bringup_share = FindPackageShare('lle_bringup')

    args = [
        DeclareLaunchArgument('hardware', default_value='mock',
                              description='mock (no hardware) or epos4 (real drives)'),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution(
            [description_share, 'config', 'lle_hardware.yaml']),
            description='EPOS4 / EC 90 flat parameter file'),
        DeclareLaunchArgument('controllers', default_value=PathJoinSubstitution(
            [bringup_share, 'config', 'lle_controllers.yaml'])),
        DeclareLaunchArgument('controller', default_value='position_controller',
                              description='Controller to activate: ' + ', '.join(CONTROLLERS)),
        DeclareLaunchArgument('walker', default_value='none',
                              description='none, walker (CPG) or lle_walker (sine)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gain_set', default_value='',
                              description='EPOS4 FPID gains: identified_unloaded, '
                              'identified_loaded or baseline (default: from hardware_config)'),
    ]

    robot_description = {'robot_description': ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description_share, 'urdf', 'lle.urdf.xacro']),
        ' hardware:=', LaunchConfiguration('hardware'),
        ' hardware_config:=', LaunchConfiguration('hardware_config'),
        ' gain_set:="', LaunchConfiguration('gain_set'), '"']), value_type=str)}

    control_node = Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[robot_description, LaunchConfiguration('controllers')])

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[robot_description])

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', PathJoinSubstitution([description_share, 'rviz', 'lle.rviz'])],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [control_node, rsp, OpaqueFunction(function=spawners), rviz])
