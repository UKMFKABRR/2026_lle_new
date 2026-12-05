"""LLE in Gazebo Fortress with gz_ros2_control (ROS 2 version of lle_gazebo.launch).

    ros2 launch lle_bringup lle_gazebo.launch.py
    ros2 launch lle_bringup lle_gazebo.launch.py gui:=false walker:=lle_walker

Needs: sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control
The exoskeleton frame is fixed to the world (test rig), as in ROS 1.
"""
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def after_spawn(context, *args, **kwargs):
    timeout = ['--controller-manager', '/controller_manager', '--controller-manager-timeout', '60']
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster'] + timeout)
    pos = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['position_controller'] + timeout)
    others = [Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['trajectory_controller', '--inactive'] + timeout)]
    walker = LaunchConfiguration('walker').perform(context)
    if walker != 'none':
        others.append(Node(package='lle_control', executable=walker, output='screen',
                           parameters=[{'use_sim_time': True}]))
    return [jsb,
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[pos])),
            RegisterEventHandler(OnProcessExit(target_action=pos, on_exit=others))]


def generate_launch_description():
    description_share = FindPackageShare('lle_description')
    controllers = PathJoinSubstitution([FindPackageShare('lle_bringup'), 'config',
                                        'lle_controllers.yaml'])
    robot_description = {'robot_description': ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description_share, 'urdf', 'lle.urdf.xacro']),
        ' hardware:=gazebo controllers_file:=', controllers]), value_type=str)}

    gz_args = PythonExpression(["'-r -v 2 ' + ('' if '", LaunchConfiguration('gui'),
                                "' == 'true' else '-s ') + 'empty.sdf'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[robot_description, {'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lle', '-z', '1.0'])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    mesh_path = os.path.dirname(get_package_share_directory('lle_description'))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('walker', default_value='none',
                              description='none, walker or lle_walker'),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', mesh_path),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', mesh_path),
        gazebo, clock, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[OpaqueFunction(function=after_spawn)])),
    ])
