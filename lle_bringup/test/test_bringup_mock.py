"""End-to-end check of lle.launch.py with mock hardware.

Starts the launch file, waits for the controllers, sends a position command through
position_controller, then switches to trajectory_controller and runs a trajectory goal.
Run with:  colcon test --packages-select lle_bringup
"""
import os
import signal
import subprocess
import time

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['j_hip_r', 'j_knee_r', 'j_hip_l', 'j_knee_l']


@pytest.fixture(scope='module')
def launch():
    env = dict(os.environ, ROS_DOMAIN_ID=str(40 + os.getpid() % 50))
    os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']
    proc = subprocess.Popen(['ros2', 'launch', 'lle_bringup', 'lle.launch.py', 'hardware:=mock'],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('test_bringup_mock')
    yield node, proc
    node.destroy_node()
    rclpy.shutdown()
    os.killpg(proc.pid, signal.SIGINT)
    try:
        out, _ = proc.communicate(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        out, _ = proc.communicate()
    print(out)


def call(node, client, request, timeout=10.0):
    assert client.wait_for_service(timeout_sec=timeout), client.srv_name
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def controller_states(node):
    client = node.create_client(ListControllers, '/controller_manager/list_controllers')
    res = call(node, client, ListControllers.Request(), timeout=30.0)
    return {c.name: c.state for c in res.controller}


def wait_for(predicate, node, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def test_mock_bringup_moves_joints(launch):
    node, _ = launch
    assert wait_for(lambda: controller_states(node).get('position_controller') == 'active',
                    node, 60.0), controller_states(node)
    states = controller_states(node)
    assert states['joint_state_broadcaster'] == 'active'
    assert wait_for(lambda: states.update(controller_states(node)) or
                    (states.get('trajectory_controller') == 'inactive' and
                     states.get('effort_controller') == 'inactive'), node, 30.0), states

    js = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: js.update(dict(zip(m.name, m.position))), 10)
    pub = node.create_publisher(Float64MultiArray, '/position_controller/commands', 10)
    target = {'j_hip_r': 0.3, 'j_knee_r': -0.5, 'j_hip_l': 0.0, 'j_knee_l': -2.0}

    def reached():
        pub.publish(Float64MultiArray(data=[target[j] for j in JOINTS]))
        return js and all(abs(js[j] - min(max(target[j], -1.6), 1.3)) < 0.02 for j in JOINTS)

    assert wait_for(reached, node, 15.0), js
    # the -2.0 knee command is held at the -1.6 rad software limit
    assert js['j_knee_l'] == pytest.approx(-1.6, abs=0.02)

    switch = node.create_client(SwitchController, '/controller_manager/switch_controller')
    req = SwitchController.Request(activate_controllers=['trajectory_controller'],
                                   deactivate_controllers=['position_controller'],
                                   strictness=SwitchController.Request.STRICT)
    assert call(node, switch, req).ok

    client = ActionClient(node, FollowJointTrajectory,
                          '/trajectory_controller/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=10.0)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    point = JointTrajectoryPoint(positions=[0.0, 0.0, 0.2, -0.3])
    point.time_from_start.sec = 3
    goal.trajectory.points = [point]
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
    handle = send.result()
    assert handle.accepted
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=20.0)
    assert result.result().result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
    assert wait_for(lambda: abs(js['j_hip_l'] - 0.2) < 0.03 and abs(js['j_knee_l'] + 0.3) < 0.03,
                    node, 5.0), js
