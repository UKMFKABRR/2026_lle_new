"""The xacro expands for every hardware option and keeps the ROS 1 kinematics."""
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.join(HERE, '..', 'urdf', 'lle.urdf.xacro')
HW = os.path.join(HERE, '..', 'config', 'lle_hardware.yaml')
JOINTS = ['j_hip_r', 'j_knee_r', 'j_hip_l', 'j_knee_l']


def expand(hardware):
    out = subprocess.run(['xacro', XACRO, f'hardware:={hardware}', f'hardware_config:={HW}',
                          'controllers_file:=/tmp/c.yaml'],
                         check=True, capture_output=True, text=True).stdout
    return ET.fromstring(out)


@pytest.mark.parametrize('hardware', ['mock', 'epos4', 'gazebo'])
def test_expands(hardware):
    root = expand(hardware)
    revolute = [j.get('name') for j in root.findall('joint') if j.get('type') == 'revolute']
    assert revolute == JOINTS
    rc = root.find('ros2_control')
    assert [j.get('name') for j in rc.findall('joint')] == JOINTS
    plugin = rc.find('hardware/plugin').text
    if hardware == 'gazebo':
        assert plugin == 'gz_ros2_control/GazeboSimSystem'
        assert root.find('gazebo/plugin/parameters').text == '/tmp/c.yaml'
    else:
        assert plugin == 'lle_hardware/Epos4SystemHardware'
        params = {p.get('name'): p.text for p in rc.findall('hardware/param')}
        assert params['mock'] == ('true' if hardware == 'mock' else 'false')
        knee_r = {p.get('name'): p.text for p in rc.find("joint[@name='j_knee_r']").findall('param')}
        assert knee_r['port_name'] == 'USB0' and knee_r['node_id'] == '1'
        assert float(knee_r['torque_constant']) == pytest.approx(0.0712)
        assert knee_r['pole_pairs'] == '11'


def test_meshes_exist():
    root = expand('mock')
    for mesh in root.iter('mesh'):
        rel = mesh.get('filename').replace('package://lle_description/', '')
        assert os.path.isfile(os.path.join(HERE, '..', rel)), rel


def test_joint_origins_unchanged_from_ros1():
    root = expand('mock')
    origins = {j.get('name'): j.find('origin').get('xyz') for j in root.findall('joint')
               if j.find('origin') is not None}
    assert origins['j_hip_r'] == '-0.010693 -0.28746 0.10063'
    assert origins['j_hip_l'] == '0.26931 -0.28746 0.10063'
    assert origins['j_knee_r'] == origins['j_knee_l'] == '0 0 -0.44654'
