# Copyright 2026 Joaquín A. Gómez
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Joaquín A. Gómez nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Check that the MoveIt configuration is self-consistent with the robot model."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

CONFIG = Path(get_package_share_directory('meca500_moveit_config')) / 'config'
JOINTS = [f'meca_axis_{i}' for i in range(1, 7)]


def load_yaml(name):
    return yaml.safe_load((CONFIG / name).read_text())


@pytest.fixture(scope='module')
def urdf():
    """Return the full model with the mock ros2_control block, as move_group sees it."""
    doc = xacro.process_file(
        str(CONFIG / 'Meca500_R4.urdf.xacro'),
        mappings={'initial_positions_file': str(CONFIG / 'initial_positions.yaml')})
    return ET.fromstring(doc.toxml())


@pytest.fixture(scope='module')
def limits(urdf):
    return {j.get('name'): (float(j.find('limit').get('lower')),
                            float(j.find('limit').get('upper')),
                            float(j.find('limit').get('velocity')))
            for j in urdf.findall('joint') if j.get('type') != 'fixed'}


def test_mock_hardware_is_the_only_backend(urdf):
    blocks = urdf.findall('ros2_control')
    assert len(blocks) == 1
    assert blocks[0].find('hardware/plugin').text.strip() == 'mock_components/GenericSystem'
    assert [j.get('name') for j in blocks[0].findall('joint')] == JOINTS


def test_controller_manager_config():
    cfg = load_yaml('ros2_controllers.yaml')
    assert cfg['controller_manager']['ros__parameters']['update_rate'] == 100
    assert cfg['meca_arm_controller']['ros__parameters']['joints'] == JOINTS
    assert (cfg['controller_manager']['ros__parameters']['meca_arm_controller']['type']
            == 'joint_trajectory_controller/JointTrajectoryController')
    assert (cfg['controller_manager']['ros__parameters']['joint_state_broadcaster']['type']
            == 'joint_state_broadcaster/JointStateBroadcaster')


def test_moveit_action_mapping():
    # The driver (phase 5) must serve this same action name and joint list.
    cfg = load_yaml('moveit_controllers.yaml')['moveit_simple_controller_manager']
    assert cfg['controller_names'] == ['meca_arm_controller']
    ctrl = cfg['meca_arm_controller']
    assert ctrl['type'] == 'FollowJointTrajectory'
    assert ctrl['action_ns'] == 'follow_joint_trajectory'
    assert ctrl['joints'] == JOINTS


def test_srdf_group_and_named_states(limits):
    srdf = ET.parse(CONFIG / 'Meca500_R4.srdf').getroot()
    chain = srdf.find("group[@name='meca_arm']/chain")
    assert (chain.get('base_link'), chain.get('tip_link')) == ('base_link', 'link_6')
    states = {s.get('name'): {j.get('name'): float(j.get('value')) for j in s.findall('joint')}
              for s in srdf.findall('group_state')}
    assert set(states) == {'zero', 'ready'}
    for name, state in states.items():
        assert list(state) == JOINTS, name
        for joint, value in state.items():
            lower, upper, _ = limits[joint]
            assert lower <= value <= upper, (name, joint)


def test_initial_positions_within_limits(limits):
    initial = load_yaml('initial_positions.yaml')['initial_positions']
    assert list(initial) == JOINTS
    for joint, value in initial.items():
        assert limits[joint][0] <= value <= limits[joint][1], joint


def test_joint_limits_do_not_exceed_model(limits):
    cfg = load_yaml('joint_limits.yaml')
    assert list(cfg['joint_limits']) == JOINTS
    for joint, props in cfg['joint_limits'].items():
        assert 0 < props['max_velocity'] <= limits[joint][2] + 1e-9, joint
        assert props['has_acceleration_limits'] is True and props['max_acceleration'] > 0


def test_kinematics_solver_for_group():
    cfg = load_yaml('kinematics.yaml')
    assert cfg['meca_arm']['kinematics_solver'] == 'kdl_kinematics_plugin/KDLKinematicsPlugin'


def test_moveit_configs_builder_loads():
    from moveit_configs_utils import MoveItConfigsBuilder
    moveit_config = MoveItConfigsBuilder(
        'Meca500_R4', package_name='meca500_moveit_config').to_moveit_configs()
    assert 'robot_description' in moveit_config.robot_description
    assert 'robot_description_semantic' in moveit_config.robot_description_semantic
    assert moveit_config.robot_description_kinematics['robot_description_kinematics']['meca_arm']
