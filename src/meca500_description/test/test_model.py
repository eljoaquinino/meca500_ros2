# Copyright 2026 Joaquín A. Gómez
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Check the expanded Meca500 R4 model: chain, joint order, axes, limits, meshes."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro

PACKAGE_DIR = Path(__file__).resolve().parents[1]
JOINTS = [f'meca_axis_{i}' for i in range(1, 7)]

# name: (axis, lower_rad, upper_rad, max_velocity_rad_s). Values as imported from the fork;
# they are not yet checked against the Mecademic datasheet (see docs/provenance.md).
EXPECTED = {
    'meca_axis_1': ('0 0 1', -3.05, 3.05, 3.926),
    'meca_axis_2': ('0 1 0', -1.22, 1.57, 3.926),
    'meca_axis_3': ('0 1 0', -2.35, 1.22, 3.926),
    'meca_axis_4': ('0 0 1', -2.96, 2.96, 6.108),
    'meca_axis_5': ('0 1 0', -2.00, 2.00, 6.108),
    'meca_axis_6': ('0 0 1', -6.28, 6.28, 8.726),
}


@pytest.fixture(scope='module')
def robot():
    """Return the root element of the model expanded from the top-level Xacro."""
    doc = xacro.process_file(str(PACKAGE_DIR / 'urdf' / 'meca500.urdf.xacro'))
    return ET.fromstring(doc.toxml())


def test_robot_name(robot):
    assert robot.get('name') == 'Meca500_R4'


def test_actuated_joints_and_order(robot):
    moving = [j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed']
    assert moving == JOINTS


def test_kinematic_chain(robot):
    parent_of = {j.find('child').get('link'): j.find('parent').get('link')
                 for j in robot.findall('joint')}
    chain = ['link_6']
    while chain[-1] in parent_of:
        chain.append(parent_of[chain[-1]])
    assert chain[::-1] == ['world', 'base_link'] + [f'link_{i}' for i in range(1, 7)]


@pytest.mark.parametrize('name', JOINTS)
def test_joint_axis_and_limits(robot, name):
    joint = next(j for j in robot.findall('joint') if j.get('name') == name)
    axis, lower, upper, velocity = EXPECTED[name]
    assert joint.get('type') == 'revolute'
    assert joint.find('axis').get('xyz') == axis
    limit = joint.find('limit')
    assert float(limit.get('lower')) == pytest.approx(lower)
    assert float(limit.get('upper')) == pytest.approx(upper)
    assert float(limit.get('velocity')) == pytest.approx(velocity)


def test_every_link_has_collision_geometry(robot):
    for link in robot.findall('link'):
        if link.get('name') != 'world':
            assert link.find('collision') is not None, link.get('name')


def test_referenced_meshes_exist(robot):
    prefix = 'package://meca500_description/'
    meshes = [m.get('filename') for m in robot.iter('mesh')]
    assert len(meshes) == 7
    for filename in meshes:
        assert filename.startswith(prefix)
        assert (PACKAGE_DIR / filename[len(prefix):]).is_file(), filename


def test_no_hardware_plugin_reference(robot):
    # The hardware package is excluded; a ros2_control block here would dangle.
    assert robot.find('ros2_control') is None
