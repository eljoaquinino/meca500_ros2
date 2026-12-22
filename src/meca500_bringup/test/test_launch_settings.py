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

"""simulation.launch.py settings: YAML < launch argument precedence and validation (D28)."""

import importlib.util
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def load_launch_module():
    path = PACKAGE / 'launch' / 'simulation.launch.py'
    spec = importlib.util.spec_from_file_location('simulation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim = load_launch_module()
SHIPPED = yaml.safe_load((PACKAGE / 'config' / 'simulation.yaml').read_text())


def test_shipped_yaml_starts_rviz_and_sets_only_robot_ip():
    settings, parameters = sim.resolve(SHIPPED)
    assert settings == {'use_rviz': True}
    assert parameters == {'robot_ip': '192.168.0.100'}


@pytest.mark.parametrize('arg, expected', [('', True), ('false', False), ('False', False),
                                           ('true', True)])
def test_use_rviz_argument_overrides_yaml(arg, expected):
    assert sim.resolve(SHIPPED, use_rviz=arg)[0]['use_rviz'] is expected


def test_yaml_can_disable_rviz():
    data = {'launch': {'use_rviz': False}, 'meca500_driver': {'ros__parameters': {}}}
    assert sim.resolve(data)[0]['use_rviz'] is False
    assert sim.resolve(data, use_rviz='true')[0]['use_rviz'] is True


def test_robot_ip_argument_overrides_yaml():
    assert sim.resolve(SHIPPED, robot_ip='10.0.0.7')[1]['robot_ip'] == '10.0.0.7'


@pytest.mark.parametrize('data, kwargs, words', [
    ({'launch': {'use_rvz': True}, 'meca500_driver': {'ros__parameters': {}}}, {}, 'unknown'),
    ({'launch': {'use_rviz': 'yes'}, 'meca500_driver': {'ros__parameters': {}}}, {}, 'bool'),
    ({'recording': {}, 'meca500_driver': {'ros__parameters': {}}}, {}, 'unknown section'),
    ({'meca500_driver': {'robot_ip': '1.2.3.4'}}, {}, 'ros__parameters'),
    (SHIPPED, {'use_rviz': 'maybe'}, 'true or false'),
])
def test_invalid_settings_are_rejected(data, kwargs, words):
    with pytest.raises(ValueError, match=words):
        sim.resolve(data, **kwargs)
