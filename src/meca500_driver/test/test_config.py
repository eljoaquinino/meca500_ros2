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

"""Configuration is validated once and immutable (D28, D29)."""

import dataclasses

from meca500_driver.config import ConfigError, DriverConfig
import pytest


def test_defaults_are_valid():
    cfg = DriverConfig()
    assert cfg.robot_ip == '192.168.0.100'
    assert cfg.monitoring_interval_s == 0.01
    assert cfg.stale_timeout_s == 0.25


def test_frozen():
    with pytest.raises(dataclasses.FrozenInstanceError):
        DriverConfig().robot_ip = '10.0.0.1'


def test_from_mapping_accepts_ints_for_floats():
    assert DriverConfig.from_mapping({'command_timeout_s': 3}).command_timeout_s == 3.0


@pytest.mark.parametrize('values, words', [
    ({'robot_ip': 'robot.local'}, 'robot_ip'),
    ({'robot_ip': '::1'}, 'IPv4'),
    ({'command_timeout_s': 0.0}, 'command_timeout_s'),
    ({'home_timeout_s': float('nan')}, 'home_timeout_s'),
    ({'monitoring_interval_s': 2.0}, 'monitoring_interval_s'),
    ({'command_timeout_s': '5'}, 'expected float'),
    ({'command_timeout_s': True}, 'expected float'),
    ({'robot_ipp': '10.0.0.1'}, 'unknown'),
    ({'stale_timeout_s': 0.015}, 'stale_timeout_s'),              # < 2 monitoring intervals
    ({'stale_timeout_s': 0.5, 'monitoring_interval_s': 0.3}, 'stale_timeout_s'),
])
def test_invalid_values_are_rejected(values, words):
    with pytest.raises(ConfigError, match=words):
        DriverConfig.from_mapping(values)
