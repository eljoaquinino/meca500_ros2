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

"""
Driver configuration: defaults, validation, and immutability (design D28, D29).

Values come from ROS parameters (config/driver.yaml plus launch overrides), are validated once
at startup, and stay fixed for the driver's lifetime. Changing a value requires a restart.
"""

import dataclasses
import ipaddress
import math


class ConfigError(ValueError):
    """A configuration value is missing, of the wrong type or out of range."""


@dataclasses.dataclass(frozen=True)
class DriverConfig:
    """Validated, read-only driver settings. Times are in seconds."""

    # Controller address. Default from the Meca500 manual; override per installation.
    robot_ip: str = '192.168.0.100'
    # TCP connection attempt (mecademicpy Connect timeout).
    connect_timeout_s: float = 5.0
    # Bound for one synchronous query or short state change (status, sim, clear, deactivate).
    command_timeout_s: float = 5.0
    # Bounds for activation and homing (mecademicpy defaults for Meca500: 30 s and 40 s).
    activate_timeout_s: float = 30.0
    home_timeout_s: float = 40.0
    # Monitoring period requested from the controller (D18: 100 Hz target).
    monitoring_interval_s: float = 0.01
    # Startup requires new measured joint samples (advancing controller timestamp) within this.
    fresh_data_timeout_s: float = 1.0
    # Feedback is stale once no new measured sample has arrived for this long (READY -> FAULT).
    stale_timeout_s: float = 0.25

    def __post_init__(self):
        """Reject invalid values; the dataclass is frozen afterwards."""
        try:
            address = ipaddress.ip_address(self.robot_ip)
        except ValueError as e:
            raise ConfigError(f'robot_ip: {e}') from None
        if address.version != 4:
            raise ConfigError('robot_ip: the controller uses IPv4')
        for field in dataclasses.fields(self):
            if field.name.endswith('_s'):
                value = getattr(self, field.name)
                if not math.isfinite(value) or value <= 0.0:
                    raise ConfigError(f'{field.name}: must be finite and > 0, got {value}')
        # Range accepted by SetMonitoringInterval per the programming manual.
        if not 0.001 <= self.monitoring_interval_s <= 1.0:
            raise ConfigError('monitoring_interval_s: must be within [0.001, 1.0]')
        # At least two intervals, so a single late cycle is not reported as stale feedback.
        if self.stale_timeout_s < 2.0 * self.monitoring_interval_s:
            raise ConfigError('stale_timeout_s: must be >= 2 * monitoring_interval_s')

    @classmethod
    def defaults(cls):
        """Return the default values as a plain dict (used to declare ROS parameters)."""
        return {f.name: f.default for f in dataclasses.fields(cls)}

    @classmethod
    def from_mapping(cls, values):
        """Build a config from a mapping, rejecting unknown keys and wrong types."""
        known = cls.defaults()
        unknown = set(values) - set(known)
        if unknown:
            raise ConfigError(f'unknown setting(s): {", ".join(sorted(unknown))}')
        merged = dict(known)
        for name, value in values.items():
            expected = type(known[name])
            if expected is float and isinstance(value, int) and not isinstance(value, bool):
                value = float(value)
            if type(value) is not expected:
                raise ConfigError(
                    f'{name}: expected {expected.__name__}, got {type(value).__name__}')
            merged[name] = value
        return cls(**merged)
