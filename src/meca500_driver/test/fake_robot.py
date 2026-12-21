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
Test-only fake of the subset of mecademicpy.robot.Robot used by the driver (design D37).

It models controller *state*, not physics: activation, homing, simulation mode, errors,
safety stops, the connection watchdog and an advancing real-time timestamp. It reuses the
SDK's own status classes and exceptions so field names cannot drift from the real API.

Safety invariants are enforced here, independent of the test asserting them:
ActivateRobot() without simulation, and DeactivateSim() at all, raise AssertionError.
"""

import types

from mecademicpy.mx_robot_def import MxRobotSimulationMode as SimMode
from mecademicpy.robot_classes import (
    CommunicationError, InvalidStateError, RobotSafetyStatus, RobotStatus, RobotVersion,
    RtDataUpdateType, TimeoutException, TimestampedData)


class FakeRobot:
    """In-memory stand-in for mecademicpy.robot.Robot (asynchronous mode)."""

    def __init__(self, firmware='11.3.3', sim_mode=SimMode.MX_SIM_MODE_DISABLED,
                 activated=False, homed=False, error=False, safety_stop_mask=0):
        self.firmware = firmware
        self.status = RobotStatus(activation_state=activated, homing_state=homed,
                                  simulation_mode=sim_mode, error_status=error,
                                  end_of_block_status=True)
        self.safety = RobotSafetyStatus(stop_mask=safety_stop_mask)
        self.connected = False
        self.calls = []                 # names of every API call, in order
        self.connect_kwargs = None
        self.fail = {}                  # method name -> exception raised when called
        self.sim_confirms = True        # False: ActivateSim is accepted but never takes effect
        self.sim_reports = None         # report this mode instead of the requested one
        self.feedback_advances = True   # False: real-time timestamp frozen (stale data)
        self.stops_after_clear = True   # False: end-of-block never reported after ClearMotion
        self.monitoring_interval = None
        self.dropped_with_watchdog = False  # disconnected while the watchdog was enabled
        self.watchdog_off_delay = 0     # status reads before a watchdog disable takes effect
        self.watchdog_off_never = False  # the controller never applies the disable
        self._pending_off = None
        self._timestamp_us = 1_000_000

    # Helpers ---------------------------------------------------------------------------

    def _call(self, name, require_connection=True):
        self.calls.append(name)
        if name in self.fail:
            raise self.fail[name]
        if require_connection and not self.connected:
            raise CommunicationError(f'{name}: not connected')

    @staticmethod
    def _wait(condition, what):
        if not condition:
            raise TimeoutException(f'timeout waiting for {what}')

    # Connection ------------------------------------------------------------------------

    def Connect(self, address, enable_synchronous_mode=False, disconnect_on_exception=True,
                monitor_mode=False, timeout=1.0, set_rtc=None):
        self._call('Connect', require_connection=False)
        self.connect_kwargs = {
            'address': address, 'enable_synchronous_mode': enable_synchronous_mode,
            'disconnect_on_exception': disconnect_on_exception, 'monitor_mode': monitor_mode,
            'timeout': timeout, 'set_rtc': set_rtc}
        self.connected = True

    def IsConnected(self):
        return self.connected

    def Disconnect(self):
        self._call('Disconnect', require_connection=False)
        if self.connected and self.status.connection_watchdog_enabled:
            self.dropped_with_watchdog = True
        self.connected = False

    def AutoConnectionWatchdog(self, enable, timeout=0, message=None):
        self._call('AutoConnectionWatchdog')
        if enable or timeout > 0:
            self.status.connection_watchdog_enabled = True
            self._pending_off = None
        elif not self.watchdog_off_never:
            # Non-blocking like the real command: applied only after some later status reads.
            self._pending_off = self.watchdog_off_delay
            if self._pending_off == 0:
                self.status.connection_watchdog_enabled = False

    # Information -----------------------------------------------------------------------

    def GetRobotInfo(self):
        self._call('GetRobotInfo')
        return types.SimpleNamespace(version=RobotVersion.from_version_string(self.firmware))

    def GetStatusRobot(self, synchronous_update=False, timeout=None):
        self._call('GetStatusRobot')
        if self._pending_off:
            self._pending_off -= 1
            if self._pending_off == 0:
                self.status.connection_watchdog_enabled = False
        return self.status.copy()

    def GetSafetyStatus(self, synchronous_update=False, timeout=None):
        self._call('GetSafetyStatus')
        return self.safety.copy()

    def GetRtTargetJointPos(self, include_timestamp=False, synchronous_update=True, timeout=None):
        self._call('GetRtTargetJointPos')
        if self.feedback_advances:
            self._timestamp_us += 10_000
        data = TimestampedData(self._timestamp_us, [0.0] * 6,
                               RtDataUpdateType.MX_RT_DATA_UPDATE_TYPE_CYCLICAL)
        return data if include_timestamp else data.data

    def SetMonitoringInterval(self, t):
        self._call('SetMonitoringInterval')
        self.monitoring_interval = t

    # Simulation ------------------------------------------------------------------------

    def ActivateSim(self, mode=None):
        self._call('ActivateSim')
        if self.status.activation_state:
            raise InvalidStateError('ActivateSim requires a deactivated robot')
        if self.sim_confirms:
            self.status.simulation_mode = self.sim_reports or mode

    def WaitSimActivated(self, timeout=None):
        self._call('WaitSimActivated')
        self._wait(self.status.simulation_mode != SimMode.MX_SIM_MODE_DISABLED, 'simulation')

    def DeactivateSim(self):
        raise AssertionError('FAKE: the driver must never request DeactivateSim')

    # Activation and motion state -------------------------------------------------------

    def ActivateRobot(self):
        self._call('ActivateRobot')
        if self.status.simulation_mode == SimMode.MX_SIM_MODE_DISABLED:
            raise AssertionError('FAKE: activation without simulation would move a real arm')
        if not (self.status.error_status or self.safety.stop_mask):
            self.status.activation_state = True

    def WaitActivated(self, timeout=None):
        self._call('WaitActivated')
        self._wait(self.status.activation_state, 'activation')

    def Home(self):
        self._call('Home')
        if self.status.activation_state:
            self.status.homing_state = True

    def WaitHomed(self, timeout=None):
        self._call('WaitHomed')
        self._wait(self.status.homing_state, 'homing')

    def ClearMotion(self):
        self._call('ClearMotion')
        self.status.motion_cleared_status = True
        self.status.end_of_block_status = self.stops_after_clear

    def WaitMotionCleared(self, timeout=None):
        self._call('WaitMotionCleared')
        self._wait(self.status.motion_cleared_status, 'motion cleared')

    def DeactivateRobot(self):
        self._call('DeactivateRobot')
        self.status.activation_state = False
        self.status.homing_state = False

    def WaitDeactivated(self, timeout=None):
        self._call('WaitDeactivated')
        self._wait(not self.status.activation_state, 'deactivation')
