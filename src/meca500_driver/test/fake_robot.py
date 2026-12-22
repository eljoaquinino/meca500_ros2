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
safety stops, the connection watchdog and the cyclic monitoring feed. It reuses the SDK's own
status, real-time data classes and exceptions so field names cannot drift from the real API.

Monitoring feed: while connected, a thread plays the SDK's callback thread. Every monitoring
interval it advances the controller timestamp, builds a RobotRtData snapshot the way the SDK
does at cycle end (optional fields not enabled are left disabled and zeroed) and calls the
registered on_end_of_cycle callback. Knobs simulate stale, repeated, gapped and incomplete feeds.

Safety invariants are enforced here, independent of the test asserting them:
ActivateRobot() without simulation, and DeactivateSim() at all, raise AssertionError.
"""

import threading
import time
import types

from mecademicpy.mx_robot_def import MX_ROBOT_CFG_DEFAULT_MONITORING_INTERVAL
from mecademicpy.mx_robot_def import MxRobotSimulationMode as SimMode
from mecademicpy.mx_robot_def import MxRobotStatusCode as StatusCode
from mecademicpy.robot_classes import (
    CommunicationError, InvalidStateError, RobotRtData, RobotSafetyStatus, RobotStatus,
    RobotVersion, TimeoutException)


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
        # Monitoring feed.
        self.joints_deg = [0.0] * 6     # measured (and target) joint position, degrees
        self.joint_vel_deg = [0.0] * 6  # measured joint velocity, deg/s
        self.cycles_running = True      # False: no cycles at all (silent feed)
        self.feedback_advances = True   # False: cycles continue, controller timestamp frozen
        self.skip_cycles = 0            # next cycle's timestamp jumps this many extra intervals
        self.withhold = set()           # status codes not sent even if enabled (incomplete)
        self.rt_monitoring = set()      # enabled optional fields (SetRealTimeMonitoring)
        self.rt_monitoring_ignored = False  # SetRealTimeMonitoring accepted but not applied
        self.rt_reads = 0               # GetRobotRtData calls (not in `calls`: too many)
        self.cycles = 0
        self._callbacks = None
        self._lock = threading.Lock()
        self._snapshot = RobotRtData(6)
        self._cycle_thread = None
        self.stops_after_clear = True   # False: end-of-block never reported after ClearMotion
        self.monitoring_interval = MX_ROBOT_CFG_DEFAULT_MONITORING_INTERVAL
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

        if self._callbacks is not None and self._callbacks.on_end_of_cycle is not None:
            self._cycle_thread = threading.Thread(target=self._cycle_loop, daemon=True)
            self._cycle_thread.start()

    def IsConnected(self):
        return self.connected

    def Disconnect(self):
        self._call('Disconnect', require_connection=False)
        if self.connected and self.status.connection_watchdog_enabled:
            self.dropped_with_watchdog = True
        self.connected = False
        # Like the SDK: the callback thread is stopped and joined before Disconnect returns.
        if self._cycle_thread is not None:
            self._cycle_thread.join(timeout=2.0)
            self._cycle_thread = None

    def RegisterCallbacks(self, callbacks, run_callbacks_in_separate_thread):
        self._call('RegisterCallbacks', require_connection=False)
        if self.connected:
            raise InvalidStateError('Callbacks cannot be set if already connected.')
        assert run_callbacks_in_separate_thread, 'FAKE: driver relies on a callback thread'
        self._callbacks = callbacks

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

    def SetMonitoringInterval(self, t):
        self._call('SetMonitoringInterval')
        self.monitoring_interval = t

    def SetRealTimeMonitoring(self, *events):
        self._call('SetRealTimeMonitoring')
        if not self.rt_monitoring_ignored:
            self.rt_monitoring = {StatusCode(e) for e in events}   # replaces, not cumulative

    def GetRealTimeMonitoring(self, timeout=None):
        self._call('GetRealTimeMonitoring')
        return sorted(self.rt_monitoring)

    def GetRobotRtData(self, synchronous_update=False, timeout=None):
        assert not synchronous_update, 'FAKE: feedback must read the cache, not query'
        if not self.connected:
            raise CommunicationError('GetRobotRtData: not connected')
        with self._lock:
            self.rt_reads += 1
            return self._snapshot.copy()

    # Monitoring feed -------------------------------------------------------------------

    def _cycle_loop(self):
        # Absolute schedule like the controller's clock: no drift from sleep overhead.
        next_cycle = time.monotonic()
        while self.connected:
            next_cycle += self.monitoring_interval
            time.sleep(max(0.0, next_cycle - time.monotonic()))
            if self.connected and self.cycles_running:
                self._cycle()
                self._callbacks.on_end_of_cycle()

    def _cycle(self):
        """Build the snapshot the SDK would hold after this cycle's CYCLE_END."""
        with self._lock:
            if self.feedback_advances:
                interval_us = round(self.monitoring_interval * 1e6)
                self._timestamp_us += interval_us * (1 + self.skip_cycles)
                self.skip_cycles = 0
            ts = self._timestamp_us
            rt = RobotRtData(6)
            rt.rt_target_joint_pos.update_from_data(ts, list(self.joints_deg))
            sent = self.rt_monitoring - self.withhold
            if StatusCode.MX_ST_RT_JOINT_POS in sent:
                rt.rt_joint_pos.update_from_data(ts, list(self.joints_deg))
            if StatusCode.MX_ST_RT_JOINT_VEL in sent:
                rt.rt_joint_vel.update_from_data(ts, list(self.joint_vel_deg))
            self._snapshot = rt
            self.cycles += 1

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
