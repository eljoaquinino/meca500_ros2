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
Controller connection: verified simulation startup and orderly shutdown (D03, D04, D30, D31).

All public methods are blocking and must be called from the driver's single command worker
(D22). Every wait is bounded by DriverConfig. This module issues no motion commands.

Feedback (D16): the SDK calls _on_cycle on its own callback thread at the end of every
monitoring cycle. It only reads the SDK's cached snapshot (nothing is sent to the controller)
and hands the measured joint position and velocity to the FeedbackMonitor.

Safety rule: ActivateRobot() is sent only after a fresh status read, taken immediately
before it, reports MX_SIM_MODE_REAL_TIME. DeactivateSim() is never sent.
"""

import contextlib
import dataclasses
import logging
import time

from meca500_driver.feedback import FeedbackMonitor
from mecademicpy.mx_robot_def import MxRobotSimulationMode as SimMode
from mecademicpy.mx_robot_def import MxRobotStatusCode as StatusCode
from mecademicpy.robot_classes import MecademicException, RobotCallbacks, SetRtcMode

# Below this firmware the status reports simulation only as on/off (legacy format), so
# real-time cannot be told apart from fast simulation. mecademicpy enables the JSON status,
# which carries the MxRobotSimulationMode value, from 11.1.5.
MIN_FIRMWARE = (11, 1, 5)

# Optional cyclic data the driver needs (off by default): measured joint position (2210,
# degrees) and velocity (2212, deg/s). SetRealTimeMonitoring replaces the enabled set.
RT_MONITORING = (StatusCode.MX_ST_RT_JOINT_POS, StatusCode.MX_ST_RT_JOINT_VEL)

# Startup requires this many new samples after monitoring is configured: the feed is moving.
FRESH_SAMPLES_REQUIRED = 2


class InitError(RuntimeError):
    """Initialization did not reach a verified ready state."""


class ResetRequired(InitError):
    """The controller reports an error or safety stop; an operator must reset it (D04)."""


class StartupRefused(InitError):
    """The controller state does not allow a verified simulation startup (D03)."""


class InitAborted(InitError):
    """Shutdown was requested while initializing."""


@dataclasses.dataclass
class ShutdownReport:
    """Outcome of shutdown(). `clean` is False if any step failed or was unconfirmed."""

    clean: bool = True
    messages: list = dataclasses.field(default_factory=list)

    def problem(self, message):
        """Record a failed or unconfirmed step."""
        self.clean = False
        self.messages.append(message)


def default_robot_factory():
    """Create the real SDK object (imported lazily so tests never need it)."""
    from mecademicpy.robot import Robot
    return Robot()


class RobotConnection:
    """Owns one mecademicpy Robot in control mode, in asynchronous mode."""

    def __init__(self, config, robot_factory=default_robot_factory, logger=None, feedback=None):
        self._cfg = config
        self._factory = robot_factory
        self._log = logger or logging.getLogger(__name__)
        self.feedback = feedback or FeedbackMonitor(config.monitoring_interval_s)
        self._cycle_errors = 0
        self._robot = None
        self._activation_sent = False   # this driver issued ActivateRobot in this session
        self._watchdog_enabled = False  # this driver enabled the connection watchdog

    # Startup ---------------------------------------------------------------------------

    def initialize(self, abort):
        """
        Connect and bring the controller to activated, homed, real-time simulation.

        Raises an InitError subclass on any refusal or failure. `abort` is a threading.Event
        checked between steps. Call shutdown() afterwards in every case.
        """
        cfg = self._cfg
        with self._step(abort, f'connect to {cfg.robot_ip} (is MecaPortal in monitoring mode?)'):
            self._robot = self._factory()
            # Feedback arrives on the SDK's own callback thread (must be registered before
            # Connect); the command worker never blocks it.
            callbacks = RobotCallbacks()
            callbacks.on_end_of_cycle = self._on_cycle
            self._robot.RegisterCallbacks(callbacks, run_callbacks_in_separate_thread=True)
            # Control mode, asynchronous; keep the controller clock; let our shutdown, not the
            # SDK, decide what to do after a failed call.
            self._robot.Connect(address=cfg.robot_ip, enable_synchronous_mode=False,
                                disconnect_on_exception=False, monitor_mode=False,
                                timeout=cfg.connect_timeout_s, set_rtc=SetRtcMode.DONT_SET_RTC)
        robot = self._robot

        # 1. Inspect before changing anything.
        with self._step(abort, 'read firmware version'):
            version = robot.GetRobotInfo().version
        if not version.is_at_least(*MIN_FIRMWARE):
            raise StartupRefused(
                f'firmware {version} cannot report the simulation type; '
                f'need >= {".".join(map(str, MIN_FIRMWARE))} to verify real-time simulation')
        status = self._check_no_reset_required(abort)
        if status.activation_state:
            raise StartupRefused(
                'robot is already activated; deactivate it (MecaPortal, control mode) and retry')
        if status.simulation_mode == SimMode.MX_SIM_MODE_FAST:
            raise StartupRefused('fast simulation is active; switch to real-time or disable '
                                 'simulation in MecaPortal and retry')
        if status.simulation_mode not in (SimMode.MX_SIM_MODE_DISABLED,
                                          SimMode.MX_SIM_MODE_REAL_TIME):
            raise StartupRefused(f'unrecognized simulation mode {status.simulation_mode!r}')

        # 2. Watchdog first, so any later loss of contact stops the controller (D31).
        with self._step(abort, 'enable connection watchdog'):
            robot.AutoConnectionWatchdog(True)
            self._watchdog_enabled = True

        # 3. Real-time simulation, requested explicitly (not via the persistent default).
        if status.simulation_mode == SimMode.MX_SIM_MODE_DISABLED:
            with self._step(abort, 'real-time simulation not confirmed'):
                robot.ActivateSim(SimMode.MX_SIM_MODE_REAL_TIME)
                robot.WaitSimActivated(timeout=cfg.command_timeout_s)

        # 4. Positive verification from a fresh read, immediately before activation.
        status = self._check_no_reset_required(abort)
        self._require_real_time(status)
        with self._step(abort, 'activation'):
            self._activation_sent = True
            robot.ActivateRobot()
            robot.WaitActivated(timeout=cfg.activate_timeout_s)
        with self._step(abort, 'homing'):
            robot.Home()
            robot.WaitHomed(timeout=cfg.home_timeout_s)
        # Activation restores the default monitoring interval, so set it afterwards.
        with self._step(abort, 'configure monitoring'):
            robot.SetMonitoringInterval(cfg.monitoring_interval_s)
            robot.SetRealTimeMonitoring(*RT_MONITORING)

        # 5. Final verification of the whole ready state.
        status = self._check_no_reset_required(abort)
        self._require_real_time(status)
        if not (status.activation_state and status.homing_state):
            raise InitError(f'not activated and homed after startup: {status}')
        if not status.connection_watchdog_enabled:
            raise InitError('controller does not report the connection watchdog as enabled')
        with self._step(abort, 'read real-time monitoring settings'):
            enabled = set(robot.GetRealTimeMonitoring(timeout=cfg.command_timeout_s))
        missing = [code.name for code in RT_MONITORING if code not in enabled]
        if missing:
            raise InitError(f'controller did not enable real-time monitoring of {missing}')
        self._wait_fresh_data(abort)
        self._log.info(f'controller ready: firmware {version}, {status}')

    def _check_no_reset_required(self, abort):
        with self._step(abort, 'read status'):
            status = self._robot.GetStatusRobot(synchronous_update=True,
                                                timeout=self._cfg.command_timeout_s)
            safety = self._robot.GetSafetyStatus(synchronous_update=True,
                                                 timeout=self._cfg.command_timeout_s)
        if status.error_status:
            raise ResetRequired(f'controller error {status.error_code} '
                                f'"{status.error_msg or ""}"; reset it in MecaPortal and retry')
        if safety.stop_mask:
            raise ResetRequired(f'safety stop active or awaiting reset (mask '
                                f'0x{safety.stop_mask:x}); reset it in MecaPortal and retry')
        return status

    @staticmethod
    def _require_real_time(status):
        if status.simulation_mode != SimMode.MX_SIM_MODE_REAL_TIME:
            raise StartupRefused(f'simulation mode is {SimMode(status.simulation_mode).name}, '
                                 f'expected {SimMode.MX_SIM_MODE_REAL_TIME.name}')

    def _wait_fresh_data(self, abort):
        """Require new measured samples through the real feedback path, not a cached value."""
        target = self.feedback.new_count + FRESH_SAMPLES_REQUIRED
        if self.feedback.wait_new(target, self._cfg.fresh_data_timeout_s, abort):
            return
        if abort.is_set():
            raise InitAborted('shutdown requested before: fresh joint feedback')
        raise InitError(f'no fresh measured joint feedback within '
                        f'{self._cfg.fresh_data_timeout_s} s')

    # Feedback (SDK callback thread) ----------------------------------------------------

    def _on_cycle(self):
        """
        End of one monitoring cycle: pass the measured position and velocity to the monitor.

        GetRobotRtData returns the SDK's atomic per-cycle snapshot; in it, an optional field the
        controller did not send this cycle is disabled and zeroed, so it must never be used.
        Must not raise: an exception would end the SDK's callback thread.
        """
        robot = self._robot
        if robot is None:
            return
        try:
            rt = robot.GetRobotRtData(synchronous_update=False)
            pos, vel = rt.rt_joint_pos, rt.rt_joint_vel
            if pos.enabled and vel.enabled and pos.timestamp == vel.timestamp:
                self.feedback.accept(pos.timestamp, pos.data, vel.data)
            else:
                self.feedback.accept(pos.timestamp, None, None)  # counted as incomplete
        except Exception as e:  # noqa: B902 - keep the SDK thread alive; staleness will show
            self._cycle_errors += 1
            if self._cycle_errors == 1:
                self._log.error(f'feedback callback failed (further errors not logged): {e!r}')

    @contextlib.contextmanager
    def _step(self, abort, what):
        if abort.is_set():
            raise InitAborted(f'shutdown requested before: {what}')
        try:
            yield
        except MecademicException as e:
            raise InitError(f'{what}: {e}') from e

    # Shutdown --------------------------------------------------------------------------

    def shutdown(self):
        """
        Leave the controller with no pending work, deactivated, and disconnected (D30).

        Never requests DeactivateSim. Only deactivates a robot this driver activated. Each
        step runs even if an earlier one failed; failures are reported, never hidden.
        """
        report = ShutdownReport()
        robot = self._robot
        if robot is None:
            return report
        if not robot.IsConnected():
            if self._activation_sent:
                report.problem('connection lost while activated: stop and controller state '
                               'unconfirmed')
            self._robot = None
            return report
        cfg = self._cfg
        try:
            status = robot.GetStatusRobot(synchronous_update=True,
                                          timeout=cfg.command_timeout_s)
            if self._activation_sent and status.activation_state:
                if status.homing_state:
                    robot.ClearMotion()
                    robot.WaitMotionCleared(timeout=cfg.command_timeout_s)
                    if not self._wait_stopped():
                        report.problem('stop unconfirmed: no end-of-block after ClearMotion')
                robot.DeactivateRobot()
                robot.WaitDeactivated(timeout=cfg.command_timeout_s)
                status = robot.GetStatusRobot(synchronous_update=True,
                                              timeout=cfg.command_timeout_s)
                if status.activation_state:
                    report.problem('deactivation unconfirmed')
            elif status.activation_state:
                self._log.info('leaving robot activated: this driver did not activate it')
        except MecademicException as e:
            report.problem(f'shutdown step failed: {e}')
        finally:
            # Disable the watchdog, and confirm the controller applied it, before closing so a
            # deliberate disconnect is not reported as a dropped connection.
            if self._watchdog_enabled:
                try:
                    robot.AutoConnectionWatchdog(False, 0)
                    self._watchdog_enabled = False
                    # The disable is non-blocking: closing the sockets before the controller
                    # has applied it raises a connection-dropped safety stop. Wait for it.
                    if not self._wait_watchdog_off():
                        report.problem('watchdog still enabled after disable request: '
                                       'disconnecting anyway (connection-dropped safety stop '
                                       'possible)')
                except MecademicException as e:
                    report.problem(f'could not disable watchdog: {e}')
            try:
                robot.Disconnect()
            except MecademicException as e:
                report.problem(f'disconnect failed: {e}')
            self._robot = None
            self._activation_sent = False
        return report

    def _wait_watchdog_off(self):
        """Poll fresh status until the controller reports the watchdog disabled, or timeout."""
        deadline = time.monotonic() + self._cfg.command_timeout_s
        while True:
            status = self._robot.GetStatusRobot(synchronous_update=True,
                                                timeout=self._cfg.command_timeout_s)
            if not status.connection_watchdog_enabled:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(self._cfg.monitoring_interval_s)

    def _wait_stopped(self):
        """Poll fresh status until end-of-block (not moving, queue empty) or timeout."""
        deadline = time.monotonic() + self._cfg.command_timeout_s
        while True:
            status = self._robot.GetStatusRobot(synchronous_update=True,
                                                timeout=self._cfg.command_timeout_s)
            if status.end_of_block_status:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(self._cfg.monitoring_interval_s)
