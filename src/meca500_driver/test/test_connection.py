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

"""Startup and shutdown policy (D03, D04, D30, D31) exercised against the fake controller."""

import math
import threading

from fake_robot import FakeRobot
from meca500_driver.config import DriverConfig
from meca500_driver.connection import (
    InitAborted, InitError, ResetRequired, RobotConnection, StartupRefused)
from mecademicpy.mx_robot_def import MxRobotSimulationMode as SimMode
from mecademicpy.mx_robot_def import MxRobotStatusCode as StatusCode
from mecademicpy.robot_classes import CommunicationError, SetRtcMode, TimeoutException
import pytest

REAL_TIME = SimMode.MX_SIM_MODE_REAL_TIME
FAST = SimMode.MX_SIM_MODE_FAST
# Short bounds so failure paths finish quickly. The fresh-data bound must allow a few real
# 10 ms cycles of the fake's feed thread.
CONFIG = DriverConfig(robot_ip='10.0.0.5', command_timeout_s=0.05, fresh_data_timeout_s=0.5)

STARTUP = ['RegisterCallbacks', 'Connect', 'GetRobotInfo', 'GetStatusRobot', 'GetSafetyStatus',
           'AutoConnectionWatchdog', 'ActivateSim', 'WaitSimActivated',
           'GetStatusRobot', 'GetSafetyStatus',            # verified right before activation
           'ActivateRobot', 'WaitActivated', 'Home', 'WaitHomed',
           'SetMonitoringInterval', 'SetRealTimeMonitoring',
           'GetStatusRobot', 'GetSafetyStatus',            # final verification
           'GetRealTimeMonitoring']
SHUTDOWN = ['GetStatusRobot', 'ClearMotion', 'WaitMotionCleared', 'GetStatusRobot',
            'DeactivateRobot', 'WaitDeactivated', 'GetStatusRobot',
            'AutoConnectionWatchdog', 'GetStatusRobot', 'Disconnect']


def make(robot):
    return RobotConnection(CONFIG, robot_factory=lambda: robot)


def initialize(conn):
    conn.initialize(abort=threading.Event())


# Startup: success -------------------------------------------------------------------------

def test_startup_from_deactivated_enables_real_time_sim_then_activates_and_homes():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    assert robot.calls == STARTUP
    s = robot.status
    assert (s.activation_state, s.homing_state, s.simulation_mode) == (True, True, REAL_TIME)
    assert s.connection_watchdog_enabled
    assert robot.monitoring_interval == CONFIG.monitoring_interval_s
    # Exactly the measured position and velocity are enabled (the set is replaced, not added).
    assert robot.rt_monitoring == {StatusCode.MX_ST_RT_JOINT_POS, StatusCode.MX_ST_RT_JOINT_VEL}
    # Ready only after new samples arrived through the real feedback path.
    assert conn.feedback.new_count >= 2
    conn.shutdown()


def test_connect_uses_control_mode_async_no_rtc_change_and_no_auto_disconnect():
    robot = FakeRobot()
    initialize(make(robot))
    assert robot.connect_kwargs == {
        'address': '10.0.0.5', 'enable_synchronous_mode': False,
        'disconnect_on_exception': False, 'monitor_mode': False,
        'timeout': CONFIG.connect_timeout_s, 'set_rtc': SetRtcMode.DONT_SET_RTC}


def test_real_time_sim_already_enabled_is_accepted_without_reissuing_it():
    robot = FakeRobot(sim_mode=REAL_TIME)
    initialize(make(robot))
    assert 'ActivateSim' not in robot.calls
    assert robot.status.homing_state


# Startup: refusals before any change ------------------------------------------------------

@pytest.mark.parametrize('kwargs, error, words', [
    ({'error': True}, ResetRequired, 'reset'),
    ({'safety_stop_mask': 0x40}, ResetRequired, 'reset'),
    ({'activated': True, 'sim_mode': REAL_TIME}, StartupRefused, 'already activated'),
    ({'activated': True, 'homed': True, 'sim_mode': REAL_TIME}, StartupRefused,
     'already activated'),
    ({'sim_mode': FAST}, StartupRefused, 'fast'),
    ({'firmware': '11.1.4'}, StartupRefused, 'firmware'),
    ({'firmware': '9.3.0'}, StartupRefused, 'firmware'),
])
def test_startup_refuses_and_changes_nothing(kwargs, error, words):
    robot = FakeRobot(**kwargs)
    conn = make(robot)
    with pytest.raises(error, match=words):
        initialize(conn)
    mutations = {'AutoConnectionWatchdog', 'ActivateSim', 'ActivateRobot', 'Home',
                 'SetMonitoringInterval', 'SetRealTimeMonitoring', 'ClearMotion',
                 'DeactivateRobot'}
    assert not mutations & set(robot.calls)
    # Shutdown after a refusal only disconnects: it leaves the controller as it found it.
    report = conn.shutdown()
    assert report.clean, report.messages
    assert robot.calls[-2:] == ['GetStatusRobot', 'Disconnect']
    assert robot.status.activation_state == kwargs.get('activated', False)


def test_connection_failure_mentions_monitoring_mode():
    robot = FakeRobot()
    robot.fail['Connect'] = CommunicationError('refused')
    with pytest.raises(InitError, match='monitoring mode'):
        initialize(make(robot))


# Startup: simulation must be positively verified before activation ------------------------

def test_unconfirmed_sim_never_activates():
    robot = FakeRobot()
    robot.sim_confirms = False
    with pytest.raises(InitError, match='simulation'):
        initialize(make(robot))
    assert 'ActivateRobot' not in robot.calls


def test_sim_reported_as_fast_after_request_never_activates():
    robot = FakeRobot()
    robot.sim_reports = FAST
    with pytest.raises(StartupRefused, match='REAL_TIME'):
        initialize(make(robot))
    assert 'ActivateRobot' not in robot.calls


def test_sim_lost_between_verification_and_activation_never_activates():
    robot = FakeRobot()
    real_status = robot.GetStatusRobot
    reads = []

    def status(**kw):
        reads.append(1)
        if len(reads) == 2:          # the verification immediately before ActivateRobot
            robot.status.simulation_mode = SimMode.MX_SIM_MODE_DISABLED
        return real_status(**kw)
    robot.GetStatusRobot = status
    with pytest.raises(StartupRefused):
        initialize(make(robot))
    assert 'ActivateRobot' not in robot.calls


# Startup: feedback must be fresh, measured and complete -----------------------------------

def test_repeated_timestamps_fail_startup():
    robot = FakeRobot()
    robot.feedback_advances = False      # cycles keep coming, but nothing new
    conn = make(robot)
    with pytest.raises(InitError, match='fresh'):
        initialize(conn)
    assert conn.feedback.new_count <= 1  # at most the first sample, never a repeat
    conn.shutdown()


def test_silent_feed_fails_startup():
    robot = FakeRobot()
    robot.cycles_running = False
    conn = make(robot)
    with pytest.raises(InitError, match='fresh'):
        initialize(conn)
    assert conn.feedback.new_count == 0
    conn.shutdown()


def test_cycles_without_velocity_are_incomplete_and_fail_startup():
    robot = FakeRobot()
    robot.withhold = {StatusCode.MX_ST_RT_JOINT_VEL}
    conn = make(robot)
    with pytest.raises(InitError, match='fresh'):
        initialize(conn)
    assert conn.feedback.new_count == 0
    assert conn.feedback.take_stats().incomplete > 0
    conn.shutdown()


def test_real_time_monitoring_not_applied_fails_startup():
    robot = FakeRobot()
    robot.rt_monitoring_ignored = True
    conn = make(robot)
    with pytest.raises(InitError, match='real-time monitoring'):
        initialize(conn)
    conn.shutdown()


def test_feedback_is_measured_joint_data_in_radians():
    robot = FakeRobot()
    robot.joints_deg = [10.0, -20.0, 30.0, -40.0, 50.0, -60.0]
    robot.joint_vel_deg = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    samples = []
    conn = make(robot)
    conn.feedback._listener = samples.append
    initialize(conn)
    conn.shutdown()
    last = samples[-1]
    assert last.position_rad == pytest.approx([math.radians(d) for d in robot.joints_deg])
    assert last.velocity_rad_s == pytest.approx([math.radians(d) for d in robot.joint_vel_deg])
    stamps = [s.controller_time_us for s in samples]
    assert stamps == sorted(set(stamps))             # strictly increasing: no repeats


def test_feedback_callback_errors_do_not_escape_to_the_sdk_thread():
    robot = FakeRobot()
    conn = make(robot)
    conn.feedback._listener = lambda sample: 1 / 0
    initialize(conn)                                 # samples are still counted as new
    conn.shutdown()
    assert conn._cycle_errors > 0


def test_no_feedback_reaches_the_monitor_after_shutdown():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    conn.shutdown()
    count = conn.feedback.new_count
    threading.Event().wait(0.05)
    assert conn.feedback.new_count == count


# Startup: failures after changes ----------------------------------------------------------


def test_homing_timeout_fails_startup_and_shutdown_deactivates():
    robot = FakeRobot()
    robot.fail['WaitHomed'] = TimeoutException('homing')
    conn = make(robot)
    with pytest.raises(InitError, match='homing'):
        initialize(conn)
    report = conn.shutdown()
    assert report.clean, report.messages
    assert not robot.status.activation_state
    assert not robot.dropped_with_watchdog


def test_abort_between_steps_stops_initialization():
    robot = FakeRobot()
    abort = threading.Event()
    abort.set()
    with pytest.raises(InitAborted):
        make(robot).initialize(abort=abort)
    assert 'ActivateRobot' not in robot.calls


# Shutdown ---------------------------------------------------------------------------------

def test_orderly_shutdown_clears_deactivates_disables_watchdog_and_keeps_sim():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    robot.calls.clear()
    report = conn.shutdown()
    assert report.clean, report.messages
    assert robot.calls == SHUTDOWN
    assert not robot.connected
    assert not robot.dropped_with_watchdog          # watchdog off before disconnect
    assert robot.status.simulation_mode == REAL_TIME  # never DeactivateSim (D30)


def test_shutdown_waits_until_controller_applies_watchdog_disable():
    robot = FakeRobot()
    robot.watchdog_off_delay = 3    # the disable takes effect only after three status reads
    conn = make(robot)
    initialize(conn)
    report = conn.shutdown()
    assert report.clean, report.messages
    assert not robot.dropped_with_watchdog


def test_shutdown_reports_watchdog_disable_never_confirmed():
    robot = FakeRobot()
    robot.watchdog_off_never = True
    conn = make(robot)
    initialize(conn)
    report = conn.shutdown()
    assert not report.clean
    assert any('watchdog' in m for m in report.messages)
    assert not robot.connected      # still disconnects


def test_shutdown_reports_unconfirmed_stop():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    robot.stops_after_clear = False
    report = conn.shutdown()
    assert not report.clean
    assert any('stop' in m for m in report.messages)
    assert not robot.connected                      # still disconnects


def test_shutdown_after_lost_connection_reports_unknown_state():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    robot.connected = False
    report = conn.shutdown()
    assert not report.clean
    assert any('unconfirmed' in m for m in report.messages)


def test_shutdown_continues_after_command_failure():
    robot = FakeRobot()
    conn = make(robot)
    initialize(conn)
    robot.fail['DeactivateRobot'] = CommunicationError('lost')
    report = conn.shutdown()
    assert not report.clean
    assert robot.calls[-3:] == ['AutoConnectionWatchdog', 'GetStatusRobot', 'Disconnect']


def test_shutdown_without_initialize_is_a_no_op():
    report = make(FakeRobot()).shutdown()
    assert report.clean
