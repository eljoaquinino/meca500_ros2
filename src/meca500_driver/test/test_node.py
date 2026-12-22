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

"""Driver node with the fake controller: states, joint states, staleness, faults, config."""

import math
import time

from fake_robot import FakeRobot
from meca500_driver.node import (
    JOINT_STATES_TOPIC, Meca500Driver, STALE_CHECK_PERIOD_S, STATE_QOS, STATE_TOPIC)
from meca500_driver.state import DriverState
from mecademicpy.mx_robot_def import MxRobotStatusCode as StatusCode
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINTS = [f'meca_axis_{i}' for i in range(1, 7)]

# Deep queue so the test sees every transition; the driver itself keeps only the latest.
HISTORY_QOS = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


class Harness:
    """Driver node plus a subscriber node on one executor."""

    def __init__(self, robot, overrides=None):
        self.robot = robot
        self.driver = Meca500Driver(robot_factory=lambda: robot,
                                    parameter_overrides=overrides or [])
        self.listener = rclpy.create_node('state_listener')
        self.seen = []
        self.listener.create_subscription(
            String, STATE_TOPIC, lambda m: self.seen.append(m.data), HISTORY_QOS)
        self.joints = []
        self.listener.create_subscription(
            JointState, JOINT_STATES_TOPIC, self.joints.append, 1000)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.driver)
        self.executor.add_node(self.listener)

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not condition():
            self.executor.spin_once(timeout_sec=0.05)
        assert condition(), f'condition not met; states seen: {self.seen}'

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def ready(self):
        self.spin_until(lambda: self.driver.state is DriverState.READY)
        self.spin_until(lambda: self.joints)

    def close(self):
        clean = self.driver.request_shutdown(timeout=5.0)
        self.spin_until(lambda: self.seen and self.seen[-1] == 'DISCONNECTED')
        self.executor.shutdown()
        self.driver.destroy_node()
        self.listener.destroy_node()
        return clean


def test_startup_reaches_ready_and_shutdown_publishes_disconnected(ros):
    h = Harness(FakeRobot())
    h.spin_until(lambda: h.driver.state is DriverState.READY)
    assert h.close()
    # Depth-one transient-local: the listener may join after DISCONNECTED/INITIALIZING.
    assert h.seen[-2:] == ['READY', 'DISCONNECTED']
    assert not h.robot.status.activation_state
    assert not h.robot.connected


def test_late_subscriber_receives_latest_state(ros):
    h = Harness(FakeRobot())
    h.spin_until(lambda: h.driver.state is DriverState.READY)
    late = []
    node = rclpy.create_node('late_listener')
    node.create_subscription(String, STATE_TOPIC, lambda m: late.append(m.data), STATE_QOS)
    h.executor.add_node(node)
    h.spin_until(lambda: late == ['READY'])
    h.executor.remove_node(node)
    node.destroy_node()
    assert h.close()


def test_reset_required_ends_in_fault_without_activation(ros):
    h = Harness(FakeRobot(error=True))
    h.spin_until(lambda: h.driver.state is DriverState.FAULT)
    assert 'reset' in h.driver._state.reason
    assert h.close()                       # clean: nothing was changed, just disconnected
    assert 'ActivateRobot' not in h.robot.calls
    assert h.seen[-2:] == ['FAULT', 'DISCONNECTED']


def test_parameters_are_applied_and_read_only(ros):
    h = Harness(FakeRobot(), overrides=[Parameter('robot_ip', value='10.1.2.3'),
                                        Parameter('command_timeout_s', value=2)])
    assert h.driver.config.robot_ip == '10.1.2.3'
    assert h.driver.config.command_timeout_s == 2.0
    h.spin_until(lambda: h.driver.state is DriverState.READY)
    result = h.driver.set_parameters([Parameter('robot_ip', value='10.9.9.9')])[0]
    assert not result.successful
    assert h.driver.config.robot_ip == '10.1.2.3'
    assert h.close()


def test_invalid_parameter_prevents_node_start(ros):
    from meca500_driver.config import ConfigError
    with pytest.raises(ConfigError):
        Meca500Driver(robot_factory=FakeRobot,
                      parameter_overrides=[Parameter('robot_ip', value='not-an-ip')])


# Joint states --------------------------------------------------------------------------------

def test_joint_states_carry_measured_joints_in_ros_order_and_units(ros):
    robot = FakeRobot()
    robot.joints_deg = [10.0, -20.0, 30.0, -40.0, 50.0, -60.0]
    robot.joint_vel_deg = [0.5, -1.0, 1.5, -2.0, 2.5, -3.0]
    h = Harness(robot)
    h.ready()
    msg = h.joints[-1]
    assert list(msg.name) == JOINTS
    assert list(msg.position) == pytest.approx([math.radians(d) for d in robot.joints_deg])
    assert list(msg.velocity) == pytest.approx([math.radians(d) for d in robot.joint_vel_deg])
    assert list(msg.effort) == []
    # Stamped with the ROS clock when processed (not the controller clock).
    now = h.driver.get_clock().now().nanoseconds * 1e-9
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    assert 0.0 <= now - stamp < 1.0
    assert h.close()


def test_joint_states_follow_the_controller_cycle_without_repeats(ros):
    robot = FakeRobot()
    h = Harness(robot)
    h.ready()
    h.joints.clear()
    cycles0 = robot.cycles
    t0 = time.monotonic()
    h.spin_for(2.0)
    elapsed = time.monotonic() - t0
    cycles = robot.cycles - cycles0
    # One message per controller cycle (fake feed at the configured 10 ms interval).
    assert cycles / elapsed == pytest.approx(100.0, rel=0.1)
    assert len(h.joints) == pytest.approx(cycles, abs=3)
    stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in h.joints]
    assert stamps == sorted(stamps)
    assert h.close()


def test_stale_feedback_faults_and_stops_publication(ros):
    robot = FakeRobot()
    h = Harness(robot)
    h.ready()
    robot.feedback_advances = False      # cycles still arrive and the cache is still read
    t0 = time.monotonic()
    h.spin_until(lambda: h.driver.state is DriverState.FAULT, timeout=2.0)
    detected = time.monotonic() - t0
    limit = h.driver.config.stale_timeout_s
    assert detected < limit + STALE_CHECK_PERIOD_S + 0.2
    assert 'stale feedback' in h.driver._state.reason
    h.spin_for(0.1)                      # let in-flight messages arrive
    count = len(h.joints)
    reads = robot.rt_reads
    h.spin_for(0.3)
    assert robot.rt_reads > reads        # the cache kept being read...
    assert len(h.joints) == count        # ...but nothing repeated was published
    assert h.close()
    assert h.seen[-3:] == ['READY', 'FAULT', 'DISCONNECTED']


def test_silent_feed_faults(ros):
    robot = FakeRobot()
    h = Harness(robot)
    h.ready()
    robot.cycles_running = False
    h.spin_until(lambda: h.driver.state is DriverState.FAULT, timeout=2.0)
    assert h.close()


def test_returning_feed_is_published_but_does_not_restore_ready(ros):
    robot = FakeRobot()
    h = Harness(robot)
    h.ready()
    robot.feedback_advances = False
    h.spin_until(lambda: h.driver.state is DriverState.FAULT, timeout=2.0)
    h.spin_for(0.1)
    count = len(h.joints)
    robot.feedback_advances = True
    h.spin_until(lambda: len(h.joints) > count + 10)
    assert h.driver.state is DriverState.FAULT
    assert h.close()


@pytest.mark.parametrize('kwargs, withhold', [
    ({'error': True}, set()),                                   # refused before monitoring
    ({}, {StatusCode.MX_ST_RT_JOINT_VEL}),                      # velocity never sent
])
def test_no_joint_states_without_complete_measured_samples(ros, kwargs, withhold):
    robot = FakeRobot(**kwargs)
    robot.withhold = withhold
    h = Harness(robot)
    h.spin_until(lambda: h.driver.state is DriverState.FAULT)
    h.spin_for(0.2)
    assert h.joints == []
    assert h.close()


def test_gap_in_controller_timestamps_is_counted(ros):
    robot = FakeRobot()
    h = Harness(robot)
    h.ready()
    h.spin_for(0.05)    # a few cycles after READY's restart, so gap detection has a reference
    h.driver.feedback.take_stats()
    robot.skip_cycles = 4
    h.spin_for(0.2)
    stats = h.driver.feedback.take_stats()
    assert (stats.gaps, stats.missed_cycles) == (1, 4)
    assert h.driver.state is DriverState.READY
    assert h.close()
