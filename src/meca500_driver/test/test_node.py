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

"""Driver node with the fake controller: published states, faults, shutdown, read-only config."""

import time

from fake_robot import FakeRobot
from meca500_driver.node import Meca500Driver, STATE_QOS, STATE_TOPIC
from meca500_driver.state import DriverState
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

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
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.driver)
        self.executor.add_node(self.listener)

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not condition():
            self.executor.spin_once(timeout_sec=0.05)
        assert condition(), f'condition not met; states seen: {self.seen}'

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
