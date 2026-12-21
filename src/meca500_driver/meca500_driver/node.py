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
ROS 2 node owning the controller connection (D21, D22, D34).

Phase 3 scope: verified simulation startup, /meca500/driver_state, orderly shutdown.
Joint states (phase 4) and the trajectory action (phase 5) are not provided yet.

Threads: the ROS executor runs callbacks; one dedicated worker thread makes every controller
call. They share only the StateMachine (locked) and a stop Event.
"""

import signal
import sys
import threading

from meca500_driver.config import ConfigError, DriverConfig
from meca500_driver.connection import default_robot_factory, InitError, RobotConnection
from meca500_driver.state import DriverState, StateMachine
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

STATE_TOPIC = '/meca500/driver_state'
# Latched-style: late subscribers with transient-local durability get the latest state.
STATE_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)


def shutdown_budget_s(cfg):
    """Worst case for the worker to finish: the longest startup step plus every shutdown step."""
    return (cfg.connect_timeout_s + cfg.activate_timeout_s + cfg.home_timeout_s
            + cfg.fresh_data_timeout_s + 8 * cfg.command_timeout_s)


class Meca500Driver(Node):
    """Connects at startup, publishes driver state, and disconnects cleanly on shutdown."""

    def __init__(self, robot_factory=default_robot_factory, **kwargs):
        super().__init__('meca500_driver', **kwargs)
        # D29: read once, validated, then read-only (ros2 param set is rejected).
        descriptor = ParameterDescriptor(read_only=True, dynamic_typing=True)
        defaults = DriverConfig.defaults()
        for name, default in defaults.items():
            self.declare_parameter(name, default, descriptor)
        self.config = DriverConfig.from_mapping(
            {name: self.get_parameter(name).value for name in defaults})

        # TODO(typed-status): evaluate a custom status message if reason codes, timestamps or
        # structured diagnostics are needed (design, deferred work). The reason is logged.
        self._state_pub = self.create_publisher(String, STATE_TOPIC, STATE_QOS)
        self._state = StateMachine(listener=self._on_transition)
        self._state_pub.publish(String(data=self._state.state.name))

        self._connection = RobotConnection(self.config, robot_factory, self.get_logger())
        self._stop = threading.Event()
        self.shutdown_clean = False
        self._worker = threading.Thread(target=self._work, name='meca500_command_worker',
                                        daemon=True)
        self._worker.start()

    @property
    def state(self):
        """Return the current DriverState."""
        return self._state.state

    def _on_transition(self, old, new, reason):
        # rclpy fixes the severity per call site, so FAULT needs its own logging call.
        if new is DriverState.FAULT:
            self.get_logger().error(f'{old.name} -> {new.name}: {reason}')
        else:
            self.get_logger().info(f'{old.name} -> {new.name}: {reason}')
        self._state_pub.publish(String(data=new.name))

    def _work(self):
        """Worker thread: the only caller of the controller API."""
        self._state.transition(DriverState.INITIALIZING, f'connecting to {self.config.robot_ip}')
        try:
            self._connection.initialize(abort=self._stop)
            self._state.transition(DriverState.READY, 'real-time simulation verified, '
                                   'activated, homed, watchdog on, feedback fresh')
        except InitError as e:
            self._state.transition(DriverState.FAULT, str(e))
        except Exception as e:  # noqa: B902 - a bug must still end in FAULT, not a dead worker
            self.get_logger().error(f'unexpected initialization error: {e!r}')
            self._state.transition(DriverState.FAULT, f'unexpected error: {e!r}')

        self._stop.wait()
        report = self._connection.shutdown()
        for message in report.messages:
            self.get_logger().error(f'shutdown: {message}')
        self.shutdown_clean = report.clean
        self._state.transition(
            DriverState.DISCONNECTED,
            'shutdown complete' if report.clean else 'shutdown finished with problems')

    def request_shutdown(self, timeout):
        """Stop the worker (bounded). Return True only if it finished and shutdown was clean."""
        self._stop.set()
        self._worker.join(timeout)
        if self._worker.is_alive():
            self.get_logger().error(f'worker still busy after {timeout:.0f} s: '
                                    'controller state unknown')
            return False
        return self.shutdown_clean


def main(args=None):
    """Entry point: run until SIGINT/SIGTERM, then shut down in order. Exit 0 only if clean."""
    # Handle signals ourselves so the ROS context survives long enough to publish the final
    # state and log the shutdown report.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Meca500Driver()
    except ConfigError as e:
        rclpy.logging.get_logger('meca500_driver').error(f'invalid configuration: {e}')
        rclpy.try_shutdown()
        return 2

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    # Spin in short slices: with rclpy's own signal handlers disabled, a blocking spin() would
    # sit in C code and the Python handler for SIGINT/SIGTERM would never get to run.
    try:
        while True:
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    def busy(signum, frame):
        node.get_logger().warning('shutdown in progress (bounded); please wait')

    signal.signal(signal.SIGINT, busy)
    signal.signal(signal.SIGTERM, busy)
    budget = shutdown_budget_s(node.config)
    node.get_logger().info(f'shutting down (at most {budget:.0f} s)')
    clean = node.request_shutdown(timeout=budget)
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if clean else 1


if __name__ == '__main__':
    sys.exit(main())
