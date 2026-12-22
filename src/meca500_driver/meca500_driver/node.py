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
ROS 2 node owning the controller connection (D16-D18, D21, D22, D34).

Phase 4 scope: verified simulation startup, /meca500/driver_state, /joint_states from measured
controller feedback, stale-feedback detection, orderly shutdown. The trajectory action comes in
phase 5.

Threads (D22):
- Command worker (one, ours): the only thread that sends commands to the controller.
- SDK callback thread: once per controller monitoring cycle, reads the SDK's cached snapshot
  and publishes /joint_states if the sample is new. Sends nothing to the controller.
- ROS executor (SingleThreadedExecutor): short timer and (later) action/service callbacks.
  Rules (design, "Concurrency and recording"): driver callbacks never block (hand work to the
  worker and return; the phase 5 execute callback is async), and heavy computation never runs
  in the driver process. The watchdog's delay is then bounded by the longest callback.
  Not MultiThreadedExecutor: measured, its polling loop competes for the GIL with mecademicpy's
  Python receive and callback threads and starved the feed (27-57 of 100 cycles/s).
Shared state: the StateMachine (locked, compare-and-set for the watchdog), the
FeedbackMonitor (locked) and a stop Event.
"""

import signal
import sys
import threading

from meca500_driver.config import ConfigError, DriverConfig
from meca500_driver.connection import default_robot_factory, InitError, RobotConnection
from meca500_driver.feedback import FeedbackMonitor, JOINT_NAMES
from meca500_driver.state import DriverState, StateMachine
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String

STATE_TOPIC = '/meca500/driver_state'
# Latched-style: late subscribers with transient-local durability get the latest state.
STATE_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)

JOINT_STATES_TOPIC = '/joint_states'
# Same depth as ros2_control's joint_state_broadcaster (default reliable, volatile).
JOINT_STATES_QOS = 10

# Stale-feedback watchdog period: detection within stale_timeout_s + this.
STALE_CHECK_PERIOD_S = 0.05
# Period of the feedback statistics log line (counts since the previous line).
STATS_PERIOD_S = 10.0

# States in which the feed is expected to be live and stale feedback is a fault.
# TODO(phase6): add EXECUTING and CANCELLING with the full D17 stale-feedback policy.
WATCHED_STATES = (DriverState.READY,)


# How long the node waits for the worker to finish shutting down. Normal shutdown takes well
# under a second. If it is exceeded the node exits with an error, "controller state unknown".
SHUTDOWN_BUDGET_S = 30.0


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

        # Only measured samples with a new controller timestamp are ever published (D16).
        self._joint_pub = self.create_publisher(JointState, JOINT_STATES_TOPIC, JOINT_STATES_QOS)
        self.feedback = FeedbackMonitor(self.config.monitoring_interval_s,
                                        listener=self._publish_sample)
        self._connection = RobotConnection(self.config, robot_factory, self.get_logger(),
                                           feedback=self.feedback)
        self._stop = threading.Event()
        # Own group, declared for intent: with the single-threaded executor it has no effect,
        # but it keeps the watchdog separate should a multi-threaded executor ever be justified.
        self._feedback_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(STALE_CHECK_PERIOD_S, self._check_stale,
                          callback_group=self._feedback_group)
        self.create_timer(STATS_PERIOD_S, self._log_stats, callback_group=self._feedback_group)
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

    # Feedback -----------------------------------------------------------------------------

    def _publish_sample(self, sample):
        """Publish one new measurement (SDK callback thread). Also in FAULT: it is fresh."""
        msg = JointState()
        # ROS time when the driver processed the sample. The controller timestamp has another
        # clock origin and is kept separately (D35).
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = list(sample.position_rad)
        msg.velocity = list(sample.velocity_rad_s)
        self._joint_pub.publish(msg)
        if sample.missed_before and self._state.state in WATCHED_STATES:
            self.get_logger().warning(
                f'feedback gap: {sample.missed_before} controller cycle(s) missing before '
                f't={sample.controller_time_us} us', throttle_duration_sec=1.0)

    def _check_stale(self):
        """Watchdog: READY -> FAULT if no new measured sample arrived within stale_timeout_s."""
        if self._stop.is_set():
            return   # shutting down: the feed ends on purpose
        state = self._state.state
        if state not in WATCHED_STATES:
            return
        age = self.feedback.age()
        limit = self.config.stale_timeout_s
        if age is None or age > limit:
            seen = 'never received' if age is None else f'last {age:.3f} s ago'
            # A returning feed does not restore READY (design, Fault); restart to recover.
            # TODO(phase6): D17 (stop submission, clear motion, abort) and /meca500/reinitialize.
            # TODO(phase6): also detect a closed connection directly (SDK on_disconnected); in
            # the phase 4 freeze test it was noticed only through stale feedback.
            self._state.transition_from(
                state, DriverState.FAULT,
                f'stale feedback: no new measured joint sample ({seen}, limit {limit} s)')

    def _log_stats(self):
        stats = self.feedback.take_stats()
        if self._state.state in (DriverState.DISCONNECTED, DriverState.INITIALIZING):
            return
        rate = stats.controller_rate_hz
        rate_text = 'n/a' if rate is None else f'{rate:.1f} Hz'
        self.get_logger().info(
            f'feedback last {STATS_PERIOD_S:.0f} s: {stats.new} new samples'
            f' ({rate_text} on controller clock),'
            f' {stats.gaps} gaps ({stats.missed_cycles} cycles missed),'
            f' {stats.repeated} repeated, {stats.backwards} out of order,'
            f' {stats.incomplete} incomplete,'
            f' max arrival interval {stats.max_arrival_gap_s * 1e3:.1f} ms,'
            f' age {self._age_text()}')

    def _age_text(self):
        age = self.feedback.age()
        return 'n/a' if age is None else f'{age * 1e3:.1f} ms'

    # Command worker -----------------------------------------------------------------------

    def _work(self):
        """Worker thread: the only caller of the controller API."""
        self._state.transition(DriverState.INITIALIZING, f'connecting to {self.config.robot_ip}')
        try:
            self._connection.initialize(abort=self._stop)
            # Count gaps only from here: earlier cycles ran at the default monitoring interval.
            self.feedback.take_stats(restart=True)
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
    executor = SingleThreadedExecutor()   # see module docstring: not multi-threaded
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
    budget = SHUTDOWN_BUDGET_S
    node.get_logger().info(f'shutting down (at most {budget:.0f} s)')
    clean = node.request_shutdown(timeout=budget)
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if clean else 1


if __name__ == '__main__':
    sys.exit(main())
