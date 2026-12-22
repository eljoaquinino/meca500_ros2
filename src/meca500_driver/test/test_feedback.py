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

"""Feedback freshness rules (D16, D18): new-sample detection, gaps, units, age, stats."""

import math
import threading

from meca500_driver.feedback import FeedbackMonitor, JOINT_NAMES
import pytest

DEG = [10.0, -20.0, 30.0, -40.0, 50.0, -60.0]
VEL = [1.0, -2.0, 3.0, -4.0, 5.0, -6.0]


class Clock:
    """Injected host clock, advanced by hand."""

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def clock():
    return Clock()


@pytest.fixture
def monitor(clock):
    return FeedbackMonitor(0.01, clock=clock)


def test_joint_names_are_the_ros_order_of_controller_joints_1_to_6():
    assert JOINT_NAMES == ('meca_axis_1', 'meca_axis_2', 'meca_axis_3',
                           'meca_axis_4', 'meca_axis_5', 'meca_axis_6')


def test_new_sample_is_converted_to_radians_in_joint_order(monitor):
    sample = monitor.accept(1_000_000, DEG, VEL)
    assert sample.controller_time_us == 1_000_000
    assert sample.position_rad == pytest.approx([math.radians(d) for d in DEG])
    assert sample.velocity_rad_s == pytest.approx([math.radians(d) for d in VEL])
    assert sample.position_rad[1] < 0 and sample.velocity_rad_s[3] < 0   # signs kept


def test_large_joint_6_values_are_passed_through_unwrapped(monitor):
    sample = monitor.accept(1, [0, 0, 0, 0, 0, 370.0], VEL)
    assert sample.position_rad[5] == pytest.approx(math.radians(370.0))


def test_repeated_timestamp_is_not_new_and_does_not_refresh_age(monitor, clock):
    monitor.accept(1_000_000, DEG, VEL)
    clock.t += 0.2
    assert monitor.accept(1_000_000, DEG, VEL) is None      # cache read again: same cycle
    assert monitor.age() == pytest.approx(0.2)              # age keeps growing
    assert monitor.new_count == 1
    assert monitor.take_stats().repeated == 1


def test_older_timestamp_is_rejected(monitor):
    monitor.accept(2_000_000, DEG, VEL)
    assert monitor.accept(1_990_000, DEG, VEL) is None
    assert monitor.take_stats().backwards == 1


@pytest.mark.parametrize('pos, vel, ts', [
    (None, VEL, 1),                       # position not sent this cycle
    (DEG, None, 1),                       # velocity not sent this cycle
    (DEG[:5], VEL, 1),                    # wrong length
    ([math.nan] + DEG[1:], VEL, 1),       # not finite
    (DEG, [math.inf] + VEL[1:], 1),
    (DEG, VEL, 0),                        # SDK's cleared timestamp
    (DEG, VEL, 1.5),                      # not an integer timestamp
    ([True] * 6, VEL, 1),
])
def test_incomplete_or_malformed_cycles_are_never_new(monitor, clock, pos, vel, ts):
    monitor.accept(1_000, DEG, VEL)
    clock.t += 0.1
    assert monitor.accept(ts if ts != 1 else 2_000, pos, vel) is None
    assert monitor.age() == pytest.approx(0.1)
    assert monitor.take_stats().incomplete == 1


def test_age_is_none_before_the_first_sample(monitor):
    assert monitor.age() is None


def test_regular_cycles_have_no_gaps_and_controller_rate(monitor, clock):
    for i in range(101):
        monitor.accept(1_000_000 + 10_000 * i, DEG, VEL)
        clock.t += 0.01
    stats = monitor.take_stats()
    assert (stats.new, stats.gaps, stats.missed_cycles) == (101, 0, 0)
    assert stats.controller_rate_hz == pytest.approx(100.0)
    assert stats.max_arrival_gap_s == pytest.approx(0.01)


def test_gap_counts_missed_cycles_and_marks_the_next_sample(monitor):
    monitor.accept(1_000_000, DEG, VEL)
    monitor.accept(1_010_000, DEG, VEL)
    sample = monitor.accept(1_050_000, DEG, VEL)     # 3 cycles missing
    assert sample.missed_before == 3
    stats = monitor.take_stats()
    assert (stats.gaps, stats.missed_cycles) == (1, 3)


def test_jitter_below_one_and_a_half_intervals_is_not_a_gap(monitor):
    monitor.accept(1_000_000, DEG, VEL)
    assert monitor.accept(1_014_000, DEG, VEL).missed_before == 0


def test_stats_windows_are_contiguous_unless_restarted(monitor):
    monitor.accept(1_000_000, DEG, VEL)
    monitor.take_stats()
    monitor.accept(1_030_000, DEG, VEL)              # gap across the window boundary
    assert monitor.take_stats().gaps == 1
    monitor.take_stats(restart=True)
    assert monitor.accept(1_090_000, DEG, VEL).missed_before == 0   # restarted: no gap


def test_restart_keeps_ordering_and_age(monitor, clock):
    monitor.accept(1_000_000, DEG, VEL)
    clock.t += 0.05
    monitor.take_stats(restart=True)
    assert monitor.accept(1_000_000, DEG, VEL) is None   # still not new
    assert monitor.age() == pytest.approx(0.05)


def test_listener_called_once_per_new_sample_outside_the_lock(clock):
    seen = []

    def listener(sample):
        seen.append(sample.controller_time_us)
        assert monitor.age() is not None             # would deadlock if called under the lock

    monitor = FeedbackMonitor(0.01, listener=listener, clock=clock)
    for ts in (10, 10, 20, 15, 30):
        monitor.accept(ts, DEG, VEL)
    assert seen == [10, 20, 30]


def test_wait_new_returns_when_samples_arrive(monitor):
    def feed():
        for i in range(3):
            monitor.accept(1_000 + i, DEG, VEL)
    threading.Timer(0.02, feed).start()
    assert monitor.wait_new(3, timeout=2.0)


def test_wait_new_times_out_and_honors_abort(monitor):
    assert not monitor.wait_new(1, timeout=0.05)
    abort = threading.Event()
    abort.set()
    assert not monitor.wait_new(1, timeout=5.0, abort=abort)
