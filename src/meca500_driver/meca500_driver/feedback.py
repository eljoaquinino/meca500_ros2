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
Joint feedback: freshness, ordering and units of controller samples (D16, D18, D35).

Pure logic, no ROS and no SDK, so every rule is unit-testable with an injected clock.

A sample is the controller's measured joint position and velocity from one monitoring cycle,
stamped by the controller (microseconds, monotonic since controller boot). A sample is *new*
only if its controller timestamp is later than every sample accepted before. Only new samples
are passed on, and freshness ("age") is measured from the host time at which the last new
sample arrived. Reading the cache, repeating a timestamp or receiving an incomplete cycle never
makes the feed look fresh.
"""

import dataclasses
import math
import threading
import time

# ROS joint order, mapped one-to-one to controller joints J1..J6.
JOINT_NAMES = tuple(f'meca_axis_{i}' for i in range(1, 7))

# Consecutive new samples further apart than this many monitoring intervals count as a gap.
GAP_FACTOR = 1.5


@dataclasses.dataclass(frozen=True)
class JointSample:
    """One new measurement in ROS units (rad, rad/s), in JOINT_NAMES order."""

    controller_time_us: int      # controller clock (D35: never compared with host clocks)
    received_monotonic_s: float  # host monotonic time when the driver accepted it
    position_rad: tuple
    velocity_rad_s: tuple
    missed_before: int = 0       # controller cycles missing just before this sample


@dataclasses.dataclass
class FeedbackStats:
    """Counters since the last reset. Rates and periods come from the controller clock."""

    new: int = 0              # genuinely new, complete samples (each published once)
    repeated: int = 0         # same controller timestamp as the last new sample
    backwards: int = 0        # older than the last new sample
    incomplete: int = 0       # position or velocity missing, mismatched or malformed
    gaps: int = 0             # new samples more than GAP_FACTOR intervals apart
    missed_cycles: int = 0    # estimated cycles lost inside those gaps
    first_us: int = None      # controller time of the first new sample in the window
    last_us: int = None       # controller time of the latest new sample in the window
    max_arrival_gap_s: float = 0.0  # largest host time between consecutive new samples

    @property
    def controller_rate_hz(self):
        """Mean rate of new samples on the controller clock, or None with fewer than two."""
        if self.new < 2 or self.last_us == self.first_us:
            return None
        return (self.new - 1) / ((self.last_us - self.first_us) * 1e-6)


class FeedbackMonitor:
    """
    Accepts raw controller cycles and passes on only new, complete samples.

    Thread-safe: accept() runs on the SDK's callback thread, age() and stats on ROS executor
    threads, wait_new() on the command worker. The listener is called outside the lock, in
    accept order (there is one SDK callback thread).
    """

    def __init__(self, interval_s, listener=None, clock=time.monotonic):
        self._interval_us = interval_s * 1e6
        self._listener = listener
        self._clock = clock
        self._cond = threading.Condition()
        self._last_us = None           # latest accepted controller timestamp (never reset)
        self._last_arrival_s = None    # host time of the latest new sample (never reset)
        self._gap_ref_us = None        # previous sample for gap detection (reset with stats)
        self._gap_ref_arrival_s = None
        self._new_total = 0
        self._stats = FeedbackStats()

    def accept(self, timestamp_us, position_deg, velocity_deg):
        """
        Offer one cycle's measured position and velocity (degrees, deg/s).

        Pass None for a value the cycle did not provide. Return the JointSample if it is new and
        complete, otherwise None.
        """
        now = self._clock()
        complete = (_valid(position_deg) and _valid(velocity_deg)
                    and isinstance(timestamp_us, int) and not isinstance(timestamp_us, bool)
                    and timestamp_us > 0)
        with self._cond:
            if not complete:
                self._stats.incomplete += 1
                return None
            if self._last_us is not None and timestamp_us <= self._last_us:
                if timestamp_us == self._last_us:
                    self._stats.repeated += 1
                else:
                    self._stats.backwards += 1
                return None
            missed = 0
            if self._gap_ref_us is not None:
                period_us = timestamp_us - self._gap_ref_us
                if period_us > GAP_FACTOR * self._interval_us:
                    missed = max(1, round(period_us / self._interval_us) - 1)
                    self._stats.gaps += 1
                    self._stats.missed_cycles += missed
                self._stats.max_arrival_gap_s = max(self._stats.max_arrival_gap_s,
                                                    now - self._gap_ref_arrival_s)
            sample = JointSample(
                controller_time_us=timestamp_us, received_monotonic_s=now,
                position_rad=tuple(math.radians(v) for v in position_deg),
                velocity_rad_s=tuple(math.radians(v) for v in velocity_deg),
                missed_before=missed)
            self._last_us = self._gap_ref_us = timestamp_us
            self._last_arrival_s = self._gap_ref_arrival_s = now
            self._new_total += 1
            self._stats.new += 1
            if self._stats.first_us is None:
                self._stats.first_us = timestamp_us
            self._stats.last_us = timestamp_us
            self._cond.notify_all()
        if self._listener is not None:
            self._listener(sample)
        return sample

    def age(self):
        """Seconds since the last new sample arrived, or None if none has ever arrived."""
        with self._cond:
            if self._last_arrival_s is None:
                return None
            return self._clock() - self._last_arrival_s

    @property
    def new_count(self):
        """Total new samples since construction (not affected by stats resets)."""
        with self._cond:
            return self._new_total

    def wait_new(self, count, timeout, abort=None):
        """Wait until new_count >= count. Return False on timeout or if `abort` gets set."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while self._new_total < count:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or (abort is not None and abort.is_set()):
                    return False
                # Short slices so an abort request is noticed promptly.
                self._cond.wait(min(remaining, 0.05))
            return True

    def take_stats(self, restart=False):
        """
        Return the counters since the last call and start a new window.

        Windows are contiguous: a gap spanning two windows is counted in the second. With
        `restart`, the next sample starts gap detection afresh (used once the configured
        monitoring interval is in effect, so cycles at the controller's default interval are
        not reported as gaps).
        """
        with self._cond:
            stats, self._stats = self._stats, FeedbackStats()
            if restart:
                self._gap_ref_us = self._gap_ref_arrival_s = None
            return stats


def _valid(values):
    return (values is not None and len(values) == len(JOINT_NAMES)
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                    for v in values))
