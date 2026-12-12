"""Confirm that fresh odometry reports a stationary robot before inspection."""

from math import isfinite


class SettleWindow:
    def __init__(self, after_stamp_ns, *, dwell_ns=250_000_000, max_gap_ns=150_000_000):
        self.last_stamp_ns = after_stamp_ns
        self.still_since = None
        self.dwell_ns = dwell_ns
        self.max_gap_ns = max_gap_ns

    def observe(self, stamp_ns, linear_mps, angular_rps):
        if stamp_ns <= self.last_stamp_ns:
            return False
        gap = stamp_ns - self.last_stamp_ns
        self.last_stamp_ns = stamp_ns
        if (not isfinite(linear_mps) or not isfinite(angular_rps) or
                abs(linear_mps) > 0.02 or abs(angular_rps) > 0.05):
            self.still_since = None
            return False
        if self.still_since is None or gap > self.max_gap_ns:
            self.still_since = stamp_ns
        return stamp_ns - self.still_since >= self.dwell_ns
