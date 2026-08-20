#!/usr/bin/env python3
"""Fail-closed continuous stability qualification for the AG95 handoff."""

import math


class GripperStabilityWindow(object):
    """Accept only after position and velocity stay valid continuously."""

    def __init__(self, target, position_tolerance, velocity_tolerance,
                 settle_duration):
        values = (target, position_tolerance, velocity_tolerance,
                  settle_duration)
        if (not all(math.isfinite(value) for value in values) or
                position_tolerance <= 0.0 or velocity_tolerance <= 0.0 or
                settle_duration <= 0.0):
            raise ValueError("finite positive gripper stability limits required")
        self.target = float(target)
        self.position_tolerance = float(position_tolerance)
        self.velocity_tolerance = float(velocity_tolerance)
        self.settle_duration = float(settle_duration)
        self.stable_since = None
        self.last_sample_time = None

    def update(self, sample_time, position, velocity):
        values = (sample_time, position, velocity)
        monotonic = (self.last_sample_time is None or
                     sample_time > self.last_sample_time)
        valid = (all(math.isfinite(value) for value in values) and monotonic and
                 abs(position - self.target) <= self.position_tolerance and
                 abs(velocity) <= self.velocity_tolerance)
        if not valid:
            self.stable_since = None
            self.last_sample_time = (sample_time if math.isfinite(sample_time)
                                     else None)
            return False
        self.last_sample_time = sample_time
        if self.stable_since is None:
            self.stable_since = sample_time
            return False
        return sample_time - self.stable_since >= self.settle_duration
