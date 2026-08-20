from __future__ import division

import math
from collections import namedtuple


PoseSample = namedtuple('PoseSample', 'stamp x y z yaw points')
GateResult = namedtuple(
    'GateResult',
    'accepted reason x y z yaw sample_count time_span xy_spread z_spread '
    'yaw_spread min_points stamp')


def _pi_delta(first, second):
    """Smallest signed angle for an axis where yaw and yaw + pi agree."""
    return 0.5 * math.atan2(math.sin(2.0 * (first - second)),
                            math.cos(2.0 * (first - second)))


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return 0.5 * (ordered[middle - 1] + ordered[middle])


def _finite(value):
    return not math.isnan(value) and not math.isinf(value)


class CoarsePoseGate(object):
    def __init__(self, min_samples, min_span, max_xy_spread, max_z_spread,
                 max_yaw_spread, min_points):
        self.min_samples = int(min_samples)
        self.min_span = float(min_span)
        self.max_xy_spread = float(max_xy_spread)
        self.max_z_spread = float(max_z_spread)
        self.max_yaw_spread = float(max_yaw_spread)
        self.min_points = int(min_points)

    @staticmethod
    def rejected(reason, samples=None):
        samples = samples or []
        span = 0.0 if len(samples) < 2 else \
            samples[-1].stamp - samples[0].stamp
        points = 0 if not samples else min(item.points for item in samples)
        return GateResult(False, reason, None, None, None, None,
                          len(samples), span, None, None, None, points,
                          None if not samples else samples[-1].stamp)

    def evaluate(self, samples, not_before):
        valid_by_stamp = {}
        for item in samples:
            values = (item.stamp, item.x, item.y, item.z, item.yaw)
            if (not all(_finite(value) for value in values) or
                    item.stamp <= not_before or item.points < self.min_points):
                continue
            valid_by_stamp[item.stamp] = item
        valid = sorted(valid_by_stamp.values(), key=lambda item: item.stamp)
        if len(valid) < self.min_samples:
            return self.rejected('insufficient_valid_samples', valid)
        valid = valid[-self.min_samples:]
        span = valid[-1].stamp - valid[0].stamp
        if span < self.min_span:
            return self.rejected('insufficient_time_span', valid)

        x = _median([item.x for item in valid])
        y = _median([item.y for item in valid])
        z = _median([item.z for item in valid])
        sin_sum = sum(math.sin(2.0 * item.yaw) for item in valid)
        cos_sum = sum(math.cos(2.0 * item.yaw) for item in valid)
        yaw = 0.5 * math.atan2(sin_sum, cos_sum)
        xy_spread = max(math.hypot(item.x - x, item.y - y)
                        for item in valid)
        z_spread = max(abs(item.z - z) for item in valid)
        yaw_spread = max(abs(_pi_delta(item.yaw, yaw)) for item in valid)
        if xy_spread > self.max_xy_spread:
            return self.rejected('xy_unstable', valid)
        if z_spread > self.max_z_spread:
            return self.rejected('z_unstable', valid)
        if yaw_spread > self.max_yaw_spread:
            return self.rejected('yaw_unstable', valid)
        return GateResult(
            True, 'stable_pose', x, y, z, yaw, len(valid), span, xy_spread,
            z_spread, yaw_spread, min(item.points for item in valid),
            valid[-1].stamp)
