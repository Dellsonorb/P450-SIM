import math
import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.source_gate import (  # noqa: E402
    SourceGate,
    SourceGateError,
    SourceMeasurement,
)


def measurement(strategy="ground", seq=7):
    return SourceMeasurement(
        strategy=strategy,
        key=(123, 456, seq),
        frame_id="odom",
        position=(1.3, -0.1, 0.0265),
        quaternion=(0.0, 0.0, 0.1, math.sqrt(0.99)),
        terminal_status="FOUND" if strategy == "ground" else "PUBLISHED",
    )


class SourceGateTest(unittest.TestCase):
    def test_first_valid_selected_measurement_is_forwarded_once(self):
        gate = SourceGate("ground")
        event = gate.offer(measurement())
        self.assertEqual("FORWARDED", event.state)
        self.assertEqual((123, 456, 7), event.measurement.key)
        self.assertEqual(1, gate.forwarded_count)

        duplicate = gate.offer(measurement(seq=8))
        self.assertEqual("DUPLICATE_IGNORED", duplicate.state)
        self.assertEqual(1, gate.forwarded_count)
        self.assertEqual(1, gate.ignored_count)

    def test_wrong_strategy_and_invalid_pose_fail_closed(self):
        with self.assertRaisesRegex(SourceGateError, "strategy"):
            SourceGate("ground").offer(measurement("aerial"))
        invalid = measurement()
        invalid = SourceMeasurement(
            invalid.strategy, invalid.key, invalid.frame_id,
            (float("nan"), 0.0, 0.0), invalid.quaternion,
            invalid.terminal_status)
        gate = SourceGate("ground")
        with self.assertRaisesRegex(SourceGateError, "finite"):
            gate.offer(invalid)
        self.assertEqual("REJECTED", gate.state)
        self.assertEqual(0, gate.forwarded_count)

    def test_rejection_is_terminal_and_never_releases_pose(self):
        gate = SourceGate("ground")
        event = gate.reject("search_exhausted")
        self.assertEqual("REJECTED", event.state)
        self.assertIsNone(event.measurement)
        ignored = gate.offer(measurement())
        self.assertEqual("DUPLICATE_IGNORED", ignored.state)
        self.assertEqual(0, gate.forwarded_count)

    def test_key_frame_quaternion_and_terminal_status_are_strict(self):
        base = measurement()
        invalid_values = [
            SourceMeasurement(base.strategy, (0, 0, 0), base.frame_id,
                              base.position, base.quaternion, base.terminal_status),
            SourceMeasurement(base.strategy, base.key, "world", base.position,
                              base.quaternion, base.terminal_status),
            SourceMeasurement(base.strategy, base.key, base.frame_id,
                              base.position, (0.0, 0.0, 0.0, 0.0),
                              base.terminal_status),
            SourceMeasurement(base.strategy, base.key, base.frame_id,
                              base.position, base.quaternion, "SEARCHING"),
        ]
        for invalid in invalid_values:
            gate = SourceGate("ground")
            with self.assertRaises(SourceGateError):
                gate.offer(invalid)
            self.assertEqual("REJECTED", gate.state)


if __name__ == "__main__":
    unittest.main()
