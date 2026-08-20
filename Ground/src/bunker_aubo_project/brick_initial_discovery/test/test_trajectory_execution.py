from __future__ import division

import unittest

from brick_initial_discovery.trajectory_execution import (
    ArrivalTracker, PlannedTrajectoryExecutor, ReadyTrajectoryExecutor)


class FakePoint(object):
    def __init__(self, positions, seconds=2.0):
        self.positions = positions
        self.time_from_start = FakeDuration(seconds)


class FakeDuration(object):
    def __init__(self, seconds):
        self.seconds = seconds

    def to_sec(self):
        return self.seconds


class FakeTrajectory(object):
    def __init__(self, names, positions):
        self.joint_names = names
        self.points = [FakePoint(positions)]


class FakePlan(object):
    def __init__(self, names, positions):
        self.joint_trajectory = FakeTrajectory(names, positions)


class FakeGroup(object):
    def __init__(self, plan):
        self.planned = plan
        self.targets = []
        self.stops = 0

    def set_start_state_to_current_state(self):
        pass

    def set_joint_value_target(self, target):
        self.targets.append(target)

    def plan(self):
        return self.planned

    def stop(self):
        self.stops += 1


class FakeClient(object):
    def __init__(self, finished=True, state=3):
        self.finished = finished
        self.state = state
        self.goals = []
        self.cancelled = 0

    def send_goal(self, goal):
        self.goals.append(goal)

    def wait_for_result(self, timeout):
        return self.finished

    def get_state(self):
        return self.state

    def get_goal_status_text(self):
        return 'fake status'

    def get_result(self):
        result = type('FakeControllerResult', (), {})()
        result.error_code = -5
        result.error_string = 'goal tolerance violated'
        return result

    def cancel_goal(self):
        self.cancelled += 1


class FakeArrivalMonitor(object):
    def __init__(self, reached=True, error=0.004):
        self.reached = reached
        self.error = error
        self.calls = []

    def wait_until_stable(self, target, timeout, position_tolerance,
                          velocity_tolerance, stable_duration):
        self.calls.append((target, timeout, position_tolerance,
                           velocity_tolerance, stable_duration))
        return self.reached, self.error

    def current_max_error(self, target):
        return self.error


def goal_builder(trajectory):
    return ('goal', trajectory)


def duration_factory(seconds):
    return FakeDuration(seconds)


class PlannedTrajectoryExecutorTest(unittest.TestCase):
    names = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
    target = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]

    def executor(self, group, client, monitor):
        return PlannedTrajectoryExecutor(
            self.names, group, client, monitor, goal_builder,
            duration_factory, succeeded_state=3,
            plan_endpoint_tolerance=0.01,
            trajectory_timeout_margin=1.5,
            arrival_timeout=2.0,
            arrival_position_tolerance=0.02,
            arrival_velocity_tolerance=0.03,
            arrival_stable_duration=0.25)

    def test_success_plans_executes_and_confirms_stable_arrival(self):
        plan = FakePlan(self.names, self.target)
        group = FakeGroup(plan)
        client = FakeClient()
        monitor = FakeArrivalMonitor()

        result = self.executor(group, client, monitor).move(self.target)

        self.assertTrue(result.success)
        self.assertEqual('motion_succeeded', result.detail)
        self.assertAlmostEqual(0.004, result.max_error)
        self.assertEqual(dict(zip(self.names, self.target)),
                         group.targets[0])
        self.assertEqual(1, len(client.goals))
        self.assertEqual(0, client.cancelled)

    def test_planning_failure_never_sends_a_controller_goal(self):
        group = FakeGroup(FakePlan(self.names, []))
        group.planned.joint_trajectory.points = []
        client = FakeClient()

        result = self.executor(
            group, client, FakeArrivalMonitor()).move(self.target)

        self.assertFalse(result.success)
        self.assertEqual('planning_failed:empty_trajectory', result.detail)
        self.assertEqual([], client.goals)
        self.assertEqual(1, group.stops)

    def test_execution_timeout_cancels_and_stops(self):
        group = FakeGroup(FakePlan(self.names, self.target))
        client = FakeClient(finished=False)

        result = self.executor(
            group, client, FakeArrivalMonitor()).move(self.target)

        self.assertFalse(result.success)
        self.assertEqual('trajectory_timeout', result.detail)
        self.assertEqual(1, client.cancelled)
        self.assertEqual(1, group.stops)

    def test_controller_abort_reports_action_status_text(self):
        group = FakeGroup(FakePlan(self.names, self.target))
        client = FakeClient(state=4)

        result = self.executor(
            group, client, FakeArrivalMonitor()).move(self.target)

        self.assertFalse(result.success)
        self.assertEqual(
            'execution_failed:state_4:code_-5:goal tolerance violated:'
            'fake status:current_error_0.004000',
            result.detail)
        self.assertAlmostEqual(0.004, result.max_error)
        self.assertEqual(1, client.cancelled)
        self.assertEqual(1, group.stops)

    def test_unstable_arrival_is_a_safe_failure(self):
        group = FakeGroup(FakePlan(self.names, self.target))
        client = FakeClient()
        monitor = FakeArrivalMonitor(reached=False, error=0.08)

        result = self.executor(group, client, monitor).move(self.target)

        self.assertFalse(result.success)
        self.assertEqual('arrival_timeout', result.detail)
        self.assertAlmostEqual(0.08, result.max_error)
        self.assertEqual(1, client.cancelled)
        self.assertEqual(1, group.stops)


class ReadyTrajectoryExecutorTest(unittest.TestCase):
    target = [0.1, -0.2]

    def executor(self, client, monitor):
        return ReadyTrajectoryExecutor(
            client, monitor, lambda target, duration: (target, duration),
            duration_factory, succeeded_state=3,
            timeout_margin=2.0, arrival_timeout=3.0,
            arrival_position_tolerance=0.02,
            arrival_velocity_tolerance=0.03,
            arrival_stable_duration=0.25)

    def test_ready_trajectory_requires_controller_and_stable_arrival(self):
        client = FakeClient()
        monitor = FakeArrivalMonitor(reached=True, error=0.006)

        result = self.executor(client, monitor).move(self.target, 5.0)

        self.assertTrue(result.success)
        self.assertEqual('ready_succeeded', result.detail)
        self.assertAlmostEqual(0.006, result.max_error)
        self.assertEqual([(self.target, 5.0)], client.goals)

    def test_ready_timeout_cancels_controller_goal(self):
        client = FakeClient(finished=False)

        result = self.executor(
            client, FakeArrivalMonitor()).move(self.target, 5.0)

        self.assertFalse(result.success)
        self.assertEqual('ready_trajectory_timeout', result.detail)
        self.assertEqual(1, client.cancelled)

    def test_ready_unstable_arrival_is_failure(self):
        client = FakeClient()

        result = self.executor(
            client, FakeArrivalMonitor(reached=False, error=0.04)).move(
                self.target, 5.0)

        self.assertFalse(result.success)
        self.assertEqual('ready_arrival_timeout', result.detail)
        self.assertAlmostEqual(0.04, result.max_error)

    def test_ready_goal_build_failure_is_bounded_failure(self):
        client = FakeClient()

        def fail_builder(target, duration):
            raise ValueError('bad ready goal')

        executor = ReadyTrajectoryExecutor(
            client, FakeArrivalMonitor(), fail_builder, duration_factory,
            succeeded_state=3, timeout_margin=2.0, arrival_timeout=3.0,
            arrival_position_tolerance=0.02,
            arrival_velocity_tolerance=0.03,
            arrival_stable_duration=0.25)
        result = executor.move(self.target, 5.0)

        self.assertFalse(result.success)
        self.assertEqual('ready_execution_exception:bad ready goal',
                         result.detail)
        self.assertEqual(1, client.cancelled)

class ArrivalTrackerTest(unittest.TestCase):
    names = ['j1', 'j2']
    target = [0.2, -0.3]

    def test_requires_continuous_low_error_and_low_velocity(self):
        tracker = ArrivalTracker(self.names)
        tracker.reset(self.target)

        reached, error = tracker.observe(
            1.0, self.names, [0.201, -0.301], [0.2, 0.0],
            0.02, 0.03, 0.25)
        self.assertFalse(reached)
        self.assertAlmostEqual(0.001, error)

        reached, unused = tracker.observe(
            1.1, self.names, [0.201, -0.301], [0.0, 0.0],
            0.02, 0.03, 0.25)
        self.assertFalse(reached)
        reached, unused = tracker.observe(
            1.36, self.names, [0.201, -0.301], [0.0, 0.0],
            0.02, 0.03, 0.25)
        self.assertTrue(reached)

    def test_disturbance_and_missing_joint_reset_stability(self):
        tracker = ArrivalTracker(self.names)
        tracker.reset(self.target)
        tracker.observe(2.0, self.names, self.target, [0.0, 0.0],
                        0.02, 0.03, 0.2)
        reached, error = tracker.observe(
            2.1, ['j1'], [0.2], [0.0], 0.02, 0.03, 0.2)
        self.assertFalse(reached)
        self.assertIsNone(error)
        reached, unused = tracker.observe(
            2.25, self.names, self.target, [0.0, 0.0],
            0.02, 0.03, 0.2)
        self.assertFalse(reached)
        reached, unused = tracker.observe(
            2.46, self.names, self.target, [0.0, 0.0],
            0.02, 0.03, 0.2)
        self.assertTrue(reached)


if __name__ == '__main__':
    unittest.main()
