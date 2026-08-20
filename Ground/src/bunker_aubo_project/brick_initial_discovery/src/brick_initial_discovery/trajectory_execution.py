from __future__ import division

import math
import time


class MotionResult(object):
    def __init__(self, success, detail, max_error=None, duration=0.0,
                 planned_duration=None):
        self.success = bool(success)
        self.detail = detail
        self.max_error = max_error
        self.duration = duration
        self.planned_duration = planned_duration


class ArrivalTracker(object):
    def __init__(self, joint_names):
        self.joint_names = list(joint_names)
        self.target = None
        self.stable_since = None

    def reset(self, target):
        self.target = dict(zip(self.joint_names, target))
        self.stable_since = None

    @staticmethod
    def _finite(value):
        return not math.isnan(value) and not math.isinf(value)

    def observe(self, stamp, names, positions, velocities,
                position_tolerance, velocity_tolerance, stable_duration):
        if self.target is None or len(names) != len(positions) or \
                len(names) != len(velocities):
            self.stable_since = None
            return False, None
        positions_by_name = dict(zip(names, positions))
        velocities_by_name = dict(zip(names, velocities))
        if not all(name in positions_by_name and name in velocities_by_name
                   for name in self.joint_names):
            self.stable_since = None
            return False, None
        errors = [abs(positions_by_name[name] - self.target[name])
                  for name in self.joint_names]
        speeds = [abs(velocities_by_name[name]) for name in self.joint_names]
        if not all(self._finite(value) for value in errors + speeds):
            self.stable_since = None
            return False, None
        maximum_error = max(errors)
        stable = maximum_error <= position_tolerance and \
            max(speeds) <= velocity_tolerance
        if not stable:
            self.stable_since = None
            return False, maximum_error
        if self.stable_since is None:
            self.stable_since = stamp
            return False, maximum_error
        return stamp - self.stable_since >= stable_duration, maximum_error


def _trajectory_from_plan(plan):
    if isinstance(plan, tuple):
        if len(plan) < 2 or not plan[0]:
            return None
        plan = plan[1]
    return getattr(plan, 'joint_trajectory', None)


class ReadyTrajectoryExecutor(object):
    def __init__(self, action_client, arrival_monitor, goal_builder,
                 duration_factory, succeeded_state, timeout_margin,
                 arrival_timeout, arrival_position_tolerance,
                 arrival_velocity_tolerance, arrival_stable_duration,
                 wall_time=None):
        self.action_client = action_client
        self.arrival_monitor = arrival_monitor
        self.goal_builder = goal_builder
        self.duration_factory = duration_factory
        self.succeeded_state = succeeded_state
        self.timeout_margin = timeout_margin
        self.arrival_timeout = arrival_timeout
        self.arrival_position_tolerance = arrival_position_tolerance
        self.arrival_velocity_tolerance = arrival_velocity_tolerance
        self.arrival_stable_duration = arrival_stable_duration
        self.wall_time = wall_time or time.time

    def move(self, target, motion_duration):
        started = self.wall_time()
        try:
            goal = self.goal_builder(target, motion_duration)
            self.action_client.send_goal(goal)
            if not self.action_client.wait_for_result(
                    self.duration_factory(
                        motion_duration + self.timeout_margin)):
                self.action_client.cancel_goal()
                return MotionResult(
                    False, 'ready_trajectory_timeout',
                    duration=self.wall_time() - started,
                    planned_duration=motion_duration)
            state = self.action_client.get_state()
            if state != self.succeeded_state:
                self.action_client.cancel_goal()
                return MotionResult(
                    False, 'ready_execution_failed:state_{}'.format(state),
                    max_error=self.arrival_monitor.current_max_error(target),
                    duration=self.wall_time() - started,
                    planned_duration=motion_duration)
            reached, maximum_error = self.arrival_monitor.wait_until_stable(
                target, self.arrival_timeout,
                self.arrival_position_tolerance,
                self.arrival_velocity_tolerance,
                self.arrival_stable_duration)
            if not reached:
                self.action_client.cancel_goal()
                return MotionResult(
                    False, 'ready_arrival_timeout',
                    max_error=maximum_error,
                    duration=self.wall_time() - started,
                    planned_duration=motion_duration)
            return MotionResult(
                True, 'ready_succeeded', max_error=maximum_error,
                duration=self.wall_time() - started,
                planned_duration=motion_duration)
        except Exception as error:
            self.action_client.cancel_goal()
            return MotionResult(
                False, 'ready_execution_exception:' + str(error),
                duration=self.wall_time() - started,
                planned_duration=motion_duration)


class PlannedTrajectoryExecutor(object):
    def __init__(self, joint_names, move_group, action_client,
                 arrival_monitor, goal_builder, duration_factory,
                 succeeded_state, plan_endpoint_tolerance,
                 trajectory_timeout_margin, arrival_timeout,
                 arrival_position_tolerance, arrival_velocity_tolerance,
                 arrival_stable_duration, wall_time=None):
        self.joint_names = list(joint_names)
        self.move_group = move_group
        self.action_client = action_client
        self.arrival_monitor = arrival_monitor
        self.goal_builder = goal_builder
        self.duration_factory = duration_factory
        self.succeeded_state = succeeded_state
        self.plan_endpoint_tolerance = plan_endpoint_tolerance
        self.trajectory_timeout_margin = trajectory_timeout_margin
        self.arrival_timeout = arrival_timeout
        self.arrival_position_tolerance = arrival_position_tolerance
        self.arrival_velocity_tolerance = arrival_velocity_tolerance
        self.arrival_stable_duration = arrival_stable_duration
        self.wall_time = wall_time or time.time

    @staticmethod
    def _finite(value):
        return not math.isnan(value) and not math.isinf(value)

    def _stop(self, cancel_goal):
        if cancel_goal:
            self.action_client.cancel_goal()
        self.move_group.stop()

    def _validated_trajectory(self, plan, target):
        trajectory = _trajectory_from_plan(plan)
        if trajectory is None or not getattr(trajectory, 'points', None):
            return None, 'planning_failed:empty_trajectory', None
        names = list(getattr(trajectory, 'joint_names', []))
        endpoint = list(trajectory.points[-1].positions)
        if len(names) != len(set(names)) or len(endpoint) != len(names) or \
                set(names) != set(self.joint_names):
            return None, 'planning_failed:joint_contract', None
        endpoint_by_name = dict(zip(names, endpoint))
        errors = [abs(endpoint_by_name[name] - value)
                  for name, value in zip(self.joint_names, target)]
        if not all(self._finite(value) for value in errors):
            return None, 'planning_failed:nonfinite_endpoint', None
        if max(errors) > self.plan_endpoint_tolerance:
            return None, 'planning_failed:endpoint_error', None
        planned_duration = trajectory.points[-1].time_from_start.to_sec()
        if not self._finite(planned_duration) or planned_duration <= 0.0:
            return None, 'planning_failed:invalid_duration', None
        return trajectory, None, planned_duration

    def move(self, target):
        started = self.wall_time()
        try:
            self.move_group.set_start_state_to_current_state()
            self.move_group.set_joint_value_target(
                dict(zip(self.joint_names, target)))
            plan = self.move_group.plan()
        except Exception as error:
            self._stop(False)
            return MotionResult(
                False, 'planning_exception:' + str(error),
                duration=self.wall_time() - started)
        trajectory, error, planned_duration = \
            self._validated_trajectory(plan, target)
        if error is not None:
            self._stop(False)
            return MotionResult(False, error,
                                duration=self.wall_time() - started)
        try:
            goal = self.goal_builder(trajectory)
            self.action_client.send_goal(goal)
            timeout = planned_duration + self.trajectory_timeout_margin
            if not self.action_client.wait_for_result(
                    self.duration_factory(timeout)):
                self._stop(True)
                return MotionResult(
                    False, 'trajectory_timeout',
                    duration=self.wall_time() - started,
                    planned_duration=planned_duration)
            state = self.action_client.get_state()
            if state != self.succeeded_state:
                status = self.action_client.get_goal_status_text()
                status = ' '.join(str(status).split())
                controller_result = self.action_client.get_result()
                error_code = getattr(controller_result, 'error_code', None)
                error_string = getattr(controller_result, 'error_string', '')
                error_string = ' '.join(str(error_string).split())
                maximum_error = self.arrival_monitor.current_max_error(target)
                error_detail = 'unknown' if maximum_error is None else \
                    '{:.6f}'.format(maximum_error)
                self._stop(True)
                return MotionResult(
                    False,
                    'execution_failed:state_{}:code_{}:{}:{}:'
                    'current_error_{}'.format(
                        state, error_code, error_string, status,
                        error_detail),
                    max_error=maximum_error,
                    duration=self.wall_time() - started,
                    planned_duration=planned_duration)
            reached, maximum_error = self.arrival_monitor.wait_until_stable(
                target, self.arrival_timeout,
                self.arrival_position_tolerance,
                self.arrival_velocity_tolerance,
                self.arrival_stable_duration)
            if not reached:
                self._stop(True)
                return MotionResult(
                    False, 'arrival_timeout', max_error=maximum_error,
                    duration=self.wall_time() - started,
                    planned_duration=planned_duration)
            self.move_group.stop()
            return MotionResult(
                True, 'motion_succeeded', max_error=maximum_error,
                duration=self.wall_time() - started,
                planned_duration=planned_duration)
        except Exception as error:
            self._stop(True)
            return MotionResult(
                False, 'execution_exception:' + str(error),
                duration=self.wall_time() - started,
                planned_duration=planned_duration)
